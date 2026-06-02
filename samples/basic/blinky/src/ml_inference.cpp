#include "ml_inference.h"

#include <errno.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/sys/time_units.h>

#include <tensorflow/lite/c/common.h>
#include <tensorflow/lite/micro/micro_interpreter.h>
#include <tensorflow/lite/micro/micro_mutable_op_resolver.h>
#include <tensorflow/lite/schema/schema_generated.h>

#include "path_b_model_data.h"

namespace {

constexpr size_t kTensorArenaSize = 24 * 1024;
alignas(16) uint8_t tensor_arena[kTensorArenaSize];

const tflite::Model *model;
tflite::MicroInterpreter *interpreter;
TfLiteTensor *input_tensor;
TfLiteTensor *output_tensor;
bool ml_ready;
struct ml_perf_metrics perf;
uint64_t infer_total_us;

int32_t clamp_to_int8(float value)
{
	if (value > 127.0f) {
		return 127;
	}
	if (value < -128.0f) {
		return -128;
	}
	return (int32_t)value;
}

size_t output_element_count(const TfLiteTensor *tensor)
{
	size_t count = 1U;

	if (!tensor || !tensor->dims) {
		return 0U;
	}

	for (int i = 0; i < tensor->dims->size; i++) {
		if (tensor->dims->data[i] <= 0) {
			return 0U;
		}
		count *= (size_t)tensor->dims->data[i];
	}

	return count;
}

} /* namespace */

int ml_init(void)
{
	int64_t t0_ms = k_uptime_get();
	static tflite::MicroMutableOpResolver<12> resolver;
	static tflite::MicroInterpreter static_interpreter(
		tflite::GetModel(g_path_b_model),
		resolver,
		tensor_arena,
		kTensorArenaSize);
	static bool ops_registered;

	ml_ready = false;
	memset(&perf, 0, sizeof(perf));
	infer_total_us = 0U;
	perf.model_bytes = g_path_b_model_len;
	perf.arena_config_bytes = (uint32_t)kTensorArenaSize;

	model = tflite::GetModel(g_path_b_model);
	if (!model) {
		printf("ML init failed: null model\n");
		return -EINVAL;
	}
	if (model->version() != TFLITE_SCHEMA_VERSION) {
		printf("ML schema mismatch: model=%d runtime=%d\n",
		       model->version(), TFLITE_SCHEMA_VERSION);
		return -EINVAL;
	}

	if (!ops_registered) {
		(void)resolver.AddConv2D();
		(void)resolver.AddExpandDims();
		(void)resolver.AddSqueeze();
		(void)resolver.AddMean();
		(void)resolver.AddFullyConnected();
		(void)resolver.AddRelu();
		(void)resolver.AddReshape();
		(void)resolver.AddSoftmax();
		(void)resolver.AddQuantize();
		(void)resolver.AddDequantize();
		(void)resolver.AddAdd();
		(void)resolver.AddMul();
		ops_registered = true;
	}

	interpreter = &static_interpreter;
	if (interpreter->AllocateTensors() != kTfLiteOk) {
		printf("ML AllocateTensors failed (arena=%uB)\n", (unsigned int)kTensorArenaSize);
		return -ENOMEM;
	}

	input_tensor = interpreter->input(0);
	output_tensor = interpreter->output(0);
	if (!input_tensor || !output_tensor) {
		printf("ML init failed: missing tensors\n");
		return -EINVAL;
	}

	if (input_tensor->type != kTfLiteInt8 &&
	    input_tensor->type != kTfLiteFloat32) {
		printf("ML unsupported input type=%d (expected int8/float32)\n", input_tensor->type);
		return -ENOTSUP;
	}
	if (output_tensor->type != kTfLiteInt8 &&
	    output_tensor->type != kTfLiteFloat32) {
		printf("ML unsupported output type=%d (expected int8/float32)\n", output_tensor->type);
		return -ENOTSUP;
	}

	perf.model_loaded = 1U;
	perf.input_bytes = (uint32_t)input_tensor->bytes;
	perf.output_bytes = (uint32_t)output_tensor->bytes;
	perf.arena_used_bytes = (uint32_t)interpreter->arena_used_bytes();
	perf.init_ms = (uint32_t)(k_uptime_get() - t0_ms);

	printf("ML ready: model=%uB in=%uB out=%uB arena=%u/%uB init=%ums\n",
	       perf.model_bytes,
	       perf.input_bytes,
	       perf.output_bytes,
	       perf.arena_used_bytes,
	       perf.arena_config_bytes,
	       perf.init_ms);

	ml_ready = true;
	return 0;
}

int ml_is_ready(void)
{
	return ml_ready ? 1 : 0;
}

int ml_get_metrics(struct ml_perf_metrics *metrics)
{
	if (!metrics) {
		return -EINVAL;
	}
	*metrics = perf;
	return 0;
}

int ml_infer_window6(const int64_t *window_flat,
		     size_t sample_count,
		     struct ml_infer_result *result)
{
	const size_t features_per_sample = 6U;
	const size_t provided_values = sample_count * features_per_sample;
	size_t input_elem_count;
	size_t output_count;
	size_t best_index;
	int32_t best_score_q;
	float best_score_f;
	uint32_t c0;
	uint32_t c1;
	uint32_t infer_us;

	if (result) {
		result->status = -ENODEV;
		result->top_index = -1;
		result->top_score_q = 0;
		result->infer_us = 0;
	}

	if (!ml_ready || !interpreter || !input_tensor || !output_tensor) {
		return -ENODEV;
	}
	if (!window_flat || sample_count == 0U) {
		return -EINVAL;
	}

	if (input_tensor->type == kTfLiteInt8) {
		input_elem_count = (size_t)input_tensor->bytes;
	} else if (input_tensor->type == kTfLiteFloat32) {
		input_elem_count = (size_t)input_tensor->bytes / sizeof(float);
	} else {
		printf("ML unsupported input type=%d (expected int8/float32)\n", input_tensor->type);
		return -ENOTSUP;
	}

	for (size_t i = 0U; i < input_elem_count; i++) {
		float normalized = 0.0f;
		if (i < provided_values) {
			normalized = (float)window_flat[i] / 1000.0f;
		}

		if (input_tensor->type == kTfLiteInt8) {
			float scaled = normalized / input_tensor->params.scale;
			float shifted = scaled + (float)input_tensor->params.zero_point;
			input_tensor->data.int8[i] = (int8_t)clamp_to_int8(roundf(shifted));
		} else {
			input_tensor->data.f[i] = normalized;
		}
	}

	c0 = k_cycle_get_32();
	if (interpreter->Invoke() != kTfLiteOk) {
		return -EIO;
	}
	c1 = k_cycle_get_32();
	infer_us = (uint32_t)k_cyc_to_us_floor64((uint64_t)(c1 - c0));

	output_count = output_element_count(output_tensor);
	if (output_count == 0U) {
		return -EINVAL;
	}

	if (output_tensor->type == kTfLiteInt8) {
		best_index = 0U;
		best_score_q = output_tensor->data.int8[0];
		for (size_t i = 1U; i < output_count; i++) {
			int32_t score_q = output_tensor->data.int8[i];
			if (score_q > best_score_q) {
				best_score_q = score_q;
				best_index = i;
			}
		}
	} else if (output_tensor->type == kTfLiteFloat32) {
		best_index = 0U;
		best_score_f = output_tensor->data.f[0];
		for (size_t i = 1U; i < output_count; i++) {
			float score_f = output_tensor->data.f[i];
			if (score_f > best_score_f) {
				best_score_f = score_f;
				best_index = i;
			}
		}
		best_score_q = (int32_t)lrintf(best_score_f * 1000.0f);
	} else {
		printf("ML unsupported output type=%d (expected int8/float32)\n", output_tensor->type);
		return -ENOTSUP;
	}

	perf.infer_count++;
	perf.infer_last_us = infer_us;
	if (infer_us > perf.infer_max_us) {
		perf.infer_max_us = infer_us;
	}
	infer_total_us += infer_us;
	perf.infer_avg_us = (uint32_t)(infer_total_us / perf.infer_count);

	if (result) {
		result->status = 0;
		result->top_index = (int)best_index;
		result->top_score_q = best_score_q;
		result->infer_us = infer_us;
	}

	return 0;
}
