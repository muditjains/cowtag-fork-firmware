#ifndef ML_INFERENCE_H_
#define ML_INFERENCE_H_

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

struct ml_infer_result {
	int status;
	int top_index;
	int32_t top_score_q;
	uint32_t infer_us;
};

struct ml_perf_metrics {
	uint8_t model_loaded;
	uint32_t model_bytes;
	uint32_t input_bytes;
	uint32_t output_bytes;
	uint32_t arena_config_bytes;
	uint32_t arena_used_bytes;
	uint32_t init_ms;
	uint32_t infer_count;
	uint32_t infer_last_us;
	uint32_t infer_avg_us;
	uint32_t infer_max_us;
};

int ml_init(void);
int ml_is_ready(void);
int ml_get_metrics(struct ml_perf_metrics *metrics);
int ml_infer_window6(const int64_t *window_flat,
		     size_t sample_count,
		     struct ml_infer_result *result);

#ifdef __cplusplus
}
#endif

#endif /* ML_INFERENCE_H_ */
