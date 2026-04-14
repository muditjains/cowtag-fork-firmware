/*
 * Copyright (c) 2016 Intel Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <limits.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/hci.h>
#include <bluetooth/services/nus.h>

#define SLEEP_TIME_MS 1000
#define DEVICE_NAME CONFIG_BT_DEVICE_NAME
#define DEVICE_NAME_LEN (sizeof(DEVICE_NAME) - 1)
#define TAG_ID 27U
#define ADV_COMPANY_ID 0xFFFFU
#define ADV_SCHEMA_VERSION 1U
#define ADV_BATTERY_DUMMY_PERCENT 84U
#define ADV_ACTIVITY_DUMMY_LEVEL 2U
#define ADV_ALARM_DUMMY_FLAGS 0x01U

#define IMU_NODE DT_ALIAS(imu0)
#define DIE_TEMP_NODE DT_ALIAS(die_temp0)
#define LED0_NODE DT_ALIAS(led0)

#if !DT_NODE_EXISTS(IMU_NODE) || !DT_NODE_HAS_STATUS(IMU_NODE, okay)
#error "No enabled imu0 alias found."
#endif

#if DT_NODE_EXISTS(DIE_TEMP_NODE) && DT_NODE_HAS_STATUS(DIE_TEMP_NODE, okay)
#define HAVE_DIE_TEMP 1
#else
#define HAVE_DIE_TEMP 0
#endif

static const struct device *const imu = DEVICE_DT_GET(IMU_NODE);
#if HAVE_DIE_TEMP
static const struct device *const die_temp = DEVICE_DT_GET(DIE_TEMP_NODE);
#endif
#if DT_NODE_EXISTS(LED0_NODE) && DT_NODE_HAS_STATUS(LED0_NODE, okay)
static const struct gpio_dt_spec status_led = GPIO_DT_SPEC_GET(LED0_NODE, gpios);
#define HAVE_STATUS_LED 1
#else
#define HAVE_STATUS_LED 0
#endif
static bool status_led_ready;

static struct bt_conn *current_conn;
static bool notify_enabled;
static bool template_sent;
static uint32_t telemetry_seq;

struct cow_adv_status {
	uint16_t company_id_le;
	uint8_t schema_version;
	uint8_t tag_id;
	uint8_t battery_percent;
	uint8_t activity_level;
	uint8_t alarm_flags;
	uint16_t sequence_number_le;
} __packed;

static struct cow_adv_status adv_status = {
	.company_id_le = sys_cpu_to_le16(ADV_COMPANY_ID),
	.schema_version = ADV_SCHEMA_VERSION,
	.tag_id = TAG_ID,
	.battery_percent = ADV_BATTERY_DUMMY_PERCENT,
	.activity_level = ADV_ACTIVITY_DUMMY_LEVEL,
	.alarm_flags = ADV_ALARM_DUMMY_FLAGS,
	.sequence_number_le = 0,
};

static const struct bt_data ad[] = {
	BT_DATA_BYTES(BT_DATA_FLAGS, (BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR)),
	BT_DATA(BT_DATA_NAME_COMPLETE, DEVICE_NAME, DEVICE_NAME_LEN),
	BT_DATA(BT_DATA_MANUFACTURER_DATA, &adv_status, sizeof(adv_status)),
};

static const struct bt_data sd[] = {
	BT_DATA_BYTES(BT_DATA_UUID128_ALL, BT_UUID_NUS_VAL),
};

static void adv_status_set_sequence(uint32_t sequence_number)
{
	adv_status.sequence_number_le = sys_cpu_to_le16((uint16_t)sequence_number);
}

static int ble_advertising_update(uint32_t sequence_number)
{
	int err;

	adv_status_set_sequence(sequence_number);

	if (current_conn) {
		return 0;
	}

	err = bt_le_adv_update_data(ad, ARRAY_SIZE(ad), sd, ARRAY_SIZE(sd));
	if (err < 0) {
		return err;
	}

	return 0;
}

static int nus_send_chunked(struct bt_conn *conn, const char *msg, size_t len)
{
	size_t offset = 0;
	uint16_t mtu_payload = 20;

	if (!conn || !msg || len == 0) {
		return -EINVAL;
	}

	if (bt_gatt_get_mtu(conn) > 3) {
		mtu_payload = bt_gatt_get_mtu(conn) - 3;
	}

	while (offset < len) {
		size_t chunk = MIN(len - offset, (size_t)mtu_payload);
		int err = bt_nus_send(conn, (const uint8_t *)&msg[offset], (uint16_t)chunk);

		if (err < 0) {
			return err;
		}

		offset += chunk;
	}

	return 0;
}

static int imu_configure(const struct device *dev)
{
	struct sensor_value accel_fs;
	struct sensor_value gyro_fs;
	struct sensor_value odr = { .val1 = 416, .val2 = 0 };
	int ret;

	/* Configure accel to 416 Hz and +/-4g. */
	ret = sensor_attr_set(dev, SENSOR_CHAN_ACCEL_XYZ,
			      SENSOR_ATTR_SAMPLING_FREQUENCY, &odr);
	if (ret < 0) {
		return ret;
	}

	sensor_g_to_ms2(4, &accel_fs);
	ret = sensor_attr_set(dev, SENSOR_CHAN_ACCEL_XYZ,
			      SENSOR_ATTR_FULL_SCALE, &accel_fs);
	if (ret < 0) {
		return ret;
	}

	/* Configure gyro to 416 Hz and +/-500 dps. */
	ret = sensor_attr_set(dev, SENSOR_CHAN_GYRO_XYZ,
			      SENSOR_ATTR_SAMPLING_FREQUENCY, &odr);
	if (ret < 0) {
		return ret;
	}

	sensor_degrees_to_rad(500, &gyro_fs);
	ret = sensor_attr_set(dev, SENSOR_CHAN_GYRO_XYZ,
			      SENSOR_ATTR_FULL_SCALE, &gyro_fs);
	if (ret < 0) {
		return ret;
	}

	return 0;
}

static int ble_advertising_start(void)
{
	int err;

	adv_status_set_sequence(telemetry_seq);
	err = bt_le_adv_start(BT_LE_ADV_CONN_FAST_1, ad, ARRAY_SIZE(ad), sd, ARRAY_SIZE(sd));
	if (err < 0) {
		return err;
	}

	printf("BLE advertising as \"%s\" (tag=%u bat=%u%% act=%u flags=0x%02x seq=%u)\n",
	       DEVICE_NAME, adv_status.tag_id, adv_status.battery_percent,
	       adv_status.activity_level, adv_status.alarm_flags, telemetry_seq);
	return 0;
}

static void connected(struct bt_conn *conn, uint8_t err)
{
	char addr[BT_ADDR_LE_STR_LEN];

	if (err) {
		printf("BLE connect failed: 0x%02x\n", err);
		return;
	}

	bt_addr_le_to_str(bt_conn_get_dst(conn), addr, sizeof(addr));
	printf("BLE connected: %s\n", addr);

	if (current_conn) {
		bt_conn_unref(current_conn);
	}
	current_conn = bt_conn_ref(conn);
}

static void disconnected(struct bt_conn *conn, uint8_t reason)
{
	char addr[BT_ADDR_LE_STR_LEN];

	bt_addr_le_to_str(bt_conn_get_dst(conn), addr, sizeof(addr));
	printf("BLE disconnected: %s (0x%02x)\n", addr, reason);

	if (current_conn) {
		bt_conn_unref(current_conn);
		current_conn = NULL;
	}
	notify_enabled = false;
	template_sent = false;

	if (ble_advertising_start() < 0) {
		printf("BLE advertising restart failed\n");
	}
}

BT_CONN_CB_DEFINE(conn_callbacks) = {
	.connected = connected,
	.disconnected = disconnected,
};

static void nus_send_enabled(enum bt_nus_send_status status)
{
	notify_enabled = (status == BT_NUS_SEND_STATUS_ENABLED);
	template_sent = false;
	printf("NUS notifications: %s\n", notify_enabled ? "enabled" : "disabled");
}

static struct bt_nus_cb nus_cb = {
	.send_enabled = nus_send_enabled,
};

static int ble_init(void)
{
	int err;

	err = bt_enable(NULL);
	if (err < 0) {
		return err;
	}

	printf("Bluetooth initialized\n");

	err = bt_nus_init(&nus_cb);
	if (err < 0) {
		return err;
	}

	return ble_advertising_start();
}

static int status_led_init(void)
{
#if HAVE_STATUS_LED
	int ret;

	if (!gpio_is_ready_dt(&status_led)) {
		return -ENODEV;
	}

	ret = gpio_pin_configure_dt(&status_led, GPIO_OUTPUT_INACTIVE);
	if (ret < 0) {
		return ret;
	}

	status_led_ready = true;
#endif
	return 0;
}

static void blink_forever(uint32_t period_ms)
{
	bool on = false;

	while (1) {
		if (status_led_ready) {
			on = !on;
			(void)gpio_pin_set_dt(&status_led, on);
		}
		k_msleep(period_ms);
	}
}

int main(void)
{
	struct sensor_value accel[3];
	struct sensor_value gyro[3];
	struct sensor_value temp = {0};
	char payload[220];
	bool temp_enabled = false;
	bool led_on = false;
	int ret;

	ret = status_led_init();
	if (ret < 0) {
		printf("Status LED init failed: %d (continuing without LED)\n", ret);
	} else {
		/* Quick startup blink to prove firmware is running after reset. */
		for (int i = 0; i < 3; i++) {
			(void)gpio_pin_set_dt(&status_led, 1);
			k_msleep(80);
			(void)gpio_pin_set_dt(&status_led, 0);
			k_msleep(80);
		}
	}

	if (!device_is_ready(imu)) {
		printf("IMU device not ready: %s\n", imu->name);
		blink_forever(150);
	}

	ret = imu_configure(imu);
	if (ret < 0) {
		printf("IMU configure failed: %d\n", ret);
		blink_forever(150);
	}

#if HAVE_DIE_TEMP
	if (device_is_ready(die_temp)) {
		temp_enabled = true;
	} else {
		printf("Die-temp device not ready: %s (continuing without temp)\n", die_temp->name);
	}
#else
	printf("No die-temp0 alias found (continuing without temp)\n");
#endif

	ret = ble_init();
	if (ret < 0) {
		printf("BLE init failed: %d\n", ret);
		blink_forever(150);
	}

	printf("Sending BLE NUS payload: seq + accel + gyro + optional die-temp\n");

	while (1) {
		int64_t ax_mms2, ay_mms2, az_mms2;
		int64_t gx_mrads, gy_mrads, gz_mrads;
		int64_t temp_centi = INT32_MIN;
		int64_t ts_ms;
		int len;

		ret = sensor_sample_fetch(imu);
		if (ret < 0) {
			printf("IMU fetch failed: %d\n", ret);
			blink_forever(150);
		}

		ret = sensor_channel_get(imu, SENSOR_CHAN_ACCEL_XYZ, accel);
		if (ret < 0) {
			printf("Accel read failed: %d\n", ret);
			blink_forever(150);
		}

		ret = sensor_channel_get(imu, SENSOR_CHAN_GYRO_XYZ, gyro);
		if (ret < 0) {
			printf("Gyro read failed: %d\n", ret);
			blink_forever(150);
		}

		ax_mms2 = sensor_value_to_milli(&accel[0]);
		ay_mms2 = sensor_value_to_milli(&accel[1]);
		az_mms2 = sensor_value_to_milli(&accel[2]);
		gx_mrads = sensor_value_to_milli(&gyro[0]);
		gy_mrads = sensor_value_to_milli(&gyro[1]);
		gz_mrads = sensor_value_to_milli(&gyro[2]);

		if (temp_enabled) {
			ret = sensor_sample_fetch(die_temp);
			if (ret >= 0) {
				ret = sensor_channel_get(die_temp, SENSOR_CHAN_DIE_TEMP, &temp);
			}

			if (ret >= 0) {
				temp_centi = sensor_value_to_centi(&temp);
			}
		}

		if (temp_centi != INT32_MIN) {
			ts_ms = k_uptime_get();
			len = snprintf(payload, sizeof(payload),
				       "n=%lu,ts_ms=%lld,ts_unix=0,tag=%u,ax=%lld,ay=%lld,az=%lld,gx=%lld,gy=%lld,gz=%lld,t=%lld\n",
				       (unsigned long)telemetry_seq, (long long)ts_ms, TAG_ID,
				       (long long)ax_mms2,
				       (long long)ay_mms2, (long long)az_mms2,
				       (long long)gx_mrads, (long long)gy_mrads,
				       (long long)gz_mrads, (long long)temp_centi);
		} else {
			ts_ms = k_uptime_get();
			len = snprintf(payload, sizeof(payload),
				       "n=%lu,ts_ms=%lld,ts_unix=0,tag=%u,ax=%lld,ay=%lld,az=%lld,gx=%lld,gy=%lld,gz=%lld,t=NA\n",
				       (unsigned long)telemetry_seq, (long long)ts_ms, TAG_ID,
				       (long long)ax_mms2,
				       (long long)ay_mms2, (long long)az_mms2,
				       (long long)gx_mrads, (long long)gy_mrads,
				       (long long)gz_mrads);
		}

		if (len < 0 || len >= sizeof(payload)) {
			printf("Payload formatting failed\n");
			blink_forever(150);
		}

		if (current_conn && notify_enabled) {
			if (!template_sent) {
				static const char *const template_payload =
					"tpl:raw_accel_samples=TODO,step_count_window=TODO,posture_history=TODO,timestamp_unix=TODO,calibration_info=TODO,firmware_version=TODO,telemetry_batch=TODO\n";
				int t_ret = nus_send_chunked(current_conn, template_payload,
							     strlen(template_payload));

				if (t_ret < 0) {
					printf("BLE template send failed: %d\n", t_ret);
				} else {
					printf("BLE template sent\n");
					template_sent = true;
				}
			}

			ret = nus_send_chunked(current_conn, payload, (size_t)len);
			if (ret < 0) {
				printf("BLE send failed: %d\n", ret);
			} else {
				printf("BLE TX %lu | %s", (unsigned long)telemetry_seq, payload);
			}
		} else {
			printf("Local %lu | %s", (unsigned long)telemetry_seq, payload);
		}

#if HAVE_STATUS_LED
		led_on = !led_on;
		(void)gpio_pin_set_dt(&status_led, led_on);
#endif

		telemetry_seq++;
		ret = ble_advertising_update(telemetry_seq);
		if (ret < 0) {
			printf("BLE advertising update failed: %d\n", ret);
		}

		k_msleep(SLEEP_TIME_MS);
	}

	return 0;
}
