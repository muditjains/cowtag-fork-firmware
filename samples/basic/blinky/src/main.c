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
#include <zephyr/fs/fs.h>
#include <zephyr/storage/disk_access.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/hci.h>
#include <bluetooth/services/nus.h>
#include <ff.h>

#define SLEEP_TIME_MS 1000
#define DEVICE_NAME CONFIG_BT_DEVICE_NAME
#define DEVICE_NAME_LEN (sizeof(DEVICE_NAME) - 1)
#define TAG_ID 27U
#define ADV_COMPANY_ID 0xFFFFU
#define ADV_SCHEMA_VERSION 1U
#define ADV_BATTERY_DUMMY_PERCENT 84U
#define ADV_ACTIVITY_DUMMY_LEVEL 2U
#define ADV_ALARM_DUMMY_FLAGS 0x01U
#define SD_DISK_DRIVE_NAME "SD"
#define SD_MOUNT_POINT "/SD:"
#define SD_LOG_FILE "/SD:/cowtag.csv"
#define SD_INIT_RETRIES 5
#define SD_INIT_RETRY_DELAY_MS 200

enum app_feature {
	APP_FEATURE_IMU = BIT(0),
	APP_FEATURE_DIE_TEMP = BIT(1),
	APP_FEATURE_BLE = BIT(2),
	APP_FEATURE_BLE_TEMPLATE = BIT(3),
	APP_FEATURE_ADV_UPDATE = BIT(4),
	APP_FEATURE_SD_LOGGING = BIT(5),
	APP_FEATURE_STATUS_LED = BIT(6),
};

/*
 * Feature switchboard.
 * Add/remove bits here to activate/deactivate features.
 * Keep SD logging disabled until the SD module is physically wired.
 */
static uint32_t app_feature_mask =
	APP_FEATURE_IMU |
	APP_FEATURE_DIE_TEMP |
	APP_FEATURE_BLE;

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
K_MUTEX_DEFINE(bt_state_lock);
static uint32_t telemetry_seq;
static bool sd_mounted;
static FATFS fat_fs;
static struct fs_mount_t sd_mount = {
	.type = FS_FATFS,
	.fs_data = &fat_fs,
};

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

struct telemetry_sample {
	uint32_t seq;
	int64_t ts_ms;
	int64_t ax_mms2;
	int64_t ay_mms2;
	int64_t az_mms2;
	int64_t gx_mrads;
	int64_t gy_mrads;
	int64_t gz_mrads;
	int64_t temp_centi;
	bool temp_valid;
	char payload[220];
	int payload_len;
};

struct ble_tx_status {
	bool ble_feature_on;
	bool conn_present;
	bool notify_on;
	bool sent;
	int send_err;
};

static bool feature_enabled(enum app_feature feature)
{
	return (app_feature_mask & feature) != 0U;
}

static void feature_set(enum app_feature feature, bool enabled)
{
	if (enabled) {
		app_feature_mask |= feature;
	} else {
		app_feature_mask &= ~feature;
	}
}

static void feature_print_config(void)
{
	printf("Features: imu=%d temp=%d ble=%d ble_tpl=%d adv_upd=%d sd=%d led=%d\n",
	       feature_enabled(APP_FEATURE_IMU),
	       feature_enabled(APP_FEATURE_DIE_TEMP),
	       feature_enabled(APP_FEATURE_BLE),
	       feature_enabled(APP_FEATURE_BLE_TEMPLATE),
	       feature_enabled(APP_FEATURE_ADV_UPDATE),
	       feature_enabled(APP_FEATURE_SD_LOGGING),
	       feature_enabled(APP_FEATURE_STATUS_LED));
}

static void sd_card_print_hw_diag(void)
{
#if DT_NODE_EXISTS(DT_NODELABEL(sdhc0))
	const struct device *const sdhc_dev = DEVICE_DT_GET(DT_NODELABEL(sdhc0));
	const struct device *const spi_dev = DEVICE_DT_GET(DT_PARENT(DT_NODELABEL(sdhc0)));

	printf("SDHC dev=%s ready=%d\n", sdhc_dev->name, device_is_ready(sdhc_dev));
	printf("SDHC SPI bus=%s ready=%d\n", spi_dev->name, device_is_ready(spi_dev));
#else
	printf("SDHC node not found in devicetree\n");
#endif
}

static void sd_card_print_ioctl_diag(const char *stage)
{
	uint32_t value = 0;
	int err;

	err = disk_access_ioctl(SD_DISK_DRIVE_NAME, DISK_IOCTL_GET_SECTOR_COUNT, &value);
	printf("SD %s ioctl sector_count: err=%d val=%u\n", stage, err, value);

	value = 0;
	err = disk_access_ioctl(SD_DISK_DRIVE_NAME, DISK_IOCTL_GET_SECTOR_SIZE, &value);
	printf("SD %s ioctl sector_size: err=%d val=%u\n", stage, err, value);

	value = 0;
	err = disk_access_ioctl(SD_DISK_DRIVE_NAME, DISK_IOCTL_GET_ERASE_BLOCK_SZ, &value);
	printf("SD %s ioctl erase_block: err=%d val=%u\n", stage, err, value);
}

static int sd_card_mount(void)
{
	uint32_t block_count = 0;
	uint32_t block_size = 0;
	uint64_t memory_size_mb;
	struct fs_file_t file;
	struct fs_dirent entry = {0};
	static const char *const header =
		"seq,ts_ms,tag,ax_mms2,ay_mms2,az_mms2,gx_mrads,gy_mrads,gz_mrads,temp_centi\n";
	int err;

	/* Some SD modules need additional power-up time before first SPI transaction. */
	k_msleep(250);
	sd_card_print_hw_diag();
	sd_card_print_ioctl_diag("pre-init");

	for (int attempt = 1; attempt <= SD_INIT_RETRIES; attempt++) {
		err = disk_access_ioctl(SD_DISK_DRIVE_NAME, DISK_IOCTL_CTRL_INIT, NULL);
		if (err == 0) {
			break;
		}

		printf("SD init attempt %d/%d failed: %d\n", attempt, SD_INIT_RETRIES, err);
		if (err == -EIO) {
			printf("SD link error (-EIO): check D8/D9/D10/D7 wiring, power rail, and card seating\n");
		}
		sd_card_print_ioctl_diag("after-fail");
		k_msleep(SD_INIT_RETRY_DELAY_MS);
	}

	if (err != 0) {
		printf("SD init failed: %d\n", err);
		return err;
	}
	sd_card_print_ioctl_diag("post-init");

	if (disk_access_ioctl(SD_DISK_DRIVE_NAME, DISK_IOCTL_GET_SECTOR_COUNT, &block_count) == 0 &&
	    disk_access_ioctl(SD_DISK_DRIVE_NAME, DISK_IOCTL_GET_SECTOR_SIZE, &block_size) == 0) {
		memory_size_mb = (uint64_t)block_count * block_size;
		printf("SD sectors=%u sector_size=%u size_mb=%u\n",
		       block_count, block_size, (uint32_t)(memory_size_mb >> 20));
	}

	sd_mount.mnt_point = SD_MOUNT_POINT;
	err = fs_mount(&sd_mount);
	if (err != FR_OK) {
		printf("SD mount failed: %d\n", err);
		return err;
	}

	sd_mounted = true;
	printf("SD mounted at %s\n", SD_MOUNT_POINT);

	if (fs_stat(SD_LOG_FILE, &entry) < 0 || entry.size == 0U) {
		fs_file_t_init(&file);
		err = fs_open(&file, SD_LOG_FILE, FS_O_CREATE | FS_O_WRITE | FS_O_APPEND);
		if (err < 0) {
			printf("SD open log failed: %d\n", err);
			return err;
		}

		if (fs_write(&file, header, strlen(header)) < 0) {
			printf("SD write header failed\n");
		}

		(void)fs_close(&file);
	}

	return 0;
}

static int sd_card_append_line(const char *line, size_t len)
{
	struct fs_file_t file;
	ssize_t wrote;
	int err;

	if (!sd_mounted || !line || len == 0U) {
		return -ENODEV;
	}

	fs_file_t_init(&file);
	err = fs_open(&file, SD_LOG_FILE, FS_O_CREATE | FS_O_WRITE | FS_O_APPEND);
	if (err < 0) {
		return err;
	}

	wrote = fs_write(&file, line, len);
	(void)fs_close(&file);
	if (wrote < 0) {
		return (int)wrote;
	}
	if ((size_t)wrote != len) {
		return -EIO;
	}

	return 0;
}

static void adv_status_set_sequence(uint32_t sequence_number)
{
	adv_status.sequence_number_le = sys_cpu_to_le16((uint16_t)sequence_number);
}

static int ble_advertising_update(uint32_t sequence_number)
{
	bool connected;
	int err;

	adv_status_set_sequence(sequence_number);

	k_mutex_lock(&bt_state_lock, K_FOREVER);
	connected = (current_conn != NULL);
	k_mutex_unlock(&bt_state_lock);
	if (connected) {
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

	k_mutex_lock(&bt_state_lock, K_FOREVER);
	if (current_conn) {
		bt_conn_unref(current_conn);
	}
	current_conn = bt_conn_ref(conn);
	notify_enabled = false;
	template_sent = false;
	k_mutex_unlock(&bt_state_lock);
}

static void disconnected(struct bt_conn *conn, uint8_t reason)
{
	char addr[BT_ADDR_LE_STR_LEN];

	bt_addr_le_to_str(bt_conn_get_dst(conn), addr, sizeof(addr));
	printf("BLE disconnected: %s (0x%02x)\n", addr, reason);

	k_mutex_lock(&bt_state_lock, K_FOREVER);
	if (current_conn) {
		bt_conn_unref(current_conn);
		current_conn = NULL;
	}
	notify_enabled = false;
	template_sent = false;
	k_mutex_unlock(&bt_state_lock);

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
	k_mutex_lock(&bt_state_lock, K_FOREVER);
	notify_enabled = (status == BT_NUS_SEND_STATUS_ENABLED);
	template_sent = false;
	k_mutex_unlock(&bt_state_lock);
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

static int telemetry_sample_collect(struct telemetry_sample *sample, bool temp_enabled)
{
	struct sensor_value accel[3];
	struct sensor_value gyro[3];
	struct sensor_value temp = {0};
	int ret;

	if (!sample) {
		return -EINVAL;
	}

	sample->seq = telemetry_seq;
	sample->ts_ms = k_uptime_get();
	sample->temp_valid = false;
	sample->temp_centi = INT32_MIN;

	if (feature_enabled(APP_FEATURE_IMU)) {
		ret = sensor_sample_fetch(imu);
		if (ret < 0) {
			return ret;
		}

		ret = sensor_channel_get(imu, SENSOR_CHAN_ACCEL_XYZ, accel);
		if (ret < 0) {
			return ret;
		}

		ret = sensor_channel_get(imu, SENSOR_CHAN_GYRO_XYZ, gyro);
		if (ret < 0) {
			return ret;
		}

		sample->ax_mms2 = sensor_value_to_milli(&accel[0]);
		sample->ay_mms2 = sensor_value_to_milli(&accel[1]);
		sample->az_mms2 = sensor_value_to_milli(&accel[2]);
		sample->gx_mrads = sensor_value_to_milli(&gyro[0]);
		sample->gy_mrads = sensor_value_to_milli(&gyro[1]);
		sample->gz_mrads = sensor_value_to_milli(&gyro[2]);
	} else {
		sample->ax_mms2 = 0;
		sample->ay_mms2 = 0;
		sample->az_mms2 = 0;
		sample->gx_mrads = 0;
		sample->gy_mrads = 0;
		sample->gz_mrads = 0;
	}

	if (feature_enabled(APP_FEATURE_DIE_TEMP) && temp_enabled) {
		ret = sensor_sample_fetch(die_temp);
		if (ret >= 0) {
			ret = sensor_channel_get(die_temp, SENSOR_CHAN_DIE_TEMP, &temp);
		}

		if (ret >= 0) {
			sample->temp_centi = sensor_value_to_centi(&temp);
			sample->temp_valid = true;
		}
	}

	if (sample->temp_valid) {
		sample->payload_len = snprintf(
			sample->payload, sizeof(sample->payload),
			"n=%lu,ts_ms=%lld,ts_unix=0,tag=%u,ax=%lld,ay=%lld,az=%lld,gx=%lld,gy=%lld,gz=%lld,t=%lld\n",
			(unsigned long)sample->seq, (long long)sample->ts_ms, TAG_ID,
			(long long)sample->ax_mms2, (long long)sample->ay_mms2,
			(long long)sample->az_mms2, (long long)sample->gx_mrads,
			(long long)sample->gy_mrads, (long long)sample->gz_mrads,
			(long long)sample->temp_centi);
	} else {
		sample->payload_len = snprintf(
			sample->payload, sizeof(sample->payload),
			"n=%lu,ts_ms=%lld,ts_unix=0,tag=%u,ax=%lld,ay=%lld,az=%lld,gx=%lld,gy=%lld,gz=%lld,t=NA\n",
			(unsigned long)sample->seq, (long long)sample->ts_ms, TAG_ID,
			(long long)sample->ax_mms2, (long long)sample->ay_mms2,
			(long long)sample->az_mms2, (long long)sample->gx_mrads,
			(long long)sample->gy_mrads, (long long)sample->gz_mrads);
	}

	if (sample->payload_len < 0 || sample->payload_len >= sizeof(sample->payload)) {
		return -EINVAL;
	}

	return 0;
}

static void telemetry_publish_sd(const struct telemetry_sample *sample)
{
	int sd_ret;

	if (!sample || !feature_enabled(APP_FEATURE_SD_LOGGING) || !sd_mounted) {
		return;
	}

	sd_ret = sd_card_append_line(sample->payload, (size_t)sample->payload_len);
	if (sd_ret < 0) {
		printf("SD append failed: %d (disabling SD logging)\n", sd_ret);
		sd_mounted = false;
	}
}

static void telemetry_publish_ble(const struct telemetry_sample *sample,
				  struct ble_tx_status *status)
{
	struct bt_conn *conn = NULL;
	bool send_template = false;
	int ret;

	if (!status) {
		return;
	}

	status->ble_feature_on = feature_enabled(APP_FEATURE_BLE);
	status->conn_present = false;
	status->notify_on = false;
	status->sent = false;
	status->send_err = 0;

	if (!sample) {
		status->send_err = -EINVAL;
		return;
	}

	if (!status->ble_feature_on) {
		return;
	}

	k_mutex_lock(&bt_state_lock, K_FOREVER);
	status->conn_present = (current_conn != NULL);
	status->notify_on = notify_enabled;
	if (current_conn && notify_enabled) {
		conn = bt_conn_ref(current_conn);
		send_template = !template_sent;
	}
	k_mutex_unlock(&bt_state_lock);

	if (!conn) {
		status->send_err = -ENOTCONN;
		return;
	}

	if (send_template && feature_enabled(APP_FEATURE_BLE_TEMPLATE)) {
		static const char *const template_payload =
			"tpl:raw_accel_samples=TODO,step_count_window=TODO,posture_history=TODO,timestamp_unix=TODO,calibration_info=TODO,firmware_version=TODO,telemetry_batch=TODO\n";
		int t_ret = nus_send_chunked(conn, template_payload, strlen(template_payload));

		if (t_ret < 0) {
			printf("BLE template send failed: %d\n", t_ret);
		} else {
			k_mutex_lock(&bt_state_lock, K_FOREVER);
			printf("BLE template sent\n");
			if (current_conn == conn && notify_enabled) {
				template_sent = true;
			}
			k_mutex_unlock(&bt_state_lock);
		}
	}

	ret = nus_send_chunked(conn, sample->payload, (size_t)sample->payload_len);
	if (ret < 0) {
		printf("BLE send failed: %d\n", ret);
		status->send_err = ret;
		bt_conn_unref(conn);
		return;
	}

	status->sent = true;
	bt_conn_unref(conn);
}

static void telemetry_publish_console(const struct telemetry_sample *sample,
				      const struct ble_tx_status *status)
{
	static uint32_t row_count;
	const char *temp_text;
	char temp_buf[12];

	if (!sample || !status) {
		return;
	}

	/* Reprint header periodically to keep long screen sessions readable. */
	if ((row_count % 20U) == 0U) {
		printf("\n");
		printf("+-----+----------+-----+----------------------+----------------------+--------+-------------+\n");
		printf("| Seq | UptimeMs | Tag | Accel (mms2) xyz     | Gyro (mrads) xyz     | TempCc | BLE c/n/s/e |\n");
		printf("+-----+----------+-----+----------------------+----------------------+--------+-------------+\n");
	}

	if (sample->temp_valid) {
		(void)snprintf(temp_buf, sizeof(temp_buf), "%lld",
			       (long long)sample->temp_centi);
		temp_text = temp_buf;
	} else {
		temp_text = "NA";
	}

	printf("| %3lu | %8lld | %3u | %6lld,%6lld,%6lld | %6lld,%6lld,%6lld | %6s | %u/%u/%u/%d |\n",
	       (unsigned long)sample->seq,
	       (long long)sample->ts_ms,
	       TAG_ID,
	       (long long)sample->ax_mms2,
	       (long long)sample->ay_mms2,
	       (long long)sample->az_mms2,
	       (long long)sample->gx_mrads,
	       (long long)sample->gy_mrads,
	       (long long)sample->gz_mrads,
	       temp_text,
	       status->ble_feature_on, status->conn_present, status->notify_on,
	       status->sent, status->send_err);

	row_count++;
}

int main(void)
{
	struct telemetry_sample sample;
	struct ble_tx_status ble_status;
	bool temp_enabled = false;
	bool led_on = false;
	int ret;

	feature_print_config();

	if (feature_enabled(APP_FEATURE_STATUS_LED)) {
		ret = status_led_init();
		if (ret < 0) {
			printf("Status LED init failed: %d (continuing without LED)\n", ret);
			feature_set(APP_FEATURE_STATUS_LED, false);
		} else {
			/* Quick startup blink to prove firmware is running after reset. */
			for (int i = 0; i < 3; i++) {
				(void)gpio_pin_set_dt(&status_led, 1);
				k_msleep(80);
				(void)gpio_pin_set_dt(&status_led, 0);
				k_msleep(80);
			}
		}
	}

	if (feature_enabled(APP_FEATURE_IMU)) {
		if (!device_is_ready(imu)) {
			printf("IMU device not ready: %s\n", imu->name);
			blink_forever(150);
		}

		ret = imu_configure(imu);
		if (ret < 0) {
			printf("IMU configure failed: %d\n", ret);
			blink_forever(150);
		}
	} else {
		printf("IMU feature disabled: telemetry will use dummy zeros\n");
	}

#if HAVE_DIE_TEMP
	if (feature_enabled(APP_FEATURE_DIE_TEMP)) {
		if (device_is_ready(die_temp)) {
			temp_enabled = true;
		} else {
			printf("Die-temp device not ready: %s (disabling temp feature)\n", die_temp->name);
			feature_set(APP_FEATURE_DIE_TEMP, false);
		}
	}
#else
	if (feature_enabled(APP_FEATURE_DIE_TEMP)) {
		printf("No die-temp0 alias found (disabling temp feature)\n");
		feature_set(APP_FEATURE_DIE_TEMP, false);
	}
#endif

	if (feature_enabled(APP_FEATURE_BLE)) {
		ret = ble_init();
		if (ret < 0) {
			printf("BLE init failed: %d\n", ret);
			blink_forever(150);
		}
	} else {
		printf("BLE feature disabled\n");
	}

	if (feature_enabled(APP_FEATURE_SD_LOGGING)) {
		ret = sd_card_mount();
		if (ret < 0) {
			printf("Continuing without SD logging\n");
			feature_set(APP_FEATURE_SD_LOGGING, false);
		} else {
			printf("SD logging file: %s\n", SD_LOG_FILE);
		}
	} else {
		printf("SD logging feature disabled\n");
	}

	printf("Telemetry loop started (seq + accel + gyro + optional die-temp)\n");

	while (1) {
		ret = telemetry_sample_collect(&sample, temp_enabled);
		if (ret < 0) {
			printf("Telemetry sample failed: %d\n", ret);
			blink_forever(150);
		}

		telemetry_publish_sd(&sample);
		telemetry_publish_ble(&sample, &ble_status);
		telemetry_publish_console(&sample, &ble_status);

#if HAVE_STATUS_LED
		if (feature_enabled(APP_FEATURE_STATUS_LED) && status_led_ready) {
			led_on = !led_on;
			(void)gpio_pin_set_dt(&status_led, led_on);
		}
#endif

		telemetry_seq++;
		if (feature_enabled(APP_FEATURE_BLE) && feature_enabled(APP_FEATURE_ADV_UPDATE)) {
			ret = ble_advertising_update(telemetry_seq);
			if (ret < 0) {
				printf("BLE advertising update failed: %d\n", ret);
			}
		}

		k_msleep(SLEEP_TIME_MS);
	}

	return 0;
}
