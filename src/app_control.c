#include "app_control.h"
#include "indicators.h"
#include "audio/audio_capture.h"
#include "audio/audio_pipeline.h"
#include "ble/ble_peripheral.h"
#include "ble/gatt_services.h"
#include "ble/pairing_button.h"
#include "storage/audio_storage.h"

#include <errno.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/logging/log.h>
#include <zephyr/settings/settings.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/poweroff.h>

LOG_MODULE_REGISTER(app_control);

/* LC3 is fixed at 16 kbps. Seal a continuous recording at about eight minutes. */
#define MAX_STORED_SEGMENT_BYTES (8U * 60U * 2000U)

static size_t segment_bytes;
static size_t stored_segment_bytes;
static bool storing_segment;

static void on_segment_begin(void)
{
  indicators_set_recording(true);
  segment_bytes = 0;
  stored_segment_bytes = 0;
  int ret = audio_storage_begin();
  storing_segment = ret == 0;
  if (ret != 0) {
    LOG_ERR("Unable to start storing segment: %d", ret);
  }
  LOG_INF("Voice segment started");
}

static void on_encoded_data(const uint8_t *bytes, size_t length)
{
  segment_bytes += length;
  if (!storing_segment) {
    return;
  }
  if (stored_segment_bytes >= MAX_STORED_SEGMENT_BYTES) {
    int ret = audio_storage_end(0);
    if (ret == 0) {
      ret = audio_storage_begin();
    }
    if (ret != 0) {
      storing_segment = false;
      LOG_ERR("Unable to split recording for sync: %d", ret);
      return;
    }
    stored_segment_bytes = 0;
  }
  if (audio_storage_write(bytes, length) == 0) {
    stored_segment_bytes += length;
  }
}

static void on_segment_end(size_t dropped_blocks)
{
  indicators_set_recording(false);
  if (storing_segment) {
    int ret = audio_storage_end(dropped_blocks);
    if (ret != 0) {
      LOG_ERR("Unable to finish storing segment: %d", ret);
    }
    storing_segment = false;
  }
  LOG_INF("Voice segment ended, %zu LC3 bytes", segment_bytes);
  if (dropped_blocks) {
    LOG_WRN("Missing %zu audio blocks", dropped_blocks);
  }
}

static const struct audio_pipeline_sink segment_sink = {
  .begin = on_segment_begin,
  .data = on_encoded_data,
  .end = on_segment_end,
};

K_MUTEX_DEFINE(control_lock);
static bool storage_ready;
static bool pipeline_ready;
static bool resetting;

#define PAIRING_TIMEOUT K_MINUTES(5)

static void publish_storage(int ret)
{
  storage_ready = ret == 0;
  gatt_status_set_storage(ret == 0 ? STORAGE_READY :
                          ret == -ENOMSG ? STORAGE_NEEDS_FORMAT : STORAGE_FAULT);
}

static void apply_auto_listen_locked(void)
{
  if (!resetting && pipeline_ready && storage_ready &&
      pairing_button_has_bond() && gatt_settings_auto_listen()) {
    int ret = audio_pipeline_set_listening(true);
    if (ret != 0) {
      LOG_ERR("Automatic listening failed: %d", ret);
    }
  }
}

static void start_bonded_listening(struct k_work *work)
{
  if (k_mutex_lock(&control_lock, K_NO_WAIT) != 0) {
    k_work_reschedule(k_work_delayable_from_work(work), K_MSEC(100));
    return;
  }
  apply_auto_listen_locked();
  k_mutex_unlock(&control_lock);
}

K_WORK_DELAYABLE_DEFINE(bonded_listening_work, start_bonded_listening);

static int power_off_locked(void)
{
  if (resetting) {
    return -EBUSY;
  }
  int ret = pipeline_ready ? audio_pipeline_set_listening(false) : 0;
  if (ret != 0) {
    return ret;
  }
  ret = audio_storage_flush();
  if (ret != 0) {
    return ret;
  }
  (void)irq_lock();
  indicators_power_off();
  sys_poweroff();
}

static void pairing_timeout(struct k_work *work)
{
  if (pairing_button_has_bond()) {
    return;
  }
  if (k_mutex_lock(&control_lock, K_NO_WAIT) != 0) {
    k_work_reschedule(k_work_delayable_from_work(work), K_SECONDS(1));
    return;
  }
  /* No recording can run without a bond. Commit the decision atomically. */
  unsigned int key = irq_lock();
  if (!pairing_button_has_bond() && !resetting) {
    indicators_power_off();
    sys_poweroff();
  }
  irq_unlock(key);
  k_mutex_unlock(&control_lock);
}

K_WORK_DELAYABLE_DEFINE(pairing_timeout_work, pairing_timeout);

void app_pairing_wait_started(void)
{
  if (!pairing_button_has_bond()) {
    k_work_schedule(&pairing_timeout_work, PAIRING_TIMEOUT);
  }
}

void app_pairing_completed(void)
{
  k_work_cancel_delayable(&pairing_timeout_work);
  k_work_reschedule(&bonded_listening_work, K_NO_WAIT);
}

int app_power_off(void)
{
  if (k_mutex_lock(&control_lock, K_NO_WAIT) != 0) {
    return -EBUSY;
  }
  int ret = power_off_locked();
  k_mutex_unlock(&control_lock);
  return ret;
}

int app_set_listening(bool enable)
{
  if (k_mutex_lock(&control_lock, K_NO_WAIT) != 0) {
    return -EBUSY;
  }
  int ret = resetting ? -EBUSY :
            enable && !pairing_button_has_bond() ? -EACCES :
            enable && !storage_ready ? -ENODEV : audio_pipeline_set_listening(enable);
  k_mutex_unlock(&control_lock);
  return ret;
}

/* The caller holds control_lock until the maintenance operation completes. */
static int format_storage_locked(void)
{
  if (resetting || audio_capture_is_active()) {
    return -EBUSY;
  }
  int ret = pipeline_ready ? audio_pipeline_set_listening(false) : 0;
  if (ret != 0) {
    return ret;
  }
  gatt_status_set_storage(STORAGE_FORMATTING);
  ret = audio_storage_format();
  publish_storage(ret);
  return ret;
}

int app_format_storage(void)
{
  if (k_mutex_lock(&control_lock, K_NO_WAIT) != 0) {
    return -EBUSY;
  }
  int ret = format_storage_locked();
  k_mutex_unlock(&control_lock);
  return ret;
}

int app_prepare_repair(void)
{
  if (k_mutex_lock(&control_lock, K_NO_WAIT) != 0) {
    return -EBUSY;
  }
  int ret = resetting ? -EBUSY :
            pipeline_ready ? audio_pipeline_set_listening(false) : 0;
  if (ret == 0) {
    gatt_status_set_storage(STORAGE_FORMATTING);
    ret = audio_storage_format();
    publish_storage(ret);
  }
  if (ret == 0) {
    ret = bt_unpair(BT_ID_DEFAULT, NULL);
    if (ret == 0) {
      pairing_button_sync_bond_state();
    }
  }
  k_mutex_unlock(&control_lock);
  return ret;
}

int app_factory_reset(void)
{
  if (k_mutex_lock(&control_lock, K_NO_WAIT) != 0) {
    return -EBUSY;
  }
  int ret = pipeline_ready ? audio_pipeline_set_listening(false) : 0;
  if (ret == 0) {
    ret = format_storage_locked();
  }
  if (ret == 0) {
    ret = gatt_settings_reset();
    if (ret == 0) {
      ret = bt_unpair(BT_ID_DEFAULT, NULL);
    }
    resetting = ret == 0;
  }
  k_mutex_unlock(&control_lock);
  return ret;
}

void app_start(void)
{
  k_mutex_lock(&control_lock, K_FOREVER);
  int ret = indicators_init();
  if (ret != 0) {
    LOG_WRN("Indicator initialization failed: %d", ret);
  }
  ret = gatt_settings_init();
  if (ret != 0) {
    LOG_ERR("Settings initialization failed: %d", ret);
  }
  ret = pairing_button_init();
  if (ret != 0) {
    LOG_ERR("Pairing button initialization failed: %d", ret);
  }
  ret = ble_peripheral_start();
  pairing_button_set_ble_ready(bt_is_ready());
  if (ret != 0) {
    LOG_ERR("BLE startup failed: %d", ret);
  }

  ret = audio_storage_init();
  publish_storage(ret);
  if (ret != 0) {
    LOG_ERR("Audio storage initialization failed: %d", ret);
  }
  ret = audio_pipeline_init(&segment_sink);
  pipeline_ready = ret == 0;
  if (ret != 0) {
    LOG_ERR("Audio pipeline initialization failed: %d", ret);
  } else {
    apply_auto_listen_locked();
  }
  k_mutex_unlock(&control_lock);
}
