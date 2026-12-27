#include "app_control.h"
#include "indicators.h"
#include "audio/audio_capture.h"
#include "audio/audio_pipeline.h"
#include "ble/ble_peripheral.h"
#include "ble/gatt_services.h"
#include "ble/owner.h"
#include "storage/audio_storage.h"

#include <errno.h>
#include <zephyr/logging/log.h>
#include <zephyr/kernel.h>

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

static void publish_storage(int ret)
{
  storage_ready = ret == 0;
  gatt_status_set_storage(ret == 0 ? STORAGE_READY :
                          ret == -ENOMSG ? STORAGE_NEEDS_FORMAT : STORAGE_FAULT);
}

int app_set_listening(bool enable)
{
  if (k_mutex_lock(&control_lock, K_NO_WAIT) != 0) {
    return -EBUSY;
  }
  int ret = resetting ? -EBUSY :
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

int app_factory_reset(void)
{
  if (k_mutex_lock(&control_lock, K_NO_WAIT) != 0) {
    return -EBUSY;
  }
  int ret = format_storage_locked();
  if (ret == 0) {
    ret = gatt_settings_reset();
    if (ret == 0) {
      ret = owner_reset();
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
  ret = owner_init();
  if (ret != 0) {
    LOG_ERR("Owner initialization failed: %d", ret);
  }
  ret = ble_peripheral_start();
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
  } else if (storage_ready && gatt_settings_auto_listen()) {
    ret = audio_pipeline_set_listening(true);
    if (ret != 0) {
      LOG_ERR("Automatic listening failed: %d", ret);
    }
  }
  k_mutex_unlock(&control_lock);
}
