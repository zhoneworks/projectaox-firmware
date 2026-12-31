#include "audio_capture.h"
#include "audio_format.h"
#include "fault_recovery.h"
#include <zephyr/drivers/regulator.h>
#include <errno.h>
#include <zephyr/audio/dmic.h>
#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>

LOG_MODULE_REGISTER(audio_capture);

#define BLOCK_COUNT 4
#define AUDIO_THREAD_STACK_SIZE 2048
#define AUDIO_THREAD_PRIORITY 5
#define AUDIO_READ_TIMEOUT_MS 100
#define READ_TIMEOUT_WARN_COUNT 3

K_MEM_SLAB_DEFINE_STATIC(audio_slab, PCM_BYTES, BLOCK_COUNT, 4);

static const struct device *const dmic_dev = DEVICE_DT_GET(DT_NODELABEL(pdm0));

static const struct device *const mic_power = DEVICE_DT_GET(DT_ALIAS(mic_power));
static atomic_t capture_error;
static audio_capture_callback_t audio_capture_callback;
static K_SEM_DEFINE(audio_start_sem, 0, 1);
static K_SEM_DEFINE(audio_idle_sem, 1, 1);
static atomic_t is_capturing = ATOMIC_INIT(0);

static void audio_thread_entry(void *p1, void *p2, void *p3) {
  ARG_UNUSED(p1);
  ARG_UNUSED(p2);
  ARG_UNUSED(p3);

  while (1) {
    k_sem_take(&audio_start_sem, K_FOREVER);
    LOG_DBG("Capture thread activated");
    unsigned int timeouts = 0;
    int read_error = 0;
    while (atomic_get(&is_capturing)) {
      void *buffer;
      size_t size;
      int ret = dmic_read(dmic_dev, 0, &buffer, &size, AUDIO_READ_TIMEOUT_MS);
      if (ret == -EAGAIN) {
        if (++timeouts < READ_TIMEOUT_WARN_COUNT) {
          continue;
        }
        ret = -ETIMEDOUT;
      }
      if (ret < 0) {
        if (!atomic_get(&is_capturing)) {
          break;
        }
        read_error = ret;
        int stop_ret = dmic_trigger(dmic_dev, DMIC_TRIGGER_STOP);
        if (stop_ret < 0) {
          LOG_ERR("DMIC stop after read failure failed: %d", stop_ret);
        }
        atomic_set(&is_capturing, 0);
        break;
      }
      timeouts = 0;
      audio_capture_callback(buffer, size / sizeof(int16_t));
      k_mem_slab_free(&audio_slab, buffer);
    }
    /* STOP is asynchronous. Free queued RX blocks and wait for the driver's
     * released-buffer events to return the DMA blocks before cutting power. */
    int64_t deadline = k_uptime_get() + 250;
    while (k_mem_slab_num_used_get(&audio_slab) != 0 && k_uptime_get() < deadline) {
      void *tail;
      size_t size;
      if (dmic_read(dmic_dev, 0, &tail, &size, 5) == 0) {
        k_mem_slab_free(&audio_slab, tail);
      }
    }
    int status = k_mem_slab_num_used_get(&audio_slab) ? -ETIMEDOUT : regulator_disable(mic_power);
    atomic_set(&capture_error, status);
    if (status != 0) {
      LOG_ERR("Capture cleanup failed: %d", status);
    }
    k_sem_give(&audio_idle_sem);
    if (read_error != 0 || status != 0) {
      fault_report(FAULT_AUDIO, status != 0 ? status : read_error);
    }
  }
}

K_THREAD_DEFINE(audio_thread_id, AUDIO_THREAD_STACK_SIZE, audio_thread_entry,
                NULL, NULL, NULL, AUDIO_THREAD_PRIORITY, 0, 0);

int audio_capture_init(void) {
  if (!device_is_ready(dmic_dev) || !device_is_ready(mic_power)) {
    LOG_ERR("DMIC device is not ready");
    return -ENODEV;
  }
  struct pcm_stream_cfg stream_cfg = {
      .block_size = PCM_BYTES,
      .mem_slab = &audio_slab,
      .pcm_rate = PCM_RATE_HZ,
      .pcm_width = PCM_BITS,
  };

  struct dmic_cfg cfg = {
      .streams = &stream_cfg,
      .channel =
          {
              .req_num_streams = 1,
              .req_num_chan = PCM_CHANNELS,
              .req_chan_map_lo = dmic_build_channel_map(0, 0, PDM_CHAN_LEFT),
          },
      .io = {
          .min_pdm_clk_dc = 40,
          .max_pdm_clk_dc = 60,
          .min_pdm_clk_freq = 1280000,
          .max_pdm_clk_freq = 1280000,
      }};
  LOG_DBG("PCM request: %d Hz, %d bit, %d channel(s), %d bytes/block",
          PCM_RATE_HZ, PCM_BITS, PCM_CHANNELS, PCM_BYTES);
  int ret = dmic_configure(dmic_dev, &cfg);
  if (ret < 0) {
    LOG_ERR("DMIC configuration failed: %d", ret);
  } else {
    LOG_INF("Audio capture initialized");
  }
  return ret;
}

int audio_capture_start(audio_capture_callback_t callback) {
  if (atomic_get(&is_capturing)) {
    LOG_WRN("Audio capture already active");
    return -EALREADY;
  }
  if (callback == NULL) {
    LOG_ERR("Capture callback is NULL");
    return -EINVAL;
  }
  if (k_sem_take(&audio_idle_sem, K_MSEC(250)) != 0) {
    return -EBUSY;
  }
  int ret = atomic_get(&capture_error);
  if (ret == 0) {
    ret = regulator_enable(mic_power);
  }
  if (ret != 0) {
    k_sem_give(&audio_idle_sem);
    return ret;
  }
  audio_capture_callback = callback;
  ret = dmic_trigger(dmic_dev, DMIC_TRIGGER_START);
  if (ret == 0) {
    atomic_set(&is_capturing, 1);
    LOG_INF("Capture start requested");
    k_sem_give(&audio_start_sem);
  } else {
    atomic_set(&capture_error, regulator_disable(mic_power));
    k_sem_give(&audio_idle_sem);
    LOG_ERR("DMIC start failed: %d", ret);
  }
  return ret;
}

int audio_capture_stop(void) {
  int ret = dmic_trigger(dmic_dev, DMIC_TRIGGER_STOP);
  if (ret == 0) {
    atomic_set(&is_capturing, 0);
    LOG_INF("Capture stop requested");
  } else {
    LOG_ERR("DMIC stop failed: %d", ret);
  }
  return ret;
}

bool audio_capture_is_active(void) {
  return atomic_get(&is_capturing) != 0;
}

int audio_capture_wait_idle(void) {
  int ret = k_sem_take(&audio_idle_sem, K_MSEC(500));
  if (ret == 0) {
    k_sem_give(&audio_idle_sem);
    ret = atomic_get(&capture_error);
  }
  return ret;
}
