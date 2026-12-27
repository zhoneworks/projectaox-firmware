#include "audio_capture.h"
#include <errno.h>
#include <zephyr/audio/dmic.h>
#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>

LOG_MODULE_REGISTER(audio_capture);

#define SAMPLE_RATE 16000
#define SAMPLE_BIT_WIDTH 16
#define CHANNEL_COUNT 1
#define BLOCK_DURATION_MS 20
#define BLOCK_COUNT 4

#define BLOCK_SIZE                                                             \
  (SAMPLE_RATE * BLOCK_DURATION_MS / 1000 * CHANNEL_COUNT *                    \
   (SAMPLE_BIT_WIDTH / 8))

#define AUDIO_THREAD_STACK_SIZE 2048
#define AUDIO_THREAD_PRIORITY 5
#define AUDIO_READ_TIMEOUT_MS 100
#define READ_TIMEOUT_WARN_COUNT 3

K_MEM_SLAB_DEFINE_STATIC(audio_slab, BLOCK_SIZE, BLOCK_COUNT, 4);

static const struct device *const dmic_dev = DEVICE_DT_GET(DT_NODELABEL(pdm0));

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
    while (atomic_get(&is_capturing)) {
      void *buffer;
      size_t size;
      int ret = dmic_read(dmic_dev, 0, &buffer, &size, AUDIO_READ_TIMEOUT_MS);
      if (ret == -EAGAIN) {
        // Warn once per timeout streak. A successful read resets the count.
        if (timeouts < READ_TIMEOUT_WARN_COUNT &&
            ++timeouts == READ_TIMEOUT_WARN_COUNT && atomic_get(&is_capturing)) {
          LOG_WRN("No PCM data for %d consecutive reads", READ_TIMEOUT_WARN_COUNT);
        }
        continue;
      }
      if (ret < 0) {
        if (!atomic_get(&is_capturing)) {
          break;
        }
        LOG_ERR("DMIC read failed: %d", ret);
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
    k_sem_give(&audio_idle_sem);
  }
}

K_THREAD_DEFINE(audio_thread_id, AUDIO_THREAD_STACK_SIZE, audio_thread_entry,
                NULL, NULL, NULL, AUDIO_THREAD_PRIORITY, 0, 0);

int audio_capture_init(void) {
  if (!device_is_ready(dmic_dev)) {
    LOG_ERR("DMIC device is not ready");
    return -ENODEV;
  }
  struct pcm_stream_cfg stream_cfg = {
      .block_size = BLOCK_SIZE,
      .mem_slab = &audio_slab,
      .pcm_rate = SAMPLE_RATE,
      .pcm_width = SAMPLE_BIT_WIDTH,
  };

  struct dmic_cfg cfg = {
      .streams = &stream_cfg,
      .channel =
          {
              .req_num_streams = 1,
              .req_num_chan = CHANNEL_COUNT,
              .req_chan_map_lo = dmic_build_channel_map(0, 0, PDM_CHAN_LEFT),
          },
      .io = {
          .min_pdm_clk_dc = 40,
          .max_pdm_clk_dc = 60,
          .min_pdm_clk_freq = 1280000,
          .max_pdm_clk_freq = 1280000,
      }};
  LOG_DBG("PCM request: %d Hz, %d bit, %d channel(s), %d bytes/block",
          SAMPLE_RATE, SAMPLE_BIT_WIDTH, CHANNEL_COUNT, BLOCK_SIZE);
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
  audio_capture_callback = callback;
  int ret = dmic_trigger(dmic_dev, DMIC_TRIGGER_START);
  if (ret == 0) {
    atomic_set(&is_capturing, 1);
    LOG_INF("Capture start requested");
    k_sem_give(&audio_start_sem);
  } else {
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
  int ret = k_sem_take(&audio_idle_sem, K_MSEC(250));
  if (ret == 0) {
    k_sem_give(&audio_idle_sem);
  }
  return ret;
}
