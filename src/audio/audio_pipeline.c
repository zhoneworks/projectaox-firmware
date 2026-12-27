#include "audio_pipeline.h"
#include "audio_capture.h"
#include "audio_encoder.h"
#include "vad.h"
#include "voice_segment.h"
#include <errno.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(audio_pipeline);

/* Allow a burst of 25 pre-roll blocks plus seven live blocks. */
#define PCM_BLOCK_COUNT 32
#define PCM_BLOCK_BYTES (AUDIO_ENCODER_BLOCK_SAMPLES * sizeof(int16_t))
#define ENCODER_STACK_SIZE 8192
#define ENCODER_PRIORITY 6

enum audio_msg_type {
  AUDIO_MSG_BEGIN,
  AUDIO_MSG_FRAME,
  AUDIO_MSG_END,
  AUDIO_MSG_DRAIN,
};

struct audio_msg {
  enum audio_msg_type type;
  union {
    int16_t *samples;
    size_t dropped_blocks;
  };
};

K_MEM_SLAB_DEFINE_STATIC(pcm_pool, PCM_BLOCK_BYTES, PCM_BLOCK_COUNT, 4);
K_MSGQ_DEFINE(encoder_queue, sizeof(struct audio_msg), PCM_BLOCK_COUNT + 2, 4);

static const struct audio_pipeline_sink *output;
static atomic_t pipeline_ready;
K_SEM_DEFINE(encoder_drained, 0, 1);

/* Only the capture thread produces messages. Always reserve a slot for END. */
static bool accepting;
static size_t dropped;

static void begin_segment(void)
{
  const struct audio_msg msg = {.type = AUDIO_MSG_BEGIN};
  dropped = 0;
  accepting = k_msgq_num_free_get(&encoder_queue) >= 2 &&
              k_msgq_put(&encoder_queue, &msg, K_NO_WAIT) == 0;
  if (!accepting) {
    LOG_ERR("Encoder queue full, skipping segment");
  }
}

static void queue_frame(const int16_t *samples, size_t count)
{
  if (!accepting) {
    return;
  }

  void *block;
  if (count != AUDIO_ENCODER_BLOCK_SAMPLES ||
      k_msgq_num_free_get(&encoder_queue) <= 1 ||
      k_mem_slab_alloc(&pcm_pool, &block, K_NO_WAIT) != 0) {
    dropped++;
    return;
  }

  memcpy(block, samples, PCM_BLOCK_BYTES);
  const struct audio_msg msg = {.type = AUDIO_MSG_FRAME, .samples = block};
  if (k_msgq_put(&encoder_queue, &msg, K_NO_WAIT) != 0) {
    k_mem_slab_free(&pcm_pool, block);
    dropped++;
  }
}

static void end_segment(void)
{
  if (accepting) {
    const struct audio_msg msg = {.type = AUDIO_MSG_END, .dropped_blocks = dropped};
    if (k_msgq_put(&encoder_queue, &msg, K_NO_WAIT) != 0) {
      LOG_ERR("Failed to queue segment end");
    }
    accepting = false;
  }
}

static const struct voice_segment_sink segment_input = {
    .begin = begin_segment,
    .frame = queue_frame,
    .end = end_segment,
};

static void capture_frame(const int16_t *samples, size_t count)
{
  voice_segment_process(samples, count, &segment_input);
}

static void encoder_thread(void *p1, void *p2, void *p3)
{
  struct audio_msg msg;
  uint8_t encoded[AUDIO_ENCODER_BLOCK_BYTES];
  bool ready = false;
  size_t errors = 0;

  while (true) {
    if (k_msgq_get(&encoder_queue, &msg, K_FOREVER) != 0) {
      continue;
    }
    switch (msg.type) {
    case AUDIO_MSG_BEGIN:
      errors = 0;
      ready = audio_encoder_init() == 0;
      if (ready) {
        output->begin();
      } else {
        LOG_ERR("LC3 initialization failed, skipping segment");
      }
      break;
    case AUDIO_MSG_FRAME: {
      int ret = ready ? audio_encoder_encode(msg.samples, AUDIO_ENCODER_BLOCK_SAMPLES,
                                             encoded, sizeof(encoded)) : -ENODEV;
      k_mem_slab_free(&pcm_pool, msg.samples);
      if (ret == 0) {
        output->data(encoded, sizeof(encoded));
      } else {
        errors++;
      }
      break;
    }
    case AUDIO_MSG_END:
      if (ready) {
        output->end(msg.dropped_blocks + errors);
      }
      ready = false;
      break;
    case AUDIO_MSG_DRAIN:
      k_sem_give(&encoder_drained);
      break;
    }
  }
}

K_THREAD_DEFINE(encoder_tid, ENCODER_STACK_SIZE, encoder_thread,
                NULL, NULL, NULL, ENCODER_PRIORITY, 0, 0);

int audio_pipeline_init(const struct audio_pipeline_sink *sink)
{
  if (!sink || !sink->begin || !sink->data || !sink->end) {
    return -EINVAL;
  }
  if (output) {
    return -EALREADY;
  }
  int ret = audio_capture_init();
  if (ret != 0) {
    return ret;
  }
  ret = vad_init();
  if (ret != 0) {
    return ret;
  }
  output = sink;
  atomic_set(&pipeline_ready, 1);
  return 0;
}

int audio_pipeline_set_listening(bool enable)
{
  if (!atomic_get(&pipeline_ready)) {
    return -ENODEV;
  }
  if (audio_capture_is_active()) {
    if (enable) {
      return 0;
    }
    int ret = audio_capture_stop();
    if (ret != 0) {
      return ret;
    }
  }
  int ret = audio_capture_wait_idle();
  if (ret != 0) {
    return ret;
  }
  voice_segment_reset(&segment_input);
  if (enable) {
    return audio_capture_start(capture_frame);
  }
  const struct audio_msg drain = {.type = AUDIO_MSG_DRAIN};
  k_msgq_put(&encoder_queue, &drain, K_FOREVER);
  return k_sem_take(&encoder_drained, K_FOREVER);
}
