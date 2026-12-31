#include "audio_pipeline.h"
#include "audio_capture.h"
#include "audio_encoder.h"
#include "vad.h"
#include "audio_format.h"
#include "fault_recovery.h"
#include "voice_segment.h"
#include <errno.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(audio_pipeline);

#define PCM_BLOCK_COUNT (PRE_ROLL_FRAMES + LIVE_BUFFER_FRAMES)
#define PCM_BLOCK_BYTES (AUDIO_ENCODER_BLOCK_SAMPLES * sizeof(int16_t))
#define ENCODER_STACK_SIZE 8192
#define ENCODER_PRIORITY 6
#define SEGMENT_FRAME_LIMIT (8U * 60U * 1000U / PCM_DURATION_MS)

enum audio_msg_type {
  AUDIO_MSG_BEGIN,
  AUDIO_MSG_FRAME,
  AUDIO_MSG_END,
  AUDIO_MSG_DRAIN,
};

struct audio_msg {
  enum audio_msg_type type;
  int16_t *samples;
};

K_MEM_SLAB_DEFINE_STATIC(pcm_pool, PCM_BLOCK_BYTES, PCM_BLOCK_COUNT, 4);
K_MSGQ_DEFINE(encoder_queue, sizeof(struct audio_msg), PCM_BLOCK_COUNT + 2, 4);

static const struct audio_pipeline_sink *output;
static atomic_t pipeline_ready;
K_SEM_DEFINE(encoder_drained, 0, 1);

/* Only the capture thread produces messages. Always reserve a slot for END. */
static bool accepting;
static unsigned int missed_frames;

static void frame_unavailable(void)
{
  /* Allow a pre-roll burst. Escalate a full additional live buffer of losses. */
  if (++missed_frames == PCM_BLOCK_COUNT) {
    fault_report(FAULT_AUDIO, -ENOBUFS);
  }
}

static void begin_segment(void)
{
  const struct audio_msg msg = {.type = AUDIO_MSG_BEGIN};
  accepting = k_msgq_num_free_get(&encoder_queue) >= 2 &&
              k_msgq_put(&encoder_queue, &msg, K_NO_WAIT) == 0;
  if (!accepting) {
    LOG_ERR("Encoder queue full, skipping segment");
    fault_report(FAULT_AUDIO, -ENOBUFS);
  }
}

static void queue_frame(const int16_t *samples, size_t count)
{
  if (!accepting) {
    return;
  }

  void *block;
  if (count != AUDIO_ENCODER_BLOCK_SAMPLES) {
    fault_report(FAULT_AUDIO, -EMSGSIZE);
    return;
  }
  if (k_msgq_num_free_get(&encoder_queue) <= 1 ||
      k_mem_slab_alloc(&pcm_pool, &block, K_NO_WAIT) != 0) {
    frame_unavailable();
    return;
  }

  memcpy(block, samples, PCM_BLOCK_BYTES);
  const struct audio_msg msg = {.type = AUDIO_MSG_FRAME, .samples = block};
  if (k_msgq_put(&encoder_queue, &msg, K_NO_WAIT) != 0) {
    k_mem_slab_free(&pcm_pool, block);
    frame_unavailable();
  } else {
    missed_frames = 0;
  }
}

static void end_segment(void)
{
  if (accepting) {
    const struct audio_msg msg = {.type = AUDIO_MSG_END};
    if (k_msgq_put(&encoder_queue, &msg, K_NO_WAIT) != 0) {
      fault_report(FAULT_AUDIO, -ENOBUFS);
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
  int ret = voice_segment_process(samples, count, &segment_input);
  if (ret != 0) {
    fault_report(FAULT_AUDIO, ret);
  }
}

static bool open_encoded_segment(void)
{
  int ret = audio_encoder_init();
  if (ret != 0) {
    fault_report(FAULT_AUDIO, ret);
    return false;
  }
  return output->begin() == 0;
}

static void encoder_thread(void *p1, void *p2, void *p3)
{
  struct audio_msg msg;
  uint8_t encoded[AUDIO_ENCODER_BLOCK_BYTES];
  bool open = false;
  unsigned int frames = 0;

  while (true) {
    k_msgq_get(&encoder_queue, &msg, K_FOREVER);
    switch (msg.type) {
    case AUDIO_MSG_BEGIN:
      if (open) {
        output->end();
        fault_report(FAULT_AUDIO, -EPIPE);
      }
      frames = 0;
      open = open_encoded_segment();
      break;
    case AUDIO_MSG_FRAME: {
      if (open && frames == SEGMENT_FRAME_LIMIT) {
        open = output->end() == 0 && open_encoded_segment();
        frames = 0;
      }
      if (open) {
        int ret = audio_encoder_encode(msg.samples, AUDIO_ENCODER_BLOCK_SAMPLES,
                                       encoded, sizeof(encoded));
        if (ret != 0) {
          output->end();
          open = false;
          fault_report(FAULT_AUDIO, ret);
        } else if (output->data(encoded, sizeof(encoded)) != 0) {
          output->end();
          open = false;
        } else {
          frames++;
        }
      }
      k_mem_slab_free(&pcm_pool, msg.samples);
      break;
    }
    case AUDIO_MSG_END:
    case AUDIO_MSG_DRAIN:
      if (open) {
        output->end();
        open = false;
      }
      if (msg.type == AUDIO_MSG_DRAIN) {
        k_sem_give(&encoder_drained);
      }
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
  if (ret == -EAGAIN || (ret != 0 && enable)) {
    return ret;
  }
  int capture_status = ret;
  voice_segment_reset(&segment_input);
  missed_frames = 0;
  if (enable) {
    ret = vad_reset();
    return ret == 0 ? audio_capture_start(capture_frame) : ret;
  }
  const struct audio_msg drain = {.type = AUDIO_MSG_DRAIN};
  ret = k_msgq_put(&encoder_queue, &drain, K_SECONDS(1));
  if (ret == 0) {
    ret = k_sem_take(&encoder_drained, K_SECONDS(2));
  }
  if (ret != 0) {
    atomic_clear(&pipeline_ready);
    LOG_ERR("Encoder drain failed: %d", ret);
  }
  return ret != 0 ? ret : capture_status;
}

bool audio_pipeline_is_ready(void)
{
  return atomic_get(&pipeline_ready) != 0;
}
