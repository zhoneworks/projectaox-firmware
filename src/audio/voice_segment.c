#include "voice_segment.h"
#include "vad.h"
#include "audio_format.h"

#include <stdbool.h>
#include <errno.h>
#include <string.h>

/* Candidate thresholds for evaluation with board recordings. */
#define START_SCORE 10
#define END_SILENCE_FRAMES (3000 / PCM_DURATION_MS)

static int16_t pre_roll[PRE_ROLL_FRAMES][PCM_SAMPLES];
static size_t write_index;
static size_t valid_frames;
static unsigned int voice_score;
static unsigned int silence_frames;
static bool segment_active;

void voice_segment_reset(const struct voice_segment_sink *sink)
{
  if (segment_active) {
    sink->end();
  }
  segment_active = false;
  voice_score = 0;
  silence_frames = 0;
  valid_frames = 0;
  write_index = 0;
}

static void save_frame(const int16_t *samples)
{
  memcpy(pre_roll[write_index], samples, sizeof(pre_roll[0]));
  write_index = (write_index + 1) % PRE_ROLL_FRAMES;
  if (valid_frames < PRE_ROLL_FRAMES) {
    valid_frames++;
  }
}

static void send_pre_roll(const struct voice_segment_sink *sink)
{
  size_t index = (write_index + PRE_ROLL_FRAMES - valid_frames) % PRE_ROLL_FRAMES;
  for (size_t i = 0; i < valid_frames; i++) {
    sink->frame(pre_roll[index], PCM_SAMPLES);
    index = (index + 1) % PRE_ROLL_FRAMES;
  }
}

int voice_segment_process(const int16_t *samples, size_t sample_count,
                           const struct voice_segment_sink *sink)
{
  if (sample_count != PCM_SAMPLES) {
    voice_score = 0;
    silence_frames = 0;
    return -EMSGSIZE;
  }

  int decision = vad_process_frame(samples, sample_count);

  if (decision < 0) {
    voice_score = 0;
    silence_frames = 0;
    return decision;
  }
  if (segment_active) {
    sink->frame(samples, sample_count);
    silence_frames = decision == 0 ? silence_frames + 1 : 0;
    if (silence_frames == END_SILENCE_FRAMES) {
      segment_active = false;
      silence_frames = 0;
      sink->end();
    }
    return 0;
  }

  save_frame(samples);
  if (decision == 1) {
    voice_score++;
  } else {
    voice_score = voice_score > 2 ? voice_score - 2 : 0;
  }
  if (voice_score == START_SCORE) {
    segment_active = true;
    voice_score = 0;
    sink->begin();
    send_pre_roll(sink);
    valid_frames = 0;
  }
  return 0;
}
