#include "voice_segment.h"
#include "vad.h"

#include <stdbool.h>
#include <string.h>

/* At 16 kHz mono, a 20 ms capture frame contains 320 samples. */
#define FRAME_SAMPLES 320
#define PRE_ROLL_FRAMES 25
#define START_VOICE_FRAMES 10
#define END_SILENCE_FRAMES 400 /* Eight seconds at 20 ms per frame. */

static int16_t pre_roll[PRE_ROLL_FRAMES][FRAME_SAMPLES];
static size_t write_index;
static size_t valid_frames;
static unsigned int voice_frames;
static unsigned int silence_frames;
static bool segment_active;

void voice_segment_reset(const struct voice_segment_sink *sink)
{
  if (segment_active) {
    sink->end();
  }
  segment_active = false;
  voice_frames = 0;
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
    sink->frame(pre_roll[index], FRAME_SAMPLES);
    index = (index + 1) % PRE_ROLL_FRAMES;
  }
}

void voice_segment_process(const int16_t *samples, size_t sample_count,
                           const struct voice_segment_sink *sink)
{
  if (sample_count != FRAME_SAMPLES) {
    voice_frames = 0;
    silence_frames = 0;
    return;
  }

  int decision = vad_process_frame(samples, sample_count);

  if (segment_active) {
    sink->frame(samples, sample_count);
    silence_frames = decision == 0 ? silence_frames + 1 : 0;
    if (silence_frames == END_SILENCE_FRAMES) {
      segment_active = false;
      silence_frames = 0;
      sink->end();
    }
    return;
  }

  save_frame(samples);
  voice_frames = decision == 1 ? voice_frames + 1 : 0;
  if (voice_frames == START_VOICE_FRAMES) {
    segment_active = true;
    voice_frames = 0;
    sink->begin();
    send_pre_roll(sink);
    valid_frames = 0;
  }
}
