#include "audio_encoder.h"
#include <errno.h>
#include <lc3.h>

#define SAMPLE_RATE_HZ 16000
#define FRAME_DURATION_US 10000
#define FRAME_SAMPLES (AUDIO_ENCODER_BLOCK_SAMPLES / 2)

static lc3_encoder_mem_16k_t encoder_memory;
static lc3_encoder_t encoder;

int audio_encoder_init(void)
{
  encoder = lc3_setup_encoder(FRAME_DURATION_US, SAMPLE_RATE_HZ, 0,
                              &encoder_memory);
  return encoder == NULL ? -EINVAL : 0;
}

int audio_encoder_encode(const int16_t *samples, size_t sample_count,
                         uint8_t *output, size_t output_capacity)
{
  if (encoder == NULL) {
    return -ENODEV;
  }
  if (samples == NULL || output == NULL || sample_count != AUDIO_ENCODER_BLOCK_SAMPLES) {
    return -EINVAL;
  }
  if (output_capacity < AUDIO_ENCODER_BLOCK_BYTES) {
    return -ENOSPC;
  }

  for (size_t i = 0; i < 2; i++) {
    int ret = lc3_encode(encoder, LC3_PCM_FORMAT_S16, samples + i * FRAME_SAMPLES,
                         1, AUDIO_ENCODER_FRAME_BYTES, output + i * AUDIO_ENCODER_FRAME_BYTES);
    if (ret != 0) {
      return -EINVAL;
    }
  }
  return 0;
}
