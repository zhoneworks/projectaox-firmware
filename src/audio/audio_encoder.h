#ifndef AUDIO_ENCODER_H
#define AUDIO_ENCODER_H

#include "audio_format.h"
#include <stddef.h>
#include <stdint.h>

/* 16 kHz mono PCM, 16 kbps LC3. Each capture block spans 20 ms. */
#define AUDIO_ENCODER_BLOCK_SAMPLES PCM_SAMPLES
#define LC3_DURATION_US 10000
#define LC3_BITRATE 16000
#define LC3_FRAMES_PER_BLOCK (PCM_DURATION_MS * 1000 / LC3_DURATION_US)
#define AUDIO_ENCODER_FRAME_BYTES (LC3_BITRATE / 1000 * LC3_DURATION_US / 8000)
#define AUDIO_ENCODER_BLOCK_BYTES (LC3_FRAMES_PER_BLOCK * AUDIO_ENCODER_FRAME_BYTES)

_Static_assert(PCM_DURATION_MS * 1000 % LC3_DURATION_US == 0, "Partial LC3 frame");
_Static_assert(PCM_RATE_HZ == 16000 && LC3_DURATION_US == 10000 && LC3_BITRATE == 16000,
               "Check LC3 encoder memory and record format for this preset");

/* Initialize or reset the encoder at the start of an independent segment.
 * Call all encoder functions from a single thread.
 */
int audio_encoder_init(void);

/* Encode one PCM block into two consecutive 10 ms LC3 frames.
 * Returns 0 on success. On error, discard the output and use the error code.
 */
int audio_encoder_encode(const int16_t *samples, size_t sample_count,
                         uint8_t *output, size_t output_capacity);

#endif
