#ifndef AUDIO_ENCODER_H
#define AUDIO_ENCODER_H

#include <stddef.h>
#include <stdint.h>

/* 16 kHz mono PCM, 16 kbps LC3. Each capture block spans 20 ms. */
#define AUDIO_ENCODER_BLOCK_SAMPLES 320
#define AUDIO_ENCODER_FRAME_BYTES 20
#define AUDIO_ENCODER_BLOCK_BYTES (2 * AUDIO_ENCODER_FRAME_BYTES)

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
