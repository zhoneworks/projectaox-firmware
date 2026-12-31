#ifndef VAD_H
#define VAD_H
#include <stddef.h>
#include <stdint.h>

/* Initialize the voice activity detector once for 16 kHz audio. */
int vad_init(void);

/* Reapply the configured mode and rate once per listening interval. */
int vad_reset(void);

/* Classify one PCM frame. Return 1 for speech, 0 for non-speech, or a negative error code. */
int vad_process_frame(const int16_t *samples, size_t sample_count);

#endif // VAD_H
