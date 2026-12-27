#ifndef AUDIO_CAPTURE_H
#define AUDIO_CAPTURE_H

#include <stdbool.h>

#include <stdint.h>
#include <stddef.h>

/* Receive one PCM block. Copy any samples needed after the callback returns. */
typedef void (*audio_capture_callback_t)(const int16_t *data, size_t sample_count);

/* Configure the microphone for 16 kHz, 16-bit mono capture. */
int audio_capture_init(void);

/* Start capture and deliver each PCM block to the callback on the capture thread. */
int audio_capture_start(audio_capture_callback_t callback);

/* Request that the microphone stop capturing audio. */
int audio_capture_stop(void);

/* Return whether the capture thread is currently listening. */
bool audio_capture_is_active(void);

/* Wait for the capture thread to finish its last callback. */
int audio_capture_wait_idle(void);

#endif // AUDIO_CAPTURE_H
