#ifndef AUDIO_PIPELINE_H
#define AUDIO_PIPELINE_H

#include <stdbool.h>

#include <stddef.h>
#include <stdint.h>

struct audio_pipeline_sink {
  /* Open an independently encoded LC3 segment. */
  int (*begin)(void);
  /* Consume two LC3 frames synchronously. Copy the bytes before returning if needed. */
  int (*data)(const uint8_t *bytes, size_t length);
  /* Finish the segment and report whether the final record was accepted. */
  int (*end)(void);
};

/* Prepare capture, voice detection and encoding once at boot.
 * The sink must remain valid for the lifetime of the encoding thread.
 */
int audio_pipeline_init(const struct audio_pipeline_sink *sink);

/* Start or stop listening from a serialized control thread. */
int audio_pipeline_set_listening(bool enable);

bool audio_pipeline_is_ready(void);

#endif
