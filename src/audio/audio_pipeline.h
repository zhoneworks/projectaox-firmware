#ifndef AUDIO_PIPELINE_H
#define AUDIO_PIPELINE_H

#include <stdbool.h>

#include <stddef.h>
#include <stdint.h>

struct audio_pipeline_sink {
  /* Open an independently encoded LC3 segment. */
  void (*begin)(void);
  /* Consume two LC3 frames synchronously. Copy the bytes before returning if needed. */
  void (*data)(const uint8_t *bytes, size_t length);
  /* Finish the segment and report any missing 20 ms blocks. */
  void (*end)(size_t dropped_blocks);
};

/* Prepare capture, voice detection and encoding once at boot.
 * The sink must remain valid for the lifetime of the encoding thread.
 */
int audio_pipeline_init(const struct audio_pipeline_sink *sink);

/* Start or stop listening from a serialized control thread. */
int audio_pipeline_set_listening(bool enable);

#endif
