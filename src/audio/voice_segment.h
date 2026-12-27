#ifndef VOICE_SEGMENT_H
#define VOICE_SEGMENT_H

#include <stddef.h>
#include <stdint.h>

struct voice_segment_sink {
  /* Start a new voice segment before delivering its pre-roll. */
  void (*begin)(void);

  /* Receive one PCM frame in chronological order, including pre-roll. */
  void (*frame)(const int16_t *samples, size_t sample_count);

  /* Close the segment after the last frame of trailing silence. */
  void (*end)(void);
};

/* Called by the capture thread. Sink callbacks run synchronously.
 * PCM passed to frame() is valid only during that callback.
 */
void voice_segment_process(const int16_t *samples, size_t sample_count,
                           const struct voice_segment_sink *sink);

/* Close any open segment and discard pre-roll after capture stops. */
void voice_segment_reset(const struct voice_segment_sink *sink);

#endif
