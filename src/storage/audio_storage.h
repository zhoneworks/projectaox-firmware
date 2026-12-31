#ifndef AUDIO_STORAGE_H
#define AUDIO_STORAGE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef void (*audio_storage_event_fn)(int result);
void audio_storage_set_event_handler(audio_storage_event_fn handler);

/* Open the audio partition and initialize its Flash Circular Buffer. */
int audio_storage_init(void);

/* Wait for queued writes, then erase and reinitialize the recording partition. */
int audio_storage_format(void);

/* Begin buffering an independent LC3 segment. Call from the encoder thread. */
int audio_storage_begin(void);

/* Copy one encoded block into storage RAM. Call from the encoder thread. */
int audio_storage_write(const uint8_t *data, size_t length);

/* Queue an END record, including when no audio bytes remain. */
int audio_storage_end(void);

struct audio_storage_record {
  uint64_t token;
  uint16_t length;
};

int audio_storage_flush(void);

/* One selection belongs to the synchronization worker. It survives unrelated rotation. */
int audio_storage_next(struct audio_storage_record *record);
int audio_storage_read(uint64_t token, uint32_t offset, uint8_t *data, size_t length);
/* -ESTALE means that the selected record was positively identified as recycled. */
int audio_storage_ack(uint64_t token);

bool audio_storage_is_ready(void);
bool audio_storage_sync_is_ready(void);
int audio_storage_reset_progress(void);

#endif
