#ifndef AUDIO_STORAGE_H
#define AUDIO_STORAGE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define AUDIO_STORAGE_FLAG_VOLATILE 0x04

/* Open the audio partition and initialize its Flash Circular Buffer. */
int audio_storage_init(void);

/* Wait for queued writes, then erase and reinitialize the recording partition. */
int audio_storage_format(void);

/* Begin buffering an independent LC3 segment. Call from the encoder thread. */
int audio_storage_begin(void);

/* Copy one encoded block into storage RAM. Call from the encoder thread. */
int audio_storage_write(const uint8_t *data, size_t length);

/* Queue the final record with the total number of missing PCM blocks. */
int audio_storage_end(size_t dropped_blocks);

struct audio_storage_segment {
  uint64_t id;
  uint64_t segment_id;
  uint64_t boot_id;
  uint64_t segment_start_ms;
  uint32_t segment_offset;
  uint32_t length;
  uint32_t crc;
  uint32_t missing_blocks;
  uint8_t flags;
};

/* Wait for queued recording writes after the capture pipeline has stopped. */
int audio_storage_flush(void);

/* Describe the next committed unacknowledged recording block after an optional ID. */
int audio_storage_next(uint64_t after, struct audio_storage_segment *segment);

/* Get metadata for a specific pending block before retransmission. */
int audio_storage_get(uint64_t id, struct audio_storage_segment *segment);

/* Read encoded bytes at a block-relative offset. */
int audio_storage_read(uint64_t id, uint32_t offset, uint8_t *data, size_t length);

/* Confirm the oldest pending block after the client verifies and saves it. */
int audio_storage_ack(uint64_t id, uint32_t crc);

/* Return whether unsynchronized audio was overwritten since boot or format. */
bool audio_storage_has_loss(void);

/* Return whether pending audio occupies around half the recording sectors. */
bool audio_storage_high_water(void);

/* Return the ID used to identify this boot's monotonic recording timeline. */
uint64_t audio_storage_boot_id(void);

#endif
