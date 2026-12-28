#include "audio_storage.h"
#include "audio/audio_encoder.h"
#include "ble/audio_sync.h"

#include <errno.h>
#include <string.h>
#include <zephyr/fs/fcb.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/random/random.h>
#include <zephyr/settings/settings.h>
#include <zephyr/sys/crc.h>
#include <zephyr/storage/flash_map.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(audio_storage);

#define AUDIO_PARTITION_ID PARTITION_ID(audio_partition)
#define AUDIO_SECTOR_SIZE CONFIG_NORDIC_QSPI_NOR_FLASH_LAYOUT_PAGE_SIZE
#define BUFFER_SIZE 4096
#define PAYLOAD_LIMIT 4000
#define LEGACY_HEADER_SIZE 8
#define SEGMENT_HEADER_SIZE 24
#define HEADER_SIZE 48
#define RECORD_VERSION 3
#define ACK_KEY "aox_sync/ack"
#define RECORD_BEGIN BIT(0)
#define RECORD_END BIT(1)

K_MEM_SLAB_DEFINE_STATIC(write_buffers, BUFFER_SIZE, 2, 4);

struct pending_record {
  uint8_t *data;
  uint16_t length;
};

K_MSGQ_DEFINE(storage_queue, sizeof(struct pending_record), 2, 4);

static struct flash_sector sectors[PARTITION_SIZE(audio_partition) / AUDIO_SECTOR_SIZE];
static struct fcb audio_fcb = {
  .f_magic = 0x414F5841,
  .f_version = 1,
  .f_sectors = sectors,
};

static uint8_t *buffer;
static uint16_t payload_length;
static uint8_t first_record;
static bool segment_open;
static atomic_t initialized;
static atomic_t audio_loss;
static atomic_t high_water;
static uint64_t segment_id;
static uint64_t boot_id;
static uint64_t segment_start_ms;
static uint32_t queued_payload_bytes;
K_MUTEX_DEFINE(flash_lock);

struct ack_position {
  uint64_t id;
  uint32_t crc;
  uint32_t end_offset;
  uint32_t end_tag;
};

struct stored_segment {
  struct audio_storage_segment info;
  struct fcb_entry first;
  struct fcb_entry last;
  uint32_t end_tag;
};

static struct ack_position acknowledged;
static struct fcb_entry ack_entry;
static struct stored_segment selected;
static struct fcb_entry read_entry;
static uint32_t read_entry_offset;
static uint8_t volatile_payload[PAYLOAD_LIMIT];
static struct audio_storage_segment volatile_block;
static uint64_t volatile_ack_id;
static uint32_t volatile_ack_crc;

static void clear_selection(void)
{
  selected.info.id = 0;
  read_entry = (struct fcb_entry){0};
  read_entry_offset = 0;
}
static size_t missing_blocks;

static void update_high_water(void)
{
  const struct flash_sector *first = ack_entry.fe_sector != NULL
                                       ? ack_entry.fe_sector : audio_fcb.f_oldest;
  ptrdiff_t used = audio_fcb.f_active.fe_sector - first;
  if (used < 0) {
    used += audio_fcb.f_sector_cnt;
  }
  bool full = used + 1 >= audio_fcb.f_sector_cnt / 2;
  if (atomic_set(&high_water, full) == 0 && full) {
    audio_sync_signal_pending();
  }
}

static int commit_record_once(const struct pending_record *record)
{
  struct fcb_entry entry;
  int ret = fcb_append(&audio_fcb, record->length, &entry);
  if (ret == -ENOSPC) {
    bool previously_confirmed = ack_entry.fe_sector != NULL && audio_fcb.f_oldest != ack_entry.fe_sector;
    struct flash_sector *oldest = audio_fcb.f_oldest;
    ret = fcb_rotate(&audio_fcb);
    if (ret == 0) {
      clear_selection();
      if (!previously_confirmed) {
        atomic_set(&audio_loss, 1);
        audio_sync_signal_pending();
      }
      if (oldest == ack_entry.fe_sector) {
        ack_entry = (struct fcb_entry){0};
      }
      ret = fcb_append(&audio_fcb, record->length, &entry);
    }
  }
  if (ret != 0) {
    return ret;
  }
  ret = flash_area_write(audio_fcb.fap, FCB_ENTRY_FA_DATA_OFF(entry),
                         record->data, record->length);
  if (ret != 0) {
    return ret;
  }

  uint8_t readback[256] __aligned(4);
  for (size_t offset = 0; offset < record->length; offset += sizeof(readback)) {
    size_t count = MIN(sizeof(readback), record->length - offset);
    ret = flash_area_read(audio_fcb.fap, FCB_ENTRY_FA_DATA_OFF(entry) + offset,
                          readback, count);
    if (ret != 0) {
      return ret;
    }
    if (memcmp(record->data + offset, readback, count) != 0) {
      LOG_WRN("Audio record verification failed at flash offset 0x%lx",
              (unsigned long)(FCB_ENTRY_FA_DATA_OFF(entry) + offset));
      return -EBADMSG;
    }
  }
  return fcb_append_finish(&audio_fcb, &entry);
}

static int commit_record(const struct pending_record *record)
{
  int ret = commit_record_once(record);
  /* A failed verification leaves the first entry uncommitted. */
  return ret == -EBADMSG ? commit_record_once(record) : ret;
}

static void storage_thread(void *p1, void *p2, void *p3)
{
  ARG_UNUSED(p1);
  ARG_UNUSED(p2);
  ARG_UNUSED(p3);
  struct pending_record record;

  while (true) {
    k_msgq_get(&storage_queue, &record, K_FOREVER);
    k_mutex_lock(&flash_lock, K_FOREVER);
    int ret = commit_record(&record);
    if (ret == 0) {
      update_high_water();
    }
    if (ret != 0) {
      if (volatile_block.id == 0) {
        volatile_block = (struct audio_storage_segment){
          .id = sys_get_le64(record.data + 24),
          .segment_id = sys_get_le64(record.data + 8),
          .boot_id = sys_get_le64(record.data + 32),
          .segment_start_ms = sys_get_le64(record.data + 40),
          .segment_offset = sys_get_le32(record.data + 20),
          .length = sys_get_le16(record.data + 2),
          .crc = sys_get_le32(record.data + 16),
          .missing_blocks = sys_get_le32(record.data + 4),
          .flags = record.data[0] | AUDIO_STORAGE_FLAG_VOLATILE,
        };
        memcpy(volatile_payload, record.data + HEADER_SIZE, volatile_block.length);
      } else {
        atomic_set(&audio_loss, 1);
      }
    }
    k_mutex_unlock(&flash_lock);
    if (ret != 0) {
      audio_sync_signal_pending();
      LOG_ERR("Audio storage write failed: %d", ret);
    } else if (record.data[0] & RECORD_END) {
      audio_sync_signal_pending();
      LOG_INF("Audio segment committed, %u missing blocks",
              sys_get_le32(record.data + 4));
    }
    k_mem_slab_free(&write_buffers, record.data);
  }
}

K_THREAD_DEFINE(storage_tid, 2048, storage_thread, NULL, NULL, NULL, 7, 0, 0);

static int acquire_buffer(void)
{
  if (buffer != NULL) {
    return 0;
  }
  void *block;
  int ret = k_mem_slab_alloc(&write_buffers, &block, K_MSEC(40));
  if (ret == 0) {
    buffer = block;
  }
  return ret;
}

static void queue_record(uint8_t flags, size_t dropped_blocks)
{
  /* Each record carries everything needed to sync it after sector rotation. */
  buffer[0] = first_record | flags;
  buffer[1] = RECORD_VERSION;
  sys_put_le16(payload_length, buffer + 2);
  sys_put_le32(dropped_blocks, buffer + 4);
  sys_put_le64(segment_id, buffer + 8);
  sys_put_le32(crc32_ieee(buffer + HEADER_SIZE, payload_length), buffer + 16);
  sys_put_le32(queued_payload_bytes, buffer + 20);
  sys_put_le64(sys_rand64_get() | BIT64(63), buffer + 24);
  sys_put_le64(boot_id, buffer + 32);
  sys_put_le64(segment_start_ms, buffer + 40);
  queued_payload_bytes += payload_length;
  const struct pending_record record = {
    .data = buffer,
    .length = HEADER_SIZE + payload_length,
  };
  /* Each queued record owns a slab block, so the queue always has room here. */
  k_msgq_put(&storage_queue, &record, K_NO_WAIT);
  buffer = NULL;
  payload_length = 0;
  first_record = 0;
}

static int initialize_storage_locked(void)
{
  const struct flash_area *area;
  int ret = flash_area_open(AUDIO_PARTITION_ID, &area);
  if (ret != 0) {
    return ret;
  }
  bool ready = flash_area_device_is_ready(area);
  flash_area_close(area);
  if (!ready) {
    return -ENODEV;
  }

  uint32_t count = ARRAY_SIZE(sectors);
  ret = flash_area_get_sectors(AUDIO_PARTITION_ID, &count, sectors);
  if (ret != 0) {
    return ret;
  }

  audio_fcb.f_sector_cnt = count;
  ret = fcb_init(AUDIO_PARTITION_ID, &audio_fcb);
  atomic_set(&initialized, ret == 0);
  return ret;
}

int audio_storage_flush(void)
{
  /* The caller has stopped and drained the only producer. */
  while (k_mem_slab_num_used_get(&write_buffers) != 0) {
    k_sleep(K_MSEC(5));
  }
  return 0;
}

int audio_storage_format(void)
{
  (void)audio_storage_flush();

  k_mutex_lock(&flash_lock, K_FOREVER);
  atomic_clear(&initialized);
  clear_selection();
  volatile_block.id = 0;
  volatile_ack_id = 0;
  ack_entry = (struct fcb_entry){0};
  if (audio_fcb.fap != NULL) {
    flash_area_close(audio_fcb.fap);
    audio_fcb.fap = NULL;
  }
  const struct flash_area *area;
  int ret = flash_area_open(AUDIO_PARTITION_ID, &area);
  if (ret == 0) {
    ret = flash_area_flatten(area, 0, area->fa_size);
    flash_area_close(area);
  }
  if (ret == 0) {
    atomic_clear(&audio_loss);
    atomic_clear(&high_water);
    /* Erase the previous format epoch checkpoint from internal settings. */
    int status = settings_delete(ACK_KEY);
    if (status != 0 && status != -ENOENT) {
      LOG_WRN("Could not delete audio sync checkpoint: %d", status);
    }
    acknowledged = (struct ack_position){0};
    ret = initialize_storage_locked();
  }
  k_mutex_unlock(&flash_lock);
  if (ret == 0) {
    audio_sync_signal_pending();
  }
  return ret;
}

int audio_storage_begin(void)
{
  if (!atomic_get(&initialized)) {
    return -ENODEV;
  }
  if (segment_open) {
    return -EBUSY;
  }
  segment_open = true;
  segment_id = sys_rand64_get() | BIT64(63);
  segment_start_ms = k_uptime_get();
  queued_payload_bytes = 0;
  first_record = RECORD_BEGIN;
  missing_blocks = 0;
  return 0;
}

int audio_storage_write(const uint8_t *data, size_t length)
{
  if (!segment_open || data == NULL || length != AUDIO_ENCODER_BLOCK_BYTES) {
    return -EINVAL;
  }
  if (payload_length + length > PAYLOAD_LIMIT) {
    queue_record(0, 0);
  }
  int ret = acquire_buffer();
  if (ret != 0) {
    missing_blocks++;
    return ret;
  }
  memcpy(buffer + HEADER_SIZE + payload_length, data, length);
  payload_length += length;
  return 0;
}

int audio_storage_end(size_t dropped_blocks)
{
  if (!segment_open) {
    return -EINVAL;
  }
  int ret = acquire_buffer();
  if (ret == 0) {
    queue_record(RECORD_END, dropped_blocks + missing_blocks);
  } else if (buffer != NULL) {
    k_mem_slab_free(&write_buffers, buffer);
    buffer = NULL;
    payload_length = 0;
  }
  segment_open = false;
  return ret;
}
static uint32_t entry_offset(const struct fcb_entry *entry)
{
  return FCB_ENTRY_FA_DATA_OFF((*entry));
}

static int load_header(const struct fcb_entry *entry, uint8_t header[HEADER_SIZE],
                       uint16_t *header_length, uint16_t *payload)
{
  if (entry->fe_data_len < LEGACY_HEADER_SIZE) {
    return -EBADMSG;
  }
  int ret = flash_area_read(audio_fcb.fap, entry_offset(entry), header, LEGACY_HEADER_SIZE);
  if (ret != 0) {
    return ret;
  }
  if (header[1] == RECORD_VERSION) {
    *header_length = HEADER_SIZE;
  } else if (header[1] == 2) {
    *header_length = SEGMENT_HEADER_SIZE;
  } else if (header[1] == 0) {
    *header_length = LEGACY_HEADER_SIZE;
  } else {
    return -EBADMSG;
  }
  *payload = sys_get_le16(header + 2);
  if (entry->fe_data_len != *header_length + *payload || *payload > PAYLOAD_LIMIT ||
      *payload % AUDIO_ENCODER_BLOCK_BYTES != 0 ||
      (header[0] & ~(RECORD_BEGIN | RECORD_END)) != 0) {
    return -EBADMSG;
  }
  if (*header_length > LEGACY_HEADER_SIZE) {
    return flash_area_read(audio_fcb.fap, entry_offset(entry) + LEGACY_HEADER_SIZE,
                           header + LEGACY_HEADER_SIZE, *header_length - LEGACY_HEADER_SIZE);
  }
  return 0;
}

static int update_flash_crc(uint32_t off, uint16_t length, uint32_t *crc)
{
  uint8_t data[256];
  while (length != 0) {
    uint16_t count = MIN(length, sizeof(data));
    int ret = flash_area_read(audio_fcb.fap, off, data, count);
    if (ret != 0) {
      return ret;
    }
    *crc = crc32_ieee_update(*crc, data, count);
    length -= count;
    off += count;
  }
  return 0;
}

static int record_tag(const struct fcb_entry *entry, uint32_t *tag)
{
  *tag = 0;
  return update_flash_crc(entry_offset(entry), entry->fe_data_len, tag);
}

int audio_storage_init(void)
{
  k_mutex_lock(&flash_lock, K_FOREVER);
  if (boot_id == 0) {
    boot_id = sys_rand64_get() | BIT64(63);
  }
  int ret = initialize_storage_locked();
  if (ret == 0) {
    uint8_t saved[20];
    if (settings_load_one(ACK_KEY, saved, sizeof(saved)) == sizeof(saved)) {
      acknowledged.id = sys_get_le64(saved);
      acknowledged.crc = sys_get_le32(saved + 8);
      acknowledged.end_offset = sys_get_le32(saved + 12);
      acknowledged.end_tag = sys_get_le32(saved + 16);
      struct fcb_entry entry = {0};
      while (fcb_getnext(&audio_fcb, &entry) == 0) {
        if (entry_offset(&entry) == acknowledged.end_offset) {
          uint32_t tag;
          if (record_tag(&entry, &tag) == 0 && tag == acknowledged.end_tag) {
            ack_entry = entry;
          }
          break;
        }
      }
      if (ack_entry.fe_sector == NULL) {
        acknowledged = (struct ack_position){0};
      }
    }
    update_high_water();
  }
  k_mutex_unlock(&flash_lock);
  if (ret == 0) {
    audio_sync_signal_pending();
  }
  return ret;
}

uint64_t audio_storage_boot_id(void)
{
  k_mutex_lock(&flash_lock, K_FOREVER);
  uint64_t id = boot_id;
  k_mutex_unlock(&flash_lock);
  return id;
}

static int complete_metadata(struct stored_segment *segment);

/* Scan the log in insertion order, skipping incomplete or damaged segments. */
static int find_segment(uint64_t id, uint64_t after, struct stored_segment *segment)
{
  struct fcb_entry entry = ack_entry;
  struct stored_segment candidate = {0};
  bool past_cursor = after == 0 || after == acknowledged.id;
  int ret;

  while ((ret = fcb_getnext(&audio_fcb, &entry)) == 0) {
    uint8_t header[HEADER_SIZE];
    uint16_t header_length, payload;
    ret = load_header(&entry, header, &header_length, &payload);
    if (ret == -EBADMSG) {
      candidate.info.id = 0;
      continue;
    }
    if (ret != 0) {
      return ret;
    }

    if (header_length == HEADER_SIZE) {
      candidate = (struct stored_segment){.first = entry, .last = entry};
      candidate.info = (struct audio_storage_segment){
        .id = sys_get_le64(header + 24),
        .segment_id = sys_get_le64(header + 8),
        .segment_offset = sys_get_le32(header + 20),
        .boot_id = sys_get_le64(header + 32),
        .segment_start_ms = sys_get_le64(header + 40),
        .flags = header[0],
        .length = payload,
        .crc = sys_get_le32(header + 16),
        .missing_blocks = sys_get_le32(header + 4),
      };
      if (candidate.info.id == 0 || candidate.info.segment_id == 0 ||
          (payload == 0 && !(candidate.info.flags & RECORD_END))) {
        atomic_set(&audio_loss, 1);
        candidate.info.id = 0;
        continue;
      }
      if (past_cursor && (id == 0 || candidate.info.id == id)) {
        ret = complete_metadata(&candidate);
        if (ret == 0) {
          *segment = candidate;
          return 0;
        }
        if (ret != -EBADMSG) {
          return ret;
        }
        atomic_set(&audio_loss, 1);
      }
      past_cursor |= candidate.info.id == after;
      candidate.info.id = 0;
      continue;
    }

    uint64_t stored_id = header_length == SEGMENT_HEADER_SIZE ? sys_get_le64(header + 8) : 0;
    if ((header[0] & RECORD_BEGIN) != 0) {
      candidate = (struct stored_segment){.first = entry};
      if (header_length == LEGACY_HEADER_SIZE) {
        uint32_t tag;
        ret = record_tag(&entry, &tag);
        if (ret != 0) {
          return ret;
        }
        /* Legacy records already on the board keep a stable ID across reboot. */
        stored_id = ((uint64_t)(tag & 0x7fffffff) << 32) | entry_offset(&entry);
      }
      candidate.info.id = stored_id;
    }
    if (candidate.info.id == 0 ||
        (header_length == SEGMENT_HEADER_SIZE &&
         (candidate.info.id != stored_id || sys_get_le32(header + 20) != candidate.info.length)) ||
        (header_length == LEGACY_HEADER_SIZE && (candidate.info.id & BIT64(63)) != 0)) {
      candidate.info.id = 0;
      continue;
    }
    candidate.info.length += payload;
    if ((header[0] & RECORD_END) == 0) {
      continue;
    }

    if (candidate.info.length != 0 && past_cursor &&
        (id == 0 || candidate.info.id == id)) {
      candidate.last = entry;
      candidate.info.segment_id = candidate.info.id;
      candidate.info.flags = RECORD_BEGIN | RECORD_END;
      candidate.info.missing_blocks = sys_get_le32(header + 4);
      if (header_length == SEGMENT_HEADER_SIZE) {
        candidate.info.crc = sys_get_le32(header + 16);
      }
      ret = complete_metadata(&candidate);
      if (ret == 0) {
        *segment = candidate;
        return 0;
      }
      if (ret != -EBADMSG) {
        return ret;
      }
      atomic_set(&audio_loss, 1);
    }
    past_cursor |= candidate.info.id == after;
    candidate.info.id = 0;
  }

  return ret == -ENOTSUP ? -ENOENT : ret;
}

static int complete_metadata(struct stored_segment *segment)
{
  uint32_t recorded_crc = segment->info.crc;
  struct fcb_entry entry = segment->first;
  uint32_t crc = 0;
  while (true) {
    uint8_t header[HEADER_SIZE];
    uint16_t header_length, payload;
    int ret = load_header(&entry, header, &header_length, &payload);
    if (ret == 0) {
      ret = update_flash_crc(entry_offset(&entry) + header_length, payload, &crc);
    }
    if (ret != 0) {
      return ret;
    }
    if (entry_offset(&entry) == entry_offset(&segment->last)) {
      if (header_length > LEGACY_HEADER_SIZE && recorded_crc != crc) {
        LOG_WRN("Segment %llu CRC differs: record %08x, flash %08x",
                (unsigned long long)segment->info.id, recorded_crc, crc);
        return -EBADMSG;
      }
      segment->info.crc = crc;
      return record_tag(&entry, &segment->end_tag);
    }
    ret = fcb_getnext(&audio_fcb, &entry);
    if (ret != 0) {
      return ret;
    }
  }
}

static int select_segment(uint64_t id, uint64_t after)
{
  if (id != 0 && selected.info.id == id) {
    return 0;
  }
  struct stored_segment segment;
  int ret = atomic_get(&initialized) ? find_segment(id, after, &segment) : -ENODEV;
  if (ret == 0) {
    selected = segment;
    read_entry = segment.first;
    read_entry_offset = 0;
  }
  return ret;
}

int audio_storage_next(uint64_t after, struct audio_storage_segment *segment)
{
  k_mutex_lock(&flash_lock, K_FOREVER);
  if (after == 0 && volatile_block.id != 0) {
    *segment = volatile_block;
    k_mutex_unlock(&flash_lock);
    return 0;
  }
  int ret = select_segment(0, after);
  if (ret == 0) {
    *segment = selected.info;
  }
  k_mutex_unlock(&flash_lock);
  return ret;
}

int audio_storage_get(uint64_t id, struct audio_storage_segment *segment)
{
  k_mutex_lock(&flash_lock, K_FOREVER);
  int ret = 0;
  if (id != 0 && id == volatile_block.id) {
    *segment = volatile_block;
  } else {
    ret = id != 0 ? select_segment(id, 0) : -EINVAL;
    if (ret == 0) {
      *segment = selected.info;
    }
  }
  k_mutex_unlock(&flash_lock);
  return ret;
}

static int read_selected(uint32_t offset, uint8_t *data, size_t length)
{
  if (offset > selected.info.length || length > selected.info.length - offset) {
    return -ERANGE;
  }
  if (offset < read_entry_offset) {
    read_entry = selected.first;
    read_entry_offset = 0;
  }

  while (length != 0) {
    uint8_t header[HEADER_SIZE];
    uint16_t header_length, payload;
    int ret = load_header(&read_entry, header, &header_length, &payload);
    if (ret != 0) {
      return ret;
    }
    if (offset < read_entry_offset + payload) {
      uint32_t local = offset - read_entry_offset;
      size_t count = MIN(length, payload - local);
      ret = flash_area_read(audio_fcb.fap, entry_offset(&read_entry) + header_length + local,
                            data, count);
      if (ret != 0) {
        return ret;
      }
      offset += count;
      data += count;
      length -= count;
      if (length == 0) {
        return 0;
      }
    }
    ret = fcb_getnext(&audio_fcb, &read_entry);
    if (ret != 0) {
      return ret;
    }
    read_entry_offset += payload;
  }
  return 0;
}

int audio_storage_read(uint64_t id, uint32_t offset, uint8_t *data, size_t length)
{
  if (id == 0 || data == NULL) {
    return -EINVAL;
  }
  k_mutex_lock(&flash_lock, K_FOREVER);
  int ret = 0;
  if (id == volatile_block.id) {
    if (offset > volatile_block.length || length > volatile_block.length - offset) {
      ret = -ERANGE;
    } else {
      memcpy(data, volatile_payload + offset, length);
    }
  } else {
    ret = select_segment(id, 0);
    if (ret == 0) {
      ret = read_selected(offset, data, length);
    }
  }
  k_mutex_unlock(&flash_lock);
  return ret;
}

static int persist_ack(const struct stored_segment *segment)
{
  uint8_t encoded[20];
  uint32_t end_offset = entry_offset(&segment->last);
  sys_put_le64(segment->info.id, encoded);
  sys_put_le32(segment->info.crc, encoded + 8);
  sys_put_le32(end_offset, encoded + 12);
  sys_put_le32(segment->end_tag, encoded + 16);
  int ret = settings_save_one(ACK_KEY, encoded, sizeof(encoded));
  if (ret != 0) {
    return ret;
  }

  acknowledged = (struct ack_position){
    .id = segment->info.id,
    .crc = segment->info.crc,
    .end_offset = end_offset,
    .end_tag = segment->end_tag,
  };
  ack_entry = segment->last;
  clear_selection();
  update_high_water();
  /* The writer reclaims confirmed sectors as space is needed. */
  return 0;
}

int audio_storage_ack(uint64_t id, uint32_t crc)
{
  if (id == 0) {
    return -EINVAL;
  }
  k_mutex_lock(&flash_lock, K_FOREVER);
  int ret;
  if (volatile_block.id == id) {
    ret = volatile_block.crc == crc ? 0 : -EBADMSG;
    if (ret == 0) {
      volatile_ack_id = id;
      volatile_ack_crc = crc;
      volatile_block.id = 0;
    }
  } else if (volatile_ack_id == id) {
    ret = volatile_ack_crc == crc ? 0 : -EBADMSG;
  } else if (acknowledged.id == id) {
    ret = acknowledged.crc == crc ? 0 : -EBADMSG;
  } else {
    ret = select_segment(0, 0);
    if (ret == 0) {
      if (selected.info.id != id) {
        ret = -ERANGE;
      } else if (selected.info.crc != crc) {
        ret = -EBADMSG;
      } else {
        ret = persist_ack(&selected);
      }
    }
  }
  k_mutex_unlock(&flash_lock);
  return ret;
}

bool audio_storage_has_loss(void)
{
  return atomic_get(&audio_loss) != 0;
}

bool audio_storage_high_water(void)
{
  return atomic_get(&high_water) != 0;
}
