#include "audio_storage.h"
#include "boot_clock.h"

#include <errno.h>
#include <string.h>
#include <zephyr/fs/fcb.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/kvss/nvs.h>
#include <zephyr/sys/crc.h>
#include <zephyr/storage/flash_map.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(audio_storage);

#define AUDIO_PARTITION_ID PARTITION_ID(audio_partition)
#define AUDIO_SECTOR_SIZE CONFIG_NORDIC_QSPI_NOR_FLASH_LAYOUT_PAGE_SIZE
#define BUFFER_SIZE 4096
#define PAYLOAD_LIMIT 4000
/* Byte arrays keep the on-flash layout independent of ABI alignment and endianness. */
struct recording_header {
  uint8_t flags;
  uint8_t version;
  uint8_t size[2];
  uint8_t sequence[4];
  uint8_t boot_id[8];
  uint8_t start_ms[8];
  uint8_t payload_offset[4];
  uint8_t crc[4];
};

#define HEADER_SIZE sizeof(struct recording_header)
BUILD_ASSERT(HEADER_SIZE == 32);
BUILD_ASSERT(offsetof(struct recording_header, boot_id) == 8);
BUILD_ASSERT(offsetof(struct recording_header, start_ms) == 16);
BUILD_ASSERT(offsetof(struct recording_header, payload_offset) == 24);
BUILD_ASSERT(offsetof(struct recording_header, crc) == 28);
BUILD_ASSERT(ROUND_UP(HEADER_SIZE + PAYLOAD_LIMIT, 4) <= BUFFER_SIZE);
#define RECORD_VERSION 4
#define METADATA_ID PARTITION_ID(audio_metadata)
#define METADATA_MAGIC 0x4E584F41U
#define ACK_NVS_ID 1
#define ACK_NONE UINT32_MAX

BUILD_ASSERT(PARTITION_SIZE(audio_metadata) % AUDIO_SECTOR_SIZE == 0);
BUILD_ASSERT(PARTITION_SIZE(audio_metadata) >= 3 * AUDIO_SECTOR_SIZE);
BUILD_ASSERT(!IS_ENABLED(CONFIG_NVS_INIT_BAD_MEMORY_REGION));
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
  .f_magic = 0x424F5841,
  .f_version = 1,
  .f_sectors = sectors,
};

static uint8_t *buffer;
static uint16_t payload_length;
static uint8_t first_record;
static bool segment_open;
static atomic_t storage_ready;
static atomic_t sync_ready;
static bool fcb_mounted;
static audio_storage_event_fn event_handler;
static uint32_t record_sequence;
static bool have_segment_start;
static uint64_t segment_start_ms;
static uint32_t queued_payload_bytes;
K_MUTEX_DEFINE(flash_lock);

static struct nvs_fs metadata;
static bool metadata_ready;
static struct fcb_entry ack_entry;
static struct fcb_entry selected;
static uint64_t selection_token;
static bool selection_covered;

void audio_storage_set_event_handler(audio_storage_event_fn handler)
{
  event_handler = handler;
}

static void report_event(int result)
{
  if (event_handler != NULL) {
    event_handler(result);
  }
}
static atomic_t write_error;
K_SEM_DEFINE(storage_drained, 0, 1);

static void clear_selection(void)
{
  selected = (struct fcb_entry){0};
  selection_covered = false;
}

#ifdef PROJECTAOX_BENCH_STORAGE
static bool reject_metadata_mount;
static bool reject_cursor_read;

void audio_storage_bench_reject_cursor_read(bool reject)
{
  reject_cursor_read = reject;
}

void audio_storage_bench_reject_metadata_mount(bool reject)
{
  reject_metadata_mount = reject;
}
#endif

/* NVS mount may erase during recovery. Identify the layout before mounting. */
static int mount_metadata(void)
{
  const struct flash_area *area;
  metadata_ready = false;
#ifdef PROJECTAOX_BENCH_STORAGE
  if (reject_metadata_mount) {
    return -EIO;
  }
#endif
  int ret = flash_area_open(METADATA_ID, &area);
  if (ret != 0) {
    return ret;
  }
  if (!flash_area_device_is_ready(area)) {
    flash_area_close(area);
    return -ENODEV;
  }
  uint8_t marker[4] __aligned(4);
  ret = flash_area_read(area, 0, marker, sizeof(marker));
  if (ret == 0 && sys_get_le32(marker) != METADATA_MAGIC) {
    uint8_t block[256] __aligned(4);
    uint8_t erased = flash_area_erased_val(area);
    for (off_t pos = 0; pos < area->fa_size && ret == 0; pos += sizeof(block)) {
      ret = flash_area_read(area, pos, block, sizeof(block));
      if (ret == 0) {
        for (size_t i = 0; i < sizeof(block); ++i) {
          if (block[i] != erased) {
            ret = -ENOMSG;
            break;
          }
        }
      }
    }
    if (ret == 0) {
      sys_put_le32(METADATA_MAGIC, marker);
      ret = flash_area_write(area, 0, marker, sizeof(marker));
    }
  }
  if (ret == 0) {
    metadata.flash_device = area->fa_dev;
    metadata.offset = area->fa_off + AUDIO_SECTOR_SIZE;
    metadata.sector_size = AUDIO_SECTOR_SIZE;
    metadata.sector_count = area->fa_size / AUDIO_SECTOR_SIZE - 1;
    ret = nvs_mount(&metadata);
    if (ret != 0) {
      LOG_ERR("External cursor NVS mount failed at 0x%lx (%u sectors): %d",
              (unsigned long)metadata.offset, metadata.sector_count, ret);
    }
  }
  flash_area_close(area);
  metadata_ready = ret == 0;
  return ret;
}

#ifdef PROJECTAOX_BENCH_STORAGE
static atomic_t reject_cursor_reset;

void audio_storage_bench_reject_cursor_reset(bool reject)
{
  atomic_set(&reject_cursor_reset, reject);
}
#endif

static int save_cursor(uint32_t offset)
{
  if (!metadata_ready) {
    return -ENODEV;
  }
#ifdef PROJECTAOX_BENCH_STORAGE
  if (offset == ACK_NONE && atomic_get(&reject_cursor_reset)) {
    return -EIO;
  }
#endif
  uint8_t value[4];
  sys_put_le32(offset, value);
  int ret = -EIO;
  for (int attempt = 0; attempt < 3; ++attempt) {
    ssize_t written = nvs_write(&metadata, ACK_NVS_ID, value, sizeof(value));
    if (written < 0) {
      ret = written;
      continue;
    }
    uint8_t readback[sizeof(value)];
    ssize_t len = nvs_read(&metadata, ACK_NVS_ID, readback, sizeof(readback));
    if (len == sizeof(readback) && memcmp(value, readback, sizeof(value)) == 0) {
      return 0;
    }
    ret = len < 0 ? len : -EIO;
  }
  return ret;
}

static int reset_cursor(void)
{
  int ret = save_cursor(ACK_NONE);
  if (ret == 0) {
    ack_entry = (struct fcb_entry){0};
  }
  return ret;
}

static int commit_record(const struct pending_record *record)
{
  struct fcb_entry entry;
  int ret = fcb_append(&audio_fcb, record->length, &entry);
  if (ret == -ENOSPC) {
    if (!atomic_get(&sync_ready)) {
      atomic_clear(&storage_ready);
      LOG_ERR("Cannot recycle while the checkpoint is unknown");
      return -EIO;
    }
    struct flash_sector *oldest = audio_fcb.f_oldest;
    struct fcb_entry pending = ack_entry;
    int lookup = fcb_getnext(&audio_fcb, &pending);
    bool overwrites_pending = lookup == 0 && pending.fe_sector == oldest;
    /* Invalidate the checkpoint before its address can be reused. */
    if (oldest == ack_entry.fe_sector) {
      ret = reset_cursor();
      if (ret != 0) {
        atomic_clear(&storage_ready);
        clear_selection();
        LOG_ERR("Cannot recycle checkpoint sector: %d", ret);
        return ret;
      }
    }
    ret = fcb_rotate(&audio_fcb);
    if (ret != 0) {
      atomic_clear(&storage_ready);
      fcb_mounted = false;
      atomic_clear(&sync_ready);
      clear_selection();
    }
    if (ret == 0) {
      if (selected.fe_sector == oldest) {
        selected.fe_sector = NULL;
        selection_covered = true;
      }
      if (overwrites_pending) {
        LOG_WRN("Recycled recording sector with unconfirmed data at 0x%lx",
                (unsigned long)oldest->fs_off);
      }
      ret = fcb_append(&audio_fcb, record->length, &entry);
    }
  }
  if (ret != 0) {
    return ret;
  }
  /* QSPI programs whole words. FCB reserves aligned space, but records retain their logical size. */
  size_t write_length = ROUND_UP(record->length, 4U);
  memset(record->data + record->length, audio_fcb.f_erase_value, write_length - record->length);
  for (int attempt = 0; attempt < 3; ++attempt) {
    ret = flash_area_write(audio_fcb.fap, FCB_ENTRY_FA_DATA_OFF(entry),
                           record->data, write_length);
    if (ret == 0) {
      break;
    }
  }
  if (ret != 0) {
    return ret;
  }

  ret = fcb_append_finish(&audio_fcb, &entry);
  if (ret != 0) {
    return ret;
  }

  uint8_t readback[256] __aligned(4);
  for (size_t offset = 0; offset < record->length; offset += sizeof(readback)) {
    size_t count = MIN(sizeof(readback), record->length - offset);
    for (int attempt = 0; attempt < 3; ++attempt) {
      ret = flash_area_read(audio_fcb.fap, FCB_ENTRY_FA_DATA_OFF(entry) + offset,
                            readback, count);
      if (ret == 0 && memcmp(record->data + offset, readback, count) == 0) {
        break;
      }
      ret = ret == 0 ? -EBADMSG : ret;
    }
    if (ret != 0) {
      LOG_WRN("Committed entry readback failed at 0x%lx: %d",
              (unsigned long)FCB_ENTRY_FA_DATA_OFF(entry), ret);
      return ret;
    }
  }
  return 0;
}


static void storage_thread(void *p1, void *p2, void *p3)
{
  ARG_UNUSED(p1);
  ARG_UNUSED(p2);
  ARG_UNUSED(p3);
  struct pending_record record;

  while (true) {
    k_msgq_get(&storage_queue, &record, K_FOREVER);
    if (record.data == NULL) {
      k_sem_give(&storage_drained);
      continue;
    }
    k_mutex_lock(&flash_lock, K_FOREVER);
    int ret = atomic_get(&storage_ready) ? commit_record(&record) : -ENODEV;
    if (ret != 0) {
      atomic_cas(&write_error, 0, ret);
    }
    k_mutex_unlock(&flash_lock);
    if (ret != 0) {
      LOG_ERR("Audio storage write failed: %d", ret);
    }
    report_event(ret);
    k_mem_slab_free(&write_buffers, record.data);
  }
}

K_THREAD_DEFINE(storage_tid, 2048, storage_thread, NULL, NULL, NULL, 7, 0, 0);

static int acquire_buffer(k_timeout_t timeout)
{
  if (buffer != NULL) {
    return 0;
  }
  void *block;
  int ret = k_mem_slab_alloc(&write_buffers, &block, timeout);
  if (ret == 0) {
    buffer = block;
  }
  return ret;
}

static int queue_record(uint8_t flags)
{
  if (record_sequence == UINT32_MAX) {
    return -EOVERFLOW;
  }
  struct recording_header header = {
    .flags = first_record | flags,
    .version = RECORD_VERSION,
  };
  sys_put_le16(HEADER_SIZE, header.size);
  sys_put_le32(record_sequence + 1, header.sequence);
  sys_put_le64(boot_clock_id(), header.boot_id);
  sys_put_le64(segment_start_ms, header.start_ms);
  sys_put_le32(queued_payload_bytes, header.payload_offset);
  uint32_t crc = crc32_ieee((const uint8_t *)&header, offsetof(struct recording_header, crc));
  crc = crc32_ieee_update(crc, buffer + HEADER_SIZE, payload_length);
  sys_put_le32(crc, header.crc);
  memcpy(buffer, &header, sizeof(header));
  const struct pending_record record = {
    .data = buffer,
    .length = HEADER_SIZE + payload_length,
  };
  int ret = k_msgq_put(&storage_queue, &record, K_NO_WAIT);
  if (ret != 0) {
    return ret;
  }
  record_sequence++;
  queued_payload_bytes += payload_length;
  buffer = NULL;
  payload_length = 0;
  first_record = 0;
  return 0;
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
  fcb_mounted = ret == 0;
  return ret;
}

int audio_storage_flush(void)
{
  /* A null record is a FIFO barrier following all accepted writes. */
  static bool outstanding;
  if (!outstanding) {
    const struct pending_record barrier = {0};
    int ret = k_msgq_put(&storage_queue, &barrier, K_SECONDS(1));
    if (ret != 0) {
      return ret;
    }
    outstanding = true;
  }
  if (k_sem_take(&storage_drained, K_SECONDS(3)) != 0) {
    return -ETIMEDOUT;
  }
  outstanding = false;
  return atomic_set(&write_error, 0);
}

int audio_storage_format(void)
{
  k_mutex_lock(&flash_lock, K_FOREVER);
  const struct flash_area *area;
  int ret = 0;
  if (!metadata_ready) {
    ret = flash_area_open(METADATA_ID, &area);
    if (ret == 0) {
      ret = flash_area_flatten(area, 0, area->fa_size);
      flash_area_close(area);
    }
    if (ret == 0) {
      ret = mount_metadata();
    }
  }
  /* A surviving checkpoint must never refer to an address reused after format. */
  if (ret == 0) {
    ret = reset_cursor();
  }
  if (ret == 0) {
    clear_selection();
    atomic_clear(&storage_ready);
    if (fcb_mounted) {
      ret = fcb_clear(&audio_fcb);
    } else {
      ret = flash_area_open(AUDIO_PARTITION_ID, &area);
      if (ret == 0) {
        ret = flash_area_flatten(area, 0, area->fa_size);
        flash_area_close(area);
      }
    }
    if (ret == 0) {
      ret = initialize_storage_locked();
    } else {
      fcb_mounted = false;
    }
    atomic_set(&storage_ready, ret == 0);
    atomic_set(&sync_ready, ret == 0);
  }
  k_mutex_unlock(&flash_lock);
  if (ret == 0) {
    report_event(ret);
  }
  return ret;
}

int audio_storage_begin(void)
{
  if (!atomic_get(&storage_ready)) {
    return -ENODEV;
  }
  if (segment_open) {
    return -EBUSY;
  }
  uint64_t start = k_uptime_get();
  if (have_segment_start && start == segment_start_ms) {
    return -EAGAIN;
  }
  segment_open = true;
  segment_start_ms = start;
  have_segment_start = true;
  queued_payload_bytes = 0;
  first_record = RECORD_BEGIN;
  return 0;
}

int audio_storage_write(const uint8_t *data, size_t length)
{
  if (!segment_open || data == NULL || length == 0 || length > PAYLOAD_LIMIT) {
    return -EINVAL;
  }
  if (payload_length + length > PAYLOAD_LIMIT) {
    int status = queue_record(0);
    if (status != 0) {
      return status;
    }
  }
  int ret = acquire_buffer(K_MSEC(40));
  if (ret != 0) {
    return ret;
  }
  memcpy(buffer + HEADER_SIZE + payload_length, data, length);
  payload_length += length;
  return 0;
}

int audio_storage_end(void)
{
  if (!segment_open) {
    return -EINVAL;
  }
  int ret = acquire_buffer(K_MSEC(200));
  if (ret == 0) {
    ret = queue_record(RECORD_END);
    if (ret != 0) {
      k_mem_slab_free(&write_buffers, buffer);
      buffer = NULL;
      payload_length = 0;
    }
  }
  segment_open = false;
  return ret;
}
static uint32_t entry_offset(const struct fcb_entry *entry)
{
  return FCB_ENTRY_FA_DATA_OFF((*entry));
}

int audio_storage_init(void)
{
  k_mutex_lock(&flash_lock, K_FOREVER);
  atomic_clear(&storage_ready);
  atomic_clear(&sync_ready);
  fcb_mounted = false;
  ack_entry = (struct fcb_entry){0};
  clear_selection();
  int ret = initialize_storage_locked();
  int cursor_ret = ret;
  if (ret == 0) {
    for (int attempt = 0; attempt < 3; ++attempt) {
      cursor_ret = mount_metadata();
      if (cursor_ret != -EIO && cursor_ret != -EAGAIN && cursor_ret != -ETIMEDOUT) {
        break;
      }
    }
  }
  if (ret == 0 && cursor_ret == 0) {
    uint8_t saved[4];
    ssize_t len = -EIO;
    for (int attempt = 0; attempt < 3; attempt++) {
      len = nvs_read(&metadata, ACK_NVS_ID, saved, sizeof(saved));
#ifdef PROJECTAOX_BENCH_STORAGE
      if (reject_cursor_read) {
        len = -EIO;
      }
#endif
      if (len >= 0 || len == -ENOENT) {
        break;
      }
    }
    uint32_t offset = len == sizeof(saved) ? sys_get_le32(saved) : ACK_NONE;
    if (offset < PARTITION_SIZE(audio_partition) && offset % 4 == 0) {
      struct fcb_entry entry = {0};
      int next;
      while ((next = fcb_getnext(&audio_fcb, &entry)) == 0) {
        if (entry_offset(&entry) == offset) {
          ack_entry = entry;
          break;
        }
      }
      if (next < 0 && next != -ENOTSUP && next != -ENOENT) {
        cursor_ret = next;
      }
    }
    if (len < 0 && len != -ENOENT) {
      cursor_ret = len;
    }
    /* A transient I/O failure cannot establish that a saved cursor is stale. */
    if (cursor_ret != 0) {
      LOG_ERR("Cursor restore failed, preserving persisted position: %d", cursor_ret);
    } else if ((offset != ACK_NONE && ack_entry.fe_sector == NULL) ||
               (len != sizeof(saved) && len != -ENOENT)) {
      LOG_WRN("Recording cursor uncertain; replaying from oldest");
      cursor_ret = reset_cursor();
    }
  }
  atomic_set(&sync_ready, ret == 0 && cursor_ret == 0);
  atomic_set(&storage_ready, ret == 0);
  k_mutex_unlock(&flash_lock);
  if (ret == 0) {
    report_event(0);
  }
  return ret != 0 ? ret : cursor_ret;
}

int audio_storage_next(struct audio_storage_record *record)
{
  k_mutex_lock(&flash_lock, K_FOREVER);
  struct fcb_entry entry = ack_entry;
  int ret = atomic_get(&sync_ready) ? fcb_getnext(&audio_fcb, &entry) : -ENODEV;
  if (ret == 0) {
    selected = entry;
    selection_covered = false;
    *record = (struct audio_storage_record){++selection_token, entry.fe_data_len};
  }
  k_mutex_unlock(&flash_lock);
  return ret == -ENOTSUP ? -ENOENT : ret;
}

static int selection_status(uint64_t token)
{
  if (!atomic_get(&sync_ready)) {
    return -ENODEV;
  }
  if (token != selection_token || token == 0) {
    return -ECANCELED;
  }
  if (selection_covered) {
    return -ESTALE;
  }
  return selected.fe_sector != NULL ? 0 : -ECANCELED;
}

int audio_storage_read(uint64_t token, uint32_t offset, uint8_t *data, size_t length)
{
  k_mutex_lock(&flash_lock, K_FOREVER);
  int ret = selection_status(token);
  if (ret == 0) {
    if (offset > selected.fe_data_len || length > selected.fe_data_len - offset) {
      ret = -ERANGE;
    } else {
      ret = flash_area_read(audio_fcb.fap, entry_offset(&selected) + offset, data, length);
    }
  }
  k_mutex_unlock(&flash_lock);
  return ret;
}

int audio_storage_ack(uint64_t token)
{
  k_mutex_lock(&flash_lock, K_FOREVER);
  int ret = selection_status(token);
  if (ret == 0) {
    ret = save_cursor(entry_offset(&selected));
    if (ret == 0) {
      ack_entry = selected;
      clear_selection();
    }
  }
  k_mutex_unlock(&flash_lock);
  return ret;
}

bool audio_storage_is_ready(void)
{
  return atomic_get(&storage_ready) != 0;
}

bool audio_storage_sync_is_ready(void)
{
  return atomic_get(&sync_ready) != 0;
}

int audio_storage_reset_progress(void)
{
  k_mutex_lock(&flash_lock, K_FOREVER);
  int ret = reset_cursor();
  if (ret == 0) {
    clear_selection();
    atomic_set(&sync_ready, fcb_mounted);
    atomic_set(&storage_ready, fcb_mounted);
  }
  k_mutex_unlock(&flash_lock);
  return ret;
}
