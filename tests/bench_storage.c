/* Destructive bench test. Included only in the explicitly selected test image. */
#include "storage/audio_storage.h"
#include "boot_clock.h"

#include <errno.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/storage/flash_map.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/crc.h>

void audio_storage_bench_reject_cursor_reset(bool reject);
void audio_storage_bench_reject_metadata_mount(bool reject);
void audio_storage_bench_reject_cursor_read(bool reject);

static uint8_t payload[4000];
static uint8_t raw[4032];

#define CHECK(condition) do { \
  if (!(condition)) { \
    printk("Aox storage test FAIL line %d: %s\n", __LINE__, #condition); \
    return -EIO; \
  } \
} while (0)

static int store_record(size_t size)
{
  k_msleep(2);
  int ret = audio_storage_begin();
  if (ret != 0) {
    return ret;
  }
  if (size != 0) {
    ret = audio_storage_write(payload, size);
  }
  int end = audio_storage_end();
  return ret != 0 ? ret : end != 0 ? end : audio_storage_flush();
}

int bench_storage_test(void)
{
  int init = audio_storage_init();
  printk("Aox storage test initial mount %d\n", init);
  CHECK(init == 0 || init == -ENOMSG);
  CHECK(audio_storage_format() == 0);
  struct audio_storage_record record;
  CHECK(audio_storage_next(&record) == -ENOENT);
  payload[0] = 0x9a;
  CHECK(store_record(1) == 0);
  CHECK(store_record(0) == 0);
  CHECK(audio_storage_next(&record) == 0 && record.length == 33);
  CHECK(audio_storage_read(record.token, 0, raw, record.length) == 0);
  CHECK(raw[0] == 3 && raw[1] == 4 && sys_get_le16(raw + 2) == 32);
  CHECK(sys_get_le64(raw + 8) == boot_clock_id() && raw[32] == 0x9a);
  uint32_t crc = crc32_ieee_update(crc32_ieee(raw, 28), raw + 32, 1);
  CHECK(sys_get_le32(raw + 28) == crc && sys_get_le32(raw + 4) == 1);
  CHECK(audio_storage_read(record.token, 33, raw, 1) == -ERANGE);
  CHECK(audio_storage_ack(record.token) == 0);
  CHECK(audio_storage_ack(record.token) == -ECANCELED);
  CHECK(audio_storage_init() == 0);
  CHECK(audio_storage_next(&record) == 0 && record.length == 32);
  CHECK(audio_storage_read(record.token, 0, raw, record.length) == 0);
  CHECK(sys_get_le32(raw + 4) == 2);
  uint64_t old_token = record.token;
  printk("Aox storage test odd-length, zero END, ACK and remount PASS\n");

  /* One large record per sector. Retain the same unconfirmed selection across rotation. */
  const unsigned int sectors = PARTITION_SIZE(audio_partition) /
                               CONFIG_NORDIC_QSPI_NOR_FLASH_LAYOUT_PAGE_SIZE;
  audio_storage_bench_reject_cursor_reset(true);
  unsigned int written = 0;
  for (; written <= sectors + 1; ++written) {
    int ret = store_record(sizeof(payload));
    if (ret != 0) {
      CHECK(ret == -EIO);
      break;
    }
    if (written == 0) {
      CHECK(audio_storage_read(old_token, 0, raw, 32) == 0);
    }
  }
  CHECK(written >= sectors - 2 && written <= sectors + 1 && !audio_storage_is_ready());
  audio_storage_bench_reject_cursor_reset(false);
  CHECK(audio_storage_init() == 0);
  CHECK(audio_storage_next(&record) == 0);
  old_token = record.token;
  CHECK(audio_storage_read(old_token, 0, raw, record.length) == 0);
  CHECK(sys_get_le32(raw + 4) == 2);
  printk("Aox storage test failed cursor reset preserves the sector PASS\n");
  for (unsigned int i = 0; i < 4; ++i) {
    CHECK(store_record(sizeof(payload)) == 0);
  }
  CHECK(audio_storage_ack(old_token) == -ESTALE);
  CHECK(audio_storage_next(&record) == 0);
  CHECK(audio_storage_read(record.token, 0, raw, record.length) == 0);
  CHECK(sys_get_le32(raw + 4) > 2);
  uint32_t oldest = sys_get_le32(raw + 4);
  CHECK(audio_storage_init() == 0);
  CHECK(audio_storage_next(&record) == 0);
  CHECK(audio_storage_read(record.token, 0, raw, record.length) == 0);
  CHECK(sys_get_le32(raw + 4) == oldest);
  printk("Aox storage test cursor-sector recycle, stale ACK and replay PASS\n");
  CHECK(audio_storage_format() == 0);
  CHECK(audio_storage_next(&record) == -ENOENT);
  CHECK(store_record(1) == 0);
  CHECK(audio_storage_next(&record) == 0);
  CHECK(audio_storage_read(record.token, 0, raw, record.length) == 0);
  CHECK(sys_get_le32(raw + 4) > oldest);
  printk("Aox storage test format, write after clear and monotonic sequence PASS\n");

  audio_storage_bench_reject_metadata_mount(true);
  CHECK(audio_storage_init() == -EIO);
  CHECK(audio_storage_is_ready() && !audio_storage_sync_is_ready());
  CHECK(audio_storage_next(&record) == -ENODEV);
  CHECK(store_record(1) == 0);
  audio_storage_bench_reject_metadata_mount(false);
  CHECK(audio_storage_init() == 0 && audio_storage_sync_is_ready());
  CHECK(audio_storage_next(&record) == 0 && record.length == 33);
  CHECK(audio_storage_ack(record.token) == 0);
  CHECK(audio_storage_next(&record) == 0 && record.length == 33);
  printk("Aox storage test metadata mount failure isolation and recovery PASS\n");
  uint8_t expected[33];
  CHECK(audio_storage_read(record.token, 0, expected, sizeof(expected)) == 0);
  audio_storage_bench_reject_cursor_read(true);
  CHECK(audio_storage_init() == -EIO);
  CHECK(audio_storage_is_ready() && !audio_storage_sync_is_ready());
  audio_storage_bench_reject_cursor_read(false);
  CHECK(audio_storage_init() == 0);
  CHECK(audio_storage_next(&record) == 0 && record.length == sizeof(expected));
  CHECK(audio_storage_read(record.token, 0, raw, record.length) == 0);
  CHECK(memcmp(expected, raw, sizeof(expected)) == 0);
  printk("Aox storage test failed cursor reads preserve ACK across remount PASS\n");
  return 0;
}
