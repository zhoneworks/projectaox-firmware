#include "audio_sync.h"
#include "boot_clock.h"
#include "fault_recovery.h"
#include "ble_peripheral.h"
#include "gatt_services.h"
#include "app_control.h"
#include "storage/audio_storage.h"

#include <errno.h>
#include <zephyr/bluetooth/att.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/crc.h>

LOG_MODULE_REGISTER(audio_sync);

#define SYNC_START 1
#define SYNC_DATA 2
#define SYNC_END 3
#define SYNC_ACK 4
#define SYNC_NACK 5
#define DATA_HEADER 11U
#define NOTIFY_CAPACITY MIN(CONFIG_BT_L2CAP_TX_MTU - 3, BT_ATT_MAX_ATTRIBUTE_LEN)
#define RESPONSE_TIMEOUT_MS 20000
#define MAX_ATTEMPTS 3

BUILD_ASSERT(NOTIFY_CAPACITY >= 17);

struct sync_response {
  struct bt_conn *conn;
  uint64_t id;
  uint32_t crc;
  bool accepted;
};

struct sync_transaction {
  struct bt_conn *conn;
  struct audio_storage_record record;
  uint64_t id;
  int64_t deadline;
  uint32_t crc;
  uint16_t offset;
  uint8_t attempts;
  bool started;
  bool waiting;
  bool accepted;
  bool retry_requested;
};

K_MSGQ_DEFINE(responses, sizeof(struct sync_response), 4, 4);
K_SEM_DEFINE(sync_pending, 0, 1);
static atomic_t permission_events;
static atomic_t pause_generation;
static atomic_t idle_generation;
K_SEM_DEFINE(sync_idle, 0, 1);

void audio_sync_signal_pending(void)
{
  k_sem_give(&sync_pending);
}

void audio_sync_subscription_changed(void)
{
  atomic_inc(&permission_events);
  audio_sync_signal_pending();
}

int audio_sync_quiesce(void)
{
  /* The coordinator has closed admission. Require a fresh idle acknowledgement. */
  k_sem_reset(&sync_idle);
  atomic_inc(&pause_generation);
  atomic_val_t target = atomic_get(&pause_generation);
  audio_sync_subscription_changed();
  k_timepoint_t deadline = sys_timepoint_calc(K_SECONDS(2));
  while (atomic_get(&idle_generation) != target) {
    if (k_sem_take(&sync_idle, sys_timepoint_timeout(deadline)) != 0) {
      return -ETIMEDOUT;
    }
  }
  return 0;
}

int audio_sync_request(struct bt_conn *conn, const uint8_t *data, size_t length)
{
  if (length != 13) {
    return -EMSGSIZE;
  }
  uint64_t id = sys_get_le64(data + 1);
  uint32_t crc = sys_get_le32(data + 9);
  if (id == 0 || (data[0] != SYNC_ACK && data[0] != SYNC_NACK) ||
      (data[0] == SYNC_NACK && crc != 0)) {
    return -EINVAL;
  }
  if (app_maintenance_active() || !ble_is_authorized(conn)) {
    return -EACCES;
  }
  struct sync_response response = {bt_conn_ref(conn), id, crc, data[0] == SYNC_ACK};
  if (k_msgq_put(&responses, &response, K_NO_WAIT) != 0) {
    bt_conn_unref(response.conn);
    return -EBUSY;
  }
  audio_sync_signal_pending();
  return 0;
}

static void drop_transaction(struct sync_transaction *tx)
{
  if (tx->conn != NULL) {
    bt_conn_unref(tx->conn);
  }
  *tx = (struct sync_transaction){0};
}

static uint64_t next_transaction_id(void)
{
  static bool initialized;
  static uint64_t id;
  if (!initialized) {
    id = boot_clock_id();
    initialized = true;
  }
  if (++id == 0) {
    ++id;
  }
  return id;
}

static void restart_transaction(struct sync_transaction *tx)
{
  tx->id = next_transaction_id();
  tx->offset = 0;
  tx->crc = 0;
  tx->started = false;
  tx->waiting = false;
  tx->accepted = false;
  tx->retry_requested = false;
  tx->attempts++;
}

static int send_record(struct sync_transaction *tx)
{
  uint16_t mtu = bt_gatt_get_mtu(tx->conn);
  if (mtu < 17U + 3U) { /* 17-byte END plus ATT notification header. */
    return -EMSGSIZE;
  }
  uint8_t packet[NOTIFY_CAPACITY];
  uint16_t limit = MIN(sizeof(packet), mtu - 3) - DATA_HEADER;
  sys_put_le64(tx->id, packet + 1);
  if (!tx->started) {
    packet[0] = SYNC_START;
    sys_put_le16(tx->record.length, packet + 9);
    int ret = gatt_recording_notify_sync(tx->conn, packet, 11);
    if (ret != 0) {
      return ret;
    }
    tx->started = true;
  }
  while (tx->offset < tx->record.length) {
    if (!gatt_recording_sync_ready(tx->conn)) {
      return -EAGAIN;
    }
    uint16_t count = MIN(limit, tx->record.length - tx->offset);
    int ret = audio_storage_read(tx->record.token, tx->offset, packet + DATA_HEADER, count);
    if (ret != 0) {
      return ret;
    }
    packet[0] = SYNC_DATA;
    sys_put_le16(tx->offset, packet + 9);
    ret = gatt_recording_notify_sync(tx->conn, packet, DATA_HEADER + count);
    if (ret != 0) {
      return ret;
    }
    tx->crc = crc32_ieee_update(tx->crc, packet + DATA_HEADER, count);
    tx->offset += count;
  }
  packet[0] = SYNC_END;
  sys_put_le32(tx->crc, packet + 9);
  sys_put_le32(0, packet + 13);
  return gatt_recording_notify_sync(tx->conn, packet, 17);
}

static void report_send_failure(const struct sync_transaction *tx, int error)
{
  if (!tx->started || !gatt_recording_sync_ready(tx->conn)) {
    return;
  }
  uint8_t end[17] = {SYNC_END};
  sys_put_le64(tx->id, end + 1);
  /* Wire result is independent of the RTOS errno namespace. */
  sys_put_le32(error == -ESTALE ? 1U : error == -ECANCELED ? 2U : 3U, end + 13);
  (void)gatt_recording_notify_sync(tx->conn, end, sizeof(end));
}

static void sync_thread(void *p1, void *p2, void *p3)
{
  struct sync_transaction tx = {0};
  atomic_val_t paused_at = 0;
  atomic_val_t generation = 0;
  bool paused = false;
  uint8_t persistence_attempts = 0;
  uint8_t send_errors = 0;
  uint8_t select_errors = 0;
  int64_t lookup_after = 0;
  int64_t retry_after = 0;
  k_timeout_t delay = K_FOREVER;

  while (true) {
    k_sem_take(&sync_pending, delay);
    delay = K_FOREVER;
    atomic_val_t current = atomic_get(&pause_generation);
    if (tx.conn != NULL && (generation != current || app_maintenance_active() ||
                            !ble_is_authorized(tx.conn))) {
      drop_transaction(&tx);
    }
    if (generation != current) {
      generation = current;
      atomic_set(&idle_generation, generation);
      k_sem_give(&sync_idle);
    }
    if (paused && paused_at != atomic_get(&permission_events)) {
      paused = false;
    }
    struct sync_response response;
    while (k_msgq_get(&responses, &response, K_NO_WAIT) == 0) {
      if (tx.waiting && !tx.accepted && !tx.retry_requested && tx.conn == response.conn &&
          tx.id == response.id && ble_is_authorized(response.conn)) {
        if (response.accepted && response.crc == tx.crc) {
          tx.accepted = true;
          persistence_attempts = 0;
        } else if (!response.accepted) {
          tx.retry_requested = true;
        }
      }
      bt_conn_unref(response.conn);
    }
    if (paused || app_maintenance_active() || generation != atomic_get(&pause_generation)) {
      continue;
    }
    /* PCM commits also wake this thread. Preserve the backoff even under load. */
    if (tx.conn != NULL && retry_after > k_uptime_get()) {
      delay = K_MSEC(MAX(0LL, retry_after - k_uptime_get()));
      continue;
    }
    retry_after = 0;
    if (tx.accepted) {
      int ret = audio_storage_ack(tx.record.token);
      if (ret != 0 && ret != -ESTALE && ret != -ECANCELED) {
        LOG_WRN("Recording cursor not confirmed: %d", ret);
        if (++persistence_attempts < MAX_ATTEMPTS) {
          retry_after = k_uptime_get() + 1000;
          delay = K_SECONDS(1);
          continue;
        }
        fault_report(FAULT_SYNC, ret);
        paused = true;
        paused_at = atomic_get(&permission_events);
      }
      drop_transaction(&tx);
      if (paused) {
        continue;
      }
    }
    if (tx.waiting) {
      int64_t remaining = tx.deadline - k_uptime_get();
      if (!tx.retry_requested && remaining > 0) {
        delay = K_MSEC(remaining);
        continue;
      }
      if (!gatt_recording_sync_ready(tx.conn)) {
        continue;
      }
      if (tx.attempts >= MAX_ATTEMPTS) {
        drop_transaction(&tx);
        paused = true;
        paused_at = atomic_get(&permission_events);
        LOG_WRN("Sync paused after response retries");
        continue;
      }
      restart_transaction(&tx);
    }
    if (tx.conn == NULL) {
      int64_t remaining = lookup_after - k_uptime_get();
      if (remaining > 0) {
        delay = K_MSEC(remaining);
        continue;
      }
      struct bt_conn *conn = ble_authorized_connection_ref();
      if (conn == NULL) {
        continue;
      }
      int ret = gatt_recording_sync_ready(conn) ? audio_storage_next(&tx.record) : -EAGAIN;
      if (ret != 0) {
        bt_conn_unref(conn);
        if (ret == -ENOENT || ret == -EAGAIN || ret == -ENODEV) {
          select_errors = 0;
        } else if (++select_errors < MAX_ATTEMPTS) {
          lookup_after = k_uptime_get() + 1000;
          delay = K_SECONDS(1);
        } else {
          LOG_WRN("Pending recording lookup paused: %d", ret);
          select_errors = 0;
          paused = true;
          paused_at = atomic_get(&permission_events);
          fault_report(FAULT_SYNC, ret);
        }
        continue;
      }
      tx.conn = conn;
      select_errors = 0;
      send_errors = 0;
      restart_transaction(&tx);
    }
    if (!gatt_recording_sync_ready(tx.conn)) {
      continue;
    }
    int ret = send_record(&tx);
    if (ret == 0) {
      send_errors = 0;
      tx.waiting = true;
      tx.deadline = k_uptime_get() + RESPONSE_TIMEOUT_MS;
      delay = K_MSEC(RESPONSE_TIMEOUT_MS);
    } else if (ret == -ESTALE || ret == -ECANCELED) {
      report_send_failure(&tx, ret);
      drop_transaction(&tx);
      delay = K_NO_WAIT;
    } else if (gatt_recording_sync_ready(tx.conn)) {
      LOG_WRN("Sync send interrupted: %d", ret);
      if (++send_errors < MAX_ATTEMPTS) {
        retry_after = k_uptime_get() + 1000;
        delay = K_SECONDS(1);
      } else {
        report_send_failure(&tx, ret);
        fault_report(FAULT_SYNC, ret);
        drop_transaction(&tx);
        paused = true;
        paused_at = atomic_get(&permission_events);
      }
    }
  }
}

K_THREAD_DEFINE(audio_sync_tid, 3072, sync_thread, NULL, NULL, NULL, 8, 0, 0);
