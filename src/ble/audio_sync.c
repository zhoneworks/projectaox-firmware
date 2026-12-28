#include "audio_sync.h"
#include "gatt_services.h"
#include "storage/audio_storage.h"

#include <errno.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/crc.h>

LOG_MODULE_REGISTER(audio_sync);

#define SYNC_ACK 0x03
#define SYNC_NACK 0x04
#define SYNC_STORAGE_FLAGS 0x80
#define SYNC_SEGMENT 0x81
#define SYNC_ACK_RESULT 0x82
#define SYNC_TRANSFER_RESULT 0x83
#define SYNC_BLOCK_POSITION 0x84
#define SYNC_BLOCK_TIME 0x85
#define SYNC_CLOCK 0x86
#define MAX_DATA_NOTIFY_BYTES 244U
#define DATA_HEADER_BYTES 4U

struct sync_ack {
  struct bt_conn *conn;
  atomic_val_t session;
  uint64_t id;
  uint32_t crc;
  bool nack;
};

K_MSGQ_DEFINE(sync_acks, sizeof(struct sync_ack), 4, 4);
K_SEM_DEFINE(sync_pending, 0, 1);
static atomic_t session_generation;

void audio_sync_signal_pending(void)
{
  k_sem_give(&sync_pending);
}

void audio_sync_subscription_changed(void)
{
  atomic_inc(&session_generation);
  audio_sync_signal_pending();
}

static void sync_disconnected(struct bt_conn *conn, uint8_t reason)
{
  ARG_UNUSED(conn);
  ARG_UNUSED(reason);
  audio_sync_subscription_changed();
}

static void sync_security_changed(struct bt_conn *conn, bt_security_t level,
                                  enum bt_security_err error)
{
  ARG_UNUSED(conn);
  if (error == BT_SECURITY_ERR_SUCCESS && level >= BT_SECURITY_L2) {
    audio_sync_signal_pending();
  }
}

BT_CONN_CB_DEFINE(sync_callbacks) = {
  .disconnected = sync_disconnected,
  .security_changed = sync_security_changed,
};

int audio_sync_request(struct bt_conn *conn, const uint8_t *data, size_t length)
{
  if (length == 0) {
    return -EMSGSIZE;
  }
  if (data[0] != SYNC_ACK && data[0] != SYNC_NACK) {
    return -ENOTSUP;
  }
  if (length != 13) {
    return -EMSGSIZE;
  }
  uint64_t id = sys_get_le64(data + 1);
  if (id == 0) {
    return -EINVAL;
  }
  if (!gatt_recording_sync_ready(conn)) {
    return -ENOTCONN;
  }

  struct sync_ack ack = {
    .conn = bt_conn_ref(conn),
    .session = atomic_get(&session_generation),
    .id = id,
    .crc = sys_get_le32(data + 9),
    .nack = data[0] == SYNC_NACK,
  };
  if (k_msgq_put(&sync_acks, &ack, K_NO_WAIT) != 0) {
    bt_conn_unref(ack.conn);
    return -EBUSY;
  }
  return 0;
}

static void find_subscriber(struct bt_conn *conn, void *user_data)
{
  struct bt_conn **subscriber = user_data;
  struct bt_conn_info info;
  if (*subscriber == NULL && bt_conn_get_info(conn, &info) == 0 &&
      info.state == BT_CONN_STATE_CONNECTED && gatt_recording_sync_ready(conn)) {
    *subscriber = bt_conn_ref(conn);
  }
}

static int notify_with_retry(struct bt_conn *conn, atomic_val_t session,
                             const struct bt_uuid *uuid, const void *data, uint16_t length)
{
  for (int attempt = 0; attempt < 20; attempt++) {
    if (session != atomic_get(&session_generation) || !gatt_recording_sync_ready(conn)) {
      return -ENOTCONN;
    }
    int ret = gatt_recording_notify_sync(conn, uuid, data, length);
    if (ret != -ENOMEM && ret != -EAGAIN && ret != -ENOBUFS) {
      return ret;
    }
    k_sleep(K_MSEC(10));
  }
  return -ETIMEDOUT;
}

static uint8_t storage_flags(void)
{
  return (audio_storage_has_loss() ? BIT(0) : 0) |
         (audio_storage_high_water() ? BIT(1) : 0);
}

static int notify_result(struct bt_conn *conn, atomic_val_t session, uint8_t type,
                         uint64_t id, int result)
{
  uint8_t event[13] = {type};
  sys_put_le64(id, event + 1);
  sys_put_le32((uint32_t)result, event + 9);
  return notify_with_retry(conn, session, PROJECTAOX_SYNC_EVENT, event, sizeof(event));
}

static int notify_clock(struct bt_conn *conn, atomic_val_t session)
{
  uint8_t clock[17] = {SYNC_CLOCK};
  sys_put_le64(audio_storage_boot_id(), clock + 1);
  sys_put_le64(k_uptime_get(), clock + 9);
  return notify_with_retry(conn, session, PROJECTAOX_SYNC_EVENT, clock, sizeof(clock));
}

static int push_segment(struct bt_conn *conn, atomic_val_t session,
                         const struct audio_storage_segment *segment)
{
  uint16_t mtu = bt_gatt_get_mtu(conn);
  LOG_INF("Audio sync ATT MTU: %u", mtu);
  if (mtu <= 3 + DATA_HEADER_BYTES) {
    return -EMSGSIZE;
  }

  int ret = notify_clock(conn, session);
  if (ret != 0) {
    return ret;
  }

  uint8_t metadata[20] = {SYNC_SEGMENT};
  sys_put_le64(segment->id, metadata + 1);
  sys_put_le32(segment->length, metadata + 9);
  sys_put_le32(segment->crc, metadata + 13);
  sys_put_le16(MIN(segment->missing_blocks, UINT16_MAX), metadata + 17);
  metadata[19] = storage_flags();
  ret = notify_with_retry(conn, session, PROJECTAOX_SYNC_EVENT, metadata, sizeof(metadata));
  if (ret != 0) {
    return ret;
  }

  uint8_t position[14] = {SYNC_BLOCK_POSITION};
  sys_put_le64(segment->segment_id, position + 1);
  sys_put_le32(segment->segment_offset, position + 9);
  position[13] = segment->flags;
  ret = notify_with_retry(conn, session, PROJECTAOX_SYNC_EVENT, position, sizeof(position));
  if (ret != 0) {
    return ret;
  }
  uint8_t time[17] = {SYNC_BLOCK_TIME};
  sys_put_le64(segment->boot_id, time + 1);
  sys_put_le64(segment->segment_start_ms, time + 9);
  ret = notify_with_retry(conn, session, PROJECTAOX_SYNC_EVENT, time, sizeof(time));
  if (ret != 0) {
    return ret;
  }

  uint16_t limit = MIN(mtu - 3, MAX_DATA_NOTIFY_BYTES) - DATA_HEADER_BYTES;
  uint8_t packet[MAX_DATA_NOTIFY_BYTES];
  uint32_t offset = 0;
  uint32_t sent_crc = 0;
  while (offset < segment->length) {
    if (session != atomic_get(&session_generation)) {
      return -ENOTCONN;
    }
    uint16_t count = MIN(limit, segment->length - offset);
    ret = audio_storage_read(segment->id, offset, packet + DATA_HEADER_BYTES, count);
    if (ret != 0) {
      break;
    }
    sys_put_le32(offset, packet);
    ret = notify_with_retry(conn, session, PROJECTAOX_SYNC_DATA, packet, count + DATA_HEADER_BYTES);
    if (ret != 0) {
      break;
    }
    sent_crc = crc32_ieee_update(sent_crc, packet + DATA_HEADER_BYTES, count);
    offset += count;
  }
  if (ret == 0 && sent_crc != segment->crc) {
    ret = -EBADMSG;
  }

  /* The client waits for this completion marker before acknowledging the block. */
  int notify_ret = notify_result(conn, session, SYNC_TRANSFER_RESULT, segment->id, ret);
  LOG_INF("Audio payload queued: %u/%u bytes, transfer %d, result notify %d",
          offset, segment->length, ret, notify_ret);
  LOG_INF("Audio CRC: queued %08x, stored %08x", sent_crc, segment->crc);
  return ret == 0 ? notify_ret : ret;
}

static void acknowledge(const struct sync_ack *ack, atomic_val_t session,
                        uint64_t *waiting_id, uint64_t *last_ack_id)
{
  if (ack->session != session || session != atomic_get(&session_generation) ||
      !gatt_recording_sync_ready(ack->conn)) {
    return;
  }
  int ret = -EINVAL;
  if (ack->id == *waiting_id || ack->id == *last_ack_id) {
    ret = audio_storage_ack(ack->id, ack->crc);
    if (ret == 0) {
      *last_ack_id = ack->id;
      if (*waiting_id == ack->id) {
        *waiting_id = 0;
      }
    }
  }
  int notify_ret = notify_result(ack->conn, session, SYNC_ACK_RESULT, ack->id, ret);
  LOG_INF("Audio ACK processed: storage %d, result notify %d", ret, notify_ret);
}

static void sync_thread(void *p1, void *p2, void *p3)
{
  struct k_poll_event events[] = {
    K_POLL_EVENT_INITIALIZER(K_POLL_TYPE_SEM_AVAILABLE, K_POLL_MODE_NOTIFY_ONLY, &sync_pending),
    K_POLL_EVENT_INITIALIZER(K_POLL_TYPE_MSGQ_DATA_AVAILABLE, K_POLL_MODE_NOTIFY_ONLY, &sync_acks),
  };
  atomic_val_t session = 0;
  uint64_t waiting_id = 0;
  uint64_t last_ack_id = 0;
  uint64_t resend_id = 0;
  bool retry = false;

  while (true) {
    k_poll(events, ARRAY_SIZE(events), retry ? K_SECONDS(1) : K_FOREVER);
    for (size_t i = 0; i < ARRAY_SIZE(events); i++) {
      events[i].state = K_POLL_STATE_NOT_READY;
    }
    bool storage_changed = k_sem_take(&sync_pending, K_NO_WAIT) == 0;
    retry = false;
    atomic_val_t generation = atomic_get(&session_generation);
    if (session != generation) {
      session = generation;
      waiting_id = 0;
      resend_id = 0;
    }

    struct sync_ack ack;
    while (k_msgq_get(&sync_acks, &ack, K_NO_WAIT) == 0) {
      if (ack.nack) {
        if (ack.id == waiting_id && ack.session == session &&
            session == atomic_get(&session_generation) &&
            gatt_recording_sync_ready(ack.conn)) {
          resend_id = waiting_id;
          waiting_id = 0;
        }
      } else {
        if (ack.id == resend_id && ack.session == session) {
          waiting_id = resend_id;
          resend_id = 0;
        }
        acknowledge(&ack, session, &waiting_id, &last_ack_id);
      }
      bt_conn_unref(ack.conn);
    }

    struct bt_conn *subscriber = NULL;
    bt_conn_foreach(BT_CONN_TYPE_LE, find_subscriber, &subscriber);
    if (subscriber == NULL) {
      continue;
    }

    if (storage_changed) {
      uint8_t event[] = {SYNC_STORAGE_FLAGS, storage_flags()};
      notify_with_retry(subscriber, session, PROJECTAOX_SYNC_EVENT, event, sizeof(event));
      notify_clock(subscriber, session);

      if (waiting_id != 0) {
        uint8_t unused;
        int ret = audio_storage_read(waiting_id, 0, &unused, 0);
        if (ret == -ENOENT || ret == -ENODEV) {
          notify_result(subscriber, session, SYNC_TRANSFER_RESULT, waiting_id, ret);
          waiting_id = 0;
        }
      }
    }

    if (waiting_id == 0) {
      struct audio_storage_segment segment;
      int lookup = resend_id ? audio_storage_get(resend_id, &segment)
                             : audio_storage_next(0, &segment);
      if (lookup == 0) {
        LOG_INF("Sending audio segment, %u bytes", segment.length);
        int ret = push_segment(subscriber, session, &segment);
        if (ret != 0) {
          LOG_WRN("Audio segment transfer stopped: %d", ret);
        }
        if (ret == 0) {
          waiting_id = segment.id;
          resend_id = 0;
        } else if (ret == -ENOENT || ret == -ETIMEDOUT || ret == -EBADMSG) {
          retry = true;
        }
      } else if (resend_id != 0) {
        notify_result(subscriber, session, SYNC_TRANSFER_RESULT, resend_id, lookup);
        resend_id = 0;
        retry = true;
      }
    }
    bt_conn_unref(subscriber);
  }
}

K_THREAD_DEFINE(audio_sync_tid, 3072, sync_thread, NULL, NULL, NULL, 8, 0, 0);
