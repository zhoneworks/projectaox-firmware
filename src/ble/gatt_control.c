#include "gatt_services.h"
#include "device_settings.h"
#include "ble_peripheral.h"

#include <errno.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(gatt_control);

bool gatt_control_subscribed(struct bt_conn *conn, const struct bt_uuid *uuid)
{
  const struct bt_gatt_attr *attr = bt_gatt_find_by_uuid(NULL, 0, uuid);
  return attr != NULL && ble_is_authorized(conn) &&
         bt_gatt_is_subscribed(conn, attr, BT_GATT_CCC_NOTIFY);
}

static uint8_t result_code(int error)
{
  switch (error) {
  case 0: return 0;
  case GATT_RESULT_PREPARED: return 1;
  case -EINVAL: return 2;
  case -EBUSY: return 3;
  case -ENODEV:
  case -ENOMSG: return 4;
  case -EACCES: return 5;
  case -ECANCELED: return 6;
  case -EAGAIN: return 7;
  case -ETIMEDOUT: return 8;
  case DEVICE_SETTINGS_STORED_ONLY: return 10;
  default: return 9;
  }
}

int gatt_send_control_result(struct bt_conn *conn, const struct bt_uuid *uuid,
                             uint16_t request_id, uint8_t operation, int status)
{
  if (!gatt_control_subscribed(conn, uuid)) {
    LOG_WRN("Result %u/%u unavailable, status %d", operation, request_id, status);
    return -ENOTCONN;
  }
  uint8_t value[4];
  sys_put_le16(request_id, value);
  value[2] = operation;
  value[3] = result_code(status);
  int ret = bt_gatt_notify_uuid(conn, uuid, NULL, value, sizeof(value));
  if (ret != 0) {
    LOG_WRN("Result %u/%u status %d notify failed: %d", operation, request_id, status, ret);
  } else if (status == DEVICE_SETTINGS_STORED_ONLY) {
    LOG_WRN("Result %u/%u stored, apply pending", operation, request_id);
  } else if (status == 0) {
    LOG_INF("Result %u/%u queued", operation, request_id);
  } else {
    LOG_WRN("Operation %u/%u failed: %d, result queued", operation, request_id, status);
  }
  return ret;
}

int gatt_notify_owner(const struct bt_uuid *uuid, const void *value, uint16_t length)
{
  struct bt_conn *conn = ble_authorized_connection_ref();
  if (conn == NULL) {
    return -ENOTCONN;
  }
  int ret = gatt_control_subscribed(conn, uuid) ?
            bt_gatt_notify_uuid(conn, uuid, NULL, value, length) : -ENOTCONN;
  bt_conn_unref(conn);
  return ret;
}

/* Only the serialized maintenance coordinator uses this completion slot. */
static struct k_spinlock completion_lock;
static uint32_t completion_id;
static uint32_t completion_next;
static int completion_status;
static struct bt_conn *completion_conn;
static uint8_t completion_value[4];
K_SEM_DEFINE(control_sent, 0, 1);

static void complete_send(uint32_t id, int status)
{
  k_spinlock_key_t key = k_spin_lock(&completion_lock);
  if (completion_id == id) {
    completion_status = status;
    k_sem_give(&control_sent);
  }
  k_spin_unlock(&completion_lock, key);
}

static void control_notified(struct bt_conn *conn, void *context)
{
  complete_send(POINTER_TO_UINT(context), 0);
}

static void send_prepared_result(struct k_work *work)
{
  struct bt_conn *conn = completion_conn;
  const struct bt_uuid *uuid = PROJECTAOX_UUID(0x61d5e823);
  uint32_t id = completion_id;
  struct bt_gatt_notify_params params = {
    .uuid = uuid,
    .data = completion_value,
    .len = sizeof(completion_value),
    .func = control_notified,
    .user_data = UINT_TO_POINTER(id),
  };
  int ret = gatt_control_subscribed(conn, uuid) ? bt_gatt_notify_cb(conn, &params) : -ENOTCONN;
  if (ret != 0) {
    complete_send(id, ret);
  }
}

K_WORK_DEFINE(prepared_work, send_prepared_result);

int gatt_send_system_prepared(struct bt_conn *conn, uint16_t request_id, uint8_t operation)
{
  k_spinlock_key_t key = k_spin_lock(&completion_lock);
  k_sem_reset(&control_sent);
  if (++completion_next == 0) {
    completion_next++;
  }
  completion_id = completion_next;
  k_spin_unlock(&completion_lock, key);
  completion_conn = conn;
  sys_put_le16(request_id, completion_value);
  completion_value[2] = operation;
  completion_value[3] = GATT_RESULT_PREPARED;
  /* The system queue does not block for ATT send buffers. */
  int ret = k_work_submit(&prepared_work);
  if (ret >= 0) {
    ret = k_sem_take(&control_sent, K_MSEC(400));
    if (ret == 0) {
      ret = completion_status;
    } else {
      ret = -ETIMEDOUT;
    }
  }
  struct k_work_sync sync;
  k_work_cancel_sync(&prepared_work, &sync);
  key = k_spin_lock(&completion_lock);
  completion_id = 0;
  k_spin_unlock(&completion_lock, key);
  return ret;
}
