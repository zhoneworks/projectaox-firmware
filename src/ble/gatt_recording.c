#include "gatt_services.h"
#include "pairing_button.h"

#include "app_control.h"
#include "audio_sync.h"

#include <errno.h>

#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>

struct listen_request {
  struct bt_conn *conn;
  uint8_t enable;
};

K_MSGQ_DEFINE(listen_requests, sizeof(struct listen_request), 1, 4);

static ssize_t write_listening(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                               const void *buf, uint16_t len, uint16_t offset, uint8_t flags)
{
  if (!pairing_button_is_authorized(conn)) {
    return BT_GATT_ERR(BT_ATT_ERR_AUTHORIZATION);
  }
  if (offset != 0) {
    return BT_GATT_ERR(BT_ATT_ERR_INVALID_OFFSET);
  }
  if (len != 1) {
    return BT_GATT_ERR(BT_ATT_ERR_INVALID_ATTRIBUTE_LEN);
  }
  const uint8_t enable = *(const uint8_t *)buf;
  if (enable > 1) {
    return BT_GATT_ERR(BT_ATT_ERR_VALUE_NOT_ALLOWED);
  }
  struct listen_request request = {.conn = bt_conn_ref(conn), .enable = enable};
  if (k_msgq_put(&listen_requests, &request, K_NO_WAIT) != 0) {
    bt_conn_unref(request.conn);
    return BT_GATT_ERR(BT_ATT_ERR_INSUFFICIENT_RESOURCES);
  }
  return len;
}

static ssize_t write_sync(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                          const void *buf, uint16_t len, uint16_t offset, uint8_t flags)
{
  if (!pairing_button_is_authorized(conn)) {
    return BT_GATT_ERR(BT_ATT_ERR_AUTHORIZATION);
  }
  if (offset != 0) {
    return BT_GATT_ERR(BT_ATT_ERR_INVALID_OFFSET);
  }
  switch (audio_sync_request(conn, buf, len)) {
  case 0:
    return len;
  case -EMSGSIZE:
    return BT_GATT_ERR(BT_ATT_ERR_INVALID_ATTRIBUTE_LEN);
  case -EINVAL:
    return BT_GATT_ERR(BT_ATT_ERR_VALUE_NOT_ALLOWED);
  case -ENOTCONN:
    return BT_GATT_ERR(BT_ATT_ERR_CCC_IMPROPER_CONF);
  case -ENOTSUP:
    return BT_GATT_ERR(BT_ATT_ERR_NOT_SUPPORTED);
  default:
    return BT_GATT_ERR(BT_ATT_ERR_INSUFFICIENT_RESOURCES);
  }
}

static void sync_subscription_changed(const struct bt_gatt_attr *attr, uint16_t value)
{
  ARG_UNUSED(attr);
  ARG_UNUSED(value);
  audio_sync_subscription_changed();
}

BT_GATT_SERVICE_DEFINE(projectaox_recording,
  BT_GATT_PRIMARY_SERVICE(PROJECTAOX_UUID(0x61d5e841)),
  BT_GATT_CHARACTERISTIC(PROJECTAOX_UUID(0x61d5e842), BT_GATT_CHRC_WRITE, BT_GATT_PERM_WRITE,
                         NULL, write_listening, NULL),
  BT_GATT_CHARACTERISTIC(PROJECTAOX_UUID(0x61d5e843), BT_GATT_CHRC_NOTIFY, BT_GATT_PERM_NONE,
                         NULL, NULL, NULL),
  BT_GATT_CCC(NULL, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),
  BT_GATT_CHARACTERISTIC(PROJECTAOX_UUID(0x61d5e844), BT_GATT_CHRC_WRITE, BT_GATT_PERM_WRITE,
                         NULL, write_sync, NULL),
  BT_GATT_CHARACTERISTIC(PROJECTAOX_SYNC_EVENT, BT_GATT_CHRC_NOTIFY, BT_GATT_PERM_NONE,
                         NULL, NULL, NULL),
  BT_GATT_CCC(sync_subscription_changed, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),
  BT_GATT_CHARACTERISTIC(PROJECTAOX_SYNC_DATA, BT_GATT_CHRC_NOTIFY, BT_GATT_PERM_NONE,
                         NULL, NULL, NULL),
  BT_GATT_CCC(sync_subscription_changed, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE)
);

static const struct bt_gatt_attr *find_sync_attribute(const struct bt_uuid *uuid)
{
  return bt_gatt_find_by_uuid(projectaox_recording.attrs, projectaox_recording.attr_count, uuid);
}

bool gatt_recording_sync_ready(struct bt_conn *conn)
{
  const struct bt_gatt_attr *event = find_sync_attribute(PROJECTAOX_SYNC_EVENT);
  const struct bt_gatt_attr *data = find_sync_attribute(PROJECTAOX_SYNC_DATA);
  return pairing_button_is_authorized(conn) && event != NULL && data != NULL &&
         bt_gatt_is_subscribed(conn, event, BT_GATT_CCC_NOTIFY) &&
         bt_gatt_is_subscribed(conn, data, BT_GATT_CCC_NOTIFY);
}

int gatt_recording_notify_sync(struct bt_conn *conn, const struct bt_uuid *uuid,
                               const void *data, uint16_t length)
{
  const struct bt_gatt_attr *attr = find_sync_attribute(uuid);
  if (attr == NULL ||
      (conn != NULL && (!pairing_button_is_authorized(conn) ||
                        !bt_gatt_is_subscribed(conn, attr, BT_GATT_CCC_NOTIFY)))) {
    return -ENOTCONN;
  }
  return bt_gatt_notify(conn, attr, data, length);
}

static void listen_worker(void *p1, void *p2, void *p3)
{
  struct listen_request request;
  while (true) {
    k_msgq_get(&listen_requests, &request, K_FOREVER);
    int ret = pairing_button_is_authorized(request.conn) ? app_set_listening(request.enable != 0) : -EACCES;
    uint8_t result[5] = {request.enable};
    sys_put_le32((uint32_t)ret, result + 1);
    bt_gatt_notify_uuid(request.conn, PROJECTAOX_UUID(0x61d5e843), projectaox_recording.attrs,
                        result, sizeof(result));
    bt_conn_unref(request.conn);
  }
}

K_THREAD_DEFINE(listen_control, 2048, listen_worker, NULL, NULL, NULL, 7, 0, 0);
