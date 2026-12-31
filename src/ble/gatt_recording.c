#include "gatt_services.h"
#include "ble_peripheral.h"
#include "app_control.h"
#include "audio/audio_capture.h"

#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>

struct listen_request {
  struct bt_conn *conn;
  uint16_t id;
  uint8_t enable;
  atomic_val_t generation;
};

K_MSGQ_DEFINE(listen_requests, sizeof(struct listen_request), 4, sizeof(void *));
static atomic_t recording;

static ssize_t read_listening(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                              void *buf, uint16_t len, uint16_t offset)
{
  if (!ble_is_authorized(conn)) {
    return BT_GATT_ERR(BT_ATT_ERR_AUTHORIZATION);
  }
  uint8_t value = audio_capture_is_active();
  return bt_gatt_attr_read(conn, attr, buf, len, offset, &value, sizeof(value));
}

static ssize_t read_recording(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                              void *buf, uint16_t len, uint16_t offset)
{
  if (!ble_is_authorized(conn)) {
    return BT_GATT_ERR(BT_ATT_ERR_AUTHORIZATION);
  }
  uint8_t value = atomic_get(&recording);
  return bt_gatt_attr_read(conn, attr, buf, len, offset, &value, sizeof(value));
}

static ssize_t write_listening(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                               const void *buf, uint16_t len, uint16_t offset, uint8_t flags)
{
  if (!ble_is_authorized(conn)) {
    return BT_GATT_ERR(BT_ATT_ERR_AUTHORIZATION);
  }
  if (offset != 0) {
    return BT_GATT_ERR(BT_ATT_ERR_INVALID_OFFSET);
  }
  if (len != 3) {
    return BT_GATT_ERR(BT_ATT_ERR_INVALID_ATTRIBUTE_LEN);
  }
  const uint8_t *data = buf;
  uint16_t id = sys_get_le16(data);
  if (id == 0 || data[2] > 1) {
    return BT_GATT_ERR(BT_ATT_ERR_VALUE_NOT_ALLOWED);
  }
  if (!gatt_control_subscribed(conn, PROJECTAOX_UUID(0x61d5e843))) {
    return BT_GATT_ERR(BT_ATT_ERR_CCC_IMPROPER_CONF);
  }
  atomic_val_t generation = app_control_generation();
  if (app_maintenance_active()) {
    return BT_GATT_ERR(BT_ATT_ERR_INSUFFICIENT_RESOURCES);
  }
  struct listen_request request = {bt_conn_ref(conn), id, data[2], generation};
  if (k_msgq_put(&listen_requests, &request, K_NO_WAIT) != 0) {
    bt_conn_unref(request.conn);
    return BT_GATT_ERR(BT_ATT_ERR_INSUFFICIENT_RESOURCES);
  }
  return len;
}

BT_GATT_SERVICE_DEFINE(projectaox_recording,
  BT_GATT_PRIMARY_SERVICE(PROJECTAOX_UUID(0x61d5e841)),
  BT_GATT_CHARACTERISTIC(PROJECTAOX_UUID(0x61d5e842),
                         BT_GATT_CHRC_READ | BT_GATT_CHRC_WRITE | BT_GATT_CHRC_NOTIFY,
                         BT_GATT_PERM_READ_ENCRYPT | BT_GATT_PERM_WRITE_ENCRYPT,
                         read_listening, write_listening, NULL),
  BT_GATT_CCC(NULL, BT_GATT_PERM_READ_ENCRYPT | BT_GATT_PERM_WRITE_ENCRYPT),
  BT_GATT_CHARACTERISTIC(PROJECTAOX_UUID(0x61d5e847), BT_GATT_CHRC_READ | BT_GATT_CHRC_NOTIFY,
                         BT_GATT_PERM_READ_ENCRYPT, read_recording, NULL, NULL),
  BT_GATT_CCC(NULL, BT_GATT_PERM_READ_ENCRYPT | BT_GATT_PERM_WRITE_ENCRYPT),
  GATT_CONTROL_RESULT(0x61d5e843)
);

void gatt_listening_changed(bool active)
{
  uint8_t value = active;
  (void)gatt_notify_owner(PROJECTAOX_UUID(0x61d5e842), &value, sizeof(value));
}

static void notify_recording(struct k_work *work)
{
  uint8_t value = atomic_get(&recording);
  (void)gatt_notify_owner(PROJECTAOX_UUID(0x61d5e847), &value, sizeof(value));
}

K_WORK_DEFINE(recording_notification, notify_recording);

void gatt_recording_changed(bool active)
{
  if (atomic_set(&recording, active) != active) {
    k_work_submit(&recording_notification);
  }
}

static void listen_worker(void *p1, void *p2, void *p3)
{
  struct listen_request request;
  while (true) {
    k_msgq_get(&listen_requests, &request, K_FOREVER);
    int ret = -EACCES;
    if (ble_is_authorized(request.conn)) {
      ret = app_set_listening(request.enable != 0, request.generation);
    }
    (void)gatt_send_control_result(request.conn, PROJECTAOX_UUID(0x61d5e843), request.id, 1, ret);
    bt_conn_unref(request.conn);
  }
}

K_THREAD_DEFINE(listen_control, 2048, listen_worker, NULL, NULL, NULL, 7, 0, 0);
