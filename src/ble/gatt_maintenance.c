#include "gatt_services.h"
#include "pairing_button.h"
#include "app_control.h"
#include "audio/audio_capture.h"

#include <errno.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/hci_types.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/reboot.h>

#define ATT_ERR_MAINTENANCE_BUSY 0x80

enum maintenance_operation {
  FORMAT_STORAGE = 1,
  FACTORY_RESET = 2,
  POWER_OFF = 3,
};

struct maintenance_request {
  struct bt_conn *conn;
  enum maintenance_operation operation;
};

K_MSGQ_DEFINE(maintenance_requests, sizeof(struct maintenance_request), 1, 4);
static atomic_t maintenance_pending;

static ssize_t request_maintenance(struct bt_conn *conn, enum maintenance_operation operation,
                                   const void *buf, uint16_t len, uint16_t offset)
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
  if (*(const uint8_t *)buf != 1) {
    return BT_GATT_ERR(BT_ATT_ERR_VALUE_NOT_ALLOWED);
  }
  if ((operation != POWER_OFF && audio_capture_is_active()) || !atomic_cas(&maintenance_pending, 0, 1)) {
    return BT_GATT_ERR(ATT_ERR_MAINTENANCE_BUSY);
  }
  struct maintenance_request request = {
    .conn = bt_conn_ref(conn),
    .operation = operation,
  };
  if (k_msgq_put(&maintenance_requests, &request, K_NO_WAIT) != 0) {
    bt_conn_unref(request.conn);
    atomic_clear(&maintenance_pending);
    return BT_GATT_ERR(BT_ATT_ERR_INSUFFICIENT_RESOURCES);
  }
  return len;
}

static ssize_t write_format_storage(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                                    const void *buf, uint16_t len, uint16_t offset, uint8_t flags)
{
  return request_maintenance(conn, FORMAT_STORAGE, buf, len, offset);
}

static ssize_t write_factory_reset(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                                   const void *buf, uint16_t len, uint16_t offset, uint8_t flags)
{
  return request_maintenance(conn, FACTORY_RESET, buf, len, offset);
}

static ssize_t write_power_off(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                               const void *buf, uint16_t len, uint16_t offset, uint8_t flags)
{
  return request_maintenance(conn, POWER_OFF, buf, len, offset);
}

BT_GATT_SERVICE_DEFINE(projectaox_maintenance,
  BT_GATT_PRIMARY_SERVICE(PROJECTAOX_UUID(0x61d5e821)),
  BT_GATT_CHARACTERISTIC(PROJECTAOX_UUID(0x61d5e822), BT_GATT_CHRC_WRITE, BT_GATT_PERM_WRITE,
                         NULL, write_format_storage, NULL),
  BT_GATT_CHARACTERISTIC(PROJECTAOX_UUID(0x61d5e823), BT_GATT_CHRC_NOTIFY, BT_GATT_PERM_NONE,
                         NULL, NULL, NULL),
  BT_GATT_CCC(NULL, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),
  BT_GATT_CHARACTERISTIC(PROJECTAOX_UUID(0x61d5e824), BT_GATT_CHRC_WRITE, BT_GATT_PERM_WRITE,
                         NULL, write_factory_reset, NULL),
  BT_GATT_CHARACTERISTIC(PROJECTAOX_UUID(0x61d5e825), BT_GATT_CHRC_WRITE, BT_GATT_PERM_WRITE,
                         NULL, write_power_off, NULL)
);

static void maintenance_worker(void *p1, void *p2, void *p3)
{
  struct maintenance_request request;
  while (true) {
    k_msgq_get(&maintenance_requests, &request, K_FOREVER);
    int ret;
    if (!pairing_button_is_authorized(request.conn)) {
      ret = -EACCES;
    } else if (request.operation == FORMAT_STORAGE) {
      ret = app_format_storage();
    } else if (request.operation == FACTORY_RESET) {
      ret = app_factory_reset();
    } else {
      /* Give the ATT Write Response time to reach the client before System OFF. */
      k_sleep(K_MSEC(200));
      ret = pairing_button_is_authorized(request.conn) ? app_power_off() : -EACCES;
    }
    if (request.operation == FACTORY_RESET && ret == 0) {
      bt_conn_disconnect(request.conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
      bt_conn_unref(request.conn);
      k_sleep(K_MSEC(200));
      sys_reboot(SYS_REBOOT_COLD);
    }
    uint8_t result[5] = {request.operation};
    sys_put_le32((uint32_t)ret, result + 1);
    bt_gatt_notify_uuid(request.conn, PROJECTAOX_UUID(0x61d5e823), projectaox_maintenance.attrs,
                        result, sizeof(result));
    bt_conn_unref(request.conn);
    atomic_clear(&maintenance_pending);
  }
}

K_THREAD_DEFINE(maintenance_control, 3072, maintenance_worker, NULL, NULL, NULL, 7, 0, 0);
