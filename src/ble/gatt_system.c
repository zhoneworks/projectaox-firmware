#include "boot_clock.h"
#include "gatt_services.h"
#include "ble_peripheral.h"
#include "app_control.h"
#include "storage/audio_storage.h"

#include <errno.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>

static atomic_t storage_state = ATOMIC_INIT(STORAGE_INITIALIZING);

static ssize_t write_control(struct bt_conn *conn, const struct bt_gatt_attr *attr,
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
  uint16_t request_id = sys_get_le16(data);
  if (request_id == 0 || data[2] < FORMAT_STORAGE || data[2] > POWER_OFF) {
    return BT_GATT_ERR(BT_ATT_ERR_VALUE_NOT_ALLOWED);
  }
  if (!gatt_control_subscribed(conn, PROJECTAOX_UUID(0x61d5e823))) {
    return BT_GATT_ERR(BT_ATT_ERR_CCC_IMPROPER_CONF);
  }
  int ret = app_request_maintenance(data[2], conn, request_id);
  return ret == 0 ? len : BT_GATT_ERR(BT_ATT_ERR_INSUFFICIENT_RESOURCES);
}

static ssize_t read_storage(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                            void *buf, uint16_t len, uint16_t offset)
{
  if (!ble_is_authorized(conn)) {
    return BT_GATT_ERR(BT_ATT_ERR_AUTHORIZATION);
  }
  uint8_t value = atomic_get(&storage_state);
  if (value == STORAGE_READY && (!audio_storage_is_ready() || !audio_storage_sync_is_ready())) {
    value = STORAGE_FAULT;
  }
  return bt_gatt_attr_read(conn, attr, buf, len, offset, &value, sizeof(value));
}

static ssize_t read_device_time(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                                void *buf, uint16_t len, uint16_t offset)
{
  if (!ble_is_authorized(conn)) {
    return BT_GATT_ERR(BT_ATT_ERR_AUTHORIZATION);
  }
  uint8_t value[16];
  sys_put_le64(boot_clock_id(), value);
  sys_put_le64(k_uptime_get(), value + 8);
  return bt_gatt_attr_read(conn, attr, buf, len, offset, value, sizeof(value));
}

BT_GATT_SERVICE_DEFINE(projectaox_system,
  BT_GATT_PRIMARY_SERVICE(PROJECTAOX_UUID(0x61d5e821)),
  BT_GATT_CHARACTERISTIC(PROJECTAOX_UUID(0x61d5e827), BT_GATT_CHRC_READ | BT_GATT_CHRC_NOTIFY,
                        BT_GATT_PERM_READ_ENCRYPT, read_storage, NULL, NULL),
  BT_GATT_CCC(NULL, BT_GATT_PERM_READ_ENCRYPT | BT_GATT_PERM_WRITE_ENCRYPT),
  BT_GATT_CHARACTERISTIC(PROJECTAOX_UUID(0x61d5e826), BT_GATT_CHRC_READ,
                         BT_GATT_PERM_READ_ENCRYPT, read_device_time, NULL, NULL),
  BT_GATT_CHARACTERISTIC(PROJECTAOX_UUID(0x61d5e822), BT_GATT_CHRC_WRITE,
                         BT_GATT_PERM_WRITE_ENCRYPT, NULL, write_control, NULL),
  GATT_CONTROL_RESULT(0x61d5e823)
);

void gatt_status_set_storage(enum storage_status status)
{
  uint8_t value = status;
  if (atomic_set(&storage_state, status) != status) {
    (void)gatt_notify_owner(PROJECTAOX_UUID(0x61d5e827), &value, sizeof(value));
  }
}
