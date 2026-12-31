#include "gatt_services.h"
#include "ble_peripheral.h"
#include "app_control.h"
#include "device_settings.h"

#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/sys/byteorder.h>

static ssize_t read_auto_listen(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                                void *buf, uint16_t len, uint16_t offset)
{
  if (!ble_is_authorized(conn)) {
    return BT_GATT_ERR(BT_ATT_ERR_AUTHORIZATION);
  }
  uint8_t value = preferences_snapshot().auto_listen;
  return bt_gatt_attr_read(conn, attr, buf, len, offset, &value, sizeof(value));
}

static ssize_t read_device_name(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                                void *buf, uint16_t len, uint16_t offset)
{
  if (!ble_is_authorized(conn)) {
    return BT_GATT_ERR(BT_ATT_ERR_AUTHORIZATION);
  }
  struct preferences saved = preferences_snapshot();
  return bt_gatt_attr_read(conn, attr, buf, len, offset, saved.name, strlen(saved.name));
}

static ssize_t read_indicators(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                               void *buf, uint16_t len, uint16_t offset)
{
  if (!ble_is_authorized(conn)) {
    return BT_GATT_ERR(BT_ATT_ERR_AUTHORIZATION);
  }
  uint8_t value = preferences_snapshot().indicators;
  return bt_gatt_attr_read(conn, attr, buf, len, offset, &value, sizeof(value));
}

static void settings_done(void *context, uint16_t request_id, enum preference_key key, int result);

static ssize_t submit_setting(struct bt_conn *conn, enum preference_key key,
                              const void *buf, uint16_t len, uint16_t offset)
{
  if (!ble_is_authorized(conn)) {
    return BT_GATT_ERR(BT_ATT_ERR_AUTHORIZATION);
  }
  if (offset != 0) {
    return BT_GATT_ERR(BT_ATT_ERR_INVALID_OFFSET);
  }
  /* Single ATT Write Request. The two-byte request ID shares the MTU. */
  if (len < 3 || (key == PREF_NAME ? len - 2U > device_name_write_limit(bt_gatt_get_mtu(conn)) :
                                      len != 3)) {
    return BT_GATT_ERR(BT_ATT_ERR_INVALID_ATTRIBUTE_LEN);
  }
  const uint8_t *data = buf;
  uint16_t request_id = sys_get_le16(data);
  if (request_id == 0) {
    return BT_GATT_ERR(BT_ATT_ERR_VALUE_NOT_ALLOWED);
  }
  if (!gatt_control_subscribed(conn, PROJECTAOX_UUID(0x61d5e835))) {
    return BT_GATT_ERR(BT_ATT_ERR_CCC_IMPROPER_CONF);
  }
  struct bt_conn *ref = bt_conn_ref(conn);
  int ret = device_settings_submit(key, data + 2, len - 2, request_id, settings_done, ref);
  if (ret != 0) {
    bt_conn_unref(ref);
    return BT_GATT_ERR(ret == -EINVAL ? BT_ATT_ERR_VALUE_NOT_ALLOWED :
                       BT_ATT_ERR_INSUFFICIENT_RESOURCES);
  }
  return len;
}

static ssize_t write_auto_listen(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                                 const void *buf, uint16_t len, uint16_t offset, uint8_t flags)
{
  return submit_setting(conn, PREF_AUTO_LISTEN, buf, len, offset);
}

static ssize_t write_device_name(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                                 const void *buf, uint16_t len, uint16_t offset, uint8_t flags)
{
  return submit_setting(conn, PREF_NAME, buf, len, offset);
}

static ssize_t write_indicators(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                                const void *buf, uint16_t len, uint16_t offset, uint8_t flags)
{
  return submit_setting(conn, PREF_INDICATORS, buf, len, offset);
}

#define PREFERENCE(value, read, write) \
  BT_GATT_CHARACTERISTIC(PROJECTAOX_UUID(value), BT_GATT_CHRC_READ | BT_GATT_CHRC_WRITE, \
                         BT_GATT_PERM_READ_ENCRYPT | BT_GATT_PERM_WRITE_ENCRYPT, read, write, NULL)

BT_GATT_SERVICE_DEFINE(projectaox_settings,
  BT_GATT_PRIMARY_SERVICE(PROJECTAOX_UUID(0x61d5e831)),
  PREFERENCE(0x61d5e832, read_auto_listen, write_auto_listen),
  PREFERENCE(0x61d5e833, read_device_name, write_device_name),
  PREFERENCE(0x61d5e834, read_indicators, write_indicators),
  GATT_CONTROL_RESULT(0x61d5e835)
);

static void settings_done(void *context, uint16_t request_id, enum preference_key key, int result)
{
  struct bt_conn *conn = context;
  gatt_send_control_result(conn, PROJECTAOX_UUID(0x61d5e835), request_id, key + 1, result);
  bt_conn_unref(conn);
}
