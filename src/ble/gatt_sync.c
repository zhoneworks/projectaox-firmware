#include "gatt_services.h"
#include "ble_peripheral.h"
#include "audio_sync.h"
#include "app_control.h"

#include <errno.h>
#include <zephyr/bluetooth/gatt.h>

static ssize_t write_sync(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                          const void *buf, uint16_t len, uint16_t offset, uint8_t flags)
{
  if (!ble_is_authorized(conn)) {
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
  case -EACCES:
    return BT_GATT_ERR(BT_ATT_ERR_AUTHORIZATION);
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

BT_GATT_SERVICE_DEFINE(projectaox_sync,
  BT_GATT_PRIMARY_SERVICE(PROJECTAOX_UUID(0x61d5e851)),
  BT_GATT_CHARACTERISTIC(PROJECTAOX_UUID(0x61d5e852), BT_GATT_CHRC_NOTIFY,
                         BT_GATT_PERM_NONE, NULL, NULL, NULL),
  BT_GATT_CCC(sync_subscription_changed, BT_GATT_PERM_READ_ENCRYPT | BT_GATT_PERM_WRITE_ENCRYPT),
  BT_GATT_CHARACTERISTIC(PROJECTAOX_UUID(0x61d5e853), BT_GATT_CHRC_WRITE,
                         BT_GATT_PERM_WRITE_ENCRYPT, NULL, write_sync, NULL)
);

static const struct bt_gatt_attr *stream_attribute(void)
{
  return bt_gatt_find_by_uuid(projectaox_sync.attrs, projectaox_sync.attr_count,
                              PROJECTAOX_UUID(0x61d5e852));
}

bool gatt_recording_sync_ready(struct bt_conn *conn)
{
  const struct bt_gatt_attr *stream = stream_attribute();
  return !app_maintenance_active() && ble_is_authorized(conn) && stream != NULL &&
         bt_gatt_is_subscribed(conn, stream, BT_GATT_CCC_NOTIFY);
}

int gatt_recording_notify_sync(struct bt_conn *conn, const void *data, uint16_t length)
{
  if (!gatt_recording_sync_ready(conn)) {
    return -EAGAIN;
  }
  return bt_gatt_notify(conn, stream_attribute(), data, length);
}
