#include "gatt_services.h"

#include "audio/audio_capture.h"
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/sys/atomic.h>

#define LISTENING_UUID PROJECTAOX_UUID(0x61d5e812)
#define STORAGE_UUID PROJECTAOX_UUID(0x61d5e813)

static atomic_t storage_state = ATOMIC_INIT(STORAGE_INITIALIZING);

static ssize_t read_listening(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                              void *buf, uint16_t len, uint16_t offset)
{
  uint8_t value = audio_capture_is_active() ? 1 : 0;
  return bt_gatt_attr_read(conn, attr, buf, len, offset, &value, sizeof(value));
}

static ssize_t read_storage(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                            void *buf, uint16_t len, uint16_t offset)
{
  uint8_t value = atomic_get(&storage_state);
  return bt_gatt_attr_read(conn, attr, buf, len, offset, &value, sizeof(value));
}

BT_GATT_SERVICE_DEFINE(projectaox_status,
  BT_GATT_PRIMARY_SERVICE(BT_UUID_DECLARE_128(PROJECTAOX_STATUS_UUID)),
  BT_GATT_CHARACTERISTIC(LISTENING_UUID,
                         BT_GATT_CHRC_READ, BT_GATT_PERM_READ, read_listening, NULL, NULL),
  BT_GATT_CHARACTERISTIC(STORAGE_UUID,
                         BT_GATT_CHRC_READ, BT_GATT_PERM_READ, read_storage, NULL, NULL)
);

void gatt_status_set_storage(enum storage_status status)
{
  atomic_set(&storage_state, status);
}
