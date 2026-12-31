#ifndef GATT_SERVICES_H
#define GATT_SERVICES_H

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/bluetooth/uuid.h>

#define PROJECTAOX_UUID_BYTES(value) \
  BT_UUID_128_ENCODE(value, 0x75c9, 0x4db5, 0x9f18, 0x6dddfc58098a)
#define PROJECTAOX_UUID(value) BT_UUID_DECLARE_128(PROJECTAOX_UUID_BYTES(value))
#define PROJECTAOX_DISCOVERY_UUID PROJECTAOX_UUID_BYTES(0x61d5e801)
#define GATT_CONTROL_RESULT(id) \
  BT_GATT_CHARACTERISTIC(PROJECTAOX_UUID(id), BT_GATT_CHRC_NOTIFY, BT_GATT_PERM_NONE, \
                         NULL, NULL, NULL), \
  BT_GATT_CCC(NULL, BT_GATT_PERM_READ_ENCRYPT | BT_GATT_PERM_WRITE_ENCRYPT)

enum storage_status {
  STORAGE_INITIALIZING = 0,
  STORAGE_READY = 1,
  STORAGE_NEEDS_FORMAT = 2,
  STORAGE_FAULT = 3,
  STORAGE_FORMATTING = 4,
};

/* Publish the storage initialization state for GATT reads. */
void gatt_status_set_storage(enum storage_status status);

struct bt_conn;

#define GATT_RESULT_PREPARED 1
bool gatt_control_subscribed(struct bt_conn *conn, const struct bt_uuid *uuid);
int gatt_send_control_result(struct bt_conn *conn, const struct bt_uuid *uuid,
                             uint16_t request_id, uint8_t operation, int status);
int gatt_send_system_prepared(struct bt_conn *conn, uint16_t request_id, uint8_t operation);
int gatt_notify_owner(const struct bt_uuid *uuid, const void *value, uint16_t length);
void gatt_listening_changed(bool active);
void gatt_recording_changed(bool active);

/* Check that the client subscribed to the Sync Stream. */
bool gatt_recording_sync_ready(struct bt_conn *conn);

/* Send an audio synchronization notification to a connected subscriber. */
int gatt_recording_notify_sync(struct bt_conn *conn, const void *data, uint16_t length);

#endif
