#ifndef GATT_SERVICES_H
#define GATT_SERVICES_H

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/bluetooth/uuid.h>

#define PROJECTAOX_UUID_BYTES(value) \
  BT_UUID_128_ENCODE(value, 0x75c9, 0x4db5, 0x9f18, 0x6dddfc58098a)
#define PROJECTAOX_UUID(value) BT_UUID_DECLARE_128(PROJECTAOX_UUID_BYTES(value))
#define PROJECTAOX_SYNC_EVENT PROJECTAOX_UUID(0x61d5e845)
#define PROJECTAOX_SYNC_DATA PROJECTAOX_UUID(0x61d5e846)
#define PROJECTAOX_STATUS_UUID PROJECTAOX_UUID_BYTES(0x61d5e811)

enum storage_status {
  STORAGE_INITIALIZING = 0,
  STORAGE_READY = 1,
  STORAGE_NEEDS_FORMAT = 2,
  STORAGE_FAULT = 3,
  STORAGE_FORMATTING = 4,
};

/* Publish the storage initialization state for GATT reads. */
void gatt_status_set_storage(enum storage_status status);

/* Load persisted device settings and apply the indicator preference. */
int gatt_settings_init(void);

/* Return whether listening should start when the board boots. */
bool gatt_settings_auto_listen(void);

/* Apply the saved device name or generate the initial name. */
int gatt_settings_apply_name(void);

/* Remove persistent user settings before a factory reboot. */
int gatt_settings_reset(void);

struct bt_conn;

/* Check that the client subscribed to both recording notifications. */
bool gatt_recording_sync_ready(struct bt_conn *conn);

/* Send an audio synchronization notification to a connected subscriber. */
int gatt_recording_notify_sync(struct bt_conn *conn, const struct bt_uuid *uuid,
                               const void *data, uint16_t length);

#endif
