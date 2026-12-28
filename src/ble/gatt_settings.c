#include "gatt_services.h"
#include "pairing_button.h"
#include "ble_peripheral.h"
#include "indicators.h"

#include <errno.h>
#include <string.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/settings/settings.h>
#include <zephyr/sys/printk.h>

LOG_MODULE_REGISTER(gatt_settings);

#define SETTINGS_KEY "projectaox/preferences"
#define MAX_NAME_BYTES MIN(26, CONFIG_BT_DEVICE_NAME_MAX)
#define PREFERENCES_VERSION 1

struct preferences {
  uint8_t version;
  uint8_t auto_listen;
  uint8_t indicators;
  char name[MAX_NAME_BYTES + 1];
};

static struct preferences prefs = {
  .version = PREFERENCES_VERSION,
  .auto_listen = 0,
  .indicators = 1,
};
static bool settings_ready;
static bool reset_pending;
K_MUTEX_DEFINE(settings_lock);

K_MSGQ_DEFINE(preference_writes, sizeof(struct preferences), 1, 1);
K_SEM_DEFINE(preference_write_done, 0, 1);
static int preference_write_result;

static void preference_writer(void *p1, void *p2, void *p3)
{
  struct preferences next;
  while (true) {
    k_msgq_get(&preference_writes, &next, K_FOREVER);
    preference_write_result = settings_save_one(SETTINGS_KEY, &next, sizeof(next));
    if (preference_write_result != 0) {
      LOG_ERR("Could not save preferences: %d", preference_write_result);
    }
    k_sem_give(&preference_write_done);
  }
}

K_THREAD_DEFINE(preference_writer_tid, 3072, preference_writer, NULL, NULL, NULL, 7, 0, 0);

static int load_preferences(const char *key, size_t len, settings_read_cb read_cb, void *arg)
{
  if (strcmp(key, "preferences") != 0) {
    return -ENOENT;
  }
  struct preferences saved;
  if (len != sizeof(saved)) {
    return -EINVAL;
  }
  ssize_t ret = read_cb(arg, &saved, sizeof(saved));
  if (ret < 0) {
    return ret;
  }
  if (ret != sizeof(saved) || saved.version != PREFERENCES_VERSION ||
      saved.auto_listen > 1 || saved.indicators > 1 ||
      memchr(saved.name, '\0', sizeof(saved.name)) == NULL) {
    return -EINVAL;
  }
  prefs = saved;
  return 0;
}

SETTINGS_STATIC_HANDLER_DEFINE(projectaox, "projectaox", NULL, load_preferences, NULL, NULL);

int gatt_settings_init(void)
{
  int ret = settings_subsys_init();
  if (ret == 0) {
    settings_ready = true;
    ret = settings_load_subtree("projectaox");
  }
  indicators_set_enabled(prefs.indicators != 0);
  return ret;
}

bool gatt_settings_auto_listen(void)
{
  k_mutex_lock(&settings_lock, K_FOREVER);
  bool enabled = prefs.auto_listen != 0;
  k_mutex_unlock(&settings_lock);
  return enabled;
}

int gatt_settings_apply_name(void)
{
  if (prefs.name[0] == '\0') {
    bt_addr_le_t address;
    size_t count = 1;
    bt_id_get(&address, &count);
    if (count == 1) {
      snprintk(prefs.name, sizeof(prefs.name), "%s %02X%02X", PROJECTAOX_NAME,
               address.a.val[1], address.a.val[0]);
    } else {
      snprintk(prefs.name, sizeof(prefs.name), "%s", PROJECTAOX_NAME);
    }
    if (settings_ready) {
      int ret = settings_save_one(SETTINGS_KEY, &prefs, sizeof(prefs));
      if (ret != 0) {
        LOG_WRN("Could not save initial device name: %d", ret);
      }
    }
  }
  return bt_set_name(prefs.name);
}

int gatt_settings_reset(void)
{
  k_mutex_lock(&settings_lock, K_FOREVER);
  int ret = settings_ready ? settings_delete(SETTINGS_KEY) : -ENODEV;
  reset_pending = ret == 0;
  k_mutex_unlock(&settings_lock);
  return ret;
}

static struct preferences preferences_snapshot(void)
{
  k_mutex_lock(&settings_lock, K_FOREVER);
  struct preferences saved = prefs;
  k_mutex_unlock(&settings_lock);
  return saved;
}

static ssize_t read_auto_listen(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                                void *buf, uint16_t len, uint16_t offset)
{
  if (!pairing_button_is_authorized(conn)) {
    return BT_GATT_ERR(BT_ATT_ERR_AUTHORIZATION);
  }
  uint8_t value = preferences_snapshot().auto_listen;
  return bt_gatt_attr_read(conn, attr, buf, len, offset, &value, sizeof(value));
}

static ssize_t read_device_name(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                                void *buf, uint16_t len, uint16_t offset)
{
  if (!pairing_button_is_authorized(conn)) {
    return BT_GATT_ERR(BT_ATT_ERR_AUTHORIZATION);
  }
  struct preferences saved = preferences_snapshot();
  return bt_gatt_attr_read(conn, attr, buf, len, offset, saved.name, strlen(saved.name));
}

static ssize_t read_indicators(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                               void *buf, uint16_t len, uint16_t offset)
{
  if (!pairing_button_is_authorized(conn)) {
    return BT_GATT_ERR(BT_ATT_ERR_AUTHORIZATION);
  }
  uint8_t value = preferences_snapshot().indicators;
  return bt_gatt_attr_read(conn, attr, buf, len, offset, &value, sizeof(value));
}

static int validate_switch_write(const void *buf, uint16_t len, uint16_t offset)
{
  if (offset != 0) {
    return BT_GATT_ERR(BT_ATT_ERR_INVALID_OFFSET);
  }
  if (len != 1) {
    return BT_GATT_ERR(BT_ATT_ERR_INVALID_ATTRIBUTE_LEN);
  }
  return *(const uint8_t *)buf <= 1 ? 0 : BT_GATT_ERR(BT_ATT_ERR_VALUE_NOT_ALLOWED);
}

/* The caller holds settings_lock while updating the saved record. */
static int save_preferences(const struct preferences *next)
{
  if (!settings_ready || reset_pending) {
    return -EBUSY;
  }
  /* Keep the flash driver off the BLE RX stack and acknowledge after commit. */
  int ret = k_msgq_put(&preference_writes, next, K_NO_WAIT);
  if (ret != 0) {
    return ret;
  }
  k_sem_take(&preference_write_done, K_FOREVER);
  if (preference_write_result == 0) {
    prefs = *next;
  }
  return preference_write_result;
}

static ssize_t write_auto_listen(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                                 const void *buf, uint16_t len, uint16_t offset, uint8_t flags)
{
  if (!pairing_button_is_authorized(conn)) {
    return BT_GATT_ERR(BT_ATT_ERR_AUTHORIZATION);
  }
  int ret = validate_switch_write(buf, len, offset);
  if (ret != 0) {
    return ret;
  }
  if (k_mutex_lock(&settings_lock, K_NO_WAIT) != 0) {
    return BT_GATT_ERR(BT_ATT_ERR_INSUFFICIENT_RESOURCES);
  }
  struct preferences next = prefs;
  next.auto_listen = *(const uint8_t *)buf;
  ret = save_preferences(&next);
  k_mutex_unlock(&settings_lock);
  return ret == 0 ? len : BT_GATT_ERR(BT_ATT_ERR_UNLIKELY);
}

static ssize_t write_device_name(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                                 const void *buf, uint16_t len, uint16_t offset, uint8_t flags)
{
  if (!pairing_button_is_authorized(conn)) {
    return BT_GATT_ERR(BT_ATT_ERR_AUTHORIZATION);
  }
  if (offset != 0) {
    return BT_GATT_ERR(BT_ATT_ERR_INVALID_OFFSET);
  }
  if (len == 0 || len > MAX_NAME_BYTES) {
    return BT_GATT_ERR(BT_ATT_ERR_INVALID_ATTRIBUTE_LEN);
  }
  if (memchr(buf, '\0', len) != NULL) {
    return BT_GATT_ERR(BT_ATT_ERR_VALUE_NOT_ALLOWED);
  }
  if (k_mutex_lock(&settings_lock, K_NO_WAIT) != 0) {
    return BT_GATT_ERR(BT_ATT_ERR_INSUFFICIENT_RESOURCES);
  }
  struct preferences next = prefs;
  memset(next.name, 0, sizeof(next.name));
  memcpy(next.name, buf, len);
  int ret = save_preferences(&next);
  if (ret == 0) {
    ret = bt_set_name(prefs.name);
  }
  k_mutex_unlock(&settings_lock);
  return ret == 0 ? len : BT_GATT_ERR(BT_ATT_ERR_UNLIKELY);
}

static ssize_t write_indicators(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                                const void *buf, uint16_t len, uint16_t offset, uint8_t flags)
{
  if (!pairing_button_is_authorized(conn)) {
    return BT_GATT_ERR(BT_ATT_ERR_AUTHORIZATION);
  }
  int ret = validate_switch_write(buf, len, offset);
  if (ret != 0) {
    return ret;
  }
  if (k_mutex_lock(&settings_lock, K_NO_WAIT) != 0) {
    return BT_GATT_ERR(BT_ATT_ERR_INSUFFICIENT_RESOURCES);
  }
  struct preferences next = prefs;
  next.indicators = *(const uint8_t *)buf;
  ret = save_preferences(&next);
  if (ret == 0) {
    indicators_set_enabled(prefs.indicators != 0);
  }
  k_mutex_unlock(&settings_lock);
  return ret == 0 ? len : BT_GATT_ERR(BT_ATT_ERR_UNLIKELY);
}

#define PREFERENCE(value, read, write) \
  BT_GATT_CHARACTERISTIC(PROJECTAOX_UUID(value), BT_GATT_CHRC_READ | BT_GATT_CHRC_WRITE, \
                         BT_GATT_PERM_READ | BT_GATT_PERM_WRITE, read, write, NULL)

BT_GATT_SERVICE_DEFINE(projectaox_settings,
  BT_GATT_PRIMARY_SERVICE(PROJECTAOX_UUID(0x61d5e831)),
  PREFERENCE(0x61d5e832, read_auto_listen, write_auto_listen),
  PREFERENCE(0x61d5e833, read_device_name, write_device_name),
  PREFERENCE(0x61d5e834, read_indicators, write_indicators)
);
