#include "ble_peripheral.h"
#include "gatt_services.h"
#include "indicators.h"

#include <errno.h>
#include <string.h>
#include <zephyr/settings/settings.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(ble_peripheral);

static const struct bt_data scan_response[] = {
  BT_DATA_BYTES(BT_DATA_UUID128_ALL, PROJECTAOX_STATUS_UUID),
};

static struct k_spinlock advertising_lock;
static unsigned int connection_generation;

static int start_advertising(void)
{
  const char *name = bt_get_name();
  const struct bt_data advertising[] = {
    BT_DATA_BYTES(BT_DATA_FLAGS, BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR),
    BT_DATA(BT_DATA_NAME_COMPLETE, name, strlen(name)),
  };
  k_spinlock_key_t key = k_spin_lock(&advertising_lock);
  unsigned int generation = connection_generation;
  k_spin_unlock(&advertising_lock, key);

  int ret = bt_le_adv_start(BT_LE_ADV_CONN_FAST_1, advertising, ARRAY_SIZE(advertising),
                            scan_response, ARRAY_SIZE(scan_response));
  key = k_spin_lock(&advertising_lock);
  if ((ret == 0 || ret == -EALREADY) && generation == connection_generation) {
    indicators_set_advertising(true);
  }
  k_spin_unlock(&advertising_lock, key);
  return ret;
}

static void restart_advertising(struct k_work *work)
{
  int ret = start_advertising();
  if (ret != 0 && ret != -EALREADY) {
    LOG_ERR("BLE advertising restart failed: %d", ret);
    k_work_reschedule(k_work_delayable_from_work(work), K_SECONDS(2));
  }
}

K_WORK_DELAYABLE_DEFINE(advertising_work, restart_advertising);

static void connection_recycled(void)
{
  k_work_reschedule(&advertising_work, K_NO_WAIT);
}

static void connected(struct bt_conn *conn, uint8_t error)
{
  ARG_UNUSED(conn);
  if (error == 0) {
    k_spinlock_key_t key = k_spin_lock(&advertising_lock);
    connection_generation++;
    indicators_set_advertising(false);
    k_spin_unlock(&advertising_lock, key);
  }
}

BT_CONN_CB_DEFINE(peripheral_callbacks) = {
  .connected = connected,
  .recycled = connection_recycled,
};

int ble_peripheral_start(void)
{
  LOG_INF("Enabling Bluetooth");
  int ret = bt_enable(NULL);
  if (ret != 0) {
    LOG_ERR("bt_enable failed: %d", ret);
    return ret;
  }
  ret = settings_load_subtree("bt");
  if (ret != 0) {
    LOG_ERR("Bluetooth settings load failed: %d", ret);
  }
  ret = gatt_settings_apply_name();
  if (ret != 0) {
    LOG_ERR("bt_set_name failed: %d", ret);
    return ret;
  }
  ret = start_advertising();
  if (ret != 0) {
    LOG_ERR("bt_le_adv_start failed: %d", ret);
    k_work_reschedule(&advertising_work, K_SECONDS(2));
  } else {
    LOG_INF("Advertising as %s", bt_get_name());
  }
  return ret;
}
