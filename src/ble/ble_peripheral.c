#include "ble_peripheral.h"
#include "app_control.h"
#include "gatt_services.h"
#include "indicators.h"
#include "pairing_button.h"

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

static void find_connected(struct bt_conn *conn, void *user_data)
{
  bool *connected = user_data;
  struct bt_conn_info info;
  if (bt_conn_get_info(conn, &info) == 0 && info.state == BT_CONN_STATE_CONNECTED) {
    *connected = true;
  }
}

static bool has_connected_peer(void)
{
  bool connected = false;
  bt_conn_foreach(BT_CONN_TYPE_LE, find_connected, &connected);
  return connected;
}

struct bond_target {
  bool found;
  bt_addr_le_t address;
};

static void find_bond(const struct bt_bond_info *info, void *user_data)
{
  struct bond_target *target = user_data;
  if (!target->found) {
    bt_addr_le_copy(&target->address, &info->addr);
    target->found = true;
  }
}

static int start_undirected_advertising(void)
{
  const char *name = bt_get_name();
  const struct bt_data advertising[] = {
    BT_DATA_BYTES(BT_DATA_FLAGS, BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR),
    BT_DATA(BT_DATA_NAME_COMPLETE, name, strlen(name)),
  };
  int ret = bt_le_adv_start(BT_LE_ADV_CONN_FAST_1, advertising, ARRAY_SIZE(advertising),
                            scan_response, ARRAY_SIZE(scan_response));
  if (ret == 0 || ret == -EALREADY) {
    indicators_set_ble_state(pairing_button_has_bond(), false);
    app_pairing_wait_started();
  }
  return ret;
}

static int start_bonded_advertising(const bt_addr_le_t *peer)
{
  int ret = bt_le_filter_accept_list_clear();
  if (ret != 0) {
    return ret;
  }
  ret = bt_le_filter_accept_list_add(peer);
  if (ret != 0) {
    return ret;
  }

  const char *name = bt_get_name();
  const struct bt_data advertising[] = {
    BT_DATA_BYTES(BT_DATA_FLAGS, BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR),
    BT_DATA(BT_DATA_NAME_COMPLETE, name, strlen(name)),
  };
  ret = bt_le_adv_start(BT_LE_ADV_PARAM(BT_LE_ADV_OPT_CONN | BT_LE_ADV_OPT_FILTER_CONN,
                                      BT_GAP_ADV_FAST_INT_MIN_2, BT_GAP_ADV_FAST_INT_MAX_2, NULL),
                        advertising, ARRAY_SIZE(advertising),
                        scan_response, ARRAY_SIZE(scan_response));
  if (ret == 0 || ret == -EALREADY) {
    indicators_set_ble_state(true, false);
    if (ret == 0) {
      LOG_INF("Advertising with bonded-peer connection filter");
    }
  }
  return ret;
}

static int start_advertising(void)
{
  if (has_connected_peer()) {
    return -EALREADY;
  }
  if (!pairing_button_has_bond()) {
    return start_undirected_advertising();
  }

  struct bond_target target = {0};
  bt_foreach_bond(BT_ID_DEFAULT, find_bond, &target);
  if (!target.found) {
    return -ENOENT;
  }
  return start_bonded_advertising(&target.address);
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

void ble_peripheral_restart_advertising(void)
{
  if (!bt_is_ready()) {
    return;
  }
  int ret = bt_le_adv_stop();
  if (ret != 0 && ret != -EALREADY) {
    LOG_WRN("Could not stop advertising before mode change: %d", ret);
  }
  k_work_reschedule(&advertising_work, K_NO_WAIT);
}

static void connection_recycled(void)
{
  k_work_reschedule(&advertising_work, K_NO_WAIT);
}

static void connected(struct bt_conn *conn, uint8_t error)
{
  if (error != 0) {
    LOG_WRN("BLE connection failed: HCI 0x%02x", error);
    return;
  }
  bool bonded = pairing_button_has_bond();
  LOG_INF("BLE connected, stored bond: %u", (unsigned int)bonded);
  indicators_set_ble_state(bonded, true);
  if (bonded) {
    int ret = bt_conn_set_security(conn, BT_SECURITY_L2);
    if (ret != 0) {
      LOG_WRN("Could not request bond encryption: %d", ret);
    }
  }
}

static void disconnected(struct bt_conn *conn, uint8_t reason)
{
  ARG_UNUSED(conn);
  LOG_INF("BLE disconnected: HCI 0x%02x", reason);
  indicators_set_ble_state(pairing_button_has_bond(), false);
}

static void security_changed(struct bt_conn *conn, bt_security_t level, enum bt_security_err error)
{
  ARG_UNUSED(conn);
  LOG_INF("BLE security level %u, result %u", (unsigned int)level, (unsigned int)error);
}

BT_CONN_CB_DEFINE(peripheral_callbacks) = {
  .connected = connected,
  .disconnected = disconnected,
  .security_changed = security_changed,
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
  pairing_button_sync_bond_state();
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
