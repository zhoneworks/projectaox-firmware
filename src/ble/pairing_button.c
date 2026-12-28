#include "pairing_button.h"
#include "app_control.h"
#include "indicators.h"
#include "ble_peripheral.h"

#include <errno.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/hci_types.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/reboot.h>

LOG_MODULE_REGISTER(pairing_button);

#define PAIRING_HOLD_MS 3000
#define FACTORY_RESET_HOLD_MS 10000
#define BUTTON_SAMPLE_MS 20

static const struct gpio_dt_spec pairing_button =
    GPIO_DT_SPEC_GET(DT_ALIAS(pairing_button), gpios);
static atomic_t initialized;
static atomic_t ble_ready;
static atomic_t bond_present;

struct bond_state {
  bool present;
};

static void find_bond(const struct bt_bond_info *info, void *user_data)
{
  ARG_UNUSED(info);
  struct bond_state *state = user_data;
  state->present = true;
}

static bool has_stored_bond(void)
{
  struct bond_state state = {0};
  bt_foreach_bond(BT_ID_DEFAULT, find_bond, &state);
  return state.present;
}

bool pairing_button_is_authorized(struct bt_conn *conn)
{
  if (conn == NULL || bt_conn_get_security(conn) < BT_SECURITY_L2) {
    return false;
  }
  const bt_addr_le_t *peer = bt_conn_get_dst(conn);
  return peer != NULL && bt_le_bond_exists(BT_ID_DEFAULT, peer);
}

void pairing_button_sync_bond_state(void)
{
  bool bonded = has_stored_bond();
  atomic_set(&bond_present, bonded);
  bt_set_bondable(!bonded);
  indicators_set_ble_state(bonded, false);
}

bool pairing_button_has_bond(void)
{
  return atomic_get(&bond_present) != 0;
}

static void disconnect_connection(struct bt_conn *conn, void *user_data)
{
  ARG_UNUSED(user_data);
  struct bt_conn_info info;
  if (bt_conn_get_info(conn, &info) == 0 && info.state == BT_CONN_STATE_CONNECTED) {
    bt_conn_disconnect(conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
  }
}

static void pairing_complete(struct bt_conn *conn, bool bonded)
{
  ARG_UNUSED(conn);
  if (bonded) {
    atomic_set(&bond_present, 1);
    bt_set_bondable(false);
    indicators_set_ble_state(true, true);
    app_pairing_completed();
  }
}

static struct bt_conn_auth_info_cb pairing_callbacks = {
  .pairing_complete = pairing_complete,
};

static void begin_repairing(void)
{
  if (!atomic_get(&ble_ready)) {
    LOG_WRN("Pairing button held before Bluetooth was ready");
    return;
  }

  int ret = app_prepare_repair();
  if (ret != 0) {
    LOG_ERR("Could not prepare for re-pairing: %d", ret);
    return;
  }

  ble_peripheral_restart_advertising();
  bt_conn_foreach(BT_CONN_TYPE_LE, disconnect_connection, NULL);
  LOG_INF("Ready to pair; recordings were cleared");
}

static void run_factory_reset(void)
{
  LOG_WRN("Physical factory reset requested");
  int ret = app_factory_reset();
  if (ret == 0) {
    LOG_INF("Physical factory reset complete, rebooting");
    k_sleep(K_MSEC(200));
    sys_reboot(SYS_REBOOT_COLD);
  }
  LOG_ERR("Physical factory reset failed: %d", ret);
}

static void pairing_button_thread(void *p1, void *p2, void *p3)
{
  bool pressed = false;
  bool reset_triggered = false;
  int64_t pressed_at = 0;

  while (true) {
    if (!atomic_get(&initialized)) {
      k_sleep(K_MSEC(BUTTON_SAMPLE_MS));
      continue;
    }

    int value = gpio_pin_get_dt(&pairing_button);
    if (value < 0) {
      LOG_ERR("Could not read pairing button: %d", value);
      k_sleep(K_MSEC(250));
      continue;
    }

    int64_t now = k_uptime_get();
    if (value != 0) {
      if (!pressed) {
        pressed = true;
        pressed_at = now;
        reset_triggered = false;
      } else if (!reset_triggered && now - pressed_at >= FACTORY_RESET_HOLD_MS) {
        reset_triggered = true;
        indicators_set_factory_reset(true);
        run_factory_reset();
        indicators_set_factory_reset(false);
      }
    } else {
      if (pressed && !reset_triggered && now - pressed_at >= PAIRING_HOLD_MS) {
        begin_repairing();
      }
      pressed = false;
      reset_triggered = false;
    }

    k_sleep(K_MSEC(BUTTON_SAMPLE_MS));
  }
}

K_THREAD_DEFINE(pairing_button_tid, 1536, pairing_button_thread,
                NULL, NULL, NULL, 7, 0, 0);

int pairing_button_init(void)
{
  if (!gpio_is_ready_dt(&pairing_button)) {
    return -ENODEV;
  }
  int ret = gpio_pin_configure_dt(&pairing_button, GPIO_INPUT);
  if (ret != 0) {
    return ret;
  }
  ret = bt_conn_auth_info_cb_register(&pairing_callbacks);
  if (ret != 0 && ret != -EALREADY) {
    return ret;
  }
  atomic_set(&initialized, 1);
  return 0;
}

void pairing_button_set_ble_ready(bool ready)
{
  atomic_set(&ble_ready, ready);
  if (ready) {
    pairing_button_sync_bond_state();
  }
}
