#include "ble_peripheral.h"
#include "app_control.h"
#include "audio_sync.h"
#include "gatt_services.h"
#include "host/keys.h"
#include "host/settings.h"
#include "indicators.h"
#include "fault_recovery.h"
#include <zephyr/bluetooth/hci_types.h>

#include <errno.h>
#include <string.h>
#include <zephyr/settings/settings.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(ble_peripheral);

static const struct bt_data scan_response[] = {
  BT_DATA_BYTES(BT_DATA_SVC_DATA128, PROJECTAOX_DISCOVERY_UUID),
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

static atomic_t initialized;
static atomic_t configured;
static atomic_t ready;
enum advertising_phase { ADV_STOPPED, ADV_STARTING, ADV_RUNNING };
static atomic_t advertising_phase;
static atomic_t verified;
static atomic_t enrollment_pending;
static atomic_t settings_restored;
static atomic_t advertising_errors;
static struct bond_target deletion_pending;
static atomic_t suspended;
K_SEM_DEFINE(link_down, 0, 1);

static struct bond_target current_bond(void)
{
  struct bond_target target = {0};
  bt_foreach_bond(BT_ID_DEFAULT, find_bond, &target);
  return target;
}

bool ble_peripheral_initialized(void)
{
  return atomic_get(&initialized) && atomic_get(&configured);
}

bool ble_peripheral_is_ready(void)
{
  return atomic_get(&ready) && !fault_blocked(FAULT_BLUETOOTH);
}

bool ble_advertising_active(void)
{
  return atomic_get(&advertising_phase) == ADV_RUNNING;
}

bool ble_owner_recovery_available(void)
{
  return atomic_get(&settings_restored);
}

bool ble_enrollment_pending(void)
{
  return atomic_get(&enrollment_pending) != 0;
}

bool ble_has_bond(void)
{
  return ble_peripheral_initialized() && atomic_get(&verified) && current_bond().found;
}

bool ble_is_authorized(struct bt_conn *conn)
{
  struct bt_conn_info info;
  return conn && ble_peripheral_is_ready() &&
         atomic_get(&verified) && !atomic_get(&suspended) &&
         bt_conn_get_info(conn, &info) == 0 && info.state == BT_CONN_STATE_CONNECTED &&
         bt_conn_get_security(conn) >= BT_SECURITY_L2 &&
         bt_le_bond_exists(BT_ID_DEFAULT, info.le.dst);
}

/* Keep the native CCC handler and persistence. Encryption alone is possible
 * before verify_pairing has confirmed ownership. Leave discovery and GAP open. */
static bool authorize_subscription(struct bt_conn *conn, const struct bt_gatt_attr *attr)
{
  return bt_uuid_cmp(attr->uuid, BT_UUID_GATT_CCC) != 0 || ble_is_authorized(conn);
}

static const struct bt_gatt_authorization_cb subscription_policy = {
  .read_authorize = authorize_subscription,
  .write_authorize = authorize_subscription,
};

static void find_authorized_connection(struct bt_conn *conn, void *context)
{
  struct bt_conn **result = context;
  if (*result == NULL && ble_is_authorized(conn)) {
    *result = bt_conn_ref(conn);
  }
}

struct bt_conn *ble_authorized_connection_ref(void)
{
  struct bt_conn *conn = NULL;
  bt_conn_foreach(BT_CONN_TYPE_LE, find_authorized_connection, &conn);
  return conn;
}

/* Compare the native serialized bond with the host's copy on the business queue.
 * The private layout and path encoder are pinned to the west Zephyr revision. */
static int check_bond(const bt_addr_le_t *addr, bool expected)
{
  char path[BT_SETTINGS_KEY_MAX];
  int ret = bt_settings_encode_key(path, sizeof(path), "keys", addr, NULL);
  if (ret != 0) {
    return ret;
  }
  uint8_t stored[BT_KEYS_STORAGE_LEN];
  ssize_t len = settings_load_one(path, stored, sizeof(stored));
  if (len < 0) {
    return len;
  }
  if (!expected) {
    return len == 0 ? 0 : -EIO;
  }
  struct bt_keys *keys = bt_keys_find_addr(BT_ID_DEFAULT, addr);
  return keys && len == sizeof(stored) &&
         memcmp(keys->storage_start, stored, sizeof(stored)) == 0 ? 0 : -EIO;
}

static int verify_stored_bond(const bt_addr_le_t *addr)
{
  int ret;
  for (int attempt = 0; attempt < 3; ++attempt) {
    ret = check_bond(addr, true);
#ifdef PROJECTAOX_BENCH_RECOVERY
    LOG_ERR("Injecting bond readback error, actual result %d, attempt %d", ret, attempt + 1);
    ret = -EIO;
#endif
    if (ret == 0 || attempt == 2) {
      break;
    }
    k_sleep(K_MSEC(30));
  }
  return ret;
}

static void show_authorized_peer(struct bt_conn *conn, void *context)
{
  indicators_set_ble_connected(ble_is_authorized(conn));
}

static void verify_pairing(struct k_work *work)
{
  struct bond_target target = current_bond();
  if (!ble_enrollment_pending()) {
    return;
  }
  if (atomic_get(&suspended)) {
    /* Disconnect cleanup owns permission. An aborted operation resumes
     * verification before it can restart any advertising. */
    return;
  }
  if (!ble_peripheral_is_ready()) {
    atomic_clear(&enrollment_pending);
    return;
  }
  if (!target.found || verify_stored_bond(&target.address) != 0) {
    atomic_clear(&ready);
    LOG_ERR("Bond persistence check failed");
    fault_report(FAULT_BLUETOOTH, -EIO);
    atomic_clear(&enrollment_pending);
    return;
  }
  atomic_set(&verified, 1);
  atomic_clear(&enrollment_pending);
  indicators_set_ble_bonded(true);
  bt_conn_foreach(BT_CONN_TYPE_LE, show_authorized_peer, NULL);
  app_pairing_completed();
  audio_sync_signal_pending();
}

K_WORK_DEFINE(verify_work, verify_pairing);

static void pairing_complete(struct bt_conn *conn, bool bonded)
{
  if (!bonded) {
    bt_conn_disconnect(conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
    return;
  }
  atomic_set(&enrollment_pending, 1);
  bt_set_bondable(false);
  int ret = k_work_submit_to_queue(&app_queue, &verify_work);
  if (ret < 0) {
    fault_report(FAULT_BLUETOOTH, ret);
    atomic_clear(&enrollment_pending);
  }
}

static struct bt_conn_auth_info_cb pairing_callbacks = {
  .pairing_complete = pairing_complete,
};

static enum bt_security_err accept_pairing(struct bt_conn *conn,
                                           const struct bt_conn_pairing_feat *feat)
{
  return ble_peripheral_is_ready() && !atomic_get(&suspended) && !ble_enrollment_pending() &&
         !app_maintenance_active() && !current_bond().found
           ? BT_SECURITY_ERR_SUCCESS : BT_SECURITY_ERR_PAIR_NOT_ALLOWED;
}

static const struct bt_conn_auth_cb auth_callbacks = {
  .pairing_accept = accept_pairing,
};

static int start_undirected_advertising(void)
{
#ifdef PROJECTAOX_BENCH_MAINTENANCE
  extern int bench_enrollment_failure(void);
  int injected = bench_enrollment_failure();
  if (injected != 0) {
    LOG_WRN("Injected enrollment advertising failure: %d", injected);
    return injected;
  }
#endif
  const char *name = bt_get_name();
  const struct bt_data advertising[] = {
    BT_DATA_BYTES(BT_DATA_FLAGS, BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR),
    BT_DATA(BT_DATA_NAME_COMPLETE, name, strlen(name)),
  };
  int ret = bt_le_adv_start(BT_LE_ADV_CONN_FAST_1, advertising, ARRAY_SIZE(advertising),
                            scan_response, ARRAY_SIZE(scan_response));
  if (ret == 0) {
    indicators_set_ble_bonded(false);
    LOG_INF("Unbonded advertising ready");
  } else {
    LOG_WRN("Unbonded advertising request failed: %d", ret);
  }
  return ret;
}

static int start_bonded_advertising(const bt_addr_le_t *peer)
{
  int ret = bt_le_filter_accept_list_clear();
  if (ret != 0) {
    LOG_ERR("Cannot clear BLE connection filter: %d", ret);
    return ret;
  }
  ret = bt_le_filter_accept_list_add(peer);
  if (ret != 0) {
    LOG_ERR("Cannot add owner to BLE connection filter: %d", ret);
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
  if (ret == 0) {
    indicators_set_ble_bonded(true);
    LOG_INF("Advertising with bonded-peer connection filter");
  } else {
    LOG_WRN("Filtered advertising request failed: %d", ret);
  }
  return ret;
}

static int start_advertising(void)
{
  if (has_connected_peer()) {
    return -EALREADY;
  }
  if (!ble_peripheral_initialized() || atomic_get(&suspended) || app_maintenance_active()) {
    return -EBUSY;
  }
  int ret = bt_le_adv_stop();
  if (ret != 0 && ret != -EALREADY) {
    LOG_ERR("Cannot stop previous advertisement: %d", ret);
    return ret;
  }
  atomic_set(&advertising_phase, ADV_STOPPED);
  struct bond_target target = current_bond();
  if (target.found != (bool)atomic_get(&verified)) {
    LOG_ERR("Advertising blocked by unverified bond state");
    return -EACCES;
  }
  atomic_set(&advertising_phase, ADV_STARTING);
  ret = target.found ? start_bonded_advertising(&target.address) :
                       start_undirected_advertising();
  /* A connection callback can consume a connectable advertisement before
   * bt_le_adv_start returns. Never overwrite that transition. */
  atomic_cas(&advertising_phase, ADV_STARTING, ret == 0 ? ADV_RUNNING : ADV_STOPPED);
  return ret;
}

static int queue_advertising(k_timeout_t delay);

static void restart_advertising(struct k_work *work)
{
  if (has_connected_peer() || ble_advertising_active() || !ble_peripheral_initialized() ||
      fault_blocked(FAULT_BLUETOOTH) || atomic_get(&suspended) || app_maintenance_active()) {
    return;
  }
  int ret = start_advertising();
  if (ret == 0) {
    atomic_clear(&advertising_errors);
    atomic_set(&ready, 1);
    fault_bluetooth_running();
    app_advertising_started(!ble_has_bond());
  } else if (!has_connected_peer() && !app_maintenance_active() && !atomic_get(&suspended)) {
    LOG_WRN("Advertising attempt %ld failed: %d", (long)atomic_get(&advertising_errors) + 1, ret);
    if (atomic_inc(&advertising_errors) + 1 < 3) {
      queue_advertising(K_MSEC(500));
    } else {
      atomic_clear(&ready);
      fault_report(FAULT_BLUETOOTH, ret);
    }
  }
}

K_WORK_DELAYABLE_DEFINE(advertising_work, restart_advertising);

static int queue_advertising(k_timeout_t delay)
{
  int ret = k_work_reschedule_for_queue(&app_queue, &advertising_work, delay);
  if (ret < 0 && !app_maintenance_active() && !atomic_get(&suspended)) {
    LOG_ERR("Advertising scheduling failed: %d", ret);
    atomic_clear(&ready);
    fault_report(FAULT_BLUETOOTH, ret);
  }
  return ret < 0 ? ret : 0;
}

int ble_peripheral_restart_advertising(void)
{
  if (!ble_peripheral_initialized() || fault_blocked(FAULT_BLUETOOTH)) {
    return -ENODEV;
  }
  atomic_clear(&suspended);
  if (ble_enrollment_pending()) {
    int ret = k_work_submit_to_queue(&app_queue, &verify_work);
    if (ret < 0) {
      return ret;
    }
  }
  atomic_clear(&advertising_errors);
  return queue_advertising(K_NO_WAIT);
}

/* A connection can remain referenced after disconnect. Do not assume that
 * disconnect implies a free controller slot. Probe once if recycling stalls. */
static void check_recycled_link(struct k_work *work)
{
  if (!app_maintenance_active() && !atomic_get(&suspended) &&
      !has_connected_peer() && !ble_advertising_active()) {
    LOG_WRN("Connection slot recovery overdue");
    queue_advertising(K_NO_WAIT);
  }
}

K_WORK_DELAYABLE_DEFINE(recycle_check, check_recycled_link);

static void connection_recycled(void)
{
  k_work_cancel_delayable(&recycle_check);
  if (!atomic_get(&suspended) && !app_maintenance_active()) {
    queue_advertising(K_NO_WAIT);
  }
}

static void connected(struct bt_conn *conn, uint8_t error)
{
  atomic_set(&advertising_phase, ADV_STOPPED);
  k_work_cancel_delayable(&recycle_check);
  if (error != 0) {
    LOG_WRN("BLE connection failed: HCI 0x%02x", error);
    queue_advertising(K_MSEC(500));
    return;
  }
  if (atomic_get(&suspended) || app_maintenance_active() || !ble_peripheral_initialized() ||
      fault_blocked(FAULT_BLUETOOTH)) {
    bt_conn_disconnect(conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
    return;
  }
  bool bonded = ble_has_bond();
  LOG_INF("BLE connected, stored bond: %u", (unsigned int)bonded);
  indicators_set_ble_connected(ble_is_authorized(conn));
  if (bonded) {
    int ret = bt_conn_set_security(conn, BT_SECURITY_L2);
    if (ret != 0) {
      LOG_WRN("Could not request bond encryption: %d", ret);
      bt_conn_disconnect(conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
    }
  }
}

static void disconnected(struct bt_conn *conn, uint8_t reason)
{
  ARG_UNUSED(conn);
  LOG_INF("BLE disconnected: HCI 0x%02x", reason);
  indicators_set_ble_connected(false);
  k_sem_give(&link_down);
  audio_sync_subscription_changed();
  if (!atomic_get(&suspended) && !app_maintenance_active()) {
    k_work_reschedule_for_queue(&app_queue, &recycle_check, K_SECONDS(3));
  }
}

static void security_changed(struct bt_conn *conn, bt_security_t level, enum bt_security_err error)
{
  indicators_set_ble_connected(error == BT_SECURITY_ERR_SUCCESS && ble_is_authorized(conn));
  audio_sync_subscription_changed();
  if (error != BT_SECURITY_ERR_SUCCESS || level < BT_SECURITY_L2) {
    bt_conn_disconnect(conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
  }
  LOG_INF("BLE security level %u, result %u", (unsigned int)level, (unsigned int)error);
}

BT_CONN_CB_DEFINE(peripheral_callbacks) = {
  .connected = connected,
  .disconnected = disconnected,
  .security_changed = security_changed,
  .recycled = connection_recycled,
};

int ble_peripheral_init(void)
{
  int ret = bt_gatt_authorization_cb_register(&subscription_policy);
  if (ret == 0) {
    ret = bt_conn_auth_cb_register(&auth_callbacks);
  }
  if (ret == 0) {
    ret = bt_conn_auth_info_cb_register(&pairing_callbacks);
  }
  if (ret == 0) {
    ret = bt_enable(NULL);
  }
  if (ret == 0) {
    bt_set_bondable(false);
    for (int attempt = 0; attempt < 3; ++attempt) {
      ret = settings_load_subtree("bt");
      if (ret == 0) {
        atomic_set(&settings_restored, 1);
        break;
      }
      k_sleep(K_MSEC(30));
    }
  }
  if (ret != 0) {
    return ret;
  }
  struct bond_target target = current_bond();
  if (target.found) {
    ret = verify_stored_bond(&target.address);
    if (ret != 0) {
      return ret;
    }
  }
#ifdef PROJECTAOX_BENCH_RECOVERY
  /* Even a missing test fixture must never open enrollment in this image. */
  return -EIO;
#endif
  LOG_INF("Restored bonds: %d", target.found);
  atomic_set(&verified, target.found);
  bt_set_bondable(!target.found);
  indicators_set_ble_bonded(target.found);
  atomic_set(&initialized, 1);
  return 0;
}

void ble_configuration_applied(void)
{
  atomic_set(&configured, 1);
}

static void disconnect_peer(struct bt_conn *conn, void *context)
{
  int *result = context;
  int ret = bt_conn_disconnect(conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
  if (ret != 0 && ret != -ENOTCONN) {
    *result = ret;
  }
}

int ble_stop_advertising(void)
{
  if (!bt_is_ready()) {
    return 0;
  }
  struct k_work_sync sync;
  k_work_cancel_delayable_sync(&recycle_check, &sync);
  k_work_cancel_delayable_sync(&advertising_work, &sync);
  int ret = bt_le_adv_stop();
  if (ret == 0 || ret == -EALREADY) {
    atomic_set(&advertising_phase, ADV_STOPPED);
    return 0;
  }
  LOG_ERR("Cannot stop advertising during cleanup: %d", ret);
  return ret;
}

int ble_disconnect_all(void)
{
  atomic_set(&suspended, 1);
  if (!bt_is_ready()) {
    return 0;
  }
  int ret = ble_stop_advertising();
  if (ret != 0) {
    return ret;
  }
  k_sem_reset(&link_down);
  bt_conn_foreach(BT_CONN_TYPE_LE, disconnect_peer, &ret);
  if (has_connected_peer() && k_sem_take(&link_down, K_SECONDS(3)) != 0) {
    return -ETIMEDOUT;
  }
  return has_connected_peer() ? -EBUSY : (ret == -EALREADY ? 0 : ret);
}

int ble_remove_bond(void)
{
  if (!ble_owner_recovery_available()) {
    return -ENODEV;
  }
  struct bond_target old = current_bond();
  if (old.found) {
    deletion_pending = old;
  }
  atomic_clear(&enrollment_pending);
  atomic_clear(&verified);
  bt_set_bondable(false);
  int ret = bt_unpair(BT_ID_DEFAULT, deletion_pending.found ? &deletion_pending.address : NULL);
  if (deletion_pending.found && (ret == 0 || ret == -ENOENT)) {
    ret = check_bond(&deletion_pending.address, false);
    if (ret != 0) {
      /* The host may already have forgotten the key. Retry native Settings deletion. */
      char path[BT_SETTINGS_KEY_MAX];
      ret = bt_settings_encode_key(path, sizeof(path), "keys", &deletion_pending.address, NULL);
      if (ret == 0) {
        ret = settings_delete(path);
      }
      if (ret == 0) {
        ret = check_bond(&deletion_pending.address, false);
      }
    }
  }
  if (ret != 0 || current_bond().found) {
    atomic_clear(&ready);
    /* The maintenance coordinator retains the address for a physical retry. */
    LOG_ERR("Bond deletion unconfirmed: %d", ret);
    return ret == 0 ? -EIO : ret;
  }
  deletion_pending = (struct bond_target){0};
  indicators_set_ble_bonded(false);
  bt_set_bondable(true);
  atomic_clear(&ready);
  fault_clear(FAULT_BLUETOOTH);
  indicators_set_fault(false);
  return 0;
}

int ble_apply_name(const char *name)
{
  /* Legacy advertising ends on connect. The next start rebuilds its AD data. */
  return bt_set_name(name);
}
