#include "app_control.h"
#include "indicators.h"
#include "device_settings.h"
#include "battery.h"
#include "fault_recovery.h"
#include "audio/audio_capture.h"
#include "audio/audio_pipeline.h"
#include "ble/ble_peripheral.h"
#include "ble/gatt_services.h"
#include "ble/pairing_button.h"
#include "storage/audio_storage.h"

#include "ble/audio_sync.h"

#include <errno.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/sys/reboot.h>
#include <zephyr/logging/log.h>
#include <zephyr/settings/settings.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/poweroff.h>

LOG_MODULE_REGISTER(app_control);

static int on_segment_begin(void)
{
  int ret = audio_storage_begin();
  if (ret == 0) {
    indicators_set_recording(true);
    gatt_recording_changed(true);
  } else if (ret != -EAGAIN) {
    fault_report(FAULT_STORAGE, ret);
  } else {
    LOG_WRN("Skipped segment sharing the previous start tick");
  }
  return ret;
}

static int on_encoded_data(const uint8_t *bytes, size_t length)
{
  int ret = audio_storage_write(bytes, length);
  if (ret != 0) {
    fault_report(FAULT_STORAGE, ret);
  }
  return ret;
}

static int on_segment_end(void)
{
  int ret = audio_storage_end();
  indicators_set_recording(false);
  gatt_recording_changed(false);
  if (ret != 0) {
    fault_report(FAULT_STORAGE, ret);
  }
  return ret;
}

static const struct audio_pipeline_sink segment_sink = {
  .begin = on_segment_begin,
  .data = on_encoded_data,
  .end = on_segment_end,
};

K_MUTEX_DEFINE(control_lock);
/* Zero is normal operation. Values above the public operations stay internal. */
#define MAINTENANCE_RECOVERY (PAIRING_TIMEOUT_OFF + 1)
static atomic_t maintenance;
static atomic_t control_generation;
static atomic_t auto_generation;

atomic_val_t app_control_generation(void)
{
  return atomic_get(&control_generation);
}
struct k_work_q app_queue;
K_THREAD_STACK_DEFINE(app_stack, 3072);
static struct bt_conn *request_conn;
static uint16_t maintenance_request_id;
static bool recovery_request;
static atomic_t repair_retry;
static atomic_t startup_complete;
/* Accessed only on app_queue. Completing unpair is separate from opening enrollment. */
static bool waiting_for_enrollment;

bool app_maintenance_active(void)
{
  return atomic_get(&maintenance) != 0;
}

static void publish_storage(int ret)
{
  gatt_status_set_storage(ret == 0 ? STORAGE_READY :
                          ret == -ENOMSG && !audio_storage_is_ready() ?
                            STORAGE_NEEDS_FORMAT : STORAGE_FAULT);
}

static void start_bonded_listening(struct k_work *work)
{
  k_mutex_lock(&control_lock, K_FOREVER);
  if (!app_maintenance_active() && atomic_get(&auto_generation) == app_control_generation() &&
      !fault_blocked(FAULT_AUDIO) && !fault_blocked(FAULT_STORAGE) && audio_pipeline_is_ready() && audio_storage_is_ready() &&
      ble_has_bond() && preferences_snapshot().auto_listen) {
    int ret = audio_pipeline_set_listening(true);
    if (ret == 0) {
      gatt_listening_changed(true);
    } else {
      LOG_ERR("Automatic listening failed: %d", ret);
    }
  }
  k_mutex_unlock(&control_lock);
}

K_WORK_DEFINE(auto_listen_work, start_bonded_listening);

static bool pairing_timeout_cancelled(void)
{
  return ble_has_bond() || ble_enrollment_pending() || fault_blocked(FAULT_BLUETOOTH);
}

static void pairing_timeout(struct k_work *work)
{
  if (!pairing_timeout_cancelled()) {
    app_request_maintenance(PAIRING_TIMEOUT_OFF, NULL, 0);
  }
}

K_WORK_DELAYABLE_DEFINE(pairing_timeout_work, pairing_timeout);

void app_advertising_started(bool pairable)
{
  if (pairable && waiting_for_enrollment) {
    waiting_for_enrollment = false;
    LOG_INF("Re-pairing completed, enrollment open, retained recordings available to new owner");
  }
  if (pairable && !ble_has_bond()) {
    k_work_schedule_for_queue(&app_queue, &pairing_timeout_work, K_MINUTES(5));
  }
}

void app_pairing_completed(void)
{
  k_work_cancel_delayable(&pairing_timeout_work);
  atomic_set(&auto_generation, app_control_generation());
  k_work_submit_to_queue(&app_queue, &auto_listen_work);
}

int app_set_listening(bool enable, atomic_val_t generation)
{
  if (k_mutex_lock(&control_lock, K_NO_WAIT) != 0) {
    return -EBUSY;
  }
  int ret;
  if (generation != app_control_generation()) {
    ret = -ECANCELED;
  } else if (app_maintenance_active()) {
    ret = -EBUSY;
  } else if (enable && !ble_has_bond()) {
    ret = -EACCES;
  } else if (enable && (fault_blocked(FAULT_AUDIO) || fault_blocked(FAULT_STORAGE) || !audio_storage_is_ready())) {
    ret = -ENODEV;
  } else {
    ret = audio_pipeline_set_listening(enable);
    if (ret == 0) {
      gatt_listening_changed(enable);
    }
  }
  k_mutex_unlock(&control_lock);
  return ret;
}

static void report_maintenance(struct bt_conn *conn, uint16_t id, uint8_t op, int status)
{
  if (conn != NULL) {
    int ret = status == GATT_RESULT_PREPARED ? gatt_send_system_prepared(conn, id, op) :
              gatt_send_control_result(conn, PROJECTAOX_UUID(0x61d5e823), id, op, status);
    if (ret != 0) {
      LOG_WRN("Maintenance result notification failed: %d", ret);
    }
  }
}

static int run_maintenance(enum maintenance_operation op, struct bt_conn *conn, uint16_t id,
                           bool *result_sent, bool *irreversible)
{
  bool shutdown = op == POWER_OFF || op == PAIRING_TIMEOUT_OFF;
  if (op == PAIRING_TIMEOUT_OFF && pairing_timeout_cancelled()) {
    return -ECANCELED;
  }
  if (op == FACTORY_RESET || op == FORMAT_STORAGE) {
    int status = battery_check_maintenance();
    if (status != 0) {
      return status;
    }
  }
  int ret = ble_stop_advertising();
  if (ret != 0 && !shutdown) {
    return ret;
  }
  int sync = audio_sync_quiesce();
  if (sync != 0) {
    LOG_WRN("Sync stop timed out: %d", sync);
    if (!shutdown) {
      return sync;
    }
  }
  int drain = device_settings_drain(op == FACTORY_RESET);
  if (drain != 0) {
    LOG_WRN("Settings drain failed: %d", drain);
    if (!shutdown) {
      return drain;
    }
  }
  if (audio_pipeline_is_ready()) {
    ret = audio_pipeline_set_listening(false);
  } else {
    ret = fault_blocked(FAULT_AUDIO) ? -EIO : 0;
  }
  if (ret == 0) {
    gatt_listening_changed(false);
  }
  if (ret == 0 || shutdown) {
    int flush = audio_storage_flush();
    if (ret == 0) {
      ret = flush;
    }
  }
  if (shutdown) {
    if (ret != 0) {
      LOG_ERR("Shutdown drain failed: %d", ret);
    }
    if (op == PAIRING_TIMEOUT_OFF && pairing_timeout_cancelled()) {
      return -ECANCELED;
    }
    report_maintenance(conn, id, op, GATT_RESULT_PREPARED);
    if (ble_peripheral_initialized()) {
      int disconnect = ble_disconnect_all();
      if (disconnect != 0) {
        LOG_WRN("Shutdown BLE cleanup failed: %d", disconnect);
      }
    }
    indicators_power_off();
    sys_poweroff();
  }
  if (ret != 0) {
    return ret;
  }
  if (op == REPAIR) {
    ret = ble_disconnect_all();
    if (ret != 0) {
      LOG_ERR("Re-pairing disconnect failed: %d", ret);
    }
    if (ret == 0) {
      ret = audio_storage_reset_progress();
      if (ret != 0) {
        LOG_ERR("Re-pairing cursor reset failed: %d", ret);
      }
    }
    if (ret == 0) {
      ret = ble_remove_bond();
      *irreversible = ret != 0;
    }
    return ret;
  }

  *irreversible = op == FACTORY_RESET;
  gatt_status_set_storage(STORAGE_FORMATTING);
  ret = audio_storage_format();
  if (*irreversible && ret != 0) {
    ret = audio_storage_format();
  }
  publish_storage(ret);
  if (ret == 0) {
    fault_clear(FAULT_STORAGE);
  }
  if (*irreversible) {
    int reset = device_settings_reset();
    if (reset != 0) {
      reset = device_settings_reset();
    }
    if (ret == 0) {
      ret = reset;
    }
    report_maintenance(conn, id, op, ret == 0 ? GATT_RESULT_PREPARED : ret);
    *result_sent = true;
    int disconnect = ble_disconnect_all();
    if (disconnect != 0) {
      LOG_WRN("Factory reset BLE cleanup failed: %d", disconnect);
    }
    int bond = ble_remove_bond();
    if (bond != 0) {
      bond = ble_remove_bond();
    }
    if (ret == 0) {
      ret = bond;
    }
  }
  return ret;
}

static void maintenance_worker(struct k_work *work)
{
  enum maintenance_operation op = atomic_get(&maintenance);
  struct bt_conn *conn = request_conn;
  uint16_t id = maintenance_request_id;
  LOG_INF("Maintenance %d started, request %u", op, id);
  request_conn = NULL;
  bool result_sent = false;
  bool irreversible = false;
  indicators_set_factory_reset(op == FACTORY_RESET);
  k_mutex_lock(&control_lock, K_FOREVER);
  int ret = run_maintenance(op, conn, id, &result_sent, &irreversible);
  k_mutex_unlock(&control_lock);
  if (ret != 0) {
    LOG_ERR("Maintenance %d failed: %d", op, ret);
  } else if (op == REPAIR) {
    waiting_for_enrollment = true;
    LOG_INF("Old owner removed, waiting for unbonded advertising");
  } else if (op == FACTORY_RESET) {
    LOG_INF("Factory reset cleanup complete, restarting");
  } else {
    LOG_INF("Maintenance %d completed", op);
  }
  if (conn != NULL) {
    if (!result_sent) {
      report_maintenance(conn, id, op, ret);
    }
    bt_conn_unref(conn);
  }
  if ((op == FACTORY_RESET || (op == REPAIR && recovery_request)) && ret == 0) {
    sys_reboot(SYS_REBOOT_COLD);
  }
  indicators_set_factory_reset(false);
  if (irreversible && op == REPAIR) {
    atomic_set(&repair_retry, 1);
  }
  if ((irreversible || recovery_request) && ret != 0) {
    atomic_set(&maintenance, MAINTENANCE_RECOVERY);
    ble_disconnect_all();
    indicators_set_fault(true);
    return;
  }
  atomic_clear(&maintenance);
  fault_resume_pending();
  int restart = ble_peripheral_restart_advertising();
  if (restart != 0) {
    LOG_ERR("Maintenance %d could not resume BLE: %d", op, restart);
    fault_report(FAULT_BLUETOOTH, restart);
  }
  audio_sync_subscription_changed();
}

K_WORK_DEFINE(maintenance_work, maintenance_worker);

int app_request_maintenance(enum maintenance_operation op, struct bt_conn *conn, uint16_t request_id)
{
  if (op < FORMAT_STORAGE || op > PAIRING_TIMEOUT_OFF) {
    return -EINVAL;
  }
  if (!atomic_get(&startup_complete) && atomic_get(&maintenance) != MAINTENANCE_RECOVERY) {
    return -EBUSY;
  }
  if (op != POWER_OFF && op != PAIRING_TIMEOUT_OFF && !ble_peripheral_is_ready() &&
      (conn != NULL || !ble_owner_recovery_available())) {
    return -ENODEV;
  }
  bool recovering = false;
  if (!atomic_cas(&maintenance, 0, op)) {
    recovering = conn == NULL && (op == FACTORY_RESET || op == POWER_OFF ||
                                  (op == REPAIR && atomic_get(&repair_retry))) &&
                 atomic_cas(&maintenance, MAINTENANCE_RECOVERY, op);
    if (!recovering) {
      return -EBUSY;
    }
  }
  atomic_inc(&control_generation);
  audio_sync_subscription_changed();
  recovery_request = recovering;
  request_conn = conn ? bt_conn_ref(conn) : NULL;
  maintenance_request_id = request_id;
  int ret = k_work_submit_to_queue(&app_queue, &maintenance_work);
  if (ret < 0) {
    if (request_conn) {
      bt_conn_unref(request_conn);
      request_conn = NULL;
    }
    atomic_set(&maintenance, recovering ? MAINTENANCE_RECOVERY : 0);
    fault_resume_pending();
    audio_sync_subscription_changed();
    return ret;
  }
  return 0;
}

static void storage_event(int result)
{
  if (result != 0 && (result != -EBADMSG || !audio_storage_is_ready())) {
    fault_report(FAULT_STORAGE, result);
  }
  audio_sync_signal_pending();
}

static void recover_fault(enum fault_source source, int error)
{
  if (source == FAULT_SYNC) {
    /* Sender keeps its cursor and owns the pause. Keep recording available. */
    fault_clear(FAULT_SYNC);
    return;
  }
  /* Maintenance and recovery share app_queue. A request may have reserved
   * admission while this handler was queued. Recheck after the worker exits. */
  if (app_maintenance_active()) {
    fault_defer(source);
    return;
  }
  if (source == FAULT_BLUETOOTH && !atomic_cas(&maintenance, 0, MAINTENANCE_RECOVERY)) {
    fault_defer(source);
    return;
  }
  k_mutex_lock(&control_lock, K_FOREVER);
  int stopped = audio_pipeline_is_ready() ? audio_pipeline_set_listening(false) : 0;
  if (fault_blocked(FAULT_AUDIO) && !audio_pipeline_is_ready()) {
    stopped = -EIO;
  }
  gatt_listening_changed(audio_capture_is_active());
  if (source == FAULT_BLUETOOTH) {
    waiting_for_enrollment = false;
    indicators_set_fault(true);
    ble_disconnect_all();
    int sync = audio_sync_quiesce();
    int drain = device_settings_drain(false);
    int flush = audio_storage_flush();
    if (stopped == 0 && drain == 0 && flush == 0 && sync == 0) {
      fault_try_restart();
    }
    LOG_ERR("Core fault isolated, physical recovery required");
  } else if (source == FAULT_AUDIO) {
    int flush = audio_storage_flush();
    if (stopped == 0 && flush == 0 && audio_pipeline_is_ready()) {
      /* Re-arm only after capture and encoder have both acknowledged idle.
       * The next explicit start resets VAD and the next segment resets LC3. */
      fault_clear(FAULT_AUDIO);
    } else {
      LOG_ERR("Audio isolated, historical sync remains available");
    }
  } else if (source == FAULT_STORAGE) {
    int drain = stopped == 0 ? audio_storage_flush() : stopped;
    if (stopped == 0 && drain != 0 && drain == error && drain != -ETIMEDOUT) {
      /* A completed FIFO barrier consumes the saved write error. A timeout
       * leaves it outstanding. Only retry after the writer actually stopped. */
      drain = audio_storage_flush();
    }
    if (drain == 0 && error != -ENOMSG) {
      int ret = audio_storage_init();
      publish_storage(ret);
      if (audio_storage_is_ready()) {
        fault_clear(FAULT_STORAGE);
        audio_sync_signal_pending();
      }
    } else {
      publish_storage(error);
    }
  }
  k_mutex_unlock(&control_lock);
}

static void button_event(enum button_event event)
{
  int ret = app_request_maintenance(event == BUTTON_REPAIR ? REPAIR : FACTORY_RESET, NULL, 0);
  if (ret != 0) {
    LOG_WRN("Button request rejected: %d", ret);
  }
}

void app_start(void)
{
  /* ATT RX must enqueue its write response before maintenance can notify and disconnect. */
  k_work_queue_start(&app_queue, app_stack, K_THREAD_STACK_SIZEOF(app_stack),
                     CONFIG_BT_RX_PRIO + 1, NULL);
  int ret = indicators_init();
  if (ret != 0) {
    LOG_WRN("Indicator initialization failed: %d", ret);
  }
  fault_recovery_init(&app_queue, recover_fault);
  audio_storage_set_event_handler(storage_event);
  int button_ret = pairing_button_init(button_event);
  if (button_ret != 0) {
    LOG_WRN("Pairing button initialization failed: %d", button_ret);
  }
  k_mutex_lock(&control_lock, K_FOREVER);
  ret = settings_subsys_init();
  if (ret == 0) {
    ret = ble_peripheral_init();
  }
  if (ret == 0) {
    ret = device_settings_init();
  }
  if (ret != 0) {
    k_mutex_unlock(&control_lock);
    fault_report(FAULT_BLUETOOTH, ret);
    return;
  }

  ble_configuration_applied();
  /* Allow secure connections while the FCB scan runs under control_lock. */
  ret = ble_peripheral_restart_advertising();
  if (ret != 0) {
    fault_report(FAULT_BLUETOOTH, ret);
  }
  ret = audio_storage_init();
  publish_storage(ret);
  if (ret != 0) {
    LOG_ERR("Audio storage initialization failed: %d", ret);
    if (ret != -ENOMSG && !audio_storage_is_ready()) {
      fault_report(FAULT_STORAGE, ret);
    }
  }
#ifdef PROJECTAOX_BENCH_MAINTENANCE
  /* J-Link arms the fixture once, so reboot after factory reset stays empty. */
  static __noinit volatile uint32_t arm_fixture;
  if (arm_fixture == 0x52455052U && ble_has_bond()) {
    arm_fixture = 0;
    extern void bench_hold_repair_key(void);
    bench_hold_repair_key();
  }
  if (ret == 0 && arm_fixture == 0x42454E43U) {
    arm_fixture = 0;
    static const uint8_t test_record[] = {0x12, 0x34, 0x56};
    if (audio_storage_begin() == 0) {
      audio_storage_write(test_record, sizeof(test_record));
      audio_storage_end();
      audio_storage_flush();
    }
  }
#endif
  ret = audio_pipeline_init(&segment_sink);
  if (ret != 0) {
    LOG_ERR("Audio pipeline initialization failed: %d", ret);
    fault_report(FAULT_AUDIO, ret);
  }
  atomic_set(&startup_complete, 1);
  if (ble_has_bond()) {
    atomic_set(&auto_generation, app_control_generation());
    k_work_submit_to_queue(&app_queue, &auto_listen_work);
  }
  k_mutex_unlock(&control_lock);
  LOG_INF("Startup complete: BLE initialized %d, operational %d, advertising %d, "
          "storage %d, audio %d, button init result %d",
          ble_peripheral_initialized(), ble_peripheral_is_ready(), ble_advertising_active(),
          audio_storage_is_ready(), audio_pipeline_is_ready(), button_ret);
}
