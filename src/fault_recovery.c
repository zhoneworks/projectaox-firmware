#include "fault_recovery.h"

#include <zephyr/kernel.h>
#include <zephyr/sys/reboot.h>
#include <zephyr/logging/log.h>
#include <zephyr/logging/log_ctrl.h>

LOG_MODULE_REGISTER(fault_recovery);

static struct k_work_q *queue;
static void (*recover_fault)(enum fault_source, int);
static atomic_t pending;
static atomic_t blocked;
static atomic_t errors[FAULT_SOURCE_COUNT];

/* Retained across software reset on nRF52840. Never write user settings on a
 * settings failure. Only a stable advertising start replenishes this budget. */
#define RETRY_MAGIC 0x41584F52U
static __noinit volatile uint32_t restart_cookie[2];

static void stable_bluetooth(struct k_work *work)
{
  if (!fault_blocked(FAULT_BLUETOOTH)) {
    restart_cookie[0] = 0;
    restart_cookie[1] = 0;
  }
}

K_WORK_DELAYABLE_DEFINE(stable_work, stable_bluetooth);

void fault_bluetooth_running(void)
{
  k_work_schedule_for_queue(queue, &stable_work, K_SECONDS(60));
}

void fault_try_restart(void)
{
  if (restart_cookie[0] == RETRY_MAGIC && restart_cookie[1] == ~RETRY_MAGIC) {
    LOG_ERR("Core recovery exhausted, waiting for physical recovery");
    return;
  }
  restart_cookie[0] = RETRY_MAGIC;
  restart_cookie[1] = ~RETRY_MAGIC;
  LOG_ERR("Controlled restart after core fault");
  LOG_PANIC();
  sys_reboot(SYS_REBOOT_COLD);
}

static void recover_work(struct k_work *work)
{
  atomic_val_t sources = atomic_set(&pending, 0);
  for (enum fault_source source = 0; source < FAULT_SOURCE_COUNT; ++source) {
    if (sources & BIT(source)) {
      int error = atomic_get(&errors[source]);
      LOG_ERR("Fault source %d: %d", source, error);
      recover_fault(source, error);
    }
  }
}

K_WORK_DEFINE(recovery_work, recover_work);

void fault_recovery_init(struct k_work_q *work_queue, void (*recover)(enum fault_source, int))
{
  recover_fault = recover;
  queue = work_queue;
}

void fault_report(enum fault_source source, int error)
{
  if (error == 0 || queue == NULL || atomic_test_and_set_bit(&blocked, source)) {
    return;
  }
  atomic_set(&errors[source], error);
  atomic_set_bit(&pending, source);
  k_work_submit_to_queue(queue, &recovery_work);
}

bool fault_blocked(enum fault_source source)
{
  return atomic_test_bit(&blocked, source);
}

void fault_resume_pending(void)
{
  if (atomic_get(&pending)) {
    k_work_submit_to_queue(queue, &recovery_work);
  }
}

void fault_defer(enum fault_source source)
{
  atomic_set_bit(&pending, source);
}

void fault_clear(enum fault_source source)
{
  atomic_clear_bit(&pending, source);
  atomic_clear_bit(&blocked, source);
}
