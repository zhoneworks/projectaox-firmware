/* The first admission fails. Hold the next requests open for conflicting ATT writes. */
#include "battery.h"
#include <zephyr/input/input.h>

#include <errno.h>
#include <zephyr/kernel.h>

static int injected_failures;

static void release_key(struct k_work *work)
{
  input_report_key(DEVICE_DT_GET(DT_PARENT(DT_ALIAS(pairing_button))),
                   DT_PROP(DT_ALIAS(pairing_button), zephyr_code), 0, true, K_NO_WAIT);
}

K_WORK_DELAYABLE_DEFINE(release_work, release_key);

void bench_hold_repair_key(void)
{
  injected_failures = 2;
  input_report_key(DEVICE_DT_GET(DT_PARENT(DT_ALIAS(pairing_button))),
                   DT_PROP(DT_ALIAS(pairing_button), zephyr_code), 1, true, K_NO_WAIT);
  k_work_schedule(&release_work, K_MSEC(3200));
}

int bench_enrollment_failure(void)
{
  if (injected_failures > 0) {
    injected_failures--;
    return -EIO;
  }
  return 0;
}

int battery_check_maintenance(void)
{
  static unsigned int calls;
  k_sleep(K_MSEC(1200));
  return ++calls == 1 ? -EAGAIN : 0;
}