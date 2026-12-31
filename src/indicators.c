#include "indicators.h"

#include <errno.h>
#include <hal/nrf_gpio.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/fatal.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/logging/log_ctrl.h>
#include <zephyr/sys/atomic.h>

LOG_MODULE_REGISTER(indicators);

#define FAST_BLINK_STEP_MS 200
#define SLOW_BLINK_STEP_MS 1000
#define FATAL_RED_NODE DT_ALIAS(led0)
#define FATAL_RED_PIN NRF_GPIO_PIN_MAP(DT_PROP(DT_GPIO_CTLR(FATAL_RED_NODE, gpios), port), \
                                      DT_GPIO_PIN(FATAL_RED_NODE, gpios))

enum indicator_flag {
  INDICATORS_ENABLED,
  BLE_BONDED,
  BLE_CONNECTED,
  RECORDING_ACTIVE,
  FACTORY_RESET_ACTIVE,
};

enum red_mode {
  RED_OFF,
  RED_FAST_BLINK,
  RED_SLOW_BLINK,
};

static const struct gpio_dt_spec red_led = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);
static const struct gpio_dt_spec green_led = GPIO_DT_SPEC_GET(DT_ALIAS(led1), gpios);
static const struct gpio_dt_spec blue_led = GPIO_DT_SPEC_GET(DT_ALIAS(led2), gpios);
static atomic_t state;
static atomic_t fault;
static bool indicators_ready;

static void refresh_indicators(struct k_work *work);
K_WORK_DELAYABLE_DEFINE(indicator_work, refresh_indicators);

static void refresh_indicators(struct k_work *work)
{
  static enum red_mode previous_mode = RED_OFF;
  static bool red_on;
  static int64_t next_toggle;
  static bool reset_phase;
  static int64_t next_reset_toggle;
  static bool previous_reset;
  if (atomic_get(&fault)) {
    gpio_pin_set_dt(&red_led, 1);
    gpio_pin_set_dt(&green_led, 0);
    gpio_pin_set_dt(&blue_led, 0);
    return;
  }
  atomic_val_t flags = atomic_get(&state);
  bool enabled = (flags & BIT(INDICATORS_ENABLED)) != 0;
  bool reset = enabled && (flags & BIT(FACTORY_RESET_ACTIVE)) != 0;
  enum red_mode mode = RED_OFF;
  if (enabled && !(flags & BIT(BLE_CONNECTED))) {
    mode = (!(flags & BIT(BLE_BONDED)))
             ? RED_FAST_BLINK : RED_SLOW_BLINK;
  }

  int64_t now = k_uptime_get();
  if (mode != previous_mode) {
    red_on = mode != RED_OFF;
    next_toggle = now + (mode == RED_FAST_BLINK ? FAST_BLINK_STEP_MS : SLOW_BLINK_STEP_MS);
    previous_mode = mode;
  } else if (mode != RED_OFF && now >= next_toggle) {
    red_on = !red_on;
    next_toggle = now + (mode == RED_FAST_BLINK ? FAST_BLINK_STEP_MS : SLOW_BLINK_STEP_MS);
  }

  bool blue_on = enabled && (flags & BIT(RECORDING_ACTIVE)) != 0;
  bool green_on = false;
  if (reset) {
    if (!previous_reset) {
      reset_phase = true;
      next_reset_toggle = now + 300;
      previous_reset = true;
    } else if (now >= next_reset_toggle) {
      reset_phase = !reset_phase;
      next_reset_toggle = now + 300;
    }
    red_on = reset_phase;
    blue_on = false;
    green_on = !reset_phase;
  }

  gpio_pin_set_dt(&red_led, red_on);
  gpio_pin_set_dt(&green_led, green_on);
  gpio_pin_set_dt(&blue_led, blue_on);

  if (reset) {
    k_work_schedule(k_work_delayable_from_work(work), K_MSEC(next_reset_toggle > now ? next_reset_toggle - now : 1));
  } else if (mode != RED_OFF) {
    previous_reset = false;
    k_work_schedule(k_work_delayable_from_work(work),
                    K_MSEC(next_toggle > now ? next_toggle - now : 1));
  } else {
    previous_reset = false;
  }
}

int indicators_init(void)
{
  if (!gpio_is_ready_dt(&red_led) || !gpio_is_ready_dt(&green_led) ||
      !gpio_is_ready_dt(&blue_led)) {
    return -ENODEV;
  }
  int ret = gpio_pin_configure_dt(&red_led, GPIO_OUTPUT_INACTIVE);
  if (ret == 0) {
    ret = gpio_pin_configure_dt(&green_led, GPIO_OUTPUT_INACTIVE);
  }
  if (ret == 0) {
    ret = gpio_pin_configure_dt(&blue_led, GPIO_OUTPUT_INACTIVE);
  }
  indicators_ready = ret == 0;
  return ret;
}

static void set_flag(enum indicator_flag flag, bool value)
{
  bool previous = value ? atomic_test_and_set_bit(&state, flag)
                        : atomic_test_and_clear_bit(&state, flag);
  if (indicators_ready && previous != value) {
    k_work_reschedule(&indicator_work, K_NO_WAIT);
  }
}

void indicators_set_fault(bool active)
{
  atomic_set(&fault, active);
  if (indicators_ready) {
    k_work_reschedule(&indicator_work, K_NO_WAIT);
  }
}

void indicators_power_off(void)
{
  if (indicators_ready) {
    struct k_work_sync sync;
    k_work_cancel_delayable_sync(&indicator_work, &sync);
    gpio_pin_set_dt(&red_led, 0);
    gpio_pin_set_dt(&green_led, 0);
    gpio_pin_set_dt(&blue_led, 0);
  }
}

void indicators_set_enabled(bool enabled)
{
  set_flag(INDICATORS_ENABLED, enabled);
}

void indicators_set_ble_bonded(bool bonded)
{
  set_flag(BLE_BONDED, bonded);
}

void indicators_set_ble_connected(bool connected)
{
  set_flag(BLE_CONNECTED, connected);
}

void indicators_set_recording(bool recording)
{
  set_flag(RECORDING_ACTIVE, recording);
}

void indicators_set_factory_reset(bool active)
{
  set_flag(FACTORY_RESET_ACTIVE, active);
}

/* Zephyr's default fatal handler uses this architecture hook to halt. */
FUNC_NORETURN void arch_system_halt(unsigned int reason);

void k_sys_fatal_error_handler(unsigned int reason, const struct arch_esf *esf)
{
  ARG_UNUSED(esf);
  (void)irq_lock();
  if (DT_GPIO_FLAGS(FATAL_RED_NODE, gpios) & GPIO_ACTIVE_LOW) {
    nrf_gpio_pin_clear(FATAL_RED_PIN);
  } else {
    nrf_gpio_pin_set(FATAL_RED_PIN);
  }
  nrf_gpio_pin_dir_set(FATAL_RED_PIN, NRF_GPIO_PIN_DIR_OUTPUT);
  LOG_PANIC();
  LOG_ERR("Halting system");
  arch_system_halt(reason);
}
