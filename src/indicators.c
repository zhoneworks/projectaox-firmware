#include "indicators.h"

#include <errno.h>
#include <hal/nrf_gpio.h>
#include <zephyr/fatal.h>
#include <zephyr/logging/log.h>
#include <zephyr/logging/log_ctrl.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>

LOG_MODULE_REGISTER(indicators);

#define RED_BLINK_STEP_MS 200
#define FATAL_RED_NODE DT_ALIAS(led0)
#define FATAL_RED_PIN NRF_GPIO_PIN_MAP(DT_PROP(DT_GPIO_CTLR(FATAL_RED_NODE, gpios), port), \
                                      DT_GPIO_PIN(FATAL_RED_NODE, gpios))


enum indicator_flag {
  INDICATORS_ENABLED,
  ADVERTISING_ACTIVE,
  RECORDING_ACTIVE,
};

static const struct gpio_dt_spec red_led = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);
static const struct gpio_dt_spec blue_led = GPIO_DT_SPEC_GET(DT_ALIAS(led2), gpios);
static atomic_t state;
static bool ready;

static void refresh_indicators(struct k_work *work);
K_WORK_DELAYABLE_DEFINE(indicator_work, refresh_indicators);

static void refresh_indicators(struct k_work *work)
{
  static bool blinking;
  static bool red_on;
  static int64_t next_toggle;
  atomic_val_t flags = atomic_get(&state);
  bool enabled = (flags & BIT(INDICATORS_ENABLED)) != 0;
  bool advertise = enabled && (flags & BIT(ADVERTISING_ACTIVE)) != 0;
  int64_t now = k_uptime_get();

  if (!advertise) {
    red_on = false;
  } else if (!blinking || now >= next_toggle) {
    red_on = !red_on;
    next_toggle = now + RED_BLINK_STEP_MS;
  }
  blinking = advertise;

  gpio_pin_set_dt(&red_led, red_on);
  gpio_pin_set_dt(&blue_led, enabled && (flags & BIT(RECORDING_ACTIVE)) != 0);
  if (blinking) {
    k_work_schedule(k_work_delayable_from_work(work), K_MSEC(next_toggle - now));
  }
}

int indicators_init(void)
{
  if (!gpio_is_ready_dt(&red_led) || !gpio_is_ready_dt(&blue_led)) {
    return -ENODEV;
  }
  int ret = gpio_pin_configure_dt(&red_led, GPIO_OUTPUT_INACTIVE);
  if (ret == 0) {
    ret = gpio_pin_configure_dt(&blue_led, GPIO_OUTPUT_INACTIVE);
  }
  ready = ret == 0;
  return ret;
}

static void set_flag(enum indicator_flag flag, bool value)
{
  bool previous = value ? atomic_test_and_set_bit(&state, flag)
                        : atomic_test_and_clear_bit(&state, flag);
  if (ready && previous != value) {
    k_work_reschedule(&indicator_work, K_NO_WAIT);
  }
}

void indicators_set_enabled(bool enabled)
{
  set_flag(INDICATORS_ENABLED, enabled);
}

void indicators_set_advertising(bool advertising)
{
  set_flag(ADVERTISING_ACTIVE, advertising);
}

void indicators_set_recording(bool recording)
{
  set_flag(RECORDING_ACTIVE, recording);
}

/* Zephyr's default fatal handler uses this architecture hook to halt. */
FUNC_NORETURN void arch_system_halt(unsigned int reason);

void k_sys_fatal_error_handler(unsigned int reason, const struct arch_esf *esf)
{
  ARG_UNUSED(esf);

  /* Keep the red LED on even if the scheduler or GPIO driver cannot run. */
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
