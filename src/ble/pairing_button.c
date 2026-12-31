#include "pairing_button.h"

#include <errno.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/input/input.h>
#include <zephyr/kernel.h>

#define PAIRING_KEYS DT_PARENT(DT_ALIAS(pairing_button))

static const struct gpio_dt_spec key_gpio = GPIO_DT_SPEC_GET(DT_ALIAS(pairing_button), gpios);
static void (*report)(enum button_event event);
static bool held;
static bool reset_sent;
static int64_t pressed_at;

static void reset_deadline(struct k_work *work)
{
  /* Debounced release may still be queued. Require a physically held key for reset. */
  if (held && pairing_action(k_uptime_get() - pressed_at, true, reset_sent) == BUTTON_FACTORY_RESET &&
      gpio_pin_get_dt(&key_gpio) > 0) {
    reset_sent = true;
    report(BUTTON_FACTORY_RESET);
  }
}

K_WORK_DELAYABLE_DEFINE(reset_work, reset_deadline);

/* Synchronous input dispatch keeps key events and the hold timer on the system workqueue. */
static void key_changed(struct input_event *event, void *user_data)
{
  if (!report || event->type != INPUT_EV_KEY ||
      event->code != DT_PROP(DT_ALIAS(pairing_button), zephyr_code)) {
    return;
  }
  if (event->value) {
    if (!held) {
      held = true;
      reset_sent = false;
      pressed_at = k_uptime_get();
      k_work_reschedule(&reset_work, K_MSEC(RESET_MS));
    }
    return;
  }
  if (!held) {
    return;
  }
  held = false;
  k_work_cancel_delayable(&reset_work);
  int64_t duration = k_uptime_get() - pressed_at;
  if (pairing_action(duration, false, reset_sent) == BUTTON_REPAIR) {
    report(BUTTON_REPAIR);
  }
}

INPUT_CALLBACK_DEFINE(DEVICE_DT_GET(PAIRING_KEYS), key_changed, NULL);

int pairing_button_init(void (*handler)(enum button_event event))
{
  if (!gpio_is_ready_dt(&key_gpio) || !device_is_ready(DEVICE_DT_GET(PAIRING_KEYS))) {
    return -ENODEV;
  }
  report = handler;
  return 0;
}
