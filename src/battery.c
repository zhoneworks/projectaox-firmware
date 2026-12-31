#include "battery.h"

#include <errno.h>
#include <zephyr/dt-bindings/adc/nrf-saadc.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(battery);

/* XIAO Sense schematic V1.1. Provisional limits pending loaded-cell tests. */
#define SAMPLE_COUNT 8

static const struct device *const adc = DEVICE_DT_GET(DT_NODELABEL(adc));
static const struct device *const port = DEVICE_DT_GET(DT_NODELABEL(gpio0));

int battery_check_maintenance(void)
{
  if (!device_is_ready(adc) || !device_is_ready(port)) {
    return -ENODEV;
  }

  /* P0.14 sinks the 1M/510k divider. Never drive it high during charging. */
  int ret = gpio_pin_configure(port, 14, GPIO_OUTPUT_LOW | GPIO_OPEN_DRAIN);
  if (ret != 0) {
    return ret;
  }
  int low = INT_MAX;
  int high = 0;
  const struct adc_channel_cfg channel = {
    .gain = ADC_GAIN_1_4,
    .reference = ADC_REF_INTERNAL,
    .acquisition_time = ADC_ACQ_TIME(ADC_ACQ_TIME_MICROSECONDS, 40),
    .channel_id = 0,
    .input_positive = NRF_SAADC_AIN7,
  };
  ret = adc_channel_setup(adc, &channel);
  if (ret != 0) {
    goto release;
  }

  int16_t sample;
  struct adc_sequence sequence = {
    .channels = BIT(0),
    .buffer = &sample,
    .buffer_size = sizeof(sample),
    .resolution = 12,
    .calibrate = true,
  };
  for (int i = 0; i < SAMPLE_COUNT; ++i) {
    k_sleep(K_MSEC(5));
    ret = adc_read(adc, &sequence);
    if (ret != 0) {
      goto release;
    }
    sequence.calibrate = false;
    int32_t mv = sample;
    ret = adc_raw_to_millivolts(adc_ref_internal(adc), channel.gain, sequence.resolution, &mv);
    if (ret != 0) {
      goto release;
    }
    mv = DIV_ROUND_CLOSEST(mv * 1510, 510);
    low = MIN(low, mv);
    high = MAX(high, mv);
  }
  LOG_INF("Battery sample range %d..%d mV", low, high);
  ret = battery_range_valid(low, high) ? 0 : -EAGAIN;
release:
  /* Release the divider when idle, including after ADC failures. */
  int release_ret = gpio_pin_configure(port, 14, GPIO_DISCONNECTED);
  return ret != 0 ? ret : release_ret;
}
