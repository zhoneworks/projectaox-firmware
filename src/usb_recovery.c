#include "app_control.h"

#include <string.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/reboot.h>

#define RECOVERY_ARM "PROJECTAOX USB RECOVERY ARM"
#define RECOVERY_CONFIRM "PROJECTAOX USB FACTORY RESET CONFIRM"
#define RECOVERY_TIMEOUT_MS 30000

static const struct device *const console = DEVICE_DT_GET(DT_CHOSEN(zephyr_console));

static void reply(const char *message)
{
  while (*message != '\0') {
    uart_poll_out(console, *message++);
  }
}

static void recovery_thread(void *p1, void *p2, void *p3)
{
  char line[sizeof(RECOVERY_CONFIRM)];
  size_t used = 0;
  bool overflow = false;
  int64_t armed_until = 0;

  if (!device_is_ready(console)) {
    return;
  }

  while (true) {
    uint8_t byte;
    if (uart_poll_in(console, &byte) != 0) {
      k_sleep(K_MSEC(100));
      continue;
    }

    if (byte != '\r' && byte != '\n') {
      if (used < sizeof(line) - 1 && byte != 0) {
        line[used++] = byte;
      } else {
        overflow = true;
      }
      continue;
    }

    if (!overflow && used != 0) {
      line[used] = '\0';
      if (strcmp(line, RECOVERY_ARM) == 0) {
        armed_until = k_uptime_get() + RECOVERY_TIMEOUT_MS;
        reply("Recovery armed for 30 seconds. Send " RECOVERY_CONFIRM "\r\n");
      } else if (strcmp(line, RECOVERY_CONFIRM) == 0) {
        if (armed_until == 0 || k_uptime_get() >= armed_until) {
          reply("Recovery is not armed\r\n");
        } else {
          armed_until = 0;
          reply("Factory reset starting\r\n");
          if (app_set_listening(false) == 0 && app_factory_reset() == 0) {
            reply("Factory reset complete. Rebooting\r\n");
            k_sleep(K_MSEC(200));
            sys_reboot(SYS_REBOOT_COLD);
          }
          reply("Factory reset failed\r\n");
        }
      }
    }
    used = 0;
    overflow = false;
  }
}

K_THREAD_DEFINE(usb_recovery_tid, 3072, recovery_thread, NULL, NULL, NULL, 7, 0, 0);
