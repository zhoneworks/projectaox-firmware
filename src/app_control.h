#ifndef APP_CONTROL_H
#define APP_CONTROL_H

#include <stdbool.h>

/* Start the device services and apply the boot listening preference. */
void app_start(void);

/* Start or stop listening with storage and maintenance checks. */
int app_set_listening(bool enable);

/* Erase and reinitialize recording storage while listening is stopped. */
int app_format_storage(void);

/* Clear recordings and persistent settings before the caller reboots. */
int app_factory_reset(void);

#endif
