#ifndef APP_CONTROL_H
#define APP_CONTROL_H

#include <stdbool.h>

/* Start the device services and apply the boot listening preference. */
void app_start(void);

/* Start or stop listening with storage and maintenance checks. */
int app_set_listening(bool enable);

/* Erase and reinitialize recording storage while listening is stopped. */
int app_format_storage(void);

/* Stop listening and clear recordings and the bond before re-pairing. */
int app_prepare_repair(void);

/* Clear recordings and persistent settings before the caller reboots. */
int app_factory_reset(void);

/* Start the shutdown timer once unbonded advertising begins. */
void app_pairing_wait_started(void);

/* Cancel unbonded shutdown and apply the listening preference to a new bond. */
void app_pairing_completed(void);

/* Finish pending recording and enter System OFF while retaining settings. */
int app_power_off(void);

#endif
