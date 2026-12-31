#ifndef INDICATORS_H
#define INDICATORS_H

#include <stdbool.h>

/* Configure the board status LEDs. */
int indicators_init(void);

/* Enable or suppress ordinary LED status indications. */
void indicators_set_enabled(bool enabled);

/* Turn off the LEDs before entering System OFF. */
void indicators_power_off(void);
void indicators_set_fault(bool active);

/* Report BLE bond and connection status. */
void indicators_set_ble_bonded(bool bonded);
void indicators_set_ble_connected(bool connected);

/* Report whether a voice segment is being recorded. */
void indicators_set_recording(bool recording);

/* Report that a physical factory reset is in progress. */
void indicators_set_factory_reset(bool active);

#endif
