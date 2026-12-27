#ifndef INDICATORS_H
#define INDICATORS_H

#include <stdbool.h>

/* Configure the board's connection and recording LEDs. */
int indicators_init(void);

/* Enable or suppress normal status indications. */
void indicators_set_enabled(bool enabled);

/* Report whether connectable BLE advertising is active. */
void indicators_set_advertising(bool advertising);

/* Report whether a voice segment is being recorded. */
void indicators_set_recording(bool recording);

#endif
