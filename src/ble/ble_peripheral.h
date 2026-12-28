#ifndef BLE_PERIPHERAL_H
#define BLE_PERIPHERAL_H

#define PROJECTAOX_NAME "ProjectAox"

/* Enable Bluetooth and advertise according to the current bond state. */
int ble_peripheral_start(void);

/* Reconfigure advertising after a pairing-window or bond-state change. */
void ble_peripheral_restart_advertising(void);

#endif
