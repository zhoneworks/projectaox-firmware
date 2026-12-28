#ifndef PAIRING_BUTTON_H
#define PAIRING_BUTTON_H

#include <stdbool.h>
struct bt_conn;

/* Configure the D0 button, bond access checks, and status lights. */
int pairing_button_init(void);

/* Load bond state, then update pairing policy and status LEDs. */
void pairing_button_sync_bond_state(void);

/* Return whether the encrypted connection matches the single stored BLE bond. */
bool pairing_button_is_authorized(struct bt_conn *conn);

/* Mark Bluetooth startup complete and apply the stored bond state. */
void pairing_button_set_ble_ready(bool ready);

/* Report whether one BLE bond is currently stored. */
bool pairing_button_has_bond(void);

#endif
