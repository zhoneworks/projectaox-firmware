#ifndef BLE_PERIPHERAL_H
#define BLE_PERIPHERAL_H

#include <stdbool.h>
struct bt_conn;

int ble_apply_name(const char *name);
int ble_peripheral_init(void);
void ble_configuration_applied(void);
bool ble_peripheral_initialized(void);
bool ble_peripheral_is_ready(void);
bool ble_advertising_active(void);
/* Physical recovery is allowed only after the native settings load succeeded. */
bool ble_owner_recovery_available(void);
bool ble_has_bond(void);
/* A just-completed SMP exchange must finish native key verification before idle shutdown. */
bool ble_enrollment_pending(void);
bool ble_is_authorized(struct bt_conn *conn);
/* Caller owns the returned reference. */
struct bt_conn *ble_authorized_connection_ref(void);
int ble_stop_advertising(void);
int ble_disconnect_all(void);
int ble_remove_bond(void);
int ble_peripheral_restart_advertising(void);

#endif
