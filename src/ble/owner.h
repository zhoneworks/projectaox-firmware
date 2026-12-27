#ifndef OWNER_H
#define OWNER_H
#include <stdbool.h>
struct bt_conn;
/* Initialize the persistent owner credential before advertising. */
int owner_init(void);
/* Check whether the encrypted connection proved the current owner credential. */
bool owner_is_authorized(struct bt_conn *conn);
/* Clear the owner credential and BLE bonds during factory recovery. */
int owner_reset(void);
#endif
