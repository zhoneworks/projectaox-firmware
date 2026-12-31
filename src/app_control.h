#ifndef APP_CONTROL_H
#define APP_CONTROL_H

#include <stdbool.h>

#include <zephyr/kernel.h>

struct bt_conn;
extern struct k_work_q app_queue;

enum maintenance_operation {
  FORMAT_STORAGE = 1,
  FACTORY_RESET = 2,
  POWER_OFF = 3,
  REPAIR,
  PAIRING_TIMEOUT_OFF,
};

void app_start(void);
atomic_val_t app_control_generation(void);
int app_set_listening(bool enable, atomic_val_t generation);
bool app_maintenance_active(void);
int app_request_maintenance(enum maintenance_operation operation, struct bt_conn *conn, uint16_t request_id);
void app_advertising_started(bool pairable);
void app_pairing_completed(void);

#endif
