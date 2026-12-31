#ifndef FAULT_RECOVERY_H
#define FAULT_RECOVERY_H

#include <stdbool.h>
struct k_work_q;

enum fault_source {
  FAULT_AUDIO,
  FAULT_STORAGE,
  FAULT_BLUETOOTH,
  FAULT_SYNC,
  FAULT_SOURCE_COUNT,
};

void fault_try_restart(void);
void fault_defer(enum fault_source source);
void fault_resume_pending(void);
void fault_bluetooth_running(void);
void fault_recovery_init(struct k_work_q *queue, void (*recover)(enum fault_source, int));
void fault_report(enum fault_source source, int error);
bool fault_blocked(enum fault_source source);
void fault_clear(enum fault_source source);

#endif
