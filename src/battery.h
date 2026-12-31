#ifndef BATTERY_H
#define BATTERY_H

#include <stdbool.h>

/* Provisional limits pending loaded-cell measurements. */
static inline bool battery_range_valid(int low_mv, int high_mv)
{
  return low_mv >= 3700 && high_mv <= 4250 && low_mv <= high_mv && high_mv - low_mv <= 60;
}

int battery_check_maintenance(void);

#endif
