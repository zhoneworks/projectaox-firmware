#ifndef PAIRING_BUTTON_H
#define PAIRING_BUTTON_H

#include <stdint.h>
#include <stdbool.h>

#define REPAIR_MS 3000
#define RESET_MS 10000

enum button_event {
  BUTTON_NONE,
  BUTTON_REPAIR,
  BUTTON_FACTORY_RESET,
};

static inline enum button_event pairing_action(int64_t duration_ms, bool pressed, bool reset_sent)
{
  if (reset_sent) {
    return BUTTON_NONE;
  }
  if (pressed) {
    return duration_ms >= RESET_MS ? BUTTON_FACTORY_RESET : BUTTON_NONE;
  }
  return duration_ms >= REPAIR_MS && duration_ms < RESET_MS ? BUTTON_REPAIR : BUTTON_NONE;
}

int pairing_button_init(void (*handler)(enum button_event event));

#endif
