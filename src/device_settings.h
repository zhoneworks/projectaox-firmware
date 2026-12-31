#ifndef DEVICE_SETTINGS_H
#define DEVICE_SETTINGS_H

#include <zephyr/kernel.h>

/* Legacy advertising contains Flags (3 bytes) and one Complete Name AD header. */
#define MAX_NAME_BYTES MIN(31 - 3 - 2, CONFIG_BT_DEVICE_NAME_MAX)

/* ATT Write Request overhead is 3 bytes, followed by the request ID (2). */
static inline size_t device_name_write_limit(uint16_t mtu)
{
  return mtu > 5U ? MIN(MAX_NAME_BYTES, mtu - 5U) : 0U;
}

/* Positive application result. The stored value is active on a successful reload. */
#define DEVICE_SETTINGS_STORED_ONLY 2

enum preference_key {
  PREF_AUTO_LISTEN,
  PREF_NAME,
  PREF_INDICATORS,
};

struct preferences {
  uint8_t auto_listen;
  uint8_t indicators;
  char name[MAX_NAME_BYTES + 1];
};

int device_settings_init(void);
int device_settings_reset(void);
struct preferences preferences_snapshot(void);
bool device_name_valid(const uint8_t *bytes, size_t length);
typedef void (*device_settings_done_fn)(void *context, uint16_t request_id,
                                        enum preference_key key, int result);
int device_settings_submit(enum preference_key key, const void *data, size_t length,
                           uint16_t request_id, device_settings_done_fn done, void *context);
int device_settings_drain(bool cancel);

#endif
