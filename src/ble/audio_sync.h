#ifndef AUDIO_SYNC_H
#define AUDIO_SYNC_H

#include <stddef.h>
#include <stdint.h>

struct bt_conn;

/* Queue an acknowledgment from the Sync Response characteristic. */
int audio_sync_request(struct bt_conn *conn, const uint8_t *data, size_t length);

/* Wake the sender when the pending recordings may have changed. */
void audio_sync_signal_pending(void);

/* Wake the sender when subscription or connection permission changes. */
void audio_sync_subscription_changed(void);
int audio_sync_quiesce(void);

#endif
