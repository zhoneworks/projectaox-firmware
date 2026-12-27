#ifndef AUDIO_SYNC_H
#define AUDIO_SYNC_H

#include <stddef.h>
#include <stdint.h>

struct bt_conn;

/* Queue an acknowledgment from the recording control characteristic. */
int audio_sync_request(struct bt_conn *conn, const uint8_t *data, size_t length);

/* Wake the sender when the pending recordings may have changed. */
void audio_sync_signal_pending(void);

/* Invalidate the previous sending session when a subscription or connection changes. */
void audio_sync_subscription_changed(void);

#endif
