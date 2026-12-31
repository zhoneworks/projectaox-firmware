#include "device_settings.h"
#include "app_control.h"
#include "ble/ble_peripheral.h"
#include "indicators.h"

#include <errno.h>
#include <string.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/logging/log.h>
#include <zephyr/settings/settings.h>

LOG_MODULE_REGISTER(device_settings);

BUILD_ASSERT(sizeof(CONFIG_BT_DEVICE_NAME) + 4 <= MAX_NAME_BYTES);
static const char *const paths[] = {
  [PREF_AUTO_LISTEN] = "audio/auto_listen",
  [PREF_NAME] = "device/name",
  [PREF_INDICATORS] = "display/indicators",
};

static struct preferences prefs = {.indicators = 1};
K_MUTEX_DEFINE(settings_lock);

bool device_name_valid(const uint8_t *bytes, size_t length)
{
  if (length == 0 || length > MAX_NAME_BYTES) {
    return false;
  }
  for (size_t i = 0; i < length;) {
    uint8_t c = bytes[i++];
    if (c == 0) {
      return false;
    }
    if (c < 0x80) {
      continue;
    }
    if (c < 0xc2 || c > 0xf4) {
      return false;
    }
    int tail = c < 0xe0 ? 1 : c < 0xf0 ? 2 : 3;
    if (length - i < tail || (c == 0xe0 && bytes[i] < 0xa0) ||
        (c == 0xed && bytes[i] >= 0xa0) || (c == 0xf0 && bytes[i] < 0x90) ||
        (c == 0xf4 && bytes[i] > 0x8f)) {
      return false;
    }
    while (tail-- > 0) {
      if ((bytes[i++] & 0xc0) != 0x80) {
        return false;
      }
    }
  }
  return true;
}

struct preferences preferences_snapshot(void)
{
  k_mutex_lock(&settings_lock, K_FOREVER);
  struct preferences saved = prefs;
  k_mutex_unlock(&settings_lock);
  return saved;
}

static int apply_preference(enum preference_key key, const uint8_t *data, size_t length)
{
  k_mutex_lock(&settings_lock, K_FOREVER);
  switch (key) {
  case PREF_NAME:
    memcpy(prefs.name, data, length);
    prefs.name[length] = '\0';
    break;
  case PREF_AUTO_LISTEN:
    prefs.auto_listen = data[0];
    break;
  case PREF_INDICATORS:
    prefs.indicators = data[0];
    break;
  }
  k_mutex_unlock(&settings_lock);
  if (key == PREF_NAME) {
    return ble_apply_name(prefs.name);
  }
  if (key == PREF_INDICATORS) {
    indicators_set_enabled(data[0] != 0);
  }
  return 0;
}

static int commit(enum preference_key key, const uint8_t *data, size_t length)
{
  int ret = settings_save_one(paths[key], data, length);
  if (ret != 0) {
    return ret;
  }
  ret = apply_preference(key, data, length);
  if (ret != 0) {
    LOG_ERR("Saved %s but apply failed: %d", paths[key], ret);
    /* The authoritative setting is durable. Do not tell a peer to blindly retry. */
    return DEVICE_SETTINGS_STORED_ONLY;
  }
  return 0;
}

int device_settings_init(void)
{
  uint8_t data[MAX_NAME_BYTES + 1];
  for (int i = 0; i < ARRAY_SIZE(paths); ++i) {
    ssize_t len = settings_load_one(paths[i], data, sizeof(data));
    if (len < 0 && len != -ENOENT) {
      return len;
    }
    if (len > 0 && (i == PREF_NAME ? device_name_valid(data, len) : len == 1 && data[0] <= 1)) {
      int ret = apply_preference(i, data, len);
      if (ret != 0) {
        return ret;
      }
      continue;
    }

    if (i == PREF_NAME) {
      bt_addr_le_t addr;
      size_t count = 1;
      bt_id_get(&addr, &count);
      len = count ? snprintk((char *)data, sizeof(data), "%s %02X%02X",
                             CONFIG_BT_DEVICE_NAME, addr.a.val[1], addr.a.val[0]) :
                    snprintk((char *)data, sizeof(data), "%s", CONFIG_BT_DEVICE_NAME);
    } else {
      data[0] = i == PREF_INDICATORS;
      len = 1;
    }
    int ret = commit(i, data, len);
    if (ret != 0) {
      return ret;
    }
  }
  return 0;
}

int device_settings_reset(void)
{
  for (int i = 0; i < ARRAY_SIZE(paths); ++i) {
    int ret = settings_delete(paths[i]);
    if (ret != 0) {
      return ret;
    }
  }
  return settings_delete("bt/name");
}

struct write_request {
  enum preference_key key;
  uint8_t length;
  uint8_t bytes[MAX_NAME_BYTES];
  device_settings_done_fn done;
  void *context;
  uint16_t request_id;
};

K_MSGQ_DEFINE(writes, sizeof(struct write_request), 4, sizeof(void *));
K_SEM_DEFINE(settings_idle, 1, 1);
static struct k_spinlock admission;
static unsigned int pending;
static bool cancelling;

static void settings_writer(void *p1, void *p2, void *p3)
{
  struct write_request req;
  while (true) {
    k_msgq_get(&writes, &req, K_FOREVER);
    k_spinlock_key_t lock = k_spin_lock(&admission);
    bool skip = cancelling;
    k_spin_unlock(&admission, lock);
    int result = skip ? -ECANCELED : 0;
#ifdef PROJECTAOX_BENCH_MAINTENANCE
    /* Hold a single in-flight request while ATT fills the four pending slots. */
    if (req.request_id == 0x7100) {
      k_sleep(K_MSEC(2000));
    } else if (req.request_id == 0x7101) {
      result = -EIO;
    }
#endif
    if (result == 0) {
      result = commit(req.key, req.bytes, req.length);
    }
    if (req.done != NULL) {
      req.done(req.context, req.request_id, req.key, result);
    }
    lock = k_spin_lock(&admission);
    if (--pending == 0) {
      k_sem_give(&settings_idle);
    }
    k_spin_unlock(&admission, lock);
  }
}

K_THREAD_DEFINE(settings_tid, 3072, settings_writer, NULL, NULL, NULL, 7, 0, 0);

int device_settings_submit(enum preference_key key, const void *data, size_t length,
                           uint16_t request_id, device_settings_done_fn done, void *context)
{
  if (data == NULL || (unsigned int)key >= ARRAY_SIZE(paths) ||
      (key == PREF_NAME ? !device_name_valid(data, length) :
                         length != 1 || *(const uint8_t *)data > 1)) {
    return -EINVAL;
  }
  struct write_request req = {.key = key, .length = length, .done = done,
                              .context = context, .request_id = request_id};
  memcpy(req.bytes, data, length);
  k_spinlock_key_t lock = k_spin_lock(&admission);
  if (app_maintenance_active() || k_msgq_put(&writes, &req, K_NO_WAIT) != 0) {
    k_spin_unlock(&admission, lock);
    return -EBUSY;
  }
  if (pending++ == 0) {
    k_sem_take(&settings_idle, K_NO_WAIT);
  }
  k_spin_unlock(&admission, lock);
  return 0;
}

int device_settings_drain(bool cancel)
{
  k_spinlock_key_t lock = k_spin_lock(&admission);
  cancelling = cancel;
  k_spin_unlock(&admission, lock);
  int ret = k_sem_take(&settings_idle, K_SECONDS(3));
  if (ret == 0) {
    k_sem_give(&settings_idle);
  }
  lock = k_spin_lock(&admission);
  cancelling = false;
  k_spin_unlock(&admission, lock);
  return ret;
}
