#include "owner.h"
#include "audio_sync.h"
#include "gatt_services.h"

#include <errno.h>
#include <psa/crypto.h>
#include <string.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/kernel.h>
#include <zephyr/random/random.h>
#include <zephyr/settings/settings.h>
#include <zephyr/sys/byteorder.h>

#define OWNER_KEY "projectaox_owner/key"
#define KEY_BYTES 65
#define SIG_BYTES 64
#define NONCE_BYTES 32
#define OWNER_RESULT PROJECTAOX_UUID(0x61d5e855)

enum owner_command { CHALLENGE = 1, ENROLL, PROVE, ROTATE };
static uint8_t owner_key[KEY_BYTES];
static uint8_t nonce[NONCE_BYTES];
static int64_t expires;
static atomic_t generation = ATOMIC_INIT(1);
static atomic_t authorized_generation;
static atomic_t ready;
static atomic_t enrolled;
static uint8_t staged[KEY_BYTES + SIG_BYTES];
static uint8_t staged_command;
static size_t staged_length;
static atomic_val_t staged_generation;
K_MUTEX_DEFINE(owner_lock);

struct owner_request {
  struct bt_conn *conn;
  atomic_val_t generation;
  uint8_t op;
  uint8_t nonce[NONCE_BYTES];
  uint8_t payload[KEY_BYTES + SIG_BYTES];
};
K_MSGQ_DEFINE(owner_requests, sizeof(struct owner_request), 1, 4);

bool owner_is_authorized(struct bt_conn *conn)
{
  return conn != NULL && atomic_get(&ready) &&
         atomic_get(&authorized_generation) == atomic_get(&generation) &&
         bt_conn_get_security(conn) >= BT_SECURITY_L2;
}

static void owner_disconnected(struct bt_conn *conn, uint8_t reason)
{
  atomic_inc(&generation);
  atomic_clear(&authorized_generation);
}
BT_CONN_CB_DEFINE(owner_callbacks) = {.disconnected = owner_disconnected};

int owner_init(void)
{
  if (psa_crypto_init() != PSA_SUCCESS) {
    return -EIO;
  }
  ssize_t n = settings_load_one(OWNER_KEY, owner_key, sizeof(owner_key));
  if (n != 0 && n != -ENOENT && (n != sizeof(owner_key) || owner_key[0] != 4)) {
    return n < 0 ? n : -EBADMSG;
  }
  atomic_set(&enrolled, n == sizeof(owner_key));
  atomic_set(&ready, 1);
  return 0;
}

int owner_reset(void)
{
  k_mutex_lock(&owner_lock, K_FOREVER);
  atomic_clear(&ready);
  atomic_clear(&authorized_generation);
  atomic_inc(&generation);
  int ret = settings_delete(OWNER_KEY);
  if (ret == 0 || ret == -ENOENT) {
    memset(owner_key, 0, sizeof(owner_key));
    atomic_clear(&enrolled);
    ret = bt_unpair(BT_ID_DEFAULT, NULL);
  }
  k_mutex_unlock(&owner_lock);
  return ret;
}

static bool import_key(const uint8_t *bytes, mbedtls_svc_key_id_t *key)
{
  psa_key_attributes_t attrs = PSA_KEY_ATTRIBUTES_INIT;
  psa_set_key_type(&attrs, PSA_KEY_TYPE_ECC_PUBLIC_KEY(PSA_ECC_FAMILY_SECP_R1));
  psa_set_key_bits(&attrs, 256);
  psa_set_key_usage_flags(&attrs, PSA_KEY_USAGE_VERIFY_MESSAGE);
  psa_set_key_algorithm(&attrs, PSA_ALG_ECDSA(PSA_ALG_SHA_256));
  return bytes[0] == 4 && psa_import_key(&attrs, bytes, KEY_BYTES, key) == PSA_SUCCESS;
}

static int execute(const struct owner_request *request)
{
  if (!atomic_get(&ready) || request->generation != atomic_get(&generation) ||
      bt_conn_get_security(request->conn) < BT_SECURITY_L2) {
    return -EACCES;
  }
  bool changes_key = request->op != PROVE;
  bool has_owner = atomic_get(&enrolled);
  if ((request->op == ENROLL && has_owner) ||
      (request->op != ENROLL && !has_owner) ||
      (request->op == ROTATE && !owner_is_authorized(request->conn))) {
    return -EACCES;
  }

  const uint8_t *verification_key = request->op == ENROLL ? request->payload : owner_key;
  const uint8_t *signature = request->payload + (changes_key ? KEY_BYTES : 0);
  static const uint8_t domain[] = "ProjectAox owner v1";
  uint8_t message[sizeof(domain) - 1 + 1 + NONCE_BYTES + KEY_BYTES];
  size_t length = sizeof(domain) - 1;
  memcpy(message, domain, length);
  message[length++] = request->op;
  memcpy(message + length, request->nonce, NONCE_BYTES);
  length += NONCE_BYTES;
  if (changes_key) {
    memcpy(message + length, request->payload, KEY_BYTES);
    length += KEY_BYTES;
  }

  mbedtls_svc_key_id_t key;
  if (!import_key(verification_key, &key)) {
    return -EINVAL;
  }
  psa_status_t verified = psa_verify_message(key, PSA_ALG_ECDSA(PSA_ALG_SHA_256),
                                            message, length, signature, SIG_BYTES);
  psa_destroy_key(key);
  if (verified != PSA_SUCCESS) {
    return -EACCES;
  }
  if (changes_key) {
    if (request->op == ROTATE) {
      if (!import_key(request->payload, &key)) {
        return -EINVAL;
      }
      psa_destroy_key(key);
    }
    int ret = settings_save_one(OWNER_KEY, request->payload, KEY_BYTES);
    if (ret != 0) {
      return ret;
    }
    memcpy(owner_key, request->payload, KEY_BYTES);
    atomic_set(&enrolled, 1);
  }

  if (request->op == ROTATE) {
    atomic_clear(&authorized_generation);
  } else {
    atomic_set(&authorized_generation, request->generation);
  }
  audio_sync_subscription_changed();
  return 0;
}

static ssize_t read_state(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                          void *buf, uint16_t len, uint16_t offset)
{
  uint8_t state = !atomic_get(&ready) ? 3 : owner_is_authorized(conn) ? 2 :
                  atomic_get(&enrolled) ? 1 : 0;
  return bt_gatt_attr_read(conn, attr, buf, len, offset, &state, sizeof(state));
}

static ssize_t read_challenge(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                              void *buf, uint16_t len, uint16_t offset)
{
  if (k_mutex_lock(&owner_lock, K_NO_WAIT) != 0) {
    return BT_GATT_ERR(BT_ATT_ERR_INSUFFICIENT_RESOURCES);
  }
  ssize_t ret = BT_GATT_ERR(BT_ATT_ERR_AUTHORIZATION);
  if (atomic_get(&ready) && staged_generation == atomic_get(&generation) &&
      expires > k_uptime_get()) {
    ret = bt_gatt_attr_read(conn, attr, buf, len, offset, nonce, sizeof(nonce));
  }
  k_mutex_unlock(&owner_lock);
  return ret;
}

static ssize_t stage_command(struct bt_conn *conn, const uint8_t *bytes, uint16_t len)
{
  uint8_t op = bytes[0];
  if (op == CHALLENGE && len == 1) {
    expires = 0;
    if (sys_csrand_get(nonce, sizeof(nonce)) != 0) {
      return BT_GATT_ERR(BT_ATT_ERR_UNLIKELY);
    }
    staged_length = 0;
    staged_command = 0;
    staged_generation = atomic_get(&generation);
    expires = k_uptime_get() + 30000;
    return len;
  }
  if (op < ENROLL || op > ROTATE || len < 3) {
    return BT_GATT_ERR(BT_ATT_ERR_INVALID_ATTRIBUTE_LEN);
  }
  if (staged_generation != atomic_get(&generation) || expires <= k_uptime_get()) {
    return BT_GATT_ERR(BT_ATT_ERR_AUTHORIZATION);
  }
  size_t expected = op == PROVE ? SIG_BYTES : sizeof(staged);
  if (bytes[1] != staged_length || len - 2 > expected - staged_length ||
      (staged_length != 0 && staged_command != op)) {
    return BT_GATT_ERR(BT_ATT_ERR_INVALID_OFFSET);
  }
  staged_command = op;
  memcpy(staged + staged_length, bytes + 2, len - 2);
  staged_length += len - 2;
  if (staged_length == expected) {
    struct owner_request request = {
      .conn = bt_conn_ref(conn), .generation = staged_generation, .op = op,
    };
    memcpy(request.nonce, nonce, sizeof(nonce));
    memcpy(request.payload, staged, expected);
    expires = 0;
    if (k_msgq_put(&owner_requests, &request, K_NO_WAIT) != 0) {
      bt_conn_unref(request.conn);
      return BT_GATT_ERR(BT_ATT_ERR_INSUFFICIENT_RESOURCES);
    }
  }
  return len;
}

static ssize_t write_command(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                             const void *buf, uint16_t len, uint16_t offset, uint8_t flags)
{
  if (offset != 0 || len == 0 || (flags & BT_GATT_WRITE_FLAG_PREPARE)) {
    return BT_GATT_ERR(BT_ATT_ERR_INVALID_ATTRIBUTE_LEN);
  }
  if (k_mutex_lock(&owner_lock, K_NO_WAIT) != 0) {
    return BT_GATT_ERR(BT_ATT_ERR_INSUFFICIENT_RESOURCES);
  }
  ssize_t ret = atomic_get(&ready) ? stage_command(conn, buf, len) :
                                    BT_GATT_ERR(BT_ATT_ERR_AUTHORIZATION);
  k_mutex_unlock(&owner_lock);
  return ret;
}

BT_GATT_SERVICE_DEFINE(owner_service,
  BT_GATT_PRIMARY_SERVICE(PROJECTAOX_UUID(0x61d5e851)),
  BT_GATT_CHARACTERISTIC(PROJECTAOX_UUID(0x61d5e852), BT_GATT_CHRC_READ, BT_GATT_PERM_READ,
                         read_state, NULL, NULL),
  BT_GATT_CHARACTERISTIC(PROJECTAOX_UUID(0x61d5e853), BT_GATT_CHRC_READ, BT_GATT_PERM_READ_ENCRYPT,
                         read_challenge, NULL, NULL),
  BT_GATT_CHARACTERISTIC(PROJECTAOX_UUID(0x61d5e854), BT_GATT_CHRC_WRITE, BT_GATT_PERM_WRITE_ENCRYPT,
                         NULL, write_command, NULL),
  BT_GATT_CHARACTERISTIC(OWNER_RESULT, BT_GATT_CHRC_NOTIFY, BT_GATT_PERM_NONE, NULL, NULL, NULL),
  BT_GATT_CCC(NULL, BT_GATT_PERM_READ_ENCRYPT | BT_GATT_PERM_WRITE_ENCRYPT)
);

static void owner_worker(void *a, void *b, void *c)
{
  struct owner_request request;
  while (true) {
    k_msgq_get(&owner_requests, &request, K_FOREVER);
    k_mutex_lock(&owner_lock, K_FOREVER);
    int ret = execute(&request);
    k_mutex_unlock(&owner_lock);
    uint8_t result[5] = {request.op};
    sys_put_le32((uint32_t)ret, result + 1);
    bt_gatt_notify_uuid(request.conn, OWNER_RESULT, owner_service.attrs, result, sizeof(result));
    bt_conn_unref(request.conn);
  }
}

K_THREAD_DEFINE(owner_worker_tid, 4096, owner_worker, NULL, NULL, NULL, 7, 0, 0);
