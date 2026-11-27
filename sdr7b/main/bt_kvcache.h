/*
 * RAM copy of the Bluetooth bond store (pairing keys and remembered devices).
 *
 * The LE Audio and Classic hosts call their key/value callbacks from threads whose stacks live in PSRAM, where
 * flash (NVS) must not be touched. They read and write this cache only; the Bluetooth manager task (internal
 * stack) loads it from NVS before the hosts start and writes changed entries back. Values are secrets: nothing
 * here logs or prints them, and diagnostics report only sizes.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BT_KV_SLOTS 5

typedef struct {
    const char *key;     /* host key, e.g. "bt.bond" */
    const char *nvs_key; /* NVS key (<= 15 characters) */
    uint8_t *buf;
    uint16_t cap;
    uint16_t len;
    bool present;
    bool dirty;
} bt_kv_slot_t;

typedef struct {
    bt_kv_slot_t slot[BT_KV_SLOTS];
    int n;
    void (*lock)(void *ctx);
    void (*unlock)(void *ctx);
    void *lock_ctx;
    uint32_t sets, rejects;
} bt_kvcache_t;

void bt_kv_init(bt_kvcache_t *c, void (*lock)(void *), void (*unlock)(void *), void *ctx);
/** Registers a key with its storage (cap bytes). */
bool bt_kv_add(bt_kvcache_t *c, const char *key, const char *nvs_key, uint8_t *buf, uint16_t cap);
/** Value loaded from NVS at start (not dirty). */
bool bt_kv_load(bt_kvcache_t *c, const char *nvs_key, const void *data, size_t len);
/** Copies the value; false = unknown key or no value. *len gets the stored length. */
bool bt_kv_get(bt_kvcache_t *c, const char *key, void *out, size_t cap, size_t *len);
/** Stores a value (marks it dirty); false = unknown key or too long. */
bool bt_kv_set(bt_kvcache_t *c, const char *key, const void *val, size_t len);
bool bt_kv_erase(bt_kvcache_t *c, const char *key);
/** Takes the next dirty entry for writing to NVS (clears its dirty flag). Returns its index or -1.
 *  *present false = erase it in NVS. If the write fails, call bt_kv_mark_dirty(index). */
int bt_kv_take_dirty(bt_kvcache_t *c, char *nvs_key, size_t key_cap, void *out, size_t cap, size_t *len,
                     bool *present);
void bt_kv_mark_dirty(bt_kvcache_t *c, int index);
/** Erases every value (dirty: the manager deletes them from NVS). */
void bt_kv_clear_all(bt_kvcache_t *c);
/** Bytes stored for a key (0 = none) - the only thing diagnostics may show. */
size_t bt_kv_size(bt_kvcache_t *c, const char *key);

#ifdef __cplusplus
}
#endif
