#include "bt_kvcache.h"

#include <stdio.h>
#include <string.h>

static void lk(bt_kvcache_t *c)
{
    if (c->lock) {
        c->lock(c->lock_ctx);
    }
}

static void ulk(bt_kvcache_t *c)
{
    if (c->unlock) {
        c->unlock(c->lock_ctx);
    }
}

static bt_kv_slot_t *find(bt_kvcache_t *c, const char *key, bool nvs)
{
    for (int i = 0; i < c->n; i++) {
        if (strcmp(nvs ? c->slot[i].nvs_key : c->slot[i].key, key) == 0) {
            return &c->slot[i];
        }
    }
    return NULL;
}

void bt_kv_init(bt_kvcache_t *c, void (*lock)(void *), void (*unlock)(void *), void *ctx)
{
    memset(c, 0, sizeof(*c));
    c->lock = lock;
    c->unlock = unlock;
    c->lock_ctx = ctx;
}

bool bt_kv_add(bt_kvcache_t *c, const char *key, const char *nvs_key, uint8_t *buf, uint16_t cap)
{
    if (c->n >= BT_KV_SLOTS || !key || !nvs_key || !buf || cap == 0 || strlen(nvs_key) > 15) {
        return false;
    }
    bt_kv_slot_t *s = &c->slot[c->n++];
    memset(s, 0, sizeof(*s));
    s->key = key;
    s->nvs_key = nvs_key;
    s->buf = buf;
    s->cap = cap;
    return true;
}

bool bt_kv_load(bt_kvcache_t *c, const char *nvs_key, const void *data, size_t len)
{
    lk(c);
    bt_kv_slot_t *s = find(c, nvs_key, true);
    const bool ok = s && len <= s->cap;
    if (ok) {
        memcpy(s->buf, data, len);
        s->len = (uint16_t)len;
        s->present = true;
        s->dirty = false;
    }
    ulk(c);
    return ok;
}

bool bt_kv_get(bt_kvcache_t *c, const char *key, void *out, size_t cap, size_t *len)
{
    lk(c);
    bt_kv_slot_t *s = find(c, key, false);
    bool ok = s && s->present;
    if (ok) {
        const size_t n = s->len < cap ? s->len : cap;
        memcpy(out, s->buf, n);
        if (len) {
            *len = s->len;
        }
        ok = n == s->len; /* a value cut short is not a value */
    }
    ulk(c);
    return ok;
}

bool bt_kv_set(bt_kvcache_t *c, const char *key, const void *val, size_t len)
{
    lk(c);
    bt_kv_slot_t *s = find(c, key, false);
    const bool ok = s && len <= s->cap;
    if (ok) {
        if (!s->present || s->len != len || memcmp(s->buf, val, len) != 0) {
            memcpy(s->buf, val, len);
            s->len = (uint16_t)len;
            s->present = true;
            s->dirty = true;
        }
        c->sets++;
    } else {
        c->rejects++;
    }
    ulk(c);
    return ok;
}

bool bt_kv_erase(bt_kvcache_t *c, const char *key)
{
    lk(c);
    bt_kv_slot_t *s = find(c, key, false);
    const bool ok = s != NULL;
    if (s && s->present) {
        memset(s->buf, 0, s->cap); /* do not leave the old key in RAM */
        s->len = 0;
        s->present = false;
        s->dirty = true;
    }
    ulk(c);
    return ok;
}

int bt_kv_take_dirty(bt_kvcache_t *c, char *nvs_key, size_t key_cap, void *out, size_t cap, size_t *len,
                     bool *present)
{
    int idx = -1;
    lk(c);
    for (int i = 0; i < c->n; i++) {
        bt_kv_slot_t *s = &c->slot[i];
        if (!s->dirty || s->len > cap) {
            continue;
        }
        snprintf(nvs_key, key_cap, "%s", s->nvs_key);
        memcpy(out, s->buf, s->len);
        *len = s->len;
        *present = s->present;
        s->dirty = false;
        idx = i;
        break;
    }
    ulk(c);
    return idx;
}

void bt_kv_mark_dirty(bt_kvcache_t *c, int index)
{
    lk(c);
    if (index >= 0 && index < c->n) {
        c->slot[index].dirty = true;
    }
    ulk(c);
}

void bt_kv_clear_all(bt_kvcache_t *c)
{
    lk(c);
    for (int i = 0; i < c->n; i++) {
        bt_kv_slot_t *s = &c->slot[i];
        if (s->present) {
            memset(s->buf, 0, s->cap);
            s->len = 0;
            s->present = false;
            s->dirty = true;
        }
    }
    ulk(c);
}

size_t bt_kv_size(bt_kvcache_t *c, const char *key)
{
    lk(c);
    bt_kv_slot_t *s = find(c, key, false);
    const size_t n = s && s->present ? s->len : 0;
    ulk(c);
    return n;
}
