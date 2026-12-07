/*
 * Helpers for the web interface without ESP-IDF dependencies (host-tested, tests/host/test_web.c):
 * a bounded JSON writer, JSON string escaping, URL decoding and query-string lookup.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** JSON text in a fixed buffer. On overflow the text is cut at the last complete value and `overflow` is set;
 * p is always NUL-terminated. Commas between values are inserted automatically. */
typedef struct {
    char *p;
    size_t cap, len;
    unsigned depth;
    uint32_t arrays; /* bit i: level i is an array */
    bool overflow;
    bool need_comma;
} jbuf_t;

void jb_init(jbuf_t *j, char *buf, size_t cap);
void jb_obj_begin(jbuf_t *j, const char *key); /* key NULL: a value (top level / in an array) */
void jb_obj_end(jbuf_t *j);
void jb_arr_begin(jbuf_t *j, const char *key);
void jb_arr_end(jbuf_t *j);
void jb_str(jbuf_t *j, const char *key, const char *val); /* val NULL -> null */
void jb_int(jbuf_t *j, const char *key, long long v);
void jb_num(jbuf_t *j, const char *key, double v, int decimals); /* NaN / inf -> null */
void jb_bool(jbuf_t *j, const char *key, bool v);

/** Escape src for a JSON string (no quotes). Control characters become \u00XX, invalid UTF-8 bytes '?'.
 * Never splits an escape sequence or a UTF-8 character. Returns the length written. */
size_t json_escape(char *dst, size_t cap, const char *src);

/** Decode %XX and '+' in place. Returns the new length. Invalid escapes are kept as they are. */
size_t url_decode(char *s);

/** Value of key in a query string "a=1&b=x%20y" (decoded). false if the key is missing. */
bool query_get(const char *query, const char *key, char *out, size_t cap);
/** Integer value (decimal, optional sign; "0x" hex). false if missing or not a number. */
bool query_get_int(const char *query, const char *key, long *out);

#ifdef __cplusplus
}
#endif
