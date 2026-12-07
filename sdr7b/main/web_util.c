#include "web_util.h"

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ------------------------------------------------------------------ JSON writer */

/* Every write is all or nothing. `depth` bytes stay free for the closing brackets, so a cut document is still
 * valid JSON (it only misses values). */

static size_t esc_len(const char *src);

void jb_init(jbuf_t *j, char *buf, size_t cap)
{
    j->p = buf;
    j->cap = cap;
    j->len = 0;
    j->depth = 0;
    j->arrays = 0;
    j->overflow = false;
    j->need_comma = false;
    if (cap) {
        buf[0] = '\0';
    }
}

/* n more bytes, the NUL and the closers of the open levels */
static bool fits(const jbuf_t *j, size_t n)
{
    return !j->overflow && j->len + n + 1 + j->depth <= j->cap;
}

static void put(jbuf_t *j, const char *s, size_t n)
{
    memcpy(j->p + j->len, s, n);
    j->len += n;
    j->p[j->len] = '\0';
}

/* the text of one value with its separator and key, or nothing */
static void emit(jbuf_t *j, const char *key, const char *val, size_t vlen, bool quote_val, int open)
{
    const size_t klen = key ? esc_len(key) + 3 : 0; /* "key": */
    /* an opening bracket also reserves its closing one */
    const size_t need = (j->need_comma ? 1 : 0) + klen + vlen + (quote_val ? 2 : 0) + (open ? 2 : 0);
    if (!fits(j, need)) {
        j->overflow = true;
        return;
    }
    if (j->need_comma) {
        put(j, ",", 1);
    }
    if (key) {
        put(j, "\"", 1);
        j->len += json_escape(j->p + j->len, klen - 2, key);
        put(j, "\":", 2);
    }
    if (quote_val) {
        put(j, "\"", 1);
        j->len += json_escape(j->p + j->len, vlen + 1, val);
        put(j, "\"", 1);
    } else if (vlen) {
        put(j, val, vlen);
    }
    if (open) {
        put(j, open == 1 ? "{" : "[", 1);
        if (j->depth < 32) {
            j->arrays = (j->arrays & ~(1u << j->depth)) | ((open == 2 ? 1u : 0u) << j->depth);
        }
        j->depth++;
        j->need_comma = false;
    } else {
        j->need_comma = true;
    }
}

/* closes the innermost open level with its own bracket (after an overflow the caller's begin/end pairs no longer
 * match the levels that really opened - the document just closes sooner) */
static void close_(jbuf_t *j)
{
    if (j->depth == 0) {
        return;
    }
    j->depth--;
    const bool arr = j->depth < 32 && (j->arrays >> j->depth) & 1u;
    j->p[j->len++] = arr ? ']' : '}'; /* room was reserved */
    j->p[j->len] = '\0';
    j->need_comma = true;
}

void jb_obj_begin(jbuf_t *j, const char *key)
{
    emit(j, key, "", 0, false, 1);
}

void jb_obj_end(jbuf_t *j)
{
    close_(j);
}

void jb_arr_begin(jbuf_t *j, const char *key)
{
    emit(j, key, "", 0, false, 2);
}

void jb_arr_end(jbuf_t *j)
{
    close_(j);
}

void jb_str(jbuf_t *j, const char *key, const char *val)
{
    if (!val) {
        emit(j, key, "null", 4, false, 0);
        return;
    }
    emit(j, key, val, esc_len(val), true, 0);
}

void jb_int(jbuf_t *j, const char *key, long long v)
{
    char b[24];
    const int n = snprintf(b, sizeof(b), "%lld", v);
    emit(j, key, b, (size_t)n, false, 0);
}

void jb_num(jbuf_t *j, const char *key, double v, int decimals)
{
    if (!isfinite(v)) {
        emit(j, key, "null", 4, false, 0);
        return;
    }
    char b[40];
    const int n = snprintf(b, sizeof(b), "%.*f", decimals < 0 ? 0 : decimals > 9 ? 9 : decimals, v);
    if (n < 0 || n >= (int)sizeof(b)) {
        emit(j, key, "null", 4, false, 0);
        return;
    }
    emit(j, key, b, (size_t)n, false, 0);
}

void jb_bool(jbuf_t *j, const char *key, bool v)
{
    emit(j, key, v ? "true" : "false", v ? 4 : 5, false, 0);
}

/* ------------------------------------------------------------------ escaping */

/* length of a valid UTF-8 sequence starting at s (1..4), 0 if invalid */
static int utf8_len(const unsigned char *s)
{
    const unsigned char c = s[0];
    int n;
    if (c < 0x80) {
        return 1;
    } else if ((c & 0xE0) == 0xC0 && c >= 0xC2) {
        n = 2;
    } else if ((c & 0xF0) == 0xE0) {
        n = 3;
    } else if ((c & 0xF8) == 0xF0 && c <= 0xF4) {
        n = 4;
    } else {
        return 0;
    }
    for (int i = 1; i < n; i++) {
        if ((s[i] & 0xC0) != 0x80) {
            return 0;
        }
    }
    return n;
}

/* bytes json_escape needs for the whole of src (without the NUL) */
static size_t esc_len(const char *src)
{
    size_t n = 0;
    const unsigned char *s = (const unsigned char *)src;
    while (*s) {
        const unsigned char c = *s;
        if (c == '"' || c == '\\' || c == '\n' || c == '\r' || c == '\t') {
            n += 2;
            s++;
        } else if (c < 0x20 || c == 0x7F) {
            n += 6;
            s++;
        } else if (c < 0x80) {
            n++;
            s++;
        } else {
            const int a = utf8_len(s);
            n += a ? (size_t)a : 1;
            s += a ? a : 1;
        }
    }
    return n;
}

size_t json_escape(char *dst, size_t cap, const char *src)
{
    if (!cap) {
        return 0;
    }
    size_t w = 0;
    const unsigned char *s = (const unsigned char *)(src ? src : "");
    while (*s) {
        char tmp[8];
        size_t n;
        int adv = 1;
        const unsigned char c = *s;
        if (c == '"' || c == '\\') {
            tmp[0] = '\\';
            tmp[1] = (char)c;
            n = 2;
        } else if (c == '\n') {
            memcpy(tmp, "\\n", 2);
            n = 2;
        } else if (c == '\r') {
            memcpy(tmp, "\\r", 2);
            n = 2;
        } else if (c == '\t') {
            memcpy(tmp, "\\t", 2);
            n = 2;
        } else if (c < 0x20 || c == 0x7F) {
            snprintf(tmp, sizeof(tmp), "\\u%04x", c);
            n = 6;
        } else if (c < 0x80) {
            tmp[0] = (char)c;
            n = 1;
        } else {
            adv = utf8_len(s);
            if (adv == 0) {
                tmp[0] = '?';
                n = 1;
                adv = 1;
            } else {
                memcpy(tmp, s, (size_t)adv);
                n = (size_t)adv;
            }
        }
        if (w + n + 1 > cap) {
            break;
        }
        memcpy(dst + w, tmp, n);
        w += n;
        s += adv;
    }
    dst[w] = '\0';
    return w;
}

/* ------------------------------------------------------------------ URLs */

static int hexval(int c)
{
    if (c >= '0' && c <= '9') {
        return c - '0';
    }
    c = tolower(c);
    if (c >= 'a' && c <= 'f') {
        return c - 'a' + 10;
    }
    return -1;
}

size_t url_decode(char *s)
{
    char *r = s, *w = s;
    while (*r) {
        if (*r == '+') {
            *w++ = ' ';
            r++;
        } else if (*r == '%' && hexval((unsigned char)r[1]) >= 0 && hexval((unsigned char)r[2]) >= 0) {
            const int v = hexval((unsigned char)r[1]) * 16 + hexval((unsigned char)r[2]);
            if (v == 0) {
                r += 3; /* no NUL inside a value */
                continue;
            }
            *w++ = (char)v;
            r += 3;
        } else {
            *w++ = *r++;
        }
    }
    *w = '\0';
    return (size_t)(w - s);
}

bool query_get(const char *query, const char *key, char *out, size_t cap)
{
    if (!query || !key || !cap) {
        return false;
    }
    const size_t kl = strlen(key);
    const char *p = query;
    if (*p == '?') {
        p++;
    }
    while (*p) {
        const char *amp = strchr(p, '&');
        const size_t seg = amp ? (size_t)(amp - p) : strlen(p);
        const char *eq = memchr(p, '=', seg);
        const size_t nl = eq ? (size_t)(eq - p) : seg;
        if (nl == kl && !strncmp(p, key, kl)) {
            const char *v = eq ? eq + 1 : p + seg;
            size_t vl = eq ? seg - nl - 1 : 0;
            if (vl > cap - 1) {
                vl = cap - 1;
            }
            memcpy(out, v, vl);
            out[vl] = '\0';
            url_decode(out);
            return true;
        }
        if (!amp) {
            break;
        }
        p = amp + 1;
    }
    return false;
}

bool query_get_int(const char *query, const char *key, long *out)
{
    char b[24];
    if (!query_get(query, key, b, sizeof(b)) || !b[0]) {
        return false;
    }
    char *end;
    const long v = strtol(b, &end, 0);
    if (*end != '\0') {
        return false;
    }
    *out = v;
    return true;
}
