/*
 * Streaming parser for radio-browser.info's station list (see radiomap_parse.h).
 */
#include "radiomap_parse.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "radiomap.h"

enum {
    F_NONE = -1,
    F_NAME,
    F_URL,
    F_URLR,
    F_CC,
    F_COUNTRY,
    F_STATE,
    F_CODEC,
    F_UUID,
    F_KBPS,
    F_HLS,
    F_LAT,
    F_LON,
};

static int field_of(const char *k)
{
    static const char *const names[] = {"name", "url", "url_resolved", "countrycode", "country", "state", "codec",
                                        "stationuuid", "bitrate", "hls", "geo_lat", "geo_long"};
    for (int i = 0; i < (int)(sizeof(names) / sizeof(names[0])); i++) {
        if (!strcmp(k, names[i])) {
            return i;
        }
    }
    return F_NONE;
}

void rm_parser_init(rm_parser_t *p, rm_rec_cb cb, void *user)
{
    memset(p, 0, sizeof(*p));
    p->cb = cb;
    p->user = user;
    p->field = F_NONE;
}

void rm_parser_init_csv(rm_parser_t *p, rm_rec_cb cb, void *user)
{
    rm_parser_init(p, cb, user);
    p->csv = true;
    memset(p->colmap, F_NONE, sizeof(p->colmap));
}

/* append one byte of the string being read (strings we do not keep are only scanned) */
static void put(rm_parser_t *p, char c)
{
    if (!p->is_key && p->field == F_NONE) {
        return;
    }
    const int cap = p->is_key ? (int)sizeof(p->key) - 1 : (int)sizeof(p->buf) - 1;
    if (p->len < cap) {
        p->buf[p->len++] = c;
    } else {
        p->over = true;
    }
}

static void put_cp(rm_parser_t *p, uint32_t cp)
{
    if (cp < 0x80) {
        put(p, (char)cp);
    } else if (cp < 0x800) {
        put(p, (char)(0xC0 | cp >> 6));
        put(p, (char)(0x80 | (cp & 0x3F)));
    } else if (cp < 0x10000) {
        put(p, (char)(0xE0 | cp >> 12));
        put(p, (char)(0x80 | (cp >> 6 & 0x3F)));
        put(p, (char)(0x80 | (cp & 0x3F)));
    } else {
        put(p, (char)(0xF0 | cp >> 18));
        put(p, (char)(0x80 | (cp >> 12 & 0x3F)));
        put(p, (char)(0x80 | (cp >> 6 & 0x3F)));
        put(p, (char)(0x80 | (cp & 0x3F)));
    }
}

/* copy with leading / trailing white space removed, cut on a UTF-8 boundary */
static void copy_trim(char *dst, size_t cap, const char *src, int len)
{
    while (len > 0 && (unsigned char)*src <= ' ') {
        src++;
        len--;
    }
    while (len > 0 && (unsigned char)src[len - 1] <= ' ') {
        len--;
    }
    if ((size_t)len >= cap) {
        len = (int)cap - 1;
        while (len > 0 && ((unsigned char)src[len] & 0xC0) == 0x80) {
            len--; /* do not split a character */
        }
    }
    memcpy(dst, src, (size_t)len);
    dst[len] = 0;
}

static void end_string(rm_parser_t *p)
{
    p->buf[p->len] = 0;
    if (p->is_key) {
        const int k = p->len < (int)sizeof(p->key) - 1 ? p->len : (int)sizeof(p->key) - 1;
        memcpy(p->key, p->buf, (size_t)k);
        p->key[k] = 0;
        return;
    }
    rm_rec_t *r = &p->rec;
    switch (p->field) {
    case F_NAME:
        copy_trim(r->name, sizeof(r->name), p->buf, p->len);
        break;
    case F_URL:
        if (!p->over) {
            copy_trim(r->url, sizeof(r->url), p->buf, p->len);
        }
        break;
    case F_URLR:
        if (!p->over) {
            copy_trim(p->url_resolved, sizeof(p->url_resolved), p->buf, p->len);
        } else {
            p->url_resolved[0] = 1; /* the stream URL is too long; "url" is often only a playlist: drop it */
            p->url_resolved[1] = 0;
        }
        break;
    case F_CC:
        copy_trim(r->cc, sizeof(r->cc), p->buf, p->len);
        break;
    case F_COUNTRY:
        copy_trim(r->country, sizeof(r->country), p->buf, p->len);
        break;
    case F_STATE:
        copy_trim(r->region, sizeof(r->region), p->buf, p->len);
        break;
    case F_CODEC:
        copy_trim(r->codec, sizeof(r->codec), p->buf, p->len);
        break;
    case F_UUID:
        copy_trim(r->uuid, sizeof(r->uuid), p->buf, p->len);
        break;
    default:
        break;
    }
}

static void end_literal(rm_parser_t *p)
{
    p->buf[p->len] = 0;
    rm_rec_t *r = &p->rec;
    if (!strcmp(p->buf, "null")) {
        return;
    }
    switch (p->field) {
    case F_KBPS:
        r->kbps = atoi(p->buf);
        break;
    case F_HLS:
        r->hls = atoi(p->buf);
        break;
    case F_LAT:
        r->lat = strtod(p->buf, NULL);
        r->has_lat = true;
        break;
    case F_LON:
        r->lon = strtod(p->buf, NULL);
        r->has_lon = true;
        break;
    default:
        break;
    }
}

static void begin_object(rm_parser_t *p)
{
    memset(&p->rec, 0, sizeof(p->rec));
    p->url_resolved[0] = 0;
    p->want_key = true;
}

static void end_object(rm_parser_t *p)
{
    p->objects++;
    if (p->url_resolved[0] == 1) {
        p->rec.url[0] = 0;
    } else if (p->url_resolved[0]) {
        snprintf(p->rec.url, sizeof(p->rec.url), "%s", p->url_resolved);
    }
    if (p->cb) {
        p->cb(&p->rec, p->user);
    }
}

static void structural(rm_parser_t *p, char c)
{
    switch (c) {
    case '{':
        p->depth++;
        if (p->depth == 2) {
            begin_object(p);
        }
        break;
    case '[':
        p->depth++;
        break;
    case '}':
        if (p->depth == 2) {
            end_object(p);
        }
        p->depth--;
        break;
    case ']':
        p->depth--;
        break;
    case ':':
        p->want_key = false;
        break;
    case ',':
        if (p->depth == 2) {
            p->want_key = true;
        }
        break;
    case '"':
        p->st = 1;
        p->len = 0;
        p->over = false;
        p->is_key = p->depth == 2 && p->want_key;
        p->field = !p->is_key && p->depth == 2 ? field_of(p->key) : F_NONE;
        break;
    case ' ':
    case '\t':
    case '\r':
    case '\n':
        break;
    default: /* a number, true, false or null */
        p->st = 2;
        p->len = 0;
        p->over = false;
        p->is_key = false;
        p->field = p->depth == 2 ? field_of(p->key) : F_NONE;
        if (p->len < (int)sizeof(p->buf) - 1) {
            p->buf[p->len++] = c;
        }
        break;
    }
}

static bool literal_field(int f)
{
    return f == F_KBPS || f == F_HLS || f == F_LAT || f == F_LON;
}

/* CSV: the field just read */
static void csv_end_field(rm_parser_t *p)
{
    if (!p->header_done) {
        if (p->col < RM_CSV_COLS) {
            p->buf[p->len] = 0;
            p->colmap[p->col] = (int8_t)field_of(p->buf);
        }
    } else if (p->field != F_NONE) {
        if (literal_field(p->field)) {
            if (p->len) {
                end_literal(p);
            }
        } else {
            end_string(p);
        }
    }
    p->col++;
    p->len = 0;
    p->over = false;
    p->field = p->header_done && p->col < RM_CSV_COLS ? p->colmap[p->col] : F_NONE;
}

static void csv_end_row(rm_parser_t *p)
{
    if (p->col == 0 && p->len == 0 && !p->row_data) {
        return; /* an empty line */
    }
    csv_end_field(p);
    if (!p->header_done) {
        p->header_done = true;
    } else {
        end_object(p);
    }
    p->col = 0;
    p->row_data = false;
    begin_object(p);
    p->field = p->colmap[0];
}

/* a byte of a CSV field; the header row is kept whole (column names), other fields only when wanted */
static void csv_put(rm_parser_t *p, char c)
{
    p->row_data = true;
    if (!p->header_done) {
        if (p->len < (int)sizeof(p->key) - 1) {
            p->buf[p->len++] = c;
        }
        return;
    }
    if (p->field == F_NONE) {
        return;
    }
    if (c == '\n' || c == '\r' || c == '\t') {
        c = ' ';
    }
    if (p->len < (int)sizeof(p->buf) - 1) {
        p->buf[p->len++] = c;
    } else {
        p->over = true;
    }
}

static void csv_feed(rm_parser_t *p, const char *data, size_t n)
{
    for (size_t i = 0; i < n; i++) {
        const char c = data[i];
        if (p->inq) {
            if (p->qq) {
                p->qq = false;
                if (c == '"') {
                    csv_put(p, '"'); /* "" = a quote */
                    continue;
                }
                p->inq = false; /* the closing quote: c is read below */
            } else if (c == '"') {
                p->qq = true;
                continue;
            } else {
                csv_put(p, c);
                continue;
            }
        }
        if (c == '"') {
            p->inq = true;
            p->row_data = true;
        } else if (c == ',') {
            p->row_data = true;
            csv_end_field(p);
        } else if (c == '\n') {
            csv_end_row(p);
        } else if (c != '\r') {
            csv_put(p, c);
        }
    }
}

bool rm_parser_complete(const rm_parser_t *p)
{
    if (p->csv) {
        return p->header_done && !p->inq && !p->qq && p->col == 0 && !p->row_data;
    }
    return p->depth == 0 && p->st == 0;
}

void rm_parser_feed(rm_parser_t *p, const char *data, size_t n)
{
    if (p->csv) {
        csv_feed(p, data, n);
        return;
    }
    for (size_t i = 0; i < n; i++) {
        const char c = data[i];
        if (p->st == 1) {
            if (p->uni > 0) {
                const int v = c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10
                              : c >= 'A' && c <= 'F' ? c - 'A' + 10
                                                     : 0;
                p->ucp = p->ucp << 4 | (uint32_t)v;
                if (--p->uni == 0) {
                    const uint32_t cp = p->ucp;
                    if (cp >= 0xD800 && cp <= 0xDBFF) {
                        p->hi = cp; /* the low half follows */
                    } else if (cp >= 0xDC00 && cp <= 0xDFFF && p->hi) {
                        put_cp(p, 0x10000 + ((p->hi - 0xD800) << 10) + (cp - 0xDC00));
                        p->hi = 0;
                    } else {
                        p->hi = 0;
                        put_cp(p, cp ? cp : ' ');
                    }
                }
            } else if (p->esc) {
                p->esc = false;
                switch (c) {
                case 'u':
                    p->uni = 4;
                    p->ucp = 0;
                    break;
                case 'n':
                case 'r':
                case 't':
                case 'b':
                case 'f':
                    put(p, ' ');
                    break;
                default:
                    put(p, c); /* \" \\ \/ */
                    break;
                }
            } else if (c == '\\') {
                p->esc = true;
            } else if (c == '"') {
                p->st = 0;
                end_string(p);
            } else {
                put(p, c);
            }
            continue;
        }
        if (p->st == 2) {
            if (c == ',' || c == '}' || c == ']' || c == ' ' || c == '\n' || c == '\r' || c == '\t') {
                p->st = 0;
                end_literal(p);
                structural(p, c);
            } else if (p->len < (int)sizeof(p->buf) - 1) {
                p->buf[p->len++] = c;
            }
            continue;
        }
        structural(p, c);
    }
}

int rm_codec_of(const char *codec)
{
    if (!strcmp(codec, "MP3")) {
        return RM_CODEC_MP3;
    }
    if (!strcmp(codec, "AAC")) {
        return RM_CODEC_AAC;
    }
    if (!strcmp(codec, "AAC+")) {
        return RM_CODEC_AACP;
    }
    if (!strcmp(codec, "FLAC")) {
        return RM_CODEC_FLAC;
    }
    return 0;
}

static int hexv(char c)
{
    return c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : c >= 'A' && c <= 'F' ? c - 'A' + 10
                                                                                                       : -1;
}

bool rm_uuid_parse(const char *s, uint8_t out[16])
{
    int n = 0;
    for (; *s && n < 32; s++) {
        if (*s == '-') {
            continue;
        }
        const int v = hexv(*s);
        if (v < 0) {
            return false;
        }
        if (n & 1) {
            out[n / 2] |= (uint8_t)v;
        } else {
            out[n / 2] = (uint8_t)(v << 4);
        }
        n++;
    }
    return n == 32 && !*s;
}

void rm_uuid_format(const uint8_t in[16], char out[37])
{
    static const char hx[] = "0123456789abcdef";
    int o = 0;
    for (int i = 0; i < 16; i++) {
        if (i == 4 || i == 6 || i == 8 || i == 10) {
            out[o++] = '-';
        }
        out[o++] = hx[in[i] >> 4];
        out[o++] = hx[in[i] & 15];
    }
    out[o] = 0;
}

bool rm_rec_usable(const rm_rec_t *r)
{
    return rm_codec_of(r->codec) && !r->hls && r->has_lat && r->has_lon && r->lat >= -90.0 && r->lat <= 90.0 &&
           r->lon >= -180.0 && r->lon <= 180.0 && (!strncmp(r->url, "http://", 7) || !strncmp(r->url, "https://", 8));
}
