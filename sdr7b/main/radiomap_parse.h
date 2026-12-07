/*
 * Streaming parser for radio-browser.info's station list: a JSON array of flat objects, or the same list as CSV
 * (RFC 4180, a header row; about half the bytes of the JSON). It takes the body in pieces of any size and calls back
 * once per station with the fields the radio map needs; it keeps no more than one station. Plain C, no ESP-IDF:
 * host-tested with a real list (tests/host/test_radiomap.c).
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RM_NAME_MAX 100 /* bytes kept of a name (cut on a UTF-8 boundary) */
#define RM_URL_MAX  300 /* longer URLs are dropped (a cut URL would not work) */

typedef struct {
    char name[RM_NAME_MAX + 1];
    char url[RM_URL_MAX + 1];      /* url_resolved, else url */
    char cc[3];
    char country[64], region[64];  /* country, state */
    char codec[16];
    char uuid[40];                 /* stationuuid */
    double lat, lon;
    int kbps, hls;
    bool has_lat, has_lon;
} rm_rec_t;

typedef void (*rm_rec_cb)(const rm_rec_t *r, void *user);

#define RM_CSV_COLS 64

typedef struct {
    rm_rec_cb cb;
    void *user;
    bool csv;
    /* CSV: column -> field, header row read, column, in quotes, quote seen in quotes, row has data */
    int8_t colmap[RM_CSV_COLS];
    bool header_done, inq, qq, row_data;
    int col;
    int depth;
    int st;               /* 0 between tokens, 1 in a string, 2 in a number / literal */
    bool esc, want_key, is_key, over;
    int uni;              /* \uXXXX: hex digits still expected */
    uint32_t ucp, hi;     /* code point being read, pending high surrogate */
    int field;            /* where the string or literal goes (-1 nowhere) */
    char key[24];
    char buf[RM_URL_MAX + 2];
    int len;
    char url_resolved[RM_URL_MAX + 1];
    rm_rec_t rec;
    int objects;          /* stations seen */
} rm_parser_t;

void rm_parser_init(rm_parser_t *p, rm_rec_cb cb, void *user);
/** The same for the CSV form of the list (first row: column names). */
void rm_parser_init_csv(rm_parser_t *p, rm_rec_cb cb, void *user);
void rm_parser_feed(rm_parser_t *p, const char *data, size_t len);
/** true = the body ended where a list may end (JSON: the array closed; CSV: at the end of a row). */
bool rm_parser_complete(const rm_parser_t *p);

/** RM_CODEC_ value (radiomap.h) for a codec name; 0 = the player cannot play it. */
int rm_codec_of(const char *codec);
/** "d1a54d2e-623e-4970-ab11-35f7b56c5ec3" -> 16 bytes. false = not a UUID. */
bool rm_uuid_parse(const char *s, uint8_t out[16]);
void rm_uuid_format(const uint8_t in[16], char out[37]);
/** A station the radio map keeps: playable codec, not HLS, a position, an http(s) URL. */
bool rm_rec_usable(const rm_rec_t *r);

#ifdef __cplusplus
}
#endif
