/*
 * Station directory of the radio map: every station with a map position from radio-browser.info, a free community
 * directory (https://www.radio-browser.info, data under its own terms; this firmware only reads it).
 *
 * The list (~25 000 stations, ~16 MB as CSV, not compressed by the server) is read over plain HTTP in pages of 2500,
 * most listened first, and parsed while it arrives, so stations appear on the map as they come; a page that breaks
 * off is fetched again from the next server. Kept: stations the player can play - MP3, AAC / AAC+ (ADTS)
 * and FLAC streams, not HLS - with name, stream URL, country, region, codec and bit rate (~4 MB of PSRAM). With a
 * microSD card the list is saved to /sdcard/sdr7b/radiomap.bin and read from there next time (Update fetches it
 * again). Playing a station tells radio-browser (GET /json/url/<uuid>), as its API asks of clients.
 *
 * One task ("radiomap", core 0, PSRAM stack) does the network and card work. Readers may use entries below
 * radiomap_count() while the list grows: entries are written before the count moves.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <time.h>

#ifdef __cplusplus
extern "C" {
#endif

enum { RM_CODEC_MP3 = 1, RM_CODEC_AAC, RM_CODEC_AACP, RM_CODEC_FLAC };

typedef struct {
    float x, y;            /* map position 0..1 (Web Mercator, worldmap.h) */
    uint32_t name, url;    /* offsets of the texts (radiomap_str) */
    uint32_t region;       /* state / region, "" when none */
    char cc[2];            /* ISO 3166-1 country code */
    uint16_t kbps;         /* 0 = unknown */
    uint8_t codec;         /* RM_CODEC_ */
    uint8_t uuid[16];      /* radio-browser station id */
} rm_station_t;

typedef enum { RM_IDLE = 0, RM_LOADING, RM_READY, RM_ERROR } rm_state_t;

typedef struct {
    rm_state_t state;
    int count;            /* stations kept */
    int seen;             /* stations in the directory so far */
    int countries;
    uint32_t kbytes;      /* downloaded */
    bool from_card;       /* the list came from the microSD card */
    time_t fetched;       /* when it was downloaded (0 = clock not set then) */
    char error[80];
} rm_status_t;

/** Load the list: from the card if saved there (unless refresh), else from the internet. Returns at once. */
void radiomap_start(bool refresh);
void radiomap_get_status(rm_status_t *out);
int radiomap_count(void);
const rm_station_t *radiomap_station(int i);
const char *radiomap_str(uint32_t off);
/** Country name for a code ("TR" -> "Turkey" as the directory spells it), or the code. */
const char *radiomap_country(const char cc[2]);
const char *radiomap_codec_name(uint8_t codec);
/** Count a play at radio-browser (in the background). */
void radiomap_click(int i);
/** Test: download url (and parse it), print the speed. Blocks the caller. */
void radiomap_speedtest(const char *url, bool parse);
void radiomap_speedtest_task(const char *url, bool parse, int prio, int core);

#ifdef __cplusplus
}
#endif
