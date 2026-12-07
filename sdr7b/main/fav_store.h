/*
 * Favourites without ESP-IDF dependencies (host-tested, tests/host/test_fav.c): stations in named lists and
 * saved songs ("now playing" texts). fav.c keeps one instance in NVS.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FAV_MAX_STATIONS 40
#define FAV_MAX_LISTS 6
#define FAV_MAX_SONGS 50
#define FAV_NAME_LEN 24
#define FAV_LIST_NAME_LEN 20
#define FAV_SONG_LEN 80

typedef enum {
    FAV_RADIO = 1, /* the receiver: frequency + demodulator */
    FAV_DAB = 2,   /* DAB+ service: channel + service id */
} fav_kind_t;

typedef struct {
    uint8_t kind;   /* fav_kind_t */
    uint8_t mode;   /* demod_mode_t (FAV_RADIO) */
    uint8_t list;   /* 0..FAV_MAX_LISTS-1 */
    uint8_t dab_ch; /* channel index (FAV_DAB) */
    uint32_t hz;    /* FAV_RADIO */
    uint32_t sid;   /* FAV_DAB */
    char name[FAV_NAME_LEN];
} fav_station_t;

typedef struct {
    uint32_t when; /* Unix time, 0 = unknown */
    char text[FAV_SONG_LEN];
    char station[FAV_NAME_LEN];
} fav_song_t;

#define FAV_STATIONS_MAGIC 0x46535431u /* "FST1" */
typedef struct {
    uint32_t magic;
    uint32_t n;
    char lists[FAV_MAX_LISTS][FAV_LIST_NAME_LEN]; /* "" = unused (list 0 always exists) */
    fav_station_t s[FAV_MAX_STATIONS];
} fav_stations_t;

#define FAV_SONGS_MAGIC 0x46534731u /* "FSG1" */
typedef struct {
    uint32_t magic;
    uint32_t n; /* newest first */
    fav_song_t s[FAV_MAX_SONGS];
} fav_songs_t;

void fav_stations_init(fav_stations_t *f);
/** Fix a loaded blob (bad magic -> empty; bad entries dropped; strings terminated). false if it was reset. */
bool fav_stations_sanitize(fav_stations_t *f);
/** The same station (radio: same mode, within 500 Hz; DAB: same service id). */
bool fav_same(const fav_station_t *a, const fav_station_t *b);
/** Index of the same station in any list, -1 if none. */
int fav_find(const fav_stations_t *f, const fav_station_t *st);
/** Add at the end of its list's entries (already there: renamed / moved to that list). Returns the index or -1
 * (full / invalid). */
int fav_add(fav_stations_t *f, const fav_station_t *st);
bool fav_del(fav_stations_t *f, int idx);
/** Move an entry one place up (dir -1) or down (+1) within the stations of its list. */
bool fav_move(fav_stations_t *f, int idx, int dir);
bool fav_rename(fav_stations_t *f, int idx, const char *name);
/** Lists: count of used ones; add returns the new index or -1; delete moves its stations to list 0. */
int fav_list_count(const fav_stations_t *f);
int fav_list_add(fav_stations_t *f, const char *name);
bool fav_list_del(fav_stations_t *f, int list);
bool fav_list_rename(fav_stations_t *f, int list, const char *name);
/** Next / previous station of a list after idx (wraps), -1 if the list is empty. */
int fav_next(const fav_stations_t *f, int list, int idx, int dir);

void fav_songs_init(fav_songs_t *s);
bool fav_songs_sanitize(fav_songs_t *s);
/** Save a song at the front (text trimmed; empty or the same as the newest -> false). Full: the oldest drops. */
bool fav_song_add(fav_songs_t *s, const char *text, const char *station, uint32_t when);
bool fav_song_del(fav_songs_t *s, int idx);

/** Copy with trailing / leading spaces removed and control characters replaced by spaces. */
void fav_clean_text(char *dst, size_t cap, const char *src);

#ifdef __cplusplus
}
#endif
