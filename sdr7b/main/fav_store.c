#include "fav_store.h"

#include <stdlib.h>
#include <string.h>

void fav_clean_text(char *dst, size_t cap, const char *src)
{
    if (!cap) {
        return;
    }
    if (!src) {
        dst[0] = '\0';
        return;
    }
    while (*src == ' ' || (unsigned char)*src < 0x20) {
        if (!*src) {
            break;
        }
        src++;
    }
    size_t n = 0;
    while (src[n] && n + 1 < cap) {
        const unsigned char c = (unsigned char)src[n];
        dst[n] = (c < 0x20 || c == 0x7F) ? ' ' : (char)c;
        n++;
    }
    /* do not cut a UTF-8 character */
    if (src[n] && n > 0) {
        size_t k = n;
        while (k > 0 && ((unsigned char)dst[k - 1] & 0xC0) == 0x80) {
            k--;
        }
        if (k > 0 && ((unsigned char)dst[k - 1] & 0x80)) {
            /* dst[k-1] starts a multi-byte character: complete? */
            const unsigned char lead = (unsigned char)dst[k - 1];
            const size_t want = (lead & 0xE0) == 0xC0 ? 2 : (lead & 0xF0) == 0xE0 ? 3 : (lead & 0xF8) == 0xF0 ? 4 : 1;
            if (n - (k - 1) < want) {
                n = k - 1;
            }
        }
    }
    while (n > 0 && dst[n - 1] == ' ') {
        n--;
    }
    dst[n] = '\0';
}

/* ------------------------------------------------------------------ stations */

void fav_stations_init(fav_stations_t *f)
{
    memset(f, 0, sizeof(*f));
    f->magic = FAV_STATIONS_MAGIC;
    strcpy(f->lists[0], "Favourites");
}

static bool station_ok(const fav_station_t *s)
{
    if (s->list >= FAV_MAX_LISTS) {
        return false;
    }
    if (s->kind == FAV_RADIO) {
        return s->hz > 0 && s->mode < 8;
    }
    if (s->kind == FAV_DAB) {
        return s->sid != 0 && s->dab_ch < 64;
    }
    return false;
}

bool fav_stations_sanitize(fav_stations_t *f)
{
    if (f->magic != FAV_STATIONS_MAGIC || f->n > FAV_MAX_STATIONS) {
        fav_stations_init(f);
        return false;
    }
    for (int i = 0; i < FAV_MAX_LISTS; i++) {
        f->lists[i][FAV_LIST_NAME_LEN - 1] = '\0';
    }
    if (!f->lists[0][0]) {
        strcpy(f->lists[0], "Favourites");
    }
    uint32_t w = 0;
    for (uint32_t i = 0; i < f->n; i++) {
        fav_station_t *s = &f->s[i];
        s->name[FAV_NAME_LEN - 1] = '\0';
        if (!station_ok(s)) {
            continue;
        }
        if (!f->lists[s->list][0]) {
            s->list = 0; /* its list is gone */
        }
        f->s[w++] = *s;
    }
    memset(&f->s[w], 0, (FAV_MAX_STATIONS - w) * sizeof(fav_station_t));
    f->n = w;
    return true;
}

bool fav_same(const fav_station_t *a, const fav_station_t *b)
{
    if (a->kind != b->kind) {
        return false;
    }
    if (a->kind == FAV_DAB) {
        return a->sid == b->sid;
    }
    const uint32_t d = a->hz > b->hz ? a->hz - b->hz : b->hz - a->hz;
    return a->mode == b->mode && d <= 500;
}

int fav_find(const fav_stations_t *f, const fav_station_t *st)
{
    for (uint32_t i = 0; i < f->n; i++) {
        if (fav_same(&f->s[i], st)) {
            return (int)i;
        }
    }
    return -1;
}

/* insert after the last entry of the same list (keeps a list's entries in their order) */
static int insert_pos(const fav_stations_t *f, uint8_t list)
{
    int pos = (int)f->n;
    for (int i = (int)f->n - 1; i >= 0; i--) {
        if (f->s[i].list == list) {
            return i + 1;
        }
    }
    return pos;
}

int fav_add(fav_stations_t *f, const fav_station_t *st)
{
    if (!station_ok(st) || !f->lists[st->list][0]) {
        return -1;
    }
    fav_station_t e = *st;
    fav_clean_text(e.name, sizeof(e.name), st->name);
    const int have = fav_find(f, &e);
    if (have >= 0) {
        if (e.name[0]) {
            memcpy(f->s[have].name, e.name, sizeof(e.name));
        }
        if (f->s[have].list == e.list) {
            return have;
        }
        fav_station_t keep = f->s[have];
        keep.list = e.list;
        fav_del(f, have);
        e = keep;
    }
    if (f->n >= FAV_MAX_STATIONS) {
        return -1;
    }
    const int pos = insert_pos(f, e.list);
    memmove(&f->s[pos + 1], &f->s[pos], (f->n - (uint32_t)pos) * sizeof(fav_station_t));
    f->s[pos] = e;
    f->n++;
    return pos;
}

bool fav_del(fav_stations_t *f, int idx)
{
    if (idx < 0 || (uint32_t)idx >= f->n) {
        return false;
    }
    memmove(&f->s[idx], &f->s[idx + 1], (f->n - (uint32_t)idx - 1) * sizeof(fav_station_t));
    f->n--;
    memset(&f->s[f->n], 0, sizeof(fav_station_t));
    return true;
}

bool fav_move(fav_stations_t *f, int idx, int dir)
{
    if (idx < 0 || (uint32_t)idx >= f->n || (dir != -1 && dir != 1)) {
        return false;
    }
    const uint8_t list = f->s[idx].list;
    for (int j = idx + dir; j >= 0 && (uint32_t)j < f->n; j += dir) {
        if (f->s[j].list == list) {
            fav_station_t t = f->s[idx];
            f->s[idx] = f->s[j];
            f->s[j] = t;
            return true;
        }
    }
    return false;
}

bool fav_rename(fav_stations_t *f, int idx, const char *name)
{
    if (idx < 0 || (uint32_t)idx >= f->n) {
        return false;
    }
    char n[FAV_NAME_LEN];
    fav_clean_text(n, sizeof(n), name);
    if (!n[0]) {
        return false;
    }
    memcpy(f->s[idx].name, n, sizeof(n));
    return true;
}

int fav_list_count(const fav_stations_t *f)
{
    int n = 0;
    for (int i = 0; i < FAV_MAX_LISTS; i++) {
        n += f->lists[i][0] != '\0';
    }
    return n;
}

int fav_list_add(fav_stations_t *f, const char *name)
{
    char n[FAV_LIST_NAME_LEN];
    fav_clean_text(n, sizeof(n), name);
    if (!n[0]) {
        return -1;
    }
    for (int i = 0; i < FAV_MAX_LISTS; i++) {
        if (!strcmp(f->lists[i], n)) {
            return i; /* exists */
        }
    }
    for (int i = 1; i < FAV_MAX_LISTS; i++) {
        if (!f->lists[i][0]) {
            memcpy(f->lists[i], n, sizeof(n));
            return i;
        }
    }
    return -1;
}

bool fav_list_del(fav_stations_t *f, int list)
{
    if (list <= 0 || list >= FAV_MAX_LISTS || !f->lists[list][0]) {
        return false; /* list 0 stays */
    }
    for (uint32_t i = 0; i < f->n; i++) {
        if (f->s[i].list == list) {
            f->s[i].list = 0;
        }
    }
    memset(f->lists[list], 0, sizeof(f->lists[list]));
    /* keep each list's stations together: stable re-order by list */
    for (uint32_t i = 1; i < f->n; i++) {
        fav_station_t t = f->s[i];
        int j = (int)i - 1;
        while (j >= 0 && f->s[j].list > t.list) {
            f->s[j + 1] = f->s[j];
            j--;
        }
        f->s[j + 1] = t;
    }
    return true;
}

bool fav_list_rename(fav_stations_t *f, int list, const char *name)
{
    if (list < 0 || list >= FAV_MAX_LISTS || !f->lists[list][0]) {
        return false;
    }
    char n[FAV_LIST_NAME_LEN];
    fav_clean_text(n, sizeof(n), name);
    if (!n[0]) {
        return false;
    }
    memcpy(f->lists[list], n, sizeof(n));
    return true;
}

int fav_next(const fav_stations_t *f, int list, int idx, int dir)
{
    const int n = (int)f->n;
    if (n == 0 || (dir != 1 && dir != -1)) {
        return -1;
    }
    int start = idx;
    if (start < 0 || start >= n) {
        start = dir > 0 ? -1 : n;
    }
    for (int k = 1; k <= n; k++) {
        int j = ((start + dir * k) % n + n) % n;
        if (f->s[j].list == list) {
            return j;
        }
    }
    return -1;
}

/* ------------------------------------------------------------------ songs */

void fav_songs_init(fav_songs_t *s)
{
    memset(s, 0, sizeof(*s));
    s->magic = FAV_SONGS_MAGIC;
}

bool fav_songs_sanitize(fav_songs_t *s)
{
    if (s->magic != FAV_SONGS_MAGIC || s->n > FAV_MAX_SONGS) {
        fav_songs_init(s);
        return false;
    }
    uint32_t w = 0;
    for (uint32_t i = 0; i < s->n; i++) {
        s->s[i].text[FAV_SONG_LEN - 1] = '\0';
        s->s[i].station[FAV_NAME_LEN - 1] = '\0';
        if (s->s[i].text[0]) {
            s->s[w++] = s->s[i];
        }
    }
    memset(&s->s[w], 0, (FAV_MAX_SONGS - w) * sizeof(fav_song_t));
    s->n = w;
    return true;
}

bool fav_song_add(fav_songs_t *s, const char *text, const char *station, uint32_t when)
{
    fav_song_t e;
    memset(&e, 0, sizeof(e));
    fav_clean_text(e.text, sizeof(e.text), text);
    if (!e.text[0]) {
        return false;
    }
    if (s->n > 0 && !strcmp(s->s[0].text, e.text)) {
        return false; /* saved a moment ago */
    }
    fav_clean_text(e.station, sizeof(e.station), station);
    e.when = when;
    const uint32_t keep = s->n < FAV_MAX_SONGS ? s->n : FAV_MAX_SONGS - 1;
    memmove(&s->s[1], &s->s[0], keep * sizeof(fav_song_t));
    s->s[0] = e;
    s->n = keep + 1;
    return true;
}

bool fav_song_del(fav_songs_t *s, int idx)
{
    if (idx < 0 || (uint32_t)idx >= s->n) {
        return false;
    }
    memmove(&s->s[idx], &s->s[idx + 1], (s->n - (uint32_t)idx - 1) * sizeof(fav_song_t));
    s->n--;
    memset(&s->s[s->n], 0, sizeof(fav_song_t));
    return true;
}
