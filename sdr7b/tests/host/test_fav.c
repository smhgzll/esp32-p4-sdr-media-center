/*
 * Host tests of the favourites store (main/fav_store.c): add / dedupe / move between lists, order, delete, move,
 * lists, next/previous, sanitize, songs (dedupe, trim, cap), text cleaning with UTF-8.
 *
 * cc -O2 -Wall -I ../../main test_fav.c ../../main/fav_store.c -o test_fav && ./test_fav
 */
#include <stdio.h>
#include <string.h>

#include "fav_store.h"

static int g_fail, g_pass;

#define CHECK(cond, ...)                                                                            \
    do {                                                                                            \
        if (cond) {                                                                                 \
            g_pass++;                                                                               \
        } else {                                                                                    \
            g_fail++;                                                                               \
            printf("  FAIL %s:%d: ", __FILE__, __LINE__);                                           \
            printf(__VA_ARGS__);                                                                    \
            printf("\n");                                                                           \
        }                                                                                           \
    } while (0)

static fav_station_t radio(uint32_t hz, int mode, int list, const char *name)
{
    fav_station_t s;
    memset(&s, 0, sizeof(s));
    s.kind = FAV_RADIO;
    s.hz = hz;
    s.mode = (uint8_t)mode;
    s.list = (uint8_t)list;
    snprintf(s.name, sizeof(s.name), "%s", name);
    return s;
}

static fav_station_t dab(uint32_t sid, int ch, int list, const char *name)
{
    fav_station_t s;
    memset(&s, 0, sizeof(s));
    s.kind = FAV_DAB;
    s.sid = sid;
    s.dab_ch = (uint8_t)ch;
    s.list = (uint8_t)list;
    snprintf(s.name, sizeof(s.name), "%s", name);
    return s;
}

static void test_add_find(void)
{
    fav_stations_t f;
    fav_stations_init(&f);
    CHECK(f.n == 0 && !strcmp(f.lists[0], "Favourites") && fav_list_count(&f) == 1, "init");
    fav_station_t a = radio(100500000, 0, 0, "Radyo 1");
    CHECK(fav_add(&f, &a) == 0 && f.n == 1, "add");
    fav_station_t a2 = radio(100500400, 0, 0, "");
    CHECK(fav_add(&f, &a2) == 0 && f.n == 1 && !strcmp(f.s[0].name, "Radyo 1"), "same station (400 Hz off) not twice, "
                                                                               "name kept");
    fav_station_t a3 = radio(100500000, 1, 0, "NFM");
    CHECK(fav_add(&f, &a3) == 1 && f.n == 2, "other mode = other station");
    fav_station_t a4 = radio(100501000, 0, 0, "1 kHz off");
    CHECK(fav_add(&f, &a4) == 2, "1 kHz off is another station");
    fav_station_t d = dab(0xF201, 12, 0, "TRT FM");
    CHECK(fav_add(&f, &d) == 3, "DAB");
    fav_station_t d2 = dab(0xF201, 20, 0, "renamed");
    CHECK(fav_add(&f, &d2) == 3 && !strcmp(f.s[3].name, "renamed"), "DAB same sid -> renamed");
    CHECK(fav_find(&f, &d) == 3 && fav_find(&f, &a2) == 0, "find");
    fav_station_t bad = radio(0, 0, 0, "x");
    CHECK(fav_add(&f, &bad) == -1, "0 Hz refused");
    fav_station_t bad2 = dab(0, 1, 0, "x");
    CHECK(fav_add(&f, &bad2) == -1, "sid 0 refused");
    fav_station_t bad3 = radio(1000, 0, 3, "x");
    CHECK(fav_add(&f, &bad3) == -1, "unused list refused");

    for (int i = 0; i < FAV_MAX_STATIONS + 5; i++) {
        fav_station_t s = radio(50000000 + i * 100000, 2, 0, "fill");
        fav_add(&f, &s);
    }
    CHECK(f.n == FAV_MAX_STATIONS, "capped at %d", FAV_MAX_STATIONS);
    fav_station_t more = radio(30000000, 2, 0, "more");
    CHECK(fav_add(&f, &more) == -1, "full");
    fav_station_t again = radio(100500000, 0, 0, "again");
    CHECK(fav_add(&f, &again) == 0, "existing still found when full");
}

static void test_lists(void)
{
    fav_stations_t f;
    fav_stations_init(&f);
    CHECK(fav_list_add(&f, "  Rock  ") == 1 && !strcmp(f.lists[1], "Rock"), "list add, trimmed");
    CHECK(fav_list_add(&f, "Rock") == 1, "existing list");
    CHECK(fav_list_add(&f, "") == -1 && fav_list_add(&f, "   ") == -1, "empty name");
    CHECK(fav_list_add(&f, "News") == 2 && fav_list_count(&f) == 3, "third list");
    fav_station_t a = radio(90000000, 0, 0, "A"), b = radio(91000000, 0, 1, "B"), c = radio(92000000, 0, 0, "C"),
                  d = radio(93000000, 0, 1, "D"), e = radio(94000000, 0, 2, "E");
    fav_add(&f, &a);
    fav_add(&f, &b);
    fav_add(&f, &c); /* goes after A */
    fav_add(&f, &d); /* goes after B */
    fav_add(&f, &e);
    CHECK(f.n == 5 && !strcmp(f.s[0].name, "A") && !strcmp(f.s[1].name, "C") && !strcmp(f.s[2].name, "B") &&
              !strcmp(f.s[3].name, "D") && !strcmp(f.s[4].name, "E"),
          "grouped by list: %s %s %s %s %s", f.s[0].name, f.s[1].name, f.s[2].name, f.s[3].name, f.s[4].name);
    /* move A to Rock */
    fav_station_t a_rock = radio(90000000, 0, 1, "");
    int i = fav_add(&f, &a_rock);
    CHECK(i >= 0 && f.s[i].list == 1 && !strcmp(f.s[i].name, "A") && f.n == 5, "moved to another list, name kept");
    CHECK(fav_next(&f, 1, -1, 1) >= 0 && !strcmp(f.s[fav_next(&f, 1, -1, 1)].name, "B"), "first of Rock");
    /* next / previous with wrap */
    const int ib = fav_find(&f, &b), id = fav_find(&f, &d), ia = fav_find(&f, &a);
    CHECK(fav_next(&f, 1, ib, 1) == id && fav_next(&f, 1, id, 1) == ia && fav_next(&f, 1, ia, 1) == ib, "next wraps");
    CHECK(fav_next(&f, 1, ib, -1) == ia, "previous wraps");
    CHECK(fav_next(&f, 5, -1, 1) == -1, "empty list");
    /* move within list */
    CHECK(fav_move(&f, id, -1) && fav_find(&f, &d) == ib && fav_find(&f, &b) == id, "move up swaps within the list");
    CHECK(!fav_move(&f, fav_find(&f, &d), -1), "first of its list cannot go up");
    CHECK(fav_rename(&f, 0, "  New name ") && !strcmp(f.s[0].name, "New name"), "rename");
    CHECK(!fav_rename(&f, 0, " "), "empty rename refused");
    /* delete Rock: its stations go to list 0 and lists stay grouped */
    CHECK(fav_list_del(&f, 1) && f.lists[1][0] == '\0' && fav_list_count(&f) == 2, "list deleted");
    int grouped = 1;
    for (uint32_t k = 1; k < f.n; k++) {
        if (f.s[k].list < f.s[k - 1].list) {
            grouped = 0;
        }
    }
    CHECK(grouped && f.n == 5 && f.s[f.n - 1].list == 2, "stations kept, grouped by list");
    CHECK(!fav_list_del(&f, 0), "list 0 stays");
    CHECK(fav_list_rename(&f, 0, "Mine") && !strcmp(f.lists[0], "Mine"), "rename list");
    CHECK(fav_del(&f, 0) && f.n == 4 && !fav_del(&f, 10), "delete station");
}

static void test_sanitize(void)
{
    fav_stations_t f;
    memset(&f, 0x55, sizeof(f));
    CHECK(!fav_stations_sanitize(&f) && f.n == 0 && fav_list_count(&f) == 1, "garbage reset");
    fav_stations_init(&f);
    fav_list_add(&f, "X");
    fav_station_t a = radio(90000000, 0, 1, "A"), b = radio(91000000, 0, 0, "B");
    fav_add(&f, &a);
    fav_add(&f, &b);
    f.s[1].kind = 9; /* broken entry */
    memset(f.lists[1], 0, sizeof(f.lists[1])); /* list gone */
    memset(f.s[0].name, 'n', sizeof(f.s[0].name));
    CHECK(fav_stations_sanitize(&f) && f.n == 1 && f.s[0].list == 0 && strlen(f.s[0].name) == FAV_NAME_LEN - 1,
          "bad entry dropped, orphan to list 0, name terminated");
}

static void test_songs(void)
{
    fav_songs_t s;
    fav_songs_init(&s);
    CHECK(fav_song_add(&s, "  Artist - Title \r\n", "Radyo 1", 1700000000), "add");
    CHECK(!strcmp(s.s[0].text, "Artist - Title") && !strcmp(s.s[0].station, "Radyo 1") && s.s[0].when == 1700000000,
          "trimmed: '%s'", s.s[0].text);
    CHECK(!fav_song_add(&s, "Artist - Title", "x", 1), "same as newest refused");
    CHECK(!fav_song_add(&s, "   ", "x", 1) && !fav_song_add(&s, NULL, "x", 1), "empty refused");
    CHECK(fav_song_add(&s, "Second", "", 0) && s.n == 2 && !strcmp(s.s[0].text, "Second"), "newest first");
    for (int i = 0; i < FAV_MAX_SONGS + 10; i++) {
        char t[16];
        snprintf(t, sizeof(t), "song %d", i);
        fav_song_add(&s, t, "", (uint32_t)i);
    }
    CHECK(s.n == FAV_MAX_SONGS, "capped");
    char last[16];
    snprintf(last, sizeof(last), "song %d", FAV_MAX_SONGS + 9);
    CHECK(!strcmp(s.s[0].text, last), "newest kept: %s", s.s[0].text);
    CHECK(fav_song_del(&s, 0) && s.n == FAV_MAX_SONGS - 1 && !fav_song_del(&s, 99), "delete");
    fav_songs_t g;
    memset(&g, 0x33, sizeof(g));
    CHECK(!fav_songs_sanitize(&g) && g.n == 0, "garbage reset");
}

static void test_clean(void)
{
    char b[8];
    fav_clean_text(b, sizeof(b), "\t  ab\x01" "c  ");
    CHECK(!strcmp(b, "ab c"), "control chars / trim: '%s'", b);
    fav_clean_text(b, sizeof(b), "abcdefghij");
    CHECK(!strcmp(b, "abcdefg"), "cut: '%s'", b);
    /* "abcde" + 'ş' (2 bytes) + 'x' needs 9: the cut must not split ş */
    fav_clean_text(b, sizeof(b), "abcdef\xc5\x9fx");
    CHECK(!strcmp(b, "abcdef"), "UTF-8 not split: '%s'", b);
    fav_clean_text(b, sizeof(b), "abcde\xc5\x9fx");
    CHECK(!strcmp(b, "abcde\xc5\x9f"), "complete UTF-8 kept: '%s'", b);
    fav_clean_text(b, sizeof(b), "ab\xe2\x82\xac" "cdef");
    CHECK(!strcmp(b, "ab\xe2\x82\xac" "cd"), "3-byte kept: '%s'", b);
    fav_clean_text(b, sizeof(b), "abcd\xe2\x82\xac");
    CHECK(!strcmp(b, "abcd\xe2\x82\xac"), "exact fit: '%s'", b);
    fav_clean_text(b, sizeof(b), "abcde\xe2\x82\xac");
    CHECK(!strcmp(b, "abcde"), "3-byte not split: '%s'", b);
    fav_clean_text(b, sizeof(b), NULL);
    CHECK(b[0] == '\0', "NULL");
    fav_clean_text(b, sizeof(b), "");
    CHECK(b[0] == '\0', "empty");
}

int main(void)
{
    test_add_find();
    test_lists();
    test_sanitize();
    test_songs();
    test_clean();
    printf("%s: %d passed, %d failed\n", g_fail ? "FAIL" : "OK", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
