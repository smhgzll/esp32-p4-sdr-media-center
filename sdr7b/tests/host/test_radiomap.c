/*
 * Host tests of the radio map's station list parser (main/radiomap_parse.c): escapes (\uXXXX, surrogate pairs,
 * \" \\ \/), trimming and cutting names on a UTF-8 boundary, url_resolved before url, over-long URLs dropped, null
 * values, nested values ignored, the same result whatever the piece sizes are, codec / HLS / position / URL filter,
 * UUID parse and format; the CSV form: quoting ("" in quotes, commas and line breaks in quotes), columns found by the
 * header row, empty numbers, piece sizes, where a body may end. Given a saved list (curl ".../json/stations/search?
 * has_geo_info=true&hidebroken=true&order=clickcount&reverse=true&limit=100000"), it also parses that in random pieces
 * and prints the counts; given the same page as JSON and as CSV (.../json/... and .../csv/...&limit=1000), it checks
 * that both give the same stations.
 *
 * cc -O2 -Wall -I ../../main test_radiomap.c ../../main/radiomap_parse.c &&
 *     ./a.out [stations.json [page.json page.csv]]
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "radiomap.h"
#include "radiomap_parse.h"

static int s_fail, s_pass;

#define CHECK(c, ...)                                                                                                  \
    do {                                                                                                               \
        if (c) {                                                                                                       \
            s_pass++;                                                                                                  \
        } else {                                                                                                       \
            s_fail++;                                                                                                  \
            printf("FAIL %s:%d: ", __FILE__, __LINE__);                                                                \
            printf(__VA_ARGS__);                                                                                       \
            printf("\n");                                                                                              \
        }                                                                                                              \
    } while (0)

#define MAXREC 8
static rm_rec_t s_rec[MAXREC];
static int s_n;

static void keep(const rm_rec_t *r, void *u)
{
    (void)u;
    if (s_n < MAXREC) {
        s_rec[s_n] = *r;
    }
    s_n++;
}

static void count_usable(const rm_rec_t *r, void *user)
{
    if (rm_rec_usable(r)) {
        (*(int *)user)++;
    }
}

static rm_parser_t s_last;

static void parse_any(const char *json, size_t piece, bool csv)
{
    rm_parser_t p;
    if (csv) {
        rm_parser_init_csv(&p, keep, NULL);
    } else {
        rm_parser_init(&p, keep, NULL);
    }
    s_n = 0;
    const size_t n = strlen(json);
    for (size_t o = 0; o < n; o += piece) {
        rm_parser_feed(&p, json + o, o + piece <= n ? piece : n - o);
    }
    s_last = p;
}

static void parse(const char *json, size_t piece)
{
    parse_any(json, piece, false);
}

static char *load(const char *path, long *len)
{
    FILE *f = fopen(path, "rb");
    if (!f) {
        perror(path);
        exit(2);
    }
    fseek(f, 0, SEEK_END);
    *len = ftell(f);
    fseek(f, 0, SEEK_SET);
    char *d = malloc((size_t)*len + 1);
    if (!d || fread(d, 1, (size_t)*len, f) != (size_t)*len) {
        exit(2);
    }
    d[*len] = 0;
    fclose(f);
    return d;
}

/* every record of a body, in order */
static rm_rec_t *s_all;
static int s_nall, s_capall;

static void keep_all(const rm_rec_t *r, void *u)
{
    (void)u;
    if (s_nall == s_capall) {
        s_capall = s_capall ? s_capall * 2 : 1024;
        s_all = realloc(s_all, sizeof(rm_rec_t) * (size_t)s_capall);
    }
    s_all[s_nall++] = *r;
}

static int all_of(const char *d, long len, bool csv, rm_rec_t **out)
{
    s_all = NULL;
    s_nall = s_capall = 0;
    static rm_parser_t p;
    if (csv) {
        rm_parser_init_csv(&p, keep_all, NULL);
    } else {
        rm_parser_init(&p, keep_all, NULL);
    }
    srand(7);
    for (long o = 0; o < len;) {
        const long n = 1 + rand() % 5000;
        rm_parser_feed(&p, d + o, (size_t)(o + n <= len ? n : len - o));
        o += n;
    }
    CHECK(rm_parser_complete(&p), "%s page complete", csv ? "CSV" : "JSON");
    *out = s_all;
    return s_nall;
}

static const char *C =
    "changeuuid,stationuuid,name,url,url_resolved,tags,country,countrycode,state,codec,bitrate,hls,geo_lat,geo_long\r\n"
    "x,d1a54d2e-623e-4970-ab11-35f7b56c5ec3,\"  Radyo, \"\"Pop\"\"\nLine\",http://a.example/x,https://b.example/live,"
    "\"a,b\",T\xC3\xBCrkiye,TR,Istanbul,MP3,128,0,41.01,28.97\r\n"
    "y,,B,http://c.example/s,,,,,,AAC+,,1,,\n";

static const char *J =
    "[{\"changeuuid\":\"x\",\"stationuuid\":\"d1a54d2e-623e-4970-ab11-35f7b56c5ec3\",\"name\":\"  Radyo \\u00c7ilek "
    "\\ud83c\\udfb5 \\\"Pop\\\"\\n\",\"url\":\"http://a.example/x\",\"url_resolved\":\"https://b.example\\/live\","
    "\"tags\":\"a,b\",\"country\":\"T\\u00fcrkiye\",\"countrycode\":\"TR\",\"state\":\"Istanbul\",\"codec\":\"MP3\","
    "\"bitrate\":128,\"hls\":0,\"geo_lat\":41.01,\"geo_long\":28.97,\"geo_distance\":null,\"extra\":{\"name\":\"no\","
    "\"codec\":\"OGG\"},\"list\":[1,2,{\"url\":\"no\"}],\"has_extended_info\":true},\n"
    " {\"name\":\"B\",\"url\":\"http://c.example/s\",\"url_resolved\":\"\",\"codec\":\"AAC+\",\"bitrate\":0,"
    "\"hls\":1,\"geo_lat\":null,\"geo_long\":null,\"countrycode\":\"\"}]";

int main(int argc, char **argv)
{
    static const size_t pieces[] = {1, 2, 3, 7, 64, 100000};
    for (size_t k = 0; k < sizeof(pieces) / sizeof(pieces[0]); k++) {
        parse(J, pieces[k]);
        CHECK(s_n == 2, "two stations with pieces of %zu (%d)", pieces[k], s_n);
        const rm_rec_t *a = &s_rec[0], *b = &s_rec[1];
        CHECK(!strcmp(a->name, "Radyo \xC3\x87ilek \xF0\x9F\x8E\xB5 \"Pop\""), "name, escapes, trimmed: [%s]", a->name);
        CHECK(!strcmp(a->url, "https://b.example/live"), "url_resolved wins, \\/: [%s]", a->url);
        CHECK(!strcmp(a->country, "T\xC3\xBCrkiye") && !strcmp(a->cc, "TR") && !strcmp(a->region, "Istanbul"),
              "country fields");
        CHECK(!strcmp(a->codec, "MP3") && a->kbps == 128 && a->hls == 0, "codec, bit rate, hls");
        CHECK(a->has_lat && a->has_lon && a->lat > 41.0 && a->lat < 41.02 && a->lon > 28.96 && a->lon < 28.98,
              "position");
        CHECK(!strcmp(a->uuid, "d1a54d2e-623e-4970-ab11-35f7b56c5ec3"), "uuid");
        CHECK(rm_rec_usable(a), "the first is usable");
        CHECK(!strcmp(b->url, "http://c.example/s"), "empty url_resolved: url kept [%s]", b->url);
        CHECK(!b->has_lat && !b->has_lon && b->hls == 1, "null position, hls");
        CHECK(!rm_rec_usable(b), "HLS without a position is not usable");
    }

    /* CSV: quotes, commas and a line break in quotes, CRLF and LF rows, empty numbers */
    for (size_t k = 0; k < sizeof(pieces) / sizeof(pieces[0]); k++) {
        parse_any(C, pieces[k], true);
        CHECK(s_n == 2, "CSV: two stations with pieces of %zu (%d)", pieces[k], s_n);
        const rm_rec_t *a = &s_rec[0], *b = &s_rec[1];
        CHECK(!strcmp(a->name, "Radyo, \"Pop\" Line"), "CSV name: [%s]", a->name);
        CHECK(!strcmp(a->url, "https://b.example/live"), "CSV url_resolved wins: [%s]", a->url);
        CHECK(!strcmp(a->country, "T\xC3\xBCrkiye") && !strcmp(a->cc, "TR") && !strcmp(a->region, "Istanbul"),
              "CSV country fields");
        CHECK(a->kbps == 128 && !a->hls && a->has_lat && a->has_lon && a->lat > 41.0 && a->lon < 28.98,
              "CSV numbers");
        CHECK(rm_rec_usable(a), "CSV first usable");
        CHECK(!strcmp(b->url, "http://c.example/s") && !b->has_lat && !b->has_lon && b->hls == 1 && !b->kbps,
              "CSV empty values");
        CHECK(rm_parser_complete(&s_last), "CSV ends at a row");
    }
    parse_any("name,url\nA,\"http://x", 3, true);
    CHECK(!rm_parser_complete(&s_last) && s_n == 0, "CSV cut in a quoted field is not complete");
    parse_any("name,url\n", 2, true);
    CHECK(rm_parser_complete(&s_last) && s_n == 0, "CSV header only: complete, no stations");
    parse("[{\"name\":\"a\"", 4);
    CHECK(!rm_parser_complete(&s_last), "JSON cut in an object is not complete");
    parse("[]", 1);
    CHECK(rm_parser_complete(&s_last) && s_n == 0, "JSON empty page complete");

    /* a long name is cut on a character boundary; an over-long URL is dropped */
    char big[2048];
    char nm[400] = "";
    for (int i = 0; i < 60; i++) {
        strcat(nm, "\xC3\xA7"); /* 120 bytes of 2-byte characters */
    }
    char url[400] = "http://x.example/";
    memset(url + strlen(url), 'a', 330);
    url[347] = 0;
    snprintf(big, sizeof(big),
             "[{\"name\":\"%s\",\"url\":\"%s\",\"codec\":\"FLAC\",\"geo_lat\":1,\"geo_long\":2},"
             "{\"name\":\"x\",\"url\":\"ftp://x\",\"codec\":\"MP3\",\"geo_lat\":1,\"geo_long\":2},"
             "{\"name\":\"y\",\"url\":\"http://y\",\"codec\":\"OGG\",\"geo_lat\":1,\"geo_long\":2},"
             "{\"name\":\"z\",\"url\":\"http://z\",\"codec\":\"AAC\",\"geo_lat\":95,\"geo_long\":2}]",
             nm, url);
    parse(big, 5);
    CHECK(s_n == 4, "four objects (%d)", s_n);
    CHECK(strlen(s_rec[0].name) == 100 && ((unsigned char)s_rec[0].name[99] & 0xC0) == 0x80, "name cut to 100 bytes "
          "between characters (%zu)", strlen(s_rec[0].name));
    CHECK(s_rec[0].url[0] == 0 && !rm_rec_usable(&s_rec[0]), "a 347-byte URL is dropped");
    CHECK(!rm_rec_usable(&s_rec[1]), "ftp is not usable");
    CHECK(!rm_rec_usable(&s_rec[2]), "OGG is not usable");
    CHECK(!rm_rec_usable(&s_rec[3]), "latitude 95 is not usable");

    CHECK(rm_codec_of("MP3") == RM_CODEC_MP3 && rm_codec_of("AAC") == RM_CODEC_AAC &&
              rm_codec_of("AAC+") == RM_CODEC_AACP && rm_codec_of("FLAC") == RM_CODEC_FLAC && !rm_codec_of("OGG") &&
              !rm_codec_of("AAC,H.264") && !rm_codec_of(""),
          "codecs");
    uint8_t u[16];
    char s[37];
    CHECK(rm_uuid_parse("d1a54d2e-623e-4970-ab11-35f7b56c5ec3", u), "uuid parses");
    rm_uuid_format(u, s);
    CHECK(!strcmp(s, "d1a54d2e-623e-4970-ab11-35f7b56c5ec3"), "uuid round trip [%s]", s);
    CHECK(!rm_uuid_parse("d1a54d2e-623e-4970-ab11", u) && !rm_uuid_parse("zz", u), "bad uuids refused");

    if (argc > 1) {
        FILE *f = fopen(argv[1], "rb");
        if (!f) {
            perror(argv[1]);
            return 2;
        }
        fseek(f, 0, SEEK_END);
        const long len = ftell(f);
        fseek(f, 0, SEEK_SET);
        char *d = malloc((size_t)len);
        if (!d || fread(d, 1, (size_t)len, f) != (size_t)len) {
            return 2;
        }
        fclose(f);
        int runs[2] = {0, 0};
        for (int run = 0; run < 2; run++) {
            static rm_parser_t p;
            int usable = 0;
            rm_parser_init(&p, count_usable, &usable);
            srand(run + 1);
            for (long o = 0; o < len;) {
                const long n = run == 0 ? 4096 : 1 + rand() % 9000;
                rm_parser_feed(&p, d + o, (size_t)(o + n <= len ? n : len - o));
                o += n;
            }
            runs[run] = usable;
            printf("list: %d stations, %d usable (pieces %s)\n", p.objects, usable, run ? "random" : "4096");
            CHECK(p.objects > 1000, "the list has stations");
        }
        CHECK(runs[0] == runs[1], "same result whatever the pieces (%d / %d)", runs[0], runs[1]);
        free(d);
    }
    if (argc > 3) {
        long lj, lc;
        char *dj = load(argv[2], &lj), *dc = load(argv[3], &lc);
        rm_rec_t *rj, *rc;
        const int nj = all_of(dj, lj, false, &rj);
        const int nc = all_of(dc, lc, true, &rc);
        printf("page: %d stations as JSON (%ld bytes), %d as CSV (%ld bytes)\n", nj, lj, nc, lc);
        CHECK(nj == nc && nj > 0, "same number of stations (%d / %d)", nj, nc);
        int diff = 0, usable = 0;
        for (int i = 0; i < nj && i < nc; i++) {
            const rm_rec_t *a = &rj[i], *b = &rc[i];
            const bool same = !strcmp(a->name, b->name) && !strcmp(a->url, b->url) && !strcmp(a->cc, b->cc) &&
                              !strcmp(a->country, b->country) && !strcmp(a->region, b->region) &&
                              !strcmp(a->codec, b->codec) && !strcmp(a->uuid, b->uuid) && a->kbps == b->kbps &&
                              a->hls == b->hls && a->has_lat == b->has_lat && a->has_lon == b->has_lon &&
                              a->lat == b->lat && a->lon == b->lon && rm_rec_usable(a) == rm_rec_usable(b);
            usable += rm_rec_usable(a);
            if (!same && diff++ < 5) {
                printf("  differ at %d: [%s|%s|%s] / [%s|%s|%s]\n", i, a->name, a->url, a->region, b->name, b->url,
                       b->region);
            }
        }
        CHECK(diff == 0, "JSON and CSV give the same stations (%d differ)", diff);
        printf("page: %d usable\n", usable);
        free(rj);
        free(rc);
        free(dj);
        free(dc);
    }

    printf("%d passed, %d failed\n", s_pass, s_fail);
    return s_fail ? 1 : 0;
}
