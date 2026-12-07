/*
 * Host tests of the radio map's world map (main/worldmap.c with main/worldmap.bin): the file parses, known land and
 * sea points come out right at every zoom (both levels of detail), a view far off the map is all sea, borders are
 * drawn, and rendering a full view stays fast. With an output folder it also writes the views as PPM images.
 *
 * cc -O2 -Wall -I ../../main test_worldmap.c ../../main/worldmap.c -lm && ./a.out ../../main/worldmap.bin [outdir]
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "worldmap.h"

#define W 680
#define H 528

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

static const wm_colors_t COLS = {.sea = 0x0841, .land = 0x3186, .border = 0x8410};
static uint16_t s_buf[W * H];

static void view_at(wm_view_t *v, float lon, float lat, int zoom)
{
    wm_project(lon, lat, &v->cx, &v->cy);
    v->zoom = zoom;
    v->scale = (float)W * (float)(1 << zoom);
}

/* colour of the pixel at lon / lat in the view */
static uint16_t at(const wm_view_t *v, float lon, float lat)
{
    float x, y;
    wm_project(lon, lat, &x, &y);
    const int px = (int)((x - v->cx) * v->scale + W / 2.0f), py = (int)((y - v->cy) * v->scale + H / 2.0f);
    if (px < 0 || px >= W || py < 0 || py >= H) {
        return 0xFFFF;
    }
    return s_buf[py * W + px];
}

static void save(const char *dir, const char *name)
{
    if (!dir) {
        return;
    }
    char p[512];
    snprintf(p, sizeof(p), "%s/%s.ppm", dir, name);
    FILE *f = fopen(p, "wb");
    if (!f) {
        return;
    }
    fprintf(f, "P6\n%d %d\n255\n", W, H);
    for (int i = 0; i < W * H; i++) {
        const uint16_t c = s_buf[i];
        const unsigned char rgb[3] = {(unsigned char)((c >> 11) * 255 / 31), (unsigned char)((c >> 5 & 63) * 255 / 63),
                                      (unsigned char)((c & 31) * 255 / 31)};
        fwrite(rgb, 1, 3, f);
    }
    fclose(f);
}

int main(int argc, char **argv)
{
    if (argc < 2) {
        printf("usage: %s worldmap.bin [outdir]\n", argv[0]);
        return 2;
    }
    FILE *f = fopen(argv[1], "rb");
    if (!f) {
        perror(argv[1]);
        return 2;
    }
    fseek(f, 0, SEEK_END);
    const long len = ftell(f);
    fseek(f, 0, SEEK_SET);
    uint8_t *d = malloc((size_t)len);
    if (!d || fread(d, 1, (size_t)len, f) != (size_t)len) {
        return 2;
    }
    fclose(f);
    const char *out = argc > 2 ? argv[2] : NULL;

    CHECK(!wm_init((const uint8_t *)"WMAX\1\0\0\0", 8), "a wrong magic is refused");
    CHECK(wm_init(d, (uint32_t)len), "the map parses");
    CHECK(!wm_init(d, 100), "a cut file is refused");
    CHECK(wm_init(d, (uint32_t)len), "parses again");

    /* projection */
    float x, y;
    wm_project(0, 0, &x, &y);
    CHECK(fabsf(x - 0.5f) < 1e-6f && fabsf(y - 0.5f) < 1e-6f, "0/0 is the centre (%f %f)", x, y);
    wm_project(-180, 85.0511f, &x, &y);
    CHECK(x < 1e-6f && y < 1e-3f, "top left corner (%f %f)", x, y);

    static const struct {
        const char *name;
        float lon, lat;
        bool land;
    } pts[] = {
        {"Ankara", 32.86f, 39.93f, true},       {"Madrid", -3.70f, 40.42f, true},     {"Moscow", 37.62f, 55.75f, true},
        {"Chicago", -87.63f, 41.88f, true},      {"Brasilia", -47.88f, -15.79f, true}, {"Nairobi", 36.82f, -1.29f, true},
        {"Alice Springs", 133.88f, -23.70f, true}, {"Beijing", 116.40f, 39.90f, true},
        {"mid Atlantic", -40.0f, 30.0f, false},  {"Ionian Sea", 18.0f, 36.0f, false}, {"Black Sea", 34.0f, 43.3f, false},
        {"Pacific", -150.0f, 0.0f, false},       {"Indian Ocean", 75.0f, -20.0f, false},
        {"Bay of Biscay", -5.0f, 45.5f, false},
    };
    double worst_ms = 0;
    for (int z = 0; z <= 5; z++) {
        for (size_t i = 0; i < sizeof(pts) / sizeof(pts[0]); i++) {
            wm_view_t v;
            view_at(&v, pts[i].lon, pts[i].lat, z);
            const clock_t t0 = clock();
            CHECK(wm_render(s_buf, W, H, W, &v, &COLS), "render z%d %s", z, pts[i].name);
            const double ms = (double)(clock() - t0) * 1000.0 / CLOCKS_PER_SEC;
            worst_ms = ms > worst_ms ? ms : worst_ms;
            const uint16_t c = at(&v, pts[i].lon, pts[i].lat);
            /* a border line may pass right through the point; take land then */
            const bool land = c == COLS.land || c == COLS.border;
            CHECK(land == pts[i].land, "zoom %d: %s should be %s (got %04x)", z, pts[i].name,
                  pts[i].land ? "land" : "sea", c);
        }
    }
    printf("render: worst %.2f ms per %dx%d view on this PC\n", worst_ms, W, H);

    /* whole world, Europe, Turkey; count the colours */
    wm_view_t v;
    view_at(&v, 0, 20, 0);
    v.cy = 0.40f;
    wm_render(s_buf, W, H, W, &v, &COLS);
    int nl = 0, ns = 0, nb = 0;
    for (int i = 0; i < W * H; i++) {
        nl += s_buf[i] == COLS.land;
        ns += s_buf[i] == COLS.sea;
        nb += s_buf[i] == COLS.border;
    }
    printf("world: land %.1f %%, sea %.1f %%, border %.1f %%\n", 100.0 * nl / (W * H), 100.0 * ns / (W * H),
           100.0 * nb / (W * H));
    CHECK(nl > W * H / 6 && nl < W * H / 2, "the world view is partly land (%d)", nl);
    CHECK(nb == 0, "no borders at zoom 0");
    save(out, "world");
    view_at(&v, 15, 50, 2);
    wm_render(s_buf, W, H, W, &v, &COLS);
    nb = 0;
    for (int i = 0; i < W * H; i++) {
        nb += s_buf[i] == COLS.border;
    }
    CHECK(nb > 500, "European borders are drawn at zoom 2 (%d px)", nb);
    save(out, "europe");
    view_at(&v, 31, 39.5f, 4);
    wm_render(s_buf, W, H, W, &v, &COLS);
    save(out, "turkey");
    view_at(&v, 29.0f, 41.0f, 7);
    wm_render(s_buf, W, H, W, &v, &COLS);
    save(out, "istanbul");

    /* far outside the map: sea only */
    v.cx = 3.0f;
    v.cy = 3.0f;
    v.zoom = 3;
    v.scale = W * 8.0f;
    wm_render(s_buf, W, H, W, &v, &COLS);
    ns = 0;
    for (int i = 0; i < W * H; i++) {
        ns += s_buf[i] == COLS.sea;
    }
    CHECK(ns == W * H, "a view off the map is sea (%d)", ns);

    printf("%d passed, %d failed\n", s_pass, s_fail);
    free(d);
    return s_fail ? 1 : 0;
}
