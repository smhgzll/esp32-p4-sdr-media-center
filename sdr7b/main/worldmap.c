/*
 * World map renderer (see worldmap.h). Plain C, no ESP-IDF calls except the allocator, so it runs in the host tests.
 */
#include "worldmap.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#ifdef ESP_PLATFORM
#include "esp_heap_caps.h"
#define WM_ALLOC(n) heap_caps_malloc((n), MALLOC_CAP_SPIRAM)
#define WM_FREE(p)  heap_caps_free(p)
#else
#define WM_ALLOC(n) malloc(n)
#define WM_FREE(p)  free(p)
#endif

#define MAX_LAYERS 8
#define LAT_MAX    85.0511f

typedef struct {
    uint8_t kind, z0, z1;
    uint32_t rings, points;
    const uint8_t *ring_tab, *pts;
} layer_t;

typedef struct {
    float y0, y1; /* rows covered: y0 <= y < y1 (pixel centres) */
    float x0;     /* x at y0 */
    float dxdy;
} edge_t;

static layer_t s_l[MAX_LAYERS];
static int s_nl;
static edge_t *s_e;
static int s_ecap;
static int *s_act;
static int s_acap;
static float *s_xs;
static int s_xcap;

static uint16_t rd16(const uint8_t *p)
{
    return (uint16_t)(p[0] | p[1] << 8);
}

static uint32_t rd32(const uint8_t *p)
{
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

bool wm_init(const uint8_t *d, uint32_t len)
{
    s_nl = 0;
    if (!d || len < 8 || memcmp(d, "WMAP", 4) || rd16(d + 4) != 1) {
        return false;
    }
    const int n = rd16(d + 6);
    if (n > MAX_LAYERS || 8u + 20u * (uint32_t)n > len) {
        return false;
    }
    for (int i = 0; i < n; i++) {
        const uint8_t *h = d + 8 + 20 * i;
        layer_t *l = &s_l[i];
        l->kind = h[0];
        l->z0 = h[1];
        l->z1 = h[2];
        l->rings = rd32(h + 4);
        l->points = rd32(h + 8);
        const uint32_t ro = rd32(h + 12), po = rd32(h + 16);
        if (ro + 16ull * l->rings > len || po + 4ull * l->points > len) {
            return false;
        }
        l->ring_tab = d + ro;
        l->pts = d + po;
    }
    s_nl = n;
    return true;
}

void wm_project(float lon, float lat, float *x, float *y)
{
    lat = lat > LAT_MAX ? LAT_MAX : lat < -LAT_MAX ? -LAT_MAX : lat;
    *x = (lon + 180.0f) / 360.0f;
    *y = 0.5f - logf(tanf((float)M_PI / 4.0f + lat * (float)M_PI / 360.0f)) / (2.0f * (float)M_PI);
}

static bool grow(void **p, int *cap, int need, size_t elem)
{
    if (need <= *cap) {
        return true;
    }
    int nc = *cap ? *cap : 4096;
    while (nc < need) {
        nc *= 2;
    }
    void *q = WM_ALLOC((size_t)nc * elem);
    if (!q) {
        return false;
    }
    if (*p) {
        memcpy(q, *p, (size_t)*cap * elem);
        WM_FREE(*p);
    }
    *p = q;
    *cap = nc;
    return true;
}

static int cmp_edge(const void *a, const void *b)
{
    const float d = ((const edge_t *)a)->y0 - ((const edge_t *)b)->y0;
    return d < 0 ? -1 : d > 0 ? 1 : 0;
}

/* Even-odd scanline fill of every ring of the layer in view. */
static bool fill_layer(const layer_t *l, uint16_t *buf, int w, int h, int stride, float ox, float oy, float k,
                       uint16_t col)
{
    int ne = 0;
    for (uint32_t r = 0; r < l->rings; r++) {
        const uint8_t *rt = l->ring_tab + 16 * r;
        const uint32_t first = rd32(rt), cnt = rd32(rt + 4);
        const float bx0 = rd16(rt + 8) * k - ox, by0 = rd16(rt + 10) * k - oy;
        const float bx1 = rd16(rt + 12) * k - ox, by1 = rd16(rt + 14) * k - oy;
        /* a ring wholly outside adds an even number of crossings left of every pixel, or none: skip it */
        if (bx1 < 0.0f || bx0 > (float)w || by1 < 0.0f || by0 > (float)h || cnt < 3) {
            continue;
        }
        if (!grow((void **)&s_e, &s_ecap, ne + (int)cnt, sizeof(edge_t))) {
            return false;
        }
        const uint8_t *p = l->pts + 4 * first;
        float px = rd16(p + 4 * (cnt - 1)) * k - ox, py = rd16(p + 4 * (cnt - 1) + 2) * k - oy;
        for (uint32_t i = 0; i < cnt; i++) {
            const float x = rd16(p + 4 * i) * k - ox, y = rd16(p + 4 * i + 2) * k - oy;
            float ya = py, yb = y, xa = px, xb = x;
            if (ya > yb) {
                ya = y;
                yb = py;
                xa = x;
                xb = px;
            }
            if (yb > ya && yb > 0.0f && ya < (float)h) {
                edge_t *e = &s_e[ne++];
                e->y0 = ya;
                e->y1 = yb;
                e->dxdy = (xb - xa) / (yb - ya);
                e->x0 = xa;
            }
            px = x;
            py = y;
        }
    }
    if (ne == 0) {
        return true;
    }
    qsort(s_e, (size_t)ne, sizeof(edge_t), cmp_edge);
    if (!grow((void **)&s_act, &s_acap, ne, sizeof(int)) || !grow((void **)&s_xs, &s_xcap, ne, sizeof(float))) {
        return false;
    }
    int next = 0, na = 0;
    for (int y = 0; y < h; y++) {
        const float yc = (float)y + 0.5f;
        while (next < ne && s_e[next].y0 <= yc) {
            s_act[na++] = next++;
        }
        int nx = 0;
        for (int i = 0; i < na;) {
            const edge_t *e = &s_e[s_act[i]];
            if (e->y1 <= yc) {
                s_act[i] = s_act[--na]; /* done */
                continue;
            }
            s_xs[nx++] = e->x0 + (yc - e->y0) * e->dxdy;
            i++;
        }
        /* insertion sort: a scanline crosses few edges */
        for (int i = 1; i < nx; i++) {
            const float v = s_xs[i];
            int j = i - 1;
            while (j >= 0 && s_xs[j] > v) {
                s_xs[j + 1] = s_xs[j];
                j--;
            }
            s_xs[j + 1] = v;
        }
        uint16_t *row = buf + (size_t)y * stride;
        for (int i = 0; i + 1 < nx; i += 2) {
            int a = (int)ceilf(s_xs[i] - 0.5f), b = (int)ceilf(s_xs[i + 1] - 0.5f);
            a = a < 0 ? 0 : a;
            b = b > w ? w : b;
            for (int x = a; x < b; x++) {
                row[x] = col;
            }
        }
    }
    return true;
}

/* 1-pixel line, clipped to the buffer (Liang-Barsky), then stepped along the longer axis. */
static void line(uint16_t *buf, int w, int h, int stride, float x0, float y0, float x1, float y1, uint16_t col)
{
    float t0 = 0.0f, t1 = 1.0f;
    const float dx = x1 - x0, dy = y1 - y0;
    const float p[4] = {-dx, dx, -dy, dy};
    const float q[4] = {x0, (float)(w - 1) - x0, y0, (float)(h - 1) - y0};
    for (int i = 0; i < 4; i++) {
        if (p[i] == 0.0f) {
            if (q[i] < 0.0f) {
                return;
            }
        } else {
            const float t = q[i] / p[i];
            if (p[i] < 0.0f) {
                if (t > t1) {
                    return;
                }
                if (t > t0) {
                    t0 = t;
                }
            } else {
                if (t < t0) {
                    return;
                }
                if (t < t1) {
                    t1 = t;
                }
            }
        }
    }
    const float ax = x0 + t0 * dx, ay = y0 + t0 * dy, bx = x0 + t1 * dx, by = y0 + t1 * dy;
    const float adx = fabsf(bx - ax), ady = fabsf(by - ay);
    const int n = (int)(adx > ady ? adx : ady) + 1;
    const float sx = n > 1 ? (bx - ax) / (float)(n - 1) : 0.0f, sy = n > 1 ? (by - ay) / (float)(n - 1) : 0.0f;
    float x = ax + 0.5f, y = ay + 0.5f;
    for (int i = 0; i < n; i++) {
        const int ix = (int)x, iy = (int)y;
        if (ix >= 0 && ix < w && iy >= 0 && iy < h) {
            buf[(size_t)iy * stride + ix] = col;
        }
        x += sx;
        y += sy;
    }
}

static void lines_layer(const layer_t *l, uint16_t *buf, int w, int h, int stride, float ox, float oy, float k,
                        uint16_t col)
{
    for (uint32_t r = 0; r < l->rings; r++) {
        const uint8_t *rt = l->ring_tab + 16 * r;
        const uint32_t first = rd32(rt), cnt = rd32(rt + 4);
        const float bx0 = rd16(rt + 8) * k - ox, by0 = rd16(rt + 10) * k - oy;
        const float bx1 = rd16(rt + 12) * k - ox, by1 = rd16(rt + 14) * k - oy;
        if (bx1 < 0.0f || bx0 >= (float)w || by1 < 0.0f || by0 >= (float)h || cnt < 2) {
            continue;
        }
        const uint8_t *p = l->pts + 4 * first;
        float px = rd16(p) * k - ox, py = rd16(p + 2) * k - oy;
        for (uint32_t i = 1; i < cnt; i++) {
            const float x = rd16(p + 4 * i) * k - ox, y = rd16(p + 4 * i + 2) * k - oy;
            line(buf, w, h, stride, px, py, x, y, col);
            px = x;
            py = y;
        }
    }
}

bool wm_render(uint16_t *buf, int w, int h, int stride, const wm_view_t *v, const wm_colors_t *c)
{
    for (int y = 0; y < h; y++) {
        uint16_t *row = buf + (size_t)y * stride;
        for (int x = 0; x < w; x++) {
            row[x] = c->sea;
        }
    }
    if (!s_nl) {
        return false;
    }
    /* screen = point * k - o, with the stored 0..65535 coordinates */
    const float k = v->scale / 65535.0f;
    const float ox = v->cx * v->scale - (float)w / 2.0f, oy = v->cy * v->scale - (float)h / 2.0f;
    bool ok = true;
    for (int i = 0; i < s_nl; i++) {
        const layer_t *l = &s_l[i];
        if (v->zoom < l->z0 || v->zoom > l->z1) {
            continue;
        }
        if (l->kind == 0) {
            ok &= fill_layer(l, buf, w, h, stride, ox, oy, k, c->land);
        } else {
            lines_layer(l, buf, w, h, stride, ox, oy, k, c->border);
        }
    }
    return ok;
}
