/*
 * World radio: the world's radio stations on a map (station list: radiomap.c, radio-browser.info; map: worldmap.c,
 * Natural Earth).
 *
 * The map shows the stations as bubbles with the number of stations each stands for (grouped in squares of CELL
 * pixels of the zoom level, so they split as you zoom in). Tapping a bubble zooms in on it, or lists its stations when
 * it holds only a few (or at the last zoom level); a single station plays. While a finger drags, the drawn map is only
 * shifted; it is drawn again when the finger lifts.
 *
 * The panel lists the stations on the map, the most listened first (radio-browser's click count: the list arrives in
 * that order, so station index = rank), or the countries by number of stations; a country lists all its stations and
 * moves the map to it. Previous / next (here, on the MEDIA tab, on the web page) step through the list a station was
 * played from.
 *
 * Drawing: the land is drawn into s_base when the view changes; the bubbles are drawn over a copy of it in the canvas
 * (LVGL draw calls into the canvas buffer once, not on every refresh of the screen).
 * LVGL task only, except step(), which the media layer calls from its own task.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "src/misc/cache/instance/lv_image_cache.h"

#include "audio_out.h"
#include "media.h"
#include "net_audio.h"
#include "radiomap.h"
#include "ui.h"
#include "ui_priv.h"
#include "wifi_manager.h"
#include "worldmap.h"

static const char *TAG = "ui_radiomap";

#define MAP_X    12
#define MAP_Y    60
#define MAP_W    680
#define MAP_H    (BSP_LCD_V_RES - MAP_Y - 12)
#define P_X      (MAP_X + MAP_W + 12)
#define P_W      (SCR_W - P_X - 12)
#define P_H      MAP_H
#define HEAD_H   60
#define NP_H     108
#define ROW_H    56
#define CROW_H   48
#define ZMAX     7
#define CELL     56   /* px: stations in one square of the zoom level make one bubble */
#define MAXB     400  /* bubbles (the view plus a margin holds ~200 squares) */
#define HASH     1024
#define VIEW_MAX 500  /* stations listed for the map view: the most listened */
#define FEW      12   /* a bubble of up to this many stations is listed, not zoomed into */
#define LIST_CAP 30000

enum { M_VIEW, M_COUNTRIES, M_LIST };

typedef struct {
    float sx, sy; /* sum, then mean, of the stations' positions on the map */
    int kx, ky;   /* square */
    int count, first;
    int16_t r;
} bubble_t;

typedef struct {
    int16_t ci;
    int count;
} country_t;

static lv_obj_t *s_modal, *s_status, *s_seg, *s_box, *s_img, *s_back, *s_place, *s_place_sub, *s_np_name,
    *s_np_title, *s_stop, *s_vol, *s_vol_val;
static ui_vlist_t s_list;
static lv_timer_t *s_tmr;
static lv_draw_buf_t *s_buf; /* the canvas: map and bubbles (PSRAM) */
static uint16_t *s_base;     /* the map without bubbles */
static int s_stride;         /* pixels */

/* kept between openings */
static wm_view_t s_v = {.cx = 0.5f, .cy = 0.40f, .scale = MAP_W, .zoom = 0};
static int s_mode = M_VIEW, s_list_from = M_VIEW;
static char s_list_cc[2];    /* M_LIST: the country, or 0 for a bubble's stations */
static int *s_rows, s_nrows; /* M_LIST */
static int *s_view, s_nview, s_view_total;
static country_t s_cty[26 * 26];
static int s_ncty;
static uint16_t s_vcc[26 * 26]; /* stations in view per country */
static bubble_t s_b[MAXB];
static int16_t s_owner[MAXB]; /* the bubble a square's stations are drawn in (itself, or a bigger one it overlapped) */
static int s_nb, s_play_b = -1;
static int16_t s_hash[HASH];
static int s_count_seen = -1; /* stations when the bubbles were made */
static uint32_t s_compose_ms;
/* what plays and the list it came from (read by step() in the media task) */
static int *s_pl;
static volatile int s_npl, s_pl_pos = -1, s_play = -1;
static volatile bool s_recompose;
/* dragging */
static bool s_drag;
static int32_t s_dx, s_dy, s_drag_sum;
/* console test requests (ui_radiomap_request) */
static char s_req[64];
static volatile bool s_req_set;

static int cc_index(const char cc[2])
{
    const int a = cc[0] - 'A', b = cc[1] - 'A';
    return a >= 0 && a < 26 && b >= 0 && b < 26 ? a * 26 + b : -1;
}

static void clamp_view(wm_view_t *v)
{
    const float hw = (float)MAP_W / 2.0f / v->scale, hh = (float)MAP_H / 2.0f / v->scale;
    v->cx = v->scale > MAP_W ? fminf(fmaxf(v->cx, hw), 1.0f - hw) : 0.5f;
    v->cy = v->scale > MAP_H ? fminf(fmaxf(v->cy, hh), 1.0f - hh) : 0.5f;
}

static void set_zoom(int z)
{
    s_v.zoom = z < 0 ? 0 : z > ZMAX ? ZMAX : z;
    s_v.scale = (float)MAP_W * (float)(1 << s_v.zoom);
}

/* ------------------------------------------------------------------ bubbles, the stations in view */

static int16_t radius_of(int count)
{
    return (int16_t)(count == 1 ? 5 : fminf(26.0f, 12.0f + 2.0f * log2f((float)count)));
}

static int cmp_bigger(const void *a, const void *b)
{
    return s_b[*(const int16_t *)b].count - s_b[*(const int16_t *)a].count;
}

/* the square of map position (x, y) at this zoom, -1 = none in view */
static int square_of(float x, float y)
{
    const int kx = (int)floorf(x * s_v.scale / CELL), ky = (int)floorf(y * s_v.scale / CELL);
    uint32_t h = ((uint32_t)kx * 73856093u ^ (uint32_t)ky * 19349663u) & (HASH - 1);
    while (s_hash[h]) {
        const int j = s_hash[h] - 1;
        if (s_b[j].kx == kx && s_b[j].ky == ky) {
            return j;
        }
        h = (h + 1) & (HASH - 1);
    }
    return -1;
}

static void clusters(void)
{
    const int n = radiomap_count();
    const rm_station_t *a = radiomap_station(0);
    const float ox = s_v.cx * s_v.scale - MAP_W / 2.0f, oy = s_v.cy * s_v.scale - MAP_H / 2.0f;
    memset(s_hash, 0, sizeof(s_hash));
    memset(s_vcc, 0, sizeof(s_vcc));
    s_nb = 0;
    s_nview = 0;
    s_view_total = 0;
    s_play_b = -1;
    for (int i = 0; a && i < n; i++) {
        const float wx = a[i].x * s_v.scale, wy = a[i].y * s_v.scale;
        const float sx = wx - ox, sy = wy - oy;
        if (sx < -CELL || sx >= MAP_W + CELL || sy < -CELL || sy >= MAP_H + CELL) {
            continue;
        }
        if (sx >= 0 && sx < MAP_W && sy >= 0 && sy < MAP_H) {
            if (s_nview < VIEW_MAX) {
                s_view[s_nview++] = i;
            }
            s_view_total++;
            const int ci = cc_index(a[i].cc);
            if (ci >= 0 && s_vcc[ci] < UINT16_MAX) {
                s_vcc[ci]++;
            }
        }
        const int kx = (int)floorf(wx / CELL), ky = (int)floorf(wy / CELL);
        uint32_t h = ((uint32_t)kx * 73856093u ^ (uint32_t)ky * 19349663u) & (HASH - 1);
        int b = -1;
        while (s_hash[h]) {
            const int j = s_hash[h] - 1;
            if (s_b[j].kx == kx && s_b[j].ky == ky) {
                b = j;
                break;
            }
            h = (h + 1) & (HASH - 1);
        }
        if (b < 0) {
            if (s_nb >= MAXB) {
                continue;
            }
            b = s_nb++;
            memset(&s_b[b], 0, sizeof(s_b[b]));
            s_b[b].kx = kx;
            s_b[b].ky = ky;
            s_b[b].first = i;
            s_hash[h] = (int16_t)(b + 1);
        }
        s_b[b].sx += sx;
        s_b[b].sy += sy;
        s_b[b].count++;
        if (i == s_play) {
            s_play_b = b;
        }
    }
    static int16_t ord[MAXB];
    for (int b = 0; b < s_nb; b++) {
        bubble_t *p = &s_b[b];
        p->sx /= (float)p->count;
        p->sy /= (float)p->count;
        p->r = radius_of(p->count);
        s_owner[b] = (int16_t)b;
        ord[b] = (int16_t)b;
    }
    /* bubbles that cover each other become one, the bigger first (squares meet where stations crowd) */
    qsort(ord, (size_t)s_nb, sizeof(ord[0]), cmp_bigger);
    for (int i = 0; i < s_nb; i++) {
        bubble_t *a = &s_b[ord[i]];
        if (s_owner[ord[i]] != ord[i]) {
            continue;
        }
        for (int j = i + 1; j < s_nb; j++) {
            const int k = ord[j];
            bubble_t *b = &s_b[k];
            if (s_owner[k] != k) {
                continue;
            }
            const float dx = a->sx - b->sx, dy = a->sy - b->sy, lim = (float)(a->r + b->r) * 0.85f;
            if (dx * dx + dy * dy < lim * lim) {
                const int c = a->count + b->count;
                a->sx = (a->sx * (float)a->count + b->sx * (float)b->count) / (float)c;
                a->sy = (a->sy * (float)a->count + b->sy * (float)b->count) / (float)c;
                a->count = c;
                a->first = b->first < a->first ? b->first : a->first;
                a->r = radius_of(c);
                s_owner[k] = ord[i];
            }
        }
    }
    if (s_play_b >= 0) {
        s_play_b = s_owner[s_play_b];
    }
    s_count_seen = n;
}

static void circle(lv_layer_t *layer, int x, int y, int r, uint32_t col, lv_opa_t opa, int border, uint32_t bcol)
{
    lv_draw_rect_dsc_t d;
    lv_draw_rect_dsc_init(&d);
    d.radius = LV_RADIUS_CIRCLE;
    d.bg_color = ui_hex(col);
    d.bg_opa = opa;
    d.border_width = border;
    d.border_color = ui_hex(bcol);
    d.border_opa = border ? LV_OPA_COVER : LV_OPA_TRANSP;
    const lv_area_t a = {x - r, y - r, x + r, y + r};
    lv_draw_rect(layer, &d, &a);
}

/* the map with the bubbles into the canvas */
static void compose(void)
{
    const int64_t t0 = esp_timer_get_time();
    clusters();
    const int64_t t1 = esp_timer_get_time();
    memcpy(s_buf->data, s_base, (size_t)s_stride * 2 * MAP_H);
    lv_layer_t layer;
    lv_canvas_init_layer(s_img, &layer);
    lv_draw_label_dsc_t ld;
    lv_draw_label_dsc_init(&ld);
    ld.font = &ui_font_14;
    ld.color = ui_hex(COL_ON_ACCENT);
    ld.align = LV_TEXT_ALIGN_CENTER;
    ld.text_local = 1;
    const int lh = lv_font_get_line_height(&ui_font_14);
    for (int b = 0; b < s_nb; b++) {
        const bubble_t *p = &s_b[b];
        const int x = (int)p->sx, y = (int)p->sy;
        if (s_owner[b] != b || x + p->r < 0 || x - p->r >= MAP_W || y + p->r < 0 || y - p->r >= MAP_H) {
            continue;
        }
        circle(&layer, x, y, p->r, COL_ACCENT, p->count == 1 ? LV_OPA_COVER : LV_OPA_90, 2, COL_PLOT_BG);
        if (p->count > 1) {
            char t[8];
            if (p->count < 1000) {
                snprintf(t, sizeof(t), "%d", p->count);
            } else if (p->count < 10000) {
                snprintf(t, sizeof(t), "%.1fk", p->count / 1000.0f);
            } else {
                snprintf(t, sizeof(t), "%dk", p->count / 1000);
            }
            ld.text = t;
            const lv_area_t ta = {x - p->r, y - lh / 2, x + p->r, y - lh / 2 + lh - 1};
            lv_draw_label(&layer, &ld, &ta);
        }
    }
    if (s_play_b >= 0) { /* the station playing: a ring around its bubble */
        const bubble_t *p = &s_b[s_play_b];
        lv_draw_rect_dsc_t d;
        lv_draw_rect_dsc_init(&d);
        d.radius = LV_RADIUS_CIRCLE;
        d.bg_opa = LV_OPA_TRANSP;
        d.border_width = 3;
        d.border_color = ui_hex(COL_TEXT);
        const int r = p->r + 5;
        const lv_area_t a = {(int)p->sx - r, (int)p->sy - r, (int)p->sx + r, (int)p->sy + r};
        lv_draw_rect(&layer, &d, &a);
    }
    lv_canvas_finish_layer(s_img, &layer);
    lv_image_cache_drop(lv_image_get_src(s_img));
    lv_obj_invalidate(s_img);
    s_compose_ms = lv_tick_get();
    ESP_LOGD(TAG, "bubbles %d (%d stations in view): %d + %d ms", s_nb, s_view_total, (int)((t1 - t0) / 1000),
             (int)((esp_timer_get_time() - t1) / 1000));
}

static void render(void)
{
    const int64_t t0 = esp_timer_get_time();
    const wm_colors_t cols = {
        .sea = ui_col565(COL_PLOT_BG), .land = ui_col565(COL_CONTROL), .border = ui_col565(COL_BORDER)};
    wm_render(s_base, MAP_W, MAP_H, s_stride, &s_v, &cols);
    ESP_LOGD(TAG, "map zoom %d: %d ms", s_v.zoom, (int)((esp_timer_get_time() - t0) / 1000));
    compose();
}

/* ------------------------------------------------------------------ panel */

static void panel_text(void);

static void show_mode(int m, bool to_top)
{
    s_mode = m;
    lv_buttonmatrix_set_button_ctrl(s_seg, m == M_COUNTRIES || (m == M_LIST && s_list_from == M_COUNTRIES) ? 1 : 0,
                                    LV_BUTTONMATRIX_CTRL_CHECKED);
    s_list.row_h = m == M_COUNTRIES ? CROW_H : ROW_H;
    ui_vlist_set_count(&s_list, m == M_VIEW ? s_nview : m == M_COUNTRIES ? s_ncty : s_nrows);
    if (to_top) {
        lv_obj_scroll_to_y(s_list.obj, 0, LV_ANIM_OFF);
    }
    const int x = m == M_LIST ? 60 : 16;
    if (m == M_LIST) {
        lv_obj_remove_flag(s_back, LV_OBJ_FLAG_HIDDEN);
    } else {
        lv_obj_add_flag(s_back, LV_OBJ_FLAG_HIDDEN);
    }
    lv_obj_set_x(s_place, x);
    lv_obj_set_x(s_place_sub, x);
    lv_obj_set_width(s_place, P_W - x - 12);
    lv_obj_set_width(s_place_sub, P_W - x - 12);
    panel_text();
}

static int cmp_country(const void *a, const void *b)
{
    return ((const country_t *)b)->count - ((const country_t *)a)->count;
}

static void countries_build(void)
{
    static int cnt[26 * 26];
    memset(cnt, 0, sizeof(cnt));
    const int n = radiomap_count();
    const rm_station_t *a = radiomap_station(0);
    for (int i = 0; a && i < n; i++) {
        const int ci = cc_index(a[i].cc);
        if (ci >= 0) {
            cnt[ci]++;
        }
    }
    s_ncty = 0;
    for (int ci = 0; ci < 26 * 26; ci++) {
        if (cnt[ci]) {
            s_cty[s_ncty].ci = (int16_t)ci;
            s_cty[s_ncty].count = cnt[ci];
            s_ncty++;
        }
    }
    qsort(s_cty, (size_t)s_ncty, sizeof(country_t), cmp_country);
}

static int cmp_float(const void *a, const void *b)
{
    const float d = *(const float *)a - *(const float *)b;
    return d < 0 ? -1 : d > 0 ? 1 : 0;
}

/* list a country's stations and move the map onto most of them (5th..95th percentile: not the far islands) */
static void open_country(const char cc[2])
{
    const int n = radiomap_count();
    const rm_station_t *a = radiomap_station(0);
    s_nrows = 0;
    for (int i = 0; a && i < n && s_nrows < LIST_CAP; i++) {
        if (a[i].cc[0] == cc[0] && a[i].cc[1] == cc[1]) {
            s_rows[s_nrows++] = i;
        }
    }
    if (!s_nrows) {
        return;
    }
    s_list_cc[0] = cc[0];
    s_list_cc[1] = cc[1];
    s_list_from = M_COUNTRIES;
    float *xs = heap_caps_malloc(sizeof(float) * 2 * (size_t)s_nrows, MALLOC_CAP_SPIRAM);
    if (xs) {
        float *ys = xs + s_nrows;
        for (int k = 0; k < s_nrows; k++) {
            xs[k] = a[s_rows[k]].x;
            ys[k] = a[s_rows[k]].y;
        }
        qsort(xs, (size_t)s_nrows, sizeof(float), cmp_float);
        qsort(ys, (size_t)s_nrows, sizeof(float), cmp_float);
        const int lo = s_nrows >= 20 ? s_nrows / 20 : 0, hi = s_nrows >= 20 ? s_nrows - 1 - s_nrows / 20 : s_nrows - 1;
        const float bw = fmaxf(xs[hi] - xs[lo], 1e-4f), bh = fmaxf(ys[hi] - ys[lo], 1e-4f);
        const float need = fminf(MAP_W * 0.8f / bw, MAP_H * 0.8f / bh);
        const int z = (int)floorf(log2f(need / MAP_W));
        set_zoom(z > ZMAX - 1 ? ZMAX - 1 : z);
        s_v.cx = (xs[lo] + xs[hi]) / 2.0f;
        s_v.cy = (ys[lo] + ys[hi]) / 2.0f;
        clamp_view(&s_v);
        heap_caps_free(xs);
    }
    render();
    show_mode(M_LIST, true);
}

static void open_bubble(int b)
{
    const int n = radiomap_count();
    const rm_station_t *a = radiomap_station(0);
    s_nrows = 0;
    for (int i = 0; a && i < n && s_nrows < LIST_CAP; i++) {
        const int q = square_of(a[i].x, a[i].y);
        if (q >= 0 && s_owner[q] == b) {
            s_rows[s_nrows++] = i;
        }
    }
    s_list_cc[0] = 0;
    s_list_from = M_VIEW;
    show_mode(M_LIST, true);
}

static void panel_text(void)
{
    char t[160];
    const rm_station_t *a = radiomap_station(0);
    if (s_mode == M_VIEW) {
        int best = -1, bn = 0;
        for (int ci = 0; ci < 26 * 26; ci++) {
            if (s_vcc[ci] > bn) {
                bn = s_vcc[ci];
                best = ci;
            }
        }
        if (!s_view_total) {
            set_text_if_changed(s_place, s_count_seen > 0 ? "No stations here" : "Loading the stations...");
            set_text_if_changed(s_place_sub, s_count_seen > 0 ? "Move the map or zoom out" : "");
            return;
        }
        if (best >= 0 && bn * 10 >= s_view_total * 7) {
            const char cc[2] = {(char)('A' + best / 26), (char)('A' + best % 26)};
            set_text_if_changed(s_place, radiomap_country(cc));
        } else {
            set_text_if_changed(s_place, s_v.zoom == 0 ? "The world" : "On the map");
        }
        if (s_view_total > s_nview) {
            snprintf(t, sizeof(t), "%d stations, the %d most listened", s_view_total, s_nview);
        } else {
            snprintf(t, sizeof(t), "%d %s, most listened first", s_view_total,
                     s_view_total == 1 ? "station" : "stations");
        }
        set_text_if_changed(s_place_sub, t);
    } else if (s_mode == M_COUNTRIES) {
        set_text_if_changed(s_place, "Countries");
        if (s_ncty) {
            snprintf(t, sizeof(t), "%d, by number of stations", s_ncty);
            set_text_if_changed(s_place_sub, t);
        } else {
            set_text_if_changed(s_place_sub, "Loading the stations...");
        }
    } else {
        if (s_list_cc[0]) {
            set_text_if_changed(s_place, radiomap_country(s_list_cc));
        } else if (a && s_nrows) {
            const rm_station_t *st = &a[s_rows[0]];
            const char *reg = radiomap_str(st->region);
            snprintf(t, sizeof(t), "%s%s%s", reg, reg[0] ? ", " : "", radiomap_country(st->cc));
            set_text_if_changed(s_place, t);
        }
        snprintf(t, sizeof(t), "%d %s, most listened first", s_nrows, s_nrows == 1 ? "station" : "stations");
        set_text_if_changed(s_place_sub, t);
    }
}

/* ------------------------------------------------------------------ playing */

static void step(int dir);

static bool play_at(int pos)
{
    const int n = s_npl;
    if (pos < 0 || pos >= n) {
        return false;
    }
    const int i = s_pl[pos];
    const rm_station_t *st = radiomap_station(i);
    if (!st || !media_stream_play(radiomap_str(st->url), radiomap_str(st->name), step)) {
        return false;
    }
    s_play = i;
    s_pl_pos = pos;
    radiomap_click(i);
    s_recompose = true;
    return true;
}

/* previous / next from the media layer (any task) */
static void step(int dir)
{
    const int n = s_npl;
    if (n <= 0) {
        return;
    }
    int pos = s_pl_pos;
    for (int tries = 0; tries < n && tries < 8; tries++) {
        pos = ((pos < 0 ? 0 : pos + dir) % n + n) % n;
        if (play_at(pos)) {
            return;
        }
    }
}

/* play rows[pos]; later previous / next go through rows */
static void play_from(const int *rows, int n, int pos)
{
    if (!wifi_manager_connected()) {
        ui_toast("Web radio needs Wi-Fi (Settings - Wi-Fi)");
        return;
    }
    s_npl = 0;
    if (rows != s_pl) {
        memcpy(s_pl, rows, sizeof(int) * (size_t)n);
    }
    s_npl = n;
    if (!play_at(pos)) {
        ui_toast("Could not start this station");
    }
    lv_obj_invalidate(s_list.obj);
}

static void station_row(lv_layer_t *layer, const lv_area_t *r, bool pressed, int i, bool show_country)
{
    const rm_station_t *st = radiomap_station(i);
    if (!st) {
        return;
    }
    const bool cur = i == s_play;
    if (cur || pressed) {
        ui_vlist_fill(layer, pressed ? COL_PRESSED : COL_CONTROL, r->x1 + 6, r->y1 + 3, r->x2 - 6, r->y2 - 3, 8);
    }
    if (cur) {
        ui_vlist_fill(layer, COL_ACCENT, r->x1 + 6, r->y1 + 12, r->x1 + 9, r->y2 - 12, 2);
    }
    const lv_area_t r1 = {r->x1, r->y1 + 5, r->x2, r->y1 + 29}, r2 = {r->x1, r->y1 + 29, r->x2, r->y2 - 5};
    ui_vlist_text(layer, &ui_font_16, cur ? COL_ACCENT : COL_TEXT, LV_TEXT_ALIGN_LEFT, r->x1 + 18, r->x2 - 14, &r1,
                  radiomap_str(st->name));
    char sub[160], kb[16] = "";
    if (st->kbps) {
        snprintf(kb, sizeof(kb), " %u kbps", st->kbps);
    }
    const char *reg = radiomap_str(st->region);
    if (show_country) {
        snprintf(sub, sizeof(sub), "%s%s  \xC2\xB7  %s%s%s", radiomap_codec_name(st->codec), kb, reg,
                 reg[0] ? ", " : "", radiomap_country(st->cc));
    } else {
        snprintf(sub, sizeof(sub), "%s%s%s%s", radiomap_codec_name(st->codec), kb, reg[0] ? "  \xC2\xB7  " : "", reg);
    }
    ui_vlist_text(layer, &ui_font_14, COL_DIM, LV_TEXT_ALIGN_LEFT, r->x1 + 18, r->x2 - 14, &r2, sub);
}

static void list_draw(ui_vlist_t *v, int row, lv_layer_t *layer, const lv_area_t *r, bool pressed)
{
    (void)v;
    if (s_mode == M_VIEW && row < s_nview) {
        station_row(layer, r, pressed, s_view[row], true);
    } else if (s_mode == M_LIST && row < s_nrows) {
        station_row(layer, r, pressed, s_rows[row], !s_list_cc[0]);
    } else if (s_mode == M_COUNTRIES && row < s_ncty) {
        if (pressed) {
            ui_vlist_fill(layer, COL_PRESSED, r->x1 + 6, r->y1 + 3, r->x2 - 6, r->y2 - 3, 8);
        }
        const int ci = s_cty[row].ci;
        const char cc[2] = {(char)('A' + ci / 26), (char)('A' + ci % 26)};
        char n[16];
        snprintf(n, sizeof(n), "%d", s_cty[row].count);
        ui_vlist_text(layer, &ui_font_16, COL_TEXT, LV_TEXT_ALIGN_LEFT, r->x1 + 18, r->x2 - 80, r,
                      radiomap_country(cc));
        ui_vlist_text(layer, &ui_font_14, COL_DIM, LV_TEXT_ALIGN_RIGHT, r->x2 - 76, r->x2 - 18, r, n);
    }
}

static void list_click(ui_vlist_t *v, int row)
{
    (void)v;
    if (s_mode == M_VIEW && row < s_nview) {
        play_from(s_view, s_nview, row);
    } else if (s_mode == M_LIST && row < s_nrows) {
        play_from(s_rows, s_nrows, row);
    } else if (s_mode == M_COUNTRIES && row < s_ncty) {
        const int ci = s_cty[row].ci;
        const char cc[2] = {(char)('A' + ci / 26), (char)('A' + ci % 26)};
        open_country(cc);
    }
}

/* ------------------------------------------------------------------ map input */

static void tap(int x, int y)
{
    int best = -1;
    float bd = 1e9f;
    for (int b = 0; b < s_nb; b++) {
        if (s_owner[b] != b) {
            continue;
        }
        const float dx = s_b[b].sx - (float)x, dy = s_b[b].sy - (float)y;
        const float d = dx * dx + dy * dy, rr = (float)(s_b[b].r + 10);
        if (d <= rr * rr && d < bd) {
            bd = d;
            best = b;
        }
    }
    if (best < 0) {
        return;
    }
    const bubble_t *p = &s_b[best];
    if (p->count == 1) {
        /* one station: play it; previous / next go through the stations on the map */
        int pos = -1;
        for (int k = 0; k < s_nview; k++) {
            if (s_view[k] == p->first) {
                pos = k;
            }
        }
        if (pos >= 0) {
            play_from(s_view, s_nview, pos);
            if (s_mode == M_VIEW) {
                ui_vlist_show_row(&s_list, pos, false, true);
            }
        } else {
            const int one = p->first;
            play_from(&one, 1, 0);
        }
    } else if (p->count <= FEW || s_v.zoom >= ZMAX) {
        open_bubble(best);
    } else {
        s_v.cx += (p->sx - MAP_W / 2.0f) / s_v.scale;
        s_v.cy += (p->sy - MAP_H / 2.0f) / s_v.scale;
        set_zoom(s_v.zoom + 2);
        clamp_view(&s_v);
        render();
        show_mode(M_VIEW, true);
    }
}

/* the move a drag of (dx, dy) makes, held inside the map's edges */
static void drag_limit(int32_t *dx, int32_t *dy)
{
    wm_view_t v = s_v;
    v.cx -= (float)*dx / v.scale;
    v.cy -= (float)*dy / v.scale;
    clamp_view(&v);
    *dx = (int32_t)lroundf((s_v.cx - v.cx) * s_v.scale);
    *dy = (int32_t)lroundf((s_v.cy - v.cy) * s_v.scale);
}

static void drag_end(void)
{
    int32_t dx = s_dx, dy = s_dy;
    drag_limit(&dx, &dy);
    s_v.cx -= (float)dx / s_v.scale;
    s_v.cy -= (float)dy / s_v.scale;
    clamp_view(&s_v);
    lv_obj_set_pos(s_img, 0, 0);
    render();
    if (s_mode == M_VIEW) {
        show_mode(M_VIEW, true);
    }
}

static void map_cb(lv_event_t *e)
{
    const lv_event_code_t code = lv_event_get_code(e);
    lv_indev_t *in = lv_indev_active();
    if (!in) {
        return;
    }
    if (code == LV_EVENT_PRESSED) {
        s_drag = false;
        s_dx = s_dy = s_drag_sum = 0;
    } else if (code == LV_EVENT_PRESSING) {
        lv_point_t d;
        lv_indev_get_vect(in, &d);
        s_dx += d.x;
        s_dy += d.y;
        s_drag_sum += LV_ABS(d.x) + LV_ABS(d.y);
        if (s_drag_sum > 14) {
            s_drag = true;
        }
        if (s_drag) {
            int32_t dx = s_dx, dy = s_dy;
            drag_limit(&dx, &dy);
            lv_obj_set_pos(s_img, dx, dy);
        }
    } else if (code == LV_EVENT_RELEASED || code == LV_EVENT_PRESS_LOST) {
        if (s_drag) {
            s_drag = false;
            drag_end();
        } else if (code == LV_EVENT_RELEASED) {
            lv_point_t p;
            lv_indev_get_point(in, &p);
            lv_area_t a;
            lv_obj_get_coords(s_box, &a);
            tap(p.x - a.x1, p.y - a.y1);
        }
    }
}

static void zoom_by(int dz)
{
    const int z = s_v.zoom + dz;
    if (z < 0 || z > ZMAX) {
        return;
    }
    set_zoom(z);
    clamp_view(&s_v);
    render();
    if (s_mode == M_VIEW) {
        show_mode(M_VIEW, true);
    }
}

static void zin_cb(lv_event_t *e)
{
    (void)e;
    zoom_by(1);
}

static void zout_cb(lv_event_t *e)
{
    (void)e;
    zoom_by(-1);
}

static void world_cb(lv_event_t *e)
{
    (void)e;
    set_zoom(0);
    s_v.cx = 0.5f;
    s_v.cy = 0.40f;
    clamp_view(&s_v);
    render();
    show_mode(M_VIEW, true);
}

/* ------------------------------------------------------------------ buttons */

static void seg_cb(lv_event_t *e)
{
    const uint32_t i = lv_buttonmatrix_get_selected_button(lv_event_get_target(e));
    if (i == 1) {
        countries_build();
        show_mode(M_COUNTRIES, true);
    } else if (i == 0) {
        show_mode(M_VIEW, true);
    }
}

static void back_cb(lv_event_t *e)
{
    (void)e;
    if (s_list_from == M_COUNTRIES) {
        countries_build();
    }
    show_mode(s_list_from, true);
}

static void close_cb(lv_event_t *e)
{
    (void)e;
    if (s_modal) {
        lv_obj_delete_async(s_modal);
    }
}

static void list_page_cb(lv_event_t *e)
{
    (void)e;
    ui_webradio_open();
}

static void update_cb(lv_event_t *e)
{
    (void)e;
    if (!wifi_manager_connected()) {
        ui_toast("Needs Wi-Fi (Settings - Wi-Fi)");
        return;
    }
    radiomap_start(true);
}

static void stop_cb(lv_event_t *e)
{
    (void)e;
    if (media_webradio_playing()) {
        media_stop();
    } else if (s_pl_pos >= 0 && s_pl_pos < s_npl) {
        play_from(s_pl, s_npl, s_pl_pos);
    }
}

static void vol_cb(lv_event_t *e)
{
    audio_out_set_volume((int)lv_slider_get_value(lv_event_get_target(e)));
    char b[12];
    snprintf(b, sizeof(b), "%d %%", audio_out_get_volume());
    set_text_if_changed(s_vol_val, b);
}

/* ------------------------------------------------------------------ refresh */

static void status_text(void)
{
    rm_status_t st;
    radiomap_get_status(&st);
    char t[160];
    switch (st.state) {
    case RM_LOADING:
        if (st.kbytes) {
            snprintf(t, sizeof(t), "Loading: %d stations (%.1f of ~16 MB)", st.count, st.kbytes / 1024.0f);
        } else {
            snprintf(t, sizeof(t), "Loading the station list...");
        }
        break;
    case RM_READY:
        snprintf(t, sizeof(t), "%d stations  \xC2\xB7  %d countries  \xC2\xB7  radio-browser.info%s%s", st.count,
                 st.countries, st.error[0] ? "  \xC2\xB7  " : "", st.error);
        break;
    case RM_ERROR:
        snprintf(t, sizeof(t), "%s", st.error);
        break;
    default:
        t[0] = 0;
        break;
    }
    set_text_if_changed(s_status, t);
}

static void np_text(void)
{
    net_audio_status_t na;
    net_audio_get_status(&na);
    const bool on = media_webradio_playing();
    const rm_station_t *st = s_play >= 0 ? radiomap_station(s_play) : NULL;
    set_text_if_changed(s_np_name, st ? radiomap_str(st->name) : on ? na.title : "Nothing playing");
    set_text_if_changed(s_np_title, on ? (na.playing ? (na.artist[0] ? na.artist : na.title) : "Connecting...")
                                       : st ? "Stopped" : "Tap a station to play it");
    button_set_text(s_stop, on ? LV_SYMBOL_STOP : LV_SYMBOL_PLAY);
    sync_slider(s_vol, audio_out_get_volume());
    char b[12];
    snprintf(b, sizeof(b), "%d %%", audio_out_get_volume());
    set_text_if_changed(s_vol_val, b);
}

void ui_radiomap_request(const char *cmd)
{
    if (!s_req_set) {
        snprintf(s_req, sizeof(s_req), "%s", cmd);
        s_req_set = true;
    }
}

/* console tests: "view <zoom> <lon> <lat>", "tap <x> <y>" (on the map), "country <CC>", "list <row>" (tap a row),
 * "mode view|countries", "bench" (time a map drawing and 10 shifted screen refreshes) */
static void request(const char *r)
{
    float lon, lat;
    int z, x, y;
    char cc[4];
    if (sscanf(r, "view %d %f %f", &z, &lon, &lat) == 3) {
        set_zoom(z);
        wm_project(lon, lat, &s_v.cx, &s_v.cy);
        clamp_view(&s_v);
        render();
        show_mode(M_VIEW, true);
    } else if (sscanf(r, "tap %d %d", &x, &y) == 2) {
        tap(x, y);
    } else if (sscanf(r, "country %2s", cc) == 1) {
        open_country(cc);
    } else if (sscanf(r, "list %d", &x) == 1) {
        list_click(&s_list, x);
    } else if (!strcmp(r, "mode countries")) {
        countries_build();
        show_mode(M_COUNTRIES, true);
    } else if (!strcmp(r, "mode view")) {
        show_mode(M_VIEW, true);
    } else if (!strcmp(r, "bench")) {
        int64_t t0 = esp_timer_get_time();
        render();
        const int draw = (int)((esp_timer_get_time() - t0) / 1000);
        lv_refr_now(NULL);
        const int full = (int)((esp_timer_get_time() - t0) / 1000);
        t0 = esp_timer_get_time();
        for (int k = 1; k <= 10; k++) {
            lv_obj_set_pos(s_img, k * 6, k * 3);
            lv_refr_now(NULL);
        }
        const int shift = (int)((esp_timer_get_time() - t0) / 10000);
        lv_obj_set_pos(s_img, 0, 0);
        t0 = esp_timer_get_time();
        compose();
        const int comp = (int)((esp_timer_get_time() - t0) / 1000);
        ESP_LOGI(TAG, "bench zoom %d: map + bubbles %d ms (bubbles alone %d ms, %d), with screen refresh %d ms, "
                      "one shifted refresh %d ms",
                 s_v.zoom, draw, comp, s_nb, full, shift);
    }
    ESP_LOGI(TAG, "%s: zoom %d, %d bubbles, %d in view, mode %d, %d rows, playing %d", r, s_v.zoom, s_nb,
             s_view_total, s_mode, s_mode == M_VIEW ? s_nview : s_mode == M_COUNTRIES ? s_ncty : s_nrows, s_play);
}

static void tmr_cb(lv_timer_t *t)
{
    (void)t;
    static int tick;
    tick++;
    if (s_req_set) {
        request(s_req);
        s_req_set = false;
    }
    const int n = radiomap_count();
    if (n < s_count_seen) { /* the list was reloaded: indexes changed */
        s_npl = 0;
        s_pl_pos = -1;
        s_play = -1;
        s_nrows = 0;
        s_recompose = true;
        if (s_mode == M_LIST) {
            show_mode(M_VIEW, true);
        }
    }
    if (s_drag) {
        return;
    }
    /* stations arriving: new bubbles now and then (the land is not drawn again) */
    if (s_recompose || (n != s_count_seen && lv_tick_elaps(s_compose_ms) > 1500)) {
        s_recompose = false;
        compose();
        if (s_mode == M_VIEW) {
            ui_vlist_set_count(&s_list, s_nview);
        } else if (s_mode == M_COUNTRIES && tick % 30 == 0) {
            countries_build();
            ui_vlist_set_count(&s_list, s_ncty);
        }
        panel_text();
    }
    if (tick % 15 == 0) {
        status_text();
        np_text();
    }
}

static void free_bufs(void *p)
{
    (void)p;
    if (s_modal) {
        return; /* opened again */
    }
    if (s_buf) {
        lv_draw_buf_destroy(s_buf);
        s_buf = NULL;
    }
    heap_caps_free(s_base);
    s_base = NULL;
}

static void deleted_cb(lv_event_t *e)
{
    (void)e;
    if (s_tmr) {
        lv_timer_delete(s_tmr);
        s_tmr = NULL;
    }
    s_modal = NULL;
    lv_async_call(free_bufs, NULL);
}

void ui_radiomap_open(void)
{
    if (s_modal) {
        return;
    }
    if (!s_rows) {
        s_rows = heap_caps_malloc(sizeof(int) * LIST_CAP, MALLOC_CAP_SPIRAM);
        s_pl = heap_caps_malloc(sizeof(int) * LIST_CAP, MALLOC_CAP_SPIRAM);
        s_view = heap_caps_malloc(sizeof(int) * VIEW_MAX, MALLOC_CAP_SPIRAM);
        if (!s_rows || !s_pl || !s_view) {
            heap_caps_free(s_rows);
            heap_caps_free(s_pl);
            heap_caps_free(s_view);
            s_rows = s_pl = s_view = NULL;
            ui_toast("Out of memory");
            return;
        }
    }
    if (!s_buf) {
        s_buf = lv_draw_buf_create(MAP_W, MAP_H, LV_COLOR_FORMAT_RGB565, 0);
    }
    if (!s_base && s_buf) {
        s_stride = (int)(s_buf->header.stride / 2);
        s_base = heap_caps_malloc((size_t)s_stride * 2 * MAP_H, MALLOC_CAP_SPIRAM);
    }
    if (!s_buf || !s_base) {
        ui_toast("Out of memory");
        return;
    }
    static bool inited;
    if (!inited) {
        extern const uint8_t worldmap_bin_start[] asm("_binary_worldmap_bin_start");
        extern const uint8_t worldmap_bin_end[] asm("_binary_worldmap_bin_end");
        inited = wm_init(worldmap_bin_start, (uint32_t)(worldmap_bin_end - worldmap_bin_start));
    }
    radiomap_start(false);
    if (radiomap_count() < s_count_seen) {
        s_npl = 0;
        s_play = -1;
        s_pl_pos = -1;
        s_nrows = 0;
    }
    if (s_mode == M_LIST && !s_nrows) {
        s_mode = M_VIEW;
    }

    s_modal = make_modal("");
    lv_obj_add_event_cb(s_modal, deleted_cb, LV_EVENT_DELETE, NULL);
    lv_obj_delete(lv_obj_get_child(s_modal, 0));
    make_button(s_modal, 12, 8, 110, 44, LV_SYMBOL_LEFT "  Back", close_cb, NULL);
    make_label(s_modal, &ui_font_20, 138, 6, "World radio");
    s_status = make_label(s_modal, &ui_font_14, 138, 34, "");
    lv_obj_set_size(s_status, P_X - 8 - 52 - 8 - 132 - 8 - 138, lv_font_get_line_height(&ui_font_14));
    lv_label_set_long_mode(s_status, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_style_text_color(s_status, ui_hex(COL_DIM), 0);
    make_button(s_modal, P_X - 8 - 52 - 8 - 132, 8, 132, 44, LV_SYMBOL_LIST "  My list", list_page_cb, NULL);
    make_button(s_modal, P_X - 8 - 52, 8, 52, 44, LV_SYMBOL_REFRESH, update_cb, NULL);
    static const char *map[] = {"On the map", "Countries", ""};
    s_seg = lv_buttonmatrix_create(s_modal);
    lv_buttonmatrix_set_map(s_seg, map);
    lv_buttonmatrix_set_button_ctrl_all(s_seg, LV_BUTTONMATRIX_CTRL_CHECKABLE);
    lv_buttonmatrix_set_one_checked(s_seg, true);
    lv_obj_set_pos(s_seg, P_X, 8);
    lv_obj_set_size(s_seg, P_W, 44);
    lv_obj_set_style_pad_all(s_seg, 3, 0);
    lv_obj_set_style_text_font(s_seg, &ui_font_16, 0);
    lv_obj_add_event_cb(s_seg, seg_cb, LV_EVENT_VALUE_CHANGED, NULL);

    /* the map: a clipping box; the canvas in it moves while a finger drags */
    s_box = lv_obj_create(s_modal);
    lv_obj_set_pos(s_box, MAP_X, MAP_Y);
    lv_obj_set_size(s_box, MAP_W, MAP_H);
    lv_obj_set_style_pad_all(s_box, 0, 0);
    lv_obj_set_style_border_width(s_box, 0, 0);
    lv_obj_set_style_radius(s_box, 0, 0);
    lv_obj_set_style_bg_color(s_box, ui_hex(COL_PLOT_BG), 0);
    lv_obj_add_flag(s_box, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_PRESS_LOCK);
    lv_obj_remove_flag(s_box, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_GESTURE_BUBBLE);
    lv_obj_add_event_cb(s_box, map_cb, LV_EVENT_ALL, NULL);
    s_img = lv_canvas_create(s_box);
    lv_canvas_set_draw_buf(s_img, s_buf);
    lv_obj_set_pos(s_img, 0, 0);
    lv_obj_remove_flag(s_img, LV_OBJ_FLAG_CLICKABLE);
    const int zx = MAP_W - 60;
    make_button(s_box, zx, 8, 52, 52, LV_SYMBOL_PLUS, zin_cb, NULL);
    make_button(s_box, zx, 68, 52, 52, LV_SYMBOL_MINUS, zout_cb, NULL);
    make_button(s_box, zx, 128, 52, 52, LV_SYMBOL_HOME, world_cb, NULL);

    /* the panel: what is on the map / the countries / one country; what plays; volume */
    lv_obj_t *p = lv_obj_create(s_modal);
    lv_obj_set_pos(p, P_X, MAP_Y);
    lv_obj_set_size(p, P_W, P_H);
    lv_obj_set_style_pad_all(p, 0, 0);
    lv_obj_set_style_border_width(p, 0, 0);
    lv_obj_set_style_radius(p, 10, 0);
    lv_obj_set_style_bg_color(p, ui_hex(COL_CARD), 0);
    lv_obj_remove_flag(p, LV_OBJ_FLAG_SCROLLABLE);
    s_back = make_button(p, 8, 8, 44, 44, LV_SYMBOL_LEFT, back_cb, NULL);
    s_place = make_label(p, &ui_font_16, 16, 9, "");
    s_place_sub = make_label(p, &ui_font_14, 16, 33, "");
    lv_label_set_long_mode(s_place, LV_LABEL_LONG_MODE_DOTS);
    lv_label_set_long_mode(s_place_sub, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_style_text_color(s_place_sub, ui_hex(COL_DIM), 0);
    ui_vlist_create(&s_list, p, ROW_H, list_draw, list_click);
    lv_obj_set_pos(s_list.obj, 0, HEAD_H);
    lv_obj_set_size(s_list.obj, P_W, P_H - HEAD_H - NP_H);
    s_list.empty = "";
    lv_obj_t *np = lv_obj_create(p);
    lv_obj_set_pos(np, 0, P_H - NP_H);
    lv_obj_set_size(np, P_W, NP_H);
    lv_obj_set_style_pad_all(np, 0, 0);
    lv_obj_set_style_border_width(np, 0, 0);
    lv_obj_set_style_radius(np, 10, 0);
    lv_obj_set_style_bg_color(np, ui_hex(COL_CONTROL), 0);
    lv_obj_remove_flag(np, LV_OBJ_FLAG_SCROLLABLE);
    s_np_name = make_label(np, &ui_font_16, 14, 9, "");
    s_np_title = make_label(np, &ui_font_14, 14, 32, "");
    lv_obj_set_width(s_np_name, P_W - 28);
    lv_obj_set_width(s_np_title, P_W - 28);
    lv_label_set_long_mode(s_np_name, LV_LABEL_LONG_MODE_DOTS);
    lv_label_set_long_mode(s_np_title, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_style_text_color(s_np_name, ui_hex(COL_ACCENT), 0);
    lv_obj_set_style_text_color(s_np_title, ui_hex(COL_DIM), 0);
    s_stop = make_button(np, 10, 56, 52, 44, LV_SYMBOL_STOP, stop_cb, NULL);
    s_vol = make_slider(np, 80, 69, P_W - 80 - 66, 0, 100, audio_out_get_volume(), vol_cb);
    s_vol_val = make_label(np, &ui_font_14, P_W - 56, 68, "");
    lv_obj_set_width(s_vol_val, 46);
    lv_obj_set_style_text_align(s_vol_val, LV_TEXT_ALIGN_RIGHT, 0);

    clamp_view(&s_v);
    render();
    if (s_mode == M_COUNTRIES || (s_mode == M_LIST && s_list_from == M_COUNTRIES)) {
        countries_build();
    }
    show_mode(s_mode, false);
    status_text();
    np_text();
    s_tmr = lv_timer_create(tmr_cb, 33, NULL);
}
