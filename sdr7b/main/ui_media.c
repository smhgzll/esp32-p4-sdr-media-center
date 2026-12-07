/*
 * MEDIA tab: the sources as cards with their state (media.c), the common "now playing" panel for whatever holds
 * the audio output (CD, music files, AirPlay, DLNA, web radio) with a measured spectrum strip, and the bottom bar
 * (equaliser, outputs, volume). LVGL task only.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "esp_heap_caps.h"
#include "esp_timer.h"

#include "audio_out.h"
#include "cd_player.h"
#include "media.h"
#include "media_file.h"
#include "media_usb.h"
#include "media_viz.h"
#include "net_audio.h"
#include "sdcard.h"
#include "ui_priv.h"

#define LEFT_W 600
#define CARD_COLS 4
#define CARD_ROWS 3
#define CARD_GAP 8
#define PANEL_X (12 + LEFT_W + 12)
#define PANEL_W (SCR_W - PANEL_X - 12)
#define BAR_Y (PAGE_H - 64)
#define STRIP_BARS 48

static lv_obj_t *s_page;
static struct {
    lv_obj_t *card, *state, *detail;
    int shown; /* media_src_state_t the styles show, -1 = none yet */
} s_cards[MS_COUNT];
static lv_obj_t *s_np_src, *s_np_title, *s_np_artist, *s_np_album, *s_np_fmt, *s_np_bar, *s_np_pos, *s_np_len;
static lv_obj_t *s_btn_play, *s_btn_shuffle, *s_btn_repeat, *s_art, *s_art_ph;
static lv_obj_t *s_strip, *s_strip_bars;
static lv_obj_t *s_out_bm, *s_vol_sl, *s_vol_lbl;
static uint32_t s_shown_gen = UINT32_MAX;

/* ------------------------------------------------------------------ bar graph widget (shared with ui_np.c) */

typedef struct {
    int n, gap;
    lv_color_t col, cap_col;
    int16_t h[UI_BARS_MAX], cap[UI_BARS_MAX];
} bars_t;

static void bars_draw_cb(lv_event_t *e)
{
    lv_obj_t *o = lv_event_get_current_target(e);
    const bars_t *b = lv_obj_get_user_data(o);
    if (!b || b->n <= 0) {
        return;
    }
    lv_layer_t *layer = lv_event_get_layer(e);
    lv_area_t c;
    lv_obj_get_coords(o, &c);
    const int w = lv_area_get_width(&c), hh = lv_area_get_height(&c);
    const int slot = w / b->n;
    const int x0 = c.x1 + (w - b->n * slot) / 2;
    lv_draw_rect_dsc_t d;
    lv_draw_rect_dsc_init(&d);
    d.bg_opa = LV_OPA_COVER;
    d.bg_color = b->col;
    for (int i = 0; i < b->n; i++) {
        const int h = b->h[i] > hh ? hh : b->h[i];
        if (h <= 0) {
            continue;
        }
        const lv_area_t r = {x0 + i * slot + b->gap / 2, c.y2 - h + 1, x0 + (i + 1) * slot - 1 - (b->gap - b->gap / 2),
                             c.y2};
        lv_draw_rect(layer, &d, &r);
    }
    d.bg_color = b->cap_col;
    for (int i = 0; i < b->n; i++) {
        if (b->cap[i] < 0) {
            continue;
        }
        const int y = c.y2 - (b->cap[i] > hh - 2 ? hh - 2 : b->cap[i]);
        const lv_area_t r = {x0 + i * slot + b->gap / 2, y - 1, x0 + (i + 1) * slot - 1 - (b->gap - b->gap / 2), y};
        lv_draw_rect(layer, &d, &r);
    }
}

static void bars_deleted_cb(lv_event_t *e)
{
    lv_free(lv_event_get_user_data(e));
}

lv_obj_t *ui_bars_create(lv_obj_t *parent, int x, int y, int w, int h, int n, int gap, uint32_t col, uint32_t cap_col)
{
    lv_obj_t *o = lv_obj_create(parent);
    lv_obj_remove_style_all(o);
    lv_obj_set_pos(o, x, y);
    lv_obj_set_size(o, w, h);
    lv_obj_remove_flag(o, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);
    bars_t *b = lv_malloc_zeroed(sizeof(bars_t));
    if (!b) {
        return o;
    }
    b->n = n > UI_BARS_MAX ? UI_BARS_MAX : n;
    b->gap = gap;
    b->col = ui_hex(col);
    b->cap_col = ui_hex(cap_col);
    for (int i = 0; i < UI_BARS_MAX; i++) {
        b->cap[i] = -1;
    }
    lv_obj_set_user_data(o, b);
    lv_obj_add_event_cb(o, bars_draw_cb, LV_EVENT_DRAW_MAIN, NULL);
    lv_obj_add_event_cb(o, bars_deleted_cb, LV_EVENT_DELETE, b);
    return o;
}

void ui_bars_update(lv_obj_t *bars, const int16_t *h, const int16_t *cap)
{
    bars_t *b = bars ? lv_obj_get_user_data(bars) : NULL;
    if (!b) {
        return;
    }
    bool changed = false;
    for (int i = 0; i < b->n; i++) {
        const int16_t nc = cap ? cap[i] : -1;
        if (b->h[i] != h[i] || b->cap[i] != nc) {
            b->h[i] = h[i];
            b->cap[i] = nc;
            changed = true;
        }
    }
    if (changed) {
        lv_obj_invalidate(bars); /* one area for the whole graph */
    }
}

/* ------------------------------------------------------------------ visualiser data (shared with ui_np.c) */

static mv_spectrum_t *s_spec;
static mv_vu_t s_vu;
static float *s_lr;
static uint32_t s_viz_w;
static int64_t s_viz_t;

bool ui_viz_update(void)
{
    if (!s_spec) {
        s_spec = heap_caps_malloc(sizeof(mv_spectrum_t), MALLOC_CAP_SPIRAM);
        s_lr = heap_caps_malloc(sizeof(float) * 2 * MV_FFT_N, MALLOC_CAP_SPIRAM);
        if (!s_spec || !s_lr) {
            heap_caps_free(s_spec);
            heap_caps_free(s_lr);
            s_spec = NULL;
            s_lr = NULL;
            return false;
        }
        mv_spectrum_init(s_spec, STRIP_BARS, 30.0f, 16000.0f, 48000.0f);
        mv_vu_init(&s_vu);
    }
    const int64_t now = esp_timer_get_time();
    float dt = s_viz_t ? (float)(now - s_viz_t) / 1e6f : 0.033f;
    s_viz_t = now;
    if (dt > 0.2f) {
        dt = 0.2f;
    }
    const uint32_t w = audio_out_viz_read(s_lr, MV_FFT_N);
    uint32_t fresh = w - s_viz_w;
    s_viz_w = w;
    if (fresh > MV_FFT_N) {
        fresh = MV_FFT_N;
    }
    if (fresh == 0) {
        memset(s_lr, 0, sizeof(float) * 2 * MV_FFT_N); /* nothing plays: the bars fall */
    }
    mv_spectrum_run(s_spec, s_lr, dt);
    mv_vu_run(&s_vu, s_lr + 2 * (MV_FFT_N - fresh), fresh, dt);
    return true;
}

const mv_spectrum_t *ui_viz_spectrum(void)
{
    return s_spec;
}

const mv_vu_t *ui_viz_vu(void)
{
    return &s_vu;
}

/* ------------------------------------------------------------------ shared small widgets */

static void out_cb(lv_event_t *e)
{
    lv_obj_t *bm = lv_event_get_target(e);
    uint8_t m = 0;
    for (uint32_t i = 0; i < 3; i++) {
        if (lv_buttonmatrix_has_button_ctrl(bm, i, LV_BUTTONMATRIX_CTRL_CHECKED)) {
            m |= (uint8_t)(1u << i);
        }
    }
    if (!m) {
        m = AUDIO_OUT_SPEAKER; /* at least one output */
        lv_buttonmatrix_set_button_ctrl(bm, 0, LV_BUTTONMATRIX_CTRL_CHECKED);
    }
    audio_out_set_outputs(m);
}

lv_obj_t *ui_outputs_create(lv_obj_t *parent, int x, int y, int w, int h)
{
    static const char *map[] = {LV_SYMBOL_VOLUME_MAX " Speaker", LV_SYMBOL_AUDIO " DAC", LV_SYMBOL_BLUETOOTH " BT",
                                ""};
    lv_obj_t *bm = lv_buttonmatrix_create(parent);
    lv_buttonmatrix_set_map(bm, map);
    lv_buttonmatrix_set_button_ctrl_all(bm, LV_BUTTONMATRIX_CTRL_CHECKABLE | LV_BUTTONMATRIX_CTRL_CLICK_TRIG);
    lv_obj_set_pos(bm, x, y);
    lv_obj_set_size(bm, w, h);
    lv_obj_set_style_pad_all(bm, 3, 0);
    lv_obj_set_style_text_font(bm, &ui_font_16, 0);
    lv_obj_add_event_cb(bm, out_cb, LV_EVENT_VALUE_CHANGED, NULL);
    ui_outputs_sync(bm);
    return bm;
}

void ui_outputs_sync(lv_obj_t *bm)
{
    if (!bm) {
        return;
    }
    const bool ext = audio_out_ext_detected() || audio_out_get_ext_force();
    if (ext) {
        lv_buttonmatrix_clear_button_ctrl(bm, 1, LV_BUTTONMATRIX_CTRL_DISABLED);
    } else {
        lv_buttonmatrix_set_button_ctrl(bm, 1, LV_BUTTONMATRIX_CTRL_DISABLED);
    }
    const uint8_t want = audio_out_get_outputs();
    for (uint32_t i = 0; i < 3; i++) {
        const bool on = (want >> i) & 1;
        if (on != lv_buttonmatrix_has_button_ctrl(bm, i, LV_BUTTONMATRIX_CTRL_CHECKED)) {
            if (on) {
                lv_buttonmatrix_set_button_ctrl(bm, i, LV_BUTTONMATRIX_CTRL_CHECKED);
            } else {
                lv_buttonmatrix_clear_button_ctrl(bm, i, LV_BUTTONMATRIX_CTRL_CHECKED);
            }
        }
    }
}

void ui_toast(const char *text)
{
    lv_obj_t *t = lv_obj_create(lv_layer_top());
    lv_obj_set_style_bg_color(t, ui_hex(COL_CONTROL), 0);
    lv_obj_set_style_bg_opa(t, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(t, ui_hex(COL_BORDER), 0);
    lv_obj_set_style_border_width(t, 1, 0);
    lv_obj_set_style_radius(t, 8, 0);
    lv_obj_set_style_pad_hor(t, 18, 0);
    lv_obj_set_style_pad_ver(t, 10, 0);
    lv_obj_set_size(t, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
    lv_obj_remove_flag(t, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);
    lv_obj_t *l = lv_label_create(t);
    lv_obj_set_style_text_font(l, &ui_font_16, 0);
    lv_obj_set_style_text_color(l, ui_hex(COL_TEXT), 0);
    lv_obj_set_style_max_width(l, SCR_W - 120, 0);
    lv_label_set_long_mode(l, LV_LABEL_LONG_MODE_WRAP);
    lv_label_set_text(l, text);
    lv_obj_align(t, LV_ALIGN_BOTTOM_MID, 0, -24);
    lv_obj_delete_delayed(t, 3000);
}

static uint32_t state_color(media_src_state_t s)
{
    switch (s) {
    case MSS_PLAYING:
        return COL_ACCENT;
    case MSS_READY:
    case MSS_CONNECTED:
        return COL_OK;
    case MSS_BUFFERING:
    case MSS_PAUSED:
        return COL_WARN;
    case MSS_ERROR:
        return COL_BAD;
    default:
        return COL_DIM;
    }
}

/* ------------------------------------------------------------------ cards */

static void card_cb(lv_event_t *e)
{
    const media_src_t s = (media_src_t)(intptr_t)lv_event_get_user_data(e);
    media_src_info_t info[MS_COUNT];
    media_get_sources(info);
    switch (s) {
    case MS_CD: {
        /* a data disc has no CD page content: its files (MP3, FLAC...) open in the browser */
        cd_status_t cd;
        cd_player_get_status(&cd);
        media_usb_status_t us;
        media_usb_get_status(&us);
        if (cd.state == CD_ST_NO_AUDIO && us.cd_mounted) {
            ui_files_open("/cd");
        } else {
            ui_cd_open();
        }
        break;
    }
    case MS_USB:
        if (info[MS_USB].state == MSS_READY || info[MS_USB].state == MSS_PLAYING ||
            info[MS_USB].state == MSS_PAUSED) {
            ui_files_open("/usb");
        } else {
            ui_toast(info[MS_USB].detail);
        }
        break;
    case MS_SD:
        if (sdcard_mount()) {
            ui_files_open(sdcard_root());
        } else {
            ui_toast("No microSD card found");
        }
        break;
    case MS_WEBRADIO:
        ui_radiomap_open();
        break;
    case MS_AIRPLAY:
        if (media_active() == NET_SRC_AIRPLAY) {
            ui_net_open();
        } else {
            ui_toast(info[s].state == MSS_READY ? "On an iPhone, iPad or Mac choose \"SDR7B\" as the speaker"
                                                : info[s].detail);
        }
        break;
    case MS_DLNA:
        if (media_active() == NET_SRC_DLNA) {
            ui_net_open();
        } else {
            ui_toast(info[s].state == MSS_READY
                         ? "In a DLNA app (BubbleUPnP, VLC, Windows \"Cast to device\") choose \"SDR7B\""
                         : info[s].detail);
        }
        break;
    default: {
        char b[96];
        snprintf(b, sizeof(b), "%s: %s", media_src_name(s), info[s].detail);
        ui_toast(b);
        break;
    }
    }
}

static void build_cards(lv_obj_t *p)
{
    static const char *const icons[MS_COUNT] = {
        LV_SYMBOL_DRIVE,     LV_SYMBOL_USB,  LV_SYMBOL_SD_CARD,   LV_SYMBOL_VOLUME_MAX,
        LV_SYMBOL_BLUETOOTH, LV_SYMBOL_WIFI, LV_SYMBOL_HOME,      LV_SYMBOL_DIRECTORY,
        LV_SYMBOL_DOWNLOAD,  LV_SYMBOL_LIST, LV_SYMBOL_VIDEO,     LV_SYMBOL_IMAGE,
    };
    const int cw = (LEFT_W - (CARD_COLS - 1) * CARD_GAP) / CARD_COLS;
    const int top = 44;
    const int ch = (BAR_Y - 8 - top - (CARD_ROWS - 1) * CARD_GAP) / CARD_ROWS;
    lv_obj_t *h = make_label(p, &ui_font_20, 14, 12, "Sources");
    (void)h;
    for (int i = 0; i < MS_COUNT; i++) {
        const int col = i % CARD_COLS, row = i / CARD_COLS;
        lv_obj_t *c = lv_obj_create(p);
        lv_obj_set_pos(c, 12 + col * (cw + CARD_GAP), top + row * (ch + CARD_GAP));
        lv_obj_set_size(c, cw, ch);
        lv_obj_set_style_pad_all(c, 12, 0);
        lv_obj_remove_flag(c, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_add_flag(c, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_set_style_bg_color(c, ui_hex(COL_PRESSED), LV_STATE_PRESSED);
        lv_obj_add_event_cb(c, card_cb, LV_EVENT_CLICKED, (void *)(intptr_t)i);
        lv_obj_t *ic = make_label(c, &ui_font_20, 0, 0, icons[i]);
        lv_obj_set_style_text_color(ic, ui_hex(COL_DIM), 0);
        lv_obj_t *nm = make_label(c, &ui_font_16, 0, 32, media_src_name((media_src_t)i));
        lv_obj_set_width(nm, cw - 24);
        lv_label_set_long_mode(nm, LV_LABEL_LONG_MODE_DOTS);
        s_cards[i].card = c;
        s_cards[i].shown = -1;
        s_cards[i].state = make_label(c, &ui_font_14, 0, 58, "");
        s_cards[i].detail = make_label(c, &ui_font_14, 0, 78, "");
        lv_obj_set_width(s_cards[i].state, cw - 24);
        lv_obj_set_width(s_cards[i].detail, cw - 24);
        lv_label_set_long_mode(s_cards[i].state, LV_LABEL_LONG_MODE_DOTS);
        lv_label_set_long_mode(s_cards[i].detail, LV_LABEL_LONG_MODE_DOTS);
        lv_obj_set_style_text_color(s_cards[i].detail, ui_hex(COL_DIM), 0);
    }
}

static void refresh_cards(void)
{
    media_src_info_t info[MS_COUNT];
    media_get_sources(info);
    for (int i = 0; i < MS_COUNT; i++) {
        set_text_if_changed(s_cards[i].state, media_src_state_name(info[i].state));
        set_text_if_changed(s_cards[i].detail, info[i].detail);
        if (s_cards[i].shown == (int)info[i].state) {
            continue; /* style setters invalidate even when nothing changes */
        }
        s_cards[i].shown = (int)info[i].state;
        lv_obj_set_style_text_color(s_cards[i].state, ui_hex(state_color(info[i].state)), 0);
        lv_obj_set_style_opa(s_cards[i].card, info[i].state == MSS_NOT_AVAILABLE ? LV_OPA_50 : LV_OPA_COVER, 0);
        lv_obj_set_style_border_color(s_cards[i].card,
                                      ui_hex(info[i].state == MSS_PLAYING ? COL_ACCENT : COL_BORDER), 0);
    }
}

/* ------------------------------------------------------------------ now playing panel */

static void play_cb(lv_event_t *e)
{
    (void)e;
    media_play_pause();
}

static void prev_cb(lv_event_t *e)
{
    (void)e;
    media_prev();
}

static void next_cb(lv_event_t *e)
{
    (void)e;
    media_next();
}

static void stop_cb(lv_event_t *e)
{
    (void)e;
    media_stop();
}

static void full_cb(lv_event_t *e)
{
    (void)e;
    ui_np_open();
}

static void shuffle_cb(lv_event_t *e)
{
    (void)e;
    const net_src_t a = media_active();
    if (a == NET_SRC_CD) {
        cd_status_t c;
        cd_player_get_status(&c);
        cd_player_set_shuffle(!c.shuffle);
    } else {
        media_file_status_t f;
        media_file_get_status(&f);
        media_file_set_shuffle(!f.shuffle);
    }
}

static void repeat_cb(lv_event_t *e)
{
    (void)e;
    if (media_active() == NET_SRC_CD) {
        cd_status_t c;
        cd_player_get_status(&c);
        cd_player_set_repeat((cd_repeat_t)((c.repeat + 1) % CD_REPEAT_COUNT));
    } else {
        media_file_status_t f;
        media_file_get_status(&f);
        media_file_set_repeat((mf_repeat_t)((f.repeat + 1) % 3));
    }
}

static void vol_cb(lv_event_t *e)
{
    audio_out_set_volume((int)lv_slider_get_value(lv_event_get_target(e)));
}

static void fmt_time(char *b, size_t cap, uint32_t s)
{
    if (s >= 3600) {
        snprintf(b, cap, "%u:%02u:%02u", (unsigned)(s / 3600), (unsigned)(s / 60 % 60), (unsigned)(s % 60));
    } else {
        snprintf(b, cap, "%u:%02u", (unsigned)(s / 60), (unsigned)(s % 60));
    }
}

static void build_panel(lv_obj_t *p)
{
    lv_obj_t *pn = lv_obj_create(p);
    lv_obj_set_pos(pn, PANEL_X, 12);
    lv_obj_set_size(pn, PANEL_W, BAR_Y - 20);
    lv_obj_set_style_pad_all(pn, 0, 0);
    lv_obj_remove_flag(pn, LV_OBJ_FLAG_SCROLLABLE);
    const int iw = PANEL_W - 24;

    lv_obj_t *box = lv_obj_create(pn);
    lv_obj_set_pos(box, 12, 12);
    lv_obj_set_size(box, 132, 132);
    lv_obj_set_style_pad_all(box, 0, 0);
    lv_obj_set_style_bg_color(box, ui_hex(COL_CONTROL), 0);
    lv_obj_set_style_border_width(box, 0, 0);
    lv_obj_remove_flag(box, LV_OBJ_FLAG_SCROLLABLE);
    s_art_ph = make_label(box, &ui_font_48, 0, 0, LV_SYMBOL_AUDIO);
    lv_obj_set_style_text_color(s_art_ph, ui_hex(COL_DIM), 0);
    lv_obj_center(s_art_ph);
    s_art = lv_image_create(box);
    lv_obj_set_size(s_art, 132, 132);
    lv_obj_center(s_art);
    lv_image_set_inner_align(s_art, LV_IMAGE_ALIGN_CONTAIN);
    lv_obj_add_flag(s_art, LV_OBJ_FLAG_HIDDEN);
    ui_art_bind(s_art, s_art_ph);

    const int tx = 156, tw = PANEL_W - tx - 12;
    s_np_src = make_label(pn, &ui_font_14, tx, 14, "");
    lv_obj_set_style_text_color(s_np_src, ui_hex(COL_ACCENT), 0);
    s_np_title = make_label(pn, &ui_font_20, tx, 38, "");
    s_np_artist = make_label(pn, &ui_font_16, tx, 70, "");
    s_np_album = make_label(pn, &ui_font_14, tx, 96, "");
    lv_obj_set_style_text_color(s_np_album, ui_hex(COL_DIM), 0);
    lv_obj_t *ls[4] = {s_np_src, s_np_title, s_np_artist, s_np_album};
    for (int i = 0; i < 4; i++) {
        lv_obj_set_width(ls[i], tw);
        lv_label_set_long_mode(ls[i], i == 1 ? LV_LABEL_LONG_MODE_SCROLL_CIRCULAR : LV_LABEL_LONG_MODE_DOTS);
    }
    s_np_fmt = make_label(pn, &ui_font_14, tx, 120, "");
    lv_obj_set_size(s_np_fmt, tw, lv_font_get_line_height(&ui_font_14)); /* one line, cut with dots */
    lv_label_set_long_mode(s_np_fmt, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_style_text_color(s_np_fmt, ui_hex(COL_DIM), 0);

    s_np_bar = lv_bar_create(pn);
    lv_obj_set_pos(s_np_bar, 12, 160);
    lv_obj_set_size(s_np_bar, iw, 8);
    s_np_pos = make_label(pn, &ui_font_14, 12, 174, "");
    s_np_len = make_label(pn, &ui_font_14, 0, 174, "");
    lv_obj_set_width(s_np_len, 100);
    lv_obj_set_style_text_align(s_np_len, LV_TEXT_ALIGN_RIGHT, 0);
    lv_obj_set_x(s_np_len, 12 + iw - 100);

    const int bw = (iw - 3 * 8) / 4;
    make_button(pn, 12, 202, bw, 56, LV_SYMBOL_PREV, prev_cb, NULL);
    s_btn_play = make_button(pn, 12 + (bw + 8), 202, bw, 56, LV_SYMBOL_PLAY, play_cb, NULL);
    ui_btn_role(s_btn_play, UI_ROLE_PRIMARY);
    make_button(pn, 12 + 2 * (bw + 8), 202, bw, 56, LV_SYMBOL_NEXT, next_cb, NULL);
    make_button(pn, 12 + 3 * (bw + 8), 202, bw, 56, LV_SYMBOL_STOP, stop_cb, NULL);

    /* shuffle (icon; lit when on), repeat (icon + mode), the full-screen player with the queue */
    const int shw = 60, rpw = 84;
    s_btn_shuffle = make_button(pn, 12, 268, shw, 44, LV_SYMBOL_SHUFFLE, shuffle_cb, NULL);
    s_btn_repeat = make_button(pn, 12 + shw + 8, 268, rpw, 44, LV_SYMBOL_LOOP, repeat_cb, NULL);
    make_button(pn, 12 + shw + rpw + 16, 268, iw - shw - rpw - 16, 44, LV_SYMBOL_LIST "  Player & queue", full_cb,
                NULL);

    /* measured spectrum of what plays (FFT, ui_viz_update) */
    const int sy = 324, sh = BAR_Y - 20 - sy - 12;
    s_strip = lv_obj_create(pn);
    lv_obj_remove_style_all(s_strip);
    lv_obj_set_pos(s_strip, 12, sy);
    lv_obj_set_size(s_strip, iw, sh);
    lv_obj_set_style_bg_color(s_strip, ui_hex(COL_PLOT_BG), 0);
    lv_obj_set_style_bg_opa(s_strip, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(s_strip, 6, 0);
    lv_obj_remove_flag(s_strip, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);
    s_strip_bars = ui_bars_create(s_strip, 0, 0, iw, sh - 1, STRIP_BARS, 2, COL_PLOT_TRACE, COL_PLOT_TRACE);
}

static void build_bottom(lv_obj_t *p)
{
    lv_obj_t *bar = lv_obj_create(p);
    lv_obj_set_pos(bar, 12, BAR_Y);
    lv_obj_set_size(bar, SCR_W - 24, 56);
    lv_obj_set_style_pad_all(bar, 0, 0);
    lv_obj_remove_flag(bar, LV_OBJ_FLAG_SCROLLABLE);
    eq_button(bar, 6, 8);
    s_out_bm = ui_outputs_create(bar, 74, 6, 370, 44);
    lv_obj_t *vl = make_label(bar, &ui_font_16, 466, 16, LV_SYMBOL_VOLUME_MID " Volume");
    (void)vl;
    s_vol_sl = make_slider(bar, 590, 19, SCR_W - 24 - 590 - 90, 0, 100, audio_out_get_volume(), vol_cb);
    s_vol_lbl = make_label(bar, &ui_font_16, SCR_W - 24 - 70, 16, "");
}

void ui_media_build(lv_obj_t *page)
{
    s_page = page;
    s_shown_gen = UINT32_MAX;
    build_cards(page);
    build_panel(page);
    build_bottom(page);
    ui_media_refresh();
}

bool ui_media_tab_active(void)
{
    return s_page && !lv_obj_has_flag(s_page, LV_OBJ_FLAG_HIDDEN) && lv_obj_is_visible(s_page);
}

static void refresh_panel(void)
{
    net_audio_status_t na;
    net_audio_get_status(&na);
    media_file_status_t mf;
    media_file_get_status(&mf);
    cd_status_t cd;
    cd_player_get_status(&cd);
    char b[160];
    const bool active = na.src != NET_SRC_NONE;
    if (active) {
        snprintf(b, sizeof(b), "%s%s%s", net_src_name(na.src), na.client[0] ? "  -  " : "", na.client);
        set_text_if_changed(s_np_src, b);
        set_text_if_changed(s_np_title, na.title[0] ? na.title : (na.playing ? "Playing" : "Starting..."));
        set_text_if_changed(s_np_artist, na.artist);
        set_text_if_changed(s_np_album, na.album);
        b[0] = 0;
        if (na.codec[0]) {
            snprintf(b, sizeof(b), "%s  ", na.codec);
        }
        char t[96];
        snprintf(t, sizeof(t), "%.1f kHz%s%s, buffer %.1f s%s", na.rate / 1000.0f, na.bits ? ", " : "",
                 na.bits ? (na.bits == 24 ? "24 bit" : na.bits == 32 ? "32 bit" : na.bits == 8 ? "8 bit" : "16 bit")
                         : "",
                 na.buffered_ms / 1000.0f, na.paused ? ", paused" : "");
        strlcat(b, t, sizeof(b));
        if (na.src == NET_SRC_FILE && mf.count > 0) {
            snprintf(t, sizeof(t), ", %d / %d", mf.index + 1, mf.count);
            strlcat(b, t, sizeof(b));
        }
        set_text_if_changed(s_np_fmt, b);
    } else if (mf.count > 0 && mf.state == MF_ST_STOPPED) {
        set_text_if_changed(s_np_src, "Music - stopped");
        set_text_if_changed(s_np_title, mf.queue_name);
        snprintf(b, sizeof(b), "%d files", mf.count);
        set_text_if_changed(s_np_artist, b);
        set_text_if_changed(s_np_album, "");
        set_text_if_changed(s_np_fmt, "");
    } else if (cd.state == CD_ST_STOPPED) {
        set_text_if_changed(s_np_src, "Audio CD - stopped");
        set_text_if_changed(s_np_title, cd.album[0] ? cd.album : "Audio CD");
        set_text_if_changed(s_np_artist, cd.artist);
        snprintf(b, sizeof(b), "%d tracks", cd.tracks);
        set_text_if_changed(s_np_album, b);
        set_text_if_changed(s_np_fmt, "");
    } else {
        set_text_if_changed(s_np_src, "Nothing playing");
        set_text_if_changed(s_np_title, "Choose a source");
        set_text_if_changed(s_np_artist, "");
        set_text_if_changed(s_np_album, "The radio plays while no source holds the output");
        set_text_if_changed(s_np_fmt, "");
    }
    if (active && na.duration_s) {
        lv_bar_set_range(s_np_bar, 0, (int32_t)na.duration_s);
        lv_bar_set_value(s_np_bar, (int32_t)(na.position_s < na.duration_s ? na.position_s : na.duration_s),
                         LV_ANIM_OFF);
        fmt_time(b, sizeof(b), na.position_s);
        set_text_if_changed(s_np_pos, b);
        fmt_time(b, sizeof(b), na.duration_s);
        set_text_if_changed(s_np_len, b);
    } else {
        lv_bar_set_value(s_np_bar, 0, LV_ANIM_OFF);
        set_text_if_changed(s_np_pos, active && na.position_s ? "" : "");
        set_text_if_changed(s_np_len, "");
    }
    const bool playing = active && !na.paused && (na.src != NET_SRC_CD || cd.state == CD_ST_PLAYING) &&
                         (na.src != NET_SRC_FILE || mf.state == MF_ST_PLAYING);
    button_set_text(s_btn_play, playing ? LV_SYMBOL_PAUSE : LV_SYMBOL_PLAY);
    /* shuffle / repeat of the local players */
    const bool local = na.src == NET_SRC_CD || na.src == NET_SRC_FILE || !active;
    bool sh = false;
    int rep = 0;
    if (na.src == NET_SRC_CD) {
        sh = cd.shuffle;
        rep = cd.repeat;
    } else {
        sh = mf.shuffle;
        rep = mf.repeat;
    }
    if (local) {
        lv_obj_remove_state(s_btn_shuffle, LV_STATE_DISABLED);
        lv_obj_remove_state(s_btn_repeat, LV_STATE_DISABLED);
    } else {
        lv_obj_add_state(s_btn_shuffle, LV_STATE_DISABLED);
        lv_obj_add_state(s_btn_repeat, LV_STATE_DISABLED);
    }

    if (sh) {
        lv_obj_add_state(s_btn_shuffle, LV_STATE_CHECKED);
    } else {
        lv_obj_remove_state(s_btn_shuffle, LV_STATE_CHECKED);
    }
    static const char *const rep_txt[] = {LV_SYMBOL_LOOP, LV_SYMBOL_LOOP " All", LV_SYMBOL_LOOP " One"};
    button_set_text(s_btn_repeat, rep_txt[rep >= 0 && rep < 3 ? rep : 0]);
    if (rep) {
        lv_obj_add_state(s_btn_repeat, LV_STATE_CHECKED);
    } else {
        lv_obj_remove_state(s_btn_repeat, LV_STATE_CHECKED);
    }
    sync_slider(s_vol_sl, audio_out_get_volume());
    snprintf(b, sizeof(b), "%d %%", audio_out_get_volume());
    set_text_if_changed(s_vol_lbl, b);
    ui_outputs_sync(s_out_bm);
}

void ui_media_refresh(void)
{
    if (!s_page) {
        return;
    }
    refresh_cards();
    refresh_panel();
}

void ui_media_fast(void)
{
    static int tick;
    if (!s_strip || (++tick & 1) || ui_top_modal()) {
        return; /* 15 frames per second, and not under a page */
    }
    if (!ui_viz_update()) {
        return;
    }
    const mv_spectrum_t *sp = ui_viz_spectrum();
    const int h = lv_obj_get_height(s_strip_bars);
    int16_t bh[STRIP_BARS] = {0};
    for (int i = 0; i < STRIP_BARS && i < sp->bands; i++) {
        float v = (sp->level[i] - MV_FLOOR_DB) / -MV_FLOOR_DB; /* -72..0 dB -> 0..1 */
        v = v < 0.0f ? 0.0f : v > 1.0f ? 1.0f : v;
        bh[i] = (int16_t)(1 + (int)(v * (float)(h - 1)));
    }
    ui_bars_update(s_strip_bars, bh, NULL);
}
