/*
 * TV tab: live analog TV picture, channel controls, status, fullscreen view,
 * stored channels and advanced decoder settings.
 *
 *  +--------------------------------+  CH 32  559.250 MHz
 *  |                                |  PAL B/G  Europe  name
 *  |        picture 640 x 480       |  signal bar, H / V / field lock
 *  |                                |  [START/STOP] [SCAN]
 *  |                                |  [CH-] [CH+] [FREQ] [LIST]
 *  +--------------------------------+  fine -/+, gain, brightness, contrast
 *  status strip (fps, rate, DSP...)    [FULL] [SNAP] [SOUND] [DEINT] [EQ] [ADV]
 *
 * Frames come from atv_rx (8-bit grey, decoder resolution); a 50 Hz LVGL
 * timer converts the newest one to RGB565 at display size (nearest
 * neighbour, brightness / contrast in the grey->RGB565 table, deinterlacing
 * by row selection). Only runs while the tab or the fullscreen view is shown.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ui_priv.h"
#include "src/misc/cache/instance/lv_image_cache.h"

#include "radio.h"
#include "atv_rx.h"
#include "sdr_perf.h"

#define VID_W 640
#define VID_H 480
#define FS_W  BSP_LCD_H_RES
#define FS_H  BSP_LCD_V_RES
/* every pixel colour passes the colour theme (ui_theme.c) */
#define RGB565(r, g, b) ui_tint565((uint16_t)((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | ((b) >> 3)))

static lv_obj_t *s_vid_img, *s_vid_ovl;
static lv_image_dsc_t s_vid_dsc;
static uint16_t *s_vid_buf;

static lv_obj_t *s_fs, *s_fs_img, *s_fs_bar, *s_fs_ovl;
static lv_image_dsc_t s_fs_dsc;
static uint16_t *s_fs_buf;
static int s_fs_w, s_fs_h;
static uint32_t s_fs_bar_t;

static lv_obj_t *s_ch_lbl, *s_std_lbl, *s_sig_bar, *s_sig_lbl, *s_lock_lbl, *s_strip, *s_hint;
static lv_obj_t *s_start_btn, *s_scan_btn, *s_fine_lbl, *s_gain_sl, *s_gain_lbl, *s_gain_sw;
static lv_obj_t *s_bri_sl, *s_bri_lbl, *s_con_sl, *s_con_lbl, *s_av_btn, *s_deint_btn;

static uint16_t s_lut[256];
static int s_lut_b = 9999, s_lut_c = -1;
static uint16_t s_xmap[FS_W];
static int s_xmap_sw = -1, s_xmap_dw = -1;
static uint32_t s_frame_seq, s_last_frame_ms;
static uint32_t s_shown, s_disp_t0;
static float s_disp_fps;
static atv_settings_t s_set;        /* cached for the video timer */
static atv_rx_status_t s_rs;

/* ------------------------------------------------------------------ rendering */

static void build_lut(int bri, int con)
{
    for (int i = 0; i < 256; i++) {
        float v = ((float)i - 128.0f) * (float)con / 100.0f + 128.0f + (float)bri * 1.28f;
        const int g = v < 0.0f ? 0 : v > 255.0f ? 255 : (int)v;
        s_lut[i] = RGB565(g, g, g);
    }
    s_lut_b = bri;
    s_lut_c = con;
}

static void render(const atv_frame_t *f, uint16_t *dst, int dw, int dh, atv_deint_t deint)
{
    if (s_xmap_sw != f->w || s_xmap_dw != dw) {
        for (int x = 0; x < dw; x++) {
            s_xmap[x] = (uint16_t)(x * f->w / dw);
        }
        s_xmap_sw = f->w;
        s_xmap_dw = dw;
    }
    int prev = -1;
    const int fh = f->interlaced ? f->h / 2 : f->h;
    for (int y = 0; y < dh; y++) {
        const int sy = y * f->h / dh;
        int par = 0, fr = sy;
        if (f->interlaced) {
            par = deint == ATV_DEINT_BOB ? f->parity : deint == ATV_DEINT_FIELD ? 0 : (sy & 1);
            fr = sy >> 1;
        }
        if (fr >= fh) {
            fr = fh - 1;
        }
        const int key = (par << 16) | fr;
        uint16_t *d = dst + (size_t)y * dw;
        if (key == prev) {
            memcpy(d, d - dw, (size_t)dw * 2);
            continue;
        }
        const uint8_t *s = f->fld[par] + (size_t)fr * f->w;
        for (int x = 0; x < dw; x++) {
            d[x] = s_lut[s[s_xmap[x]]];
        }
        prev = key;
    }
}

static void show_buffer(lv_obj_t *img, lv_image_dsc_t *dsc, uint16_t *buf, int w, int h)
{
    sync_cache(buf, (size_t)w * h * 2);
    if (dsc->header.w != w || dsc->header.h != h || dsc->data != (const uint8_t *)buf) {
        memset(dsc, 0, sizeof(*dsc));
        dsc->header.magic = LV_IMAGE_HEADER_MAGIC;
        dsc->header.cf = LV_COLOR_FORMAT_RGB565;
        dsc->header.w = w;
        dsc->header.h = h;
        dsc->header.stride = w * 2;
        dsc->data = (const uint8_t *)buf;
        dsc->data_size = (uint32_t)w * h * 2;
        lv_image_set_src(img, dsc);
    }
    lv_image_cache_drop(dsc);
    lv_obj_invalidate(img);
}

static void fs_geometry(atv_aspect_t a, int *w, int *h)
{
    switch (a) {
    case ATV_ASPECT_43:
        *w = 768;
        *h = 576;
        break;
    case ATV_ASPECT_STRETCH:
        *w = FS_W;
        *h = FS_H;
        break;
    default:
        *w = FS_H * 4 / 3;
        *h = FS_H;
        break;
    }
}

static void video_timer_cb(lv_timer_t *t)
{
    (void)t;
    const bool fs = s_fs != NULL;
    if (!fs && !ui_tv_tab_active()) {
        return;
    }
    atv_rx_viewing();
    atv_frame_t f;
    if (atv_rx_frame_acquire(s_frame_seq, &f)) {
        if (s_lut_b != s_set.brightness || s_lut_c != s_set.contrast) {
            build_lut(s_set.brightness, s_set.contrast);
        }
        if (fs) {
            int w, h;
            fs_geometry(s_set.aspect, &w, &h);
            render(&f, s_fs_buf, w, h, s_set.deint);
            atv_rx_frame_release();
            if (w != s_fs_w || h != s_fs_h) {
                s_fs_w = w;
                s_fs_h = h;
                lv_obj_set_size(s_fs_img, w, h);
                lv_obj_center(s_fs_img);
            }
            show_buffer(s_fs_img, &s_fs_dsc, s_fs_buf, w, h);
        } else {
            render(&f, s_vid_buf, VID_W, VID_H, s_set.deint);
            atv_rx_frame_release();
            show_buffer(s_vid_img, &s_vid_dsc, s_vid_buf, VID_W, VID_H);
        }
        s_frame_seq = f.seq;
        s_last_frame_ms = lv_tick_get();
        s_shown++;
    }
    const uint32_t now = lv_tick_get();
    if (now - s_disp_t0 >= 1000) {
        s_disp_fps = (float)s_shown * 1000.0f / (float)(now - s_disp_t0);
        s_shown = 0;
        s_disp_t0 = now;
    }
    if (fs && s_fs_bar && !lv_obj_has_flag(s_fs_bar, LV_OBJ_FLAG_HIDDEN) && now - s_fs_bar_t > 4000) {
        lv_obj_add_flag(s_fs_bar, LV_OBJ_FLAG_HIDDEN);
    }
}

/* ------------------------------------------------------------------ actions */

static void apply(const atv_settings_t *s)
{
    atv_rx_apply_settings(s);
    s_set = *s;
}

static void start_cb(lv_event_t *e)
{
    (void)e;
    radio_snapshot_t st;
    radio_get_snapshot(&st);
    radio_set_app(st.app == RADIO_APP_ATV ? RADIO_APP_LISTEN : RADIO_APP_ATV);
}

static void scan_band_cb(lv_event_t *e)
{
    const int b = (int)(intptr_t)lv_event_get_user_data(e);
    lv_obj_t *modal = lv_obj_get_parent(lv_event_get_target(e));
    if (b >= 0) {
        radio_set_app(RADIO_APP_ATV);
        atv_rx_scan((atv_scan_band_t)b, 0, 0, 0);
    }
    lv_obj_delete_async(modal);
}

static void scan_cb(lv_event_t *e)
{
    (void)e;
    if (s_rs.scanning) {
        atv_rx_scan_cancel();
        return;
    }
    lv_obj_t *m = make_modal("Scan for analog TV - choose the bands (" LV_SYMBOL_CLOSE " cancel)");
    static const struct { const char *t; int b; } k[] = {
        {"All bands (VHF I, VHF III, UHF)", ATV_SCAN_ALL}, {"VHF I  (E2 - E4)", ATV_SCAN_VHF1},
        {"VHF III  (E5 - E12)", ATV_SCAN_VHF3}, {"UHF  (21 - 69)", ATV_SCAN_UHF}, {LV_SYMBOL_CLOSE "  Cancel", -1},
    };
    for (int i = 0; i < 5; i++) {
        lv_obj_t *b = make_button(m, (SCR_W - 480) / 2, 70 + i * 74, 480, 60, k[i].t, scan_band_cb,
                                  (void *)(intptr_t)k[i].b);
        lv_obj_set_style_text_font(lv_obj_get_child(b, 0), &lv_font_montserrat_20, 0);
    }
    lv_obj_t *hint = make_label(m, &lv_font_montserrat_16, (SCR_W - 700) / 2, 450,
                                "Each channel is tuned and checked for TV line and field sync (not just RF power).\n"
                                "Found channels are stored; CH+ / CH- step through them.");
    lv_obj_set_width(hint, 700);
}

static void ch_cb(lv_event_t *e)
{
    atv_rx_step((int)(intptr_t)lv_event_get_user_data(e));
}

static void fine_cb(lv_event_t *e)
{
    atv_rx_fine((int32_t)(intptr_t)lv_event_get_user_data(e));
}

static void freq_kb_cb(lv_event_t *e)
{
    const lv_event_code_t code = lv_event_get_code(e);
    lv_obj_t *kb = lv_event_get_target(e);
    lv_obj_t *modal = lv_event_get_user_data(e);
    if (code == LV_EVENT_READY) {
        const double mhz = atof(lv_textarea_get_text(lv_keyboard_get_textarea(kb)));
        if (mhz >= 24.0 && mhz <= 1766.0) {
            atv_rx_set_freq((uint32_t)llround(mhz * 1e6));
        }
    }
    if (code == LV_EVENT_READY || code == LV_EVENT_CANCEL) {
        lv_obj_delete_async(modal);
    }
}

static void freq_cb(lv_event_t *e)
{
    (void)e;
    lv_obj_t *modal = make_modal("Picture carrier in MHz   -   " LV_SYMBOL_OK " tune   " LV_SYMBOL_CLOSE " cancel");
    lv_obj_t *ta = lv_textarea_create(modal);
    lv_textarea_set_one_line(ta, true);
    lv_textarea_set_accepted_chars(ta, "0123456789.");
    lv_textarea_set_max_length(ta, 12);
    lv_obj_set_width(ta, 420);
    lv_obj_set_style_text_font(ta, &lv_font_montserrat_48, 0);
    lv_obj_align(ta, LV_ALIGN_TOP_MID, 0, 56);
    char cur[24];
    snprintf(cur, sizeof(cur), "%.4f", s_rs.picture_hz / 1e6);
    lv_textarea_set_placeholder_text(ta, cur);
    lv_obj_t *kb = lv_keyboard_create(modal);
    lv_keyboard_set_mode(kb, LV_KEYBOARD_MODE_NUMBER);
    lv_keyboard_set_textarea(kb, ta);
    lv_obj_set_size(kb, 700, 360);
    lv_obj_align(kb, LV_ALIGN_BOTTOM_MID, 0, -10);
    lv_obj_add_event_cb(kb, freq_kb_cb, LV_EVENT_READY, modal);
    lv_obj_add_event_cb(kb, freq_kb_cb, LV_EVENT_CANCEL, modal);
}

/* ---- stored channels ---- */

static void name_kb_cb(lv_event_t *e)
{
    const lv_event_code_t code = lv_event_get_code(e);
    lv_obj_t *kb = lv_event_get_target(e);
    lv_obj_t *modal = lv_event_get_user_data(e);
    if (code == LV_EVENT_READY) {
        atv_rx_name_current(lv_textarea_get_text(lv_keyboard_get_textarea(kb)));
    }
    if (code == LV_EVENT_READY || code == LV_EVENT_CANCEL) {
        lv_obj_delete_async(modal);
    }
}

static void name_cb(lv_event_t *e)
{
    lv_obj_delete_async(lv_obj_get_parent(lv_event_get_target(e)));
    lv_obj_t *modal = make_modal("Name for this channel   -   " LV_SYMBOL_OK " save   " LV_SYMBOL_CLOSE " cancel");
    lv_obj_t *ta = lv_textarea_create(modal);
    lv_textarea_set_one_line(ta, true);
    lv_textarea_set_max_length(ta, 17);
    lv_obj_set_width(ta, 520);
    lv_obj_set_style_text_font(ta, &lv_font_montserrat_24, 0);
    lv_obj_align(ta, LV_ALIGN_TOP_MID, 0, 60);
    lv_textarea_set_text(ta, s_rs.preset_name);
    lv_obj_t *kb = lv_keyboard_create(modal);
    lv_keyboard_set_textarea(kb, ta);
    lv_obj_set_size(kb, 900, 380);
    lv_obj_align(kb, LV_ALIGN_BOTTOM_MID, 0, -10);
    lv_obj_add_event_cb(kb, name_kb_cb, LV_EVENT_READY, modal);
    lv_obj_add_event_cb(kb, name_kb_cb, LV_EVENT_CANCEL, modal);
}

static void preset_pick_cb(lv_event_t *e)
{
    atv_rx_tune_preset((int)(intptr_t)lv_event_get_user_data(e));
    lv_obj_t *o = lv_event_get_target(e);
    while (o && lv_obj_get_parent(o) != lv_layer_top()) {
        o = lv_obj_get_parent(o);
    }
    if (o) {
        lv_obj_delete_async(o);
    }
}

static void close_parent_cb(lv_event_t *e)
{
    lv_obj_delete_async(lv_obj_get_parent(lv_event_get_target(e)));
}

static void clear_cb(lv_event_t *e)
{
    atv_rx_clear_presets();
    close_parent_cb(e);
}

static void list_cb(lv_event_t *e)
{
    (void)e;
    lv_obj_t *m = make_modal("Stored TV channels - tap to tune");
    lv_obj_t *list = lv_list_create(m);
    lv_obj_set_size(list, 760, 400);
    lv_obj_align(list, LV_ALIGN_TOP_MID, 0, 56);
    static atv_preset_t p[ATV_MAX_PRESETS];
    const size_t n = atv_rx_get_presets(p, ATV_MAX_PRESETS);
    for (size_t i = 0; i < n; i++) {
        char t[96];
        snprintf(t, sizeof(t), "%-4s %9.3f MHz   %-17s  %s  %s%s", p[i].ch[0] ? p[i].ch : "-", p[i].picture_hz / 1e6,
                 p[i].name[0] ? p[i].name : "", atv_standard((atv_std_id_t)p[i].std)->name,
                 (p[i].flags & ATV_PRESET_FOUND) ? "found" : "", (p[i].flags & ATV_PRESET_FOUND) ? "" : "stored");
        lv_obj_t *b = lv_list_add_button(list, LV_SYMBOL_VIDEO, t);
        lv_obj_add_event_cb(b, preset_pick_cb, LV_EVENT_CLICKED, (void *)(intptr_t)i);
    }
    if (n == 0) {
        lv_list_add_text(list, "No channels stored yet - run SCAN, or tune and use 'Name this channel'.");
    }
    make_button(m, (SCR_W - 760) / 2, 470, 250, 56, LV_SYMBOL_EDIT "  Name this channel", name_cb, NULL);
    make_button(m, (SCR_W - 760) / 2 + 255, 470, 250, 56, LV_SYMBOL_TRASH "  Delete all", clear_cb, NULL);
    make_button(m, (SCR_W - 760) / 2 + 510, 470, 250, 56, LV_SYMBOL_CLOSE "  Close", close_parent_cb, NULL);
}

/* ---- sliders / toggles ---- */

static void gain_sl_cb(lv_event_t *e)
{
    atv_settings_t s = s_set;
    s.gain_auto = false;
    s.gain_tenth_db = lv_slider_get_value(lv_event_get_target(e)) * 10;
    apply(&s);
}

static void gain_sw_cb(lv_event_t *e)
{
    atv_settings_t s = s_set;
    s.gain_auto = lv_obj_has_state(lv_event_get_target(e), LV_STATE_CHECKED);
    apply(&s);
}

static void bri_cb(lv_event_t *e)
{
    atv_settings_t s = s_set;
    s.brightness = lv_slider_get_value(lv_event_get_target(e));
    apply(&s);
}

static void con_cb(lv_event_t *e)
{
    atv_settings_t s = s_set;
    s.contrast = lv_slider_get_value(lv_event_get_target(e));
    apply(&s);
}

static void av_cb(lv_event_t *e)
{
    (void)e;
    atv_settings_t s = s_set;
    s.av = s.av == ATV_AV_AUDIO ? ATV_AV_VIDEO : ATV_AV_AUDIO;
    apply(&s);
}

static void deint_cb(lv_event_t *e)
{
    (void)e;
    atv_settings_t s = s_set;
    s.deint = (atv_deint_t)((s.deint + 1) % ATV_DEINT_COUNT);
    apply(&s);
}

static void snap_cb(lv_event_t *e)
{
    (void)e;
    atv_rx_snapshot();
}

/* ---- fullscreen ---- */

static void fs_close_cb(lv_event_t *e)
{
    (void)e;
    if (s_fs) {
        lv_obj_delete(s_fs);
        s_fs = s_fs_img = s_fs_bar = s_fs_ovl = NULL;
        memset(&s_fs_dsc, 0, sizeof(s_fs_dsc));
        s_frame_seq = 0; /* redraw the tab picture */
    }
}

static void fs_touch_cb(lv_event_t *e)
{
    (void)e;
    if (s_fs_bar) {
        if (lv_obj_has_flag(s_fs_bar, LV_OBJ_FLAG_HIDDEN)) {
            lv_obj_remove_flag(s_fs_bar, LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(s_fs_bar, LV_OBJ_FLAG_HIDDEN);
        }
        s_fs_bar_t = lv_tick_get();
    }
}

static void fs_aspect_cb(lv_event_t *e)
{
    (void)e;
    atv_settings_t s = s_set;
    s.aspect = (atv_aspect_t)((s.aspect + 1) % ATV_ASPECT_COUNT);
    apply(&s);
    memset(s_fs_buf, 0, (size_t)FS_W * FS_H * 2);
    s_fs_bar_t = lv_tick_get();
    s_frame_seq = 0;
}

static void fs_btn_cb(lv_event_t *e)
{
    const int k = (int)(intptr_t)lv_event_get_user_data(e);
    if (k == 1 || k == -1) {
        atv_rx_step(k);
    } else if (k == 2) {
        atv_rx_snapshot();
    }
    s_fs_bar_t = lv_tick_get();
}

static void fullscreen_cb(lv_event_t *e)
{
    (void)e;
    if (!s_fs_buf) {
        s_fs_buf = alloc_pixels(FS_W, FS_H);
    }
    s_fs = lv_obj_create(lv_layer_top());
    lv_obj_set_size(s_fs, FS_W, FS_H);
    lv_obj_set_pos(s_fs, 0, 0);
    lv_obj_set_style_bg_color(s_fs, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(s_fs, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(s_fs, 0, 0);
    lv_obj_set_style_radius(s_fs, 0, 0);
    lv_obj_set_style_pad_all(s_fs, 0, 0);
    lv_obj_remove_flag(s_fs, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_event_cb(s_fs, fs_touch_cb, LV_EVENT_CLICKED, NULL);
    s_fs_img = lv_image_create(s_fs);
    s_fs_w = s_fs_h = 0;
    lv_obj_remove_flag(s_fs_img, LV_OBJ_FLAG_CLICKABLE);
    s_fs_ovl = make_label(s_fs, &lv_font_montserrat_24, 0, 0, "");
    lv_obj_set_style_text_align(s_fs_ovl, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_bg_color(s_fs_ovl, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(s_fs_ovl, LV_OPA_60, 0);
    lv_obj_set_style_pad_all(s_fs_ovl, 10, 0);
    lv_obj_align(s_fs_ovl, LV_ALIGN_TOP_MID, 0, 20);
    lv_obj_add_flag(s_fs_ovl, LV_OBJ_FLAG_HIDDEN);

    s_fs_bar = lv_obj_create(s_fs);
    lv_obj_set_size(s_fs_bar, 760, 76);
    lv_obj_align(s_fs_bar, LV_ALIGN_BOTTOM_MID, 0, -12);
    lv_obj_set_style_bg_color(s_fs_bar, ui_hex(0x1B2433), 0);
    lv_obj_set_style_bg_opa(s_fs_bar, LV_OPA_80, 0);
    lv_obj_set_style_pad_all(s_fs_bar, 8, 0);
    lv_obj_remove_flag(s_fs_bar, LV_OBJ_FLAG_SCROLLABLE);
    make_button(s_fs_bar, 0, 0, 140, 56, LV_SYMBOL_LEFT " CH-", fs_btn_cb, (void *)(intptr_t)-1);
    make_button(s_fs_bar, 148, 0, 140, 56, "CH+ " LV_SYMBOL_RIGHT, fs_btn_cb, (void *)(intptr_t)1);
    make_button(s_fs_bar, 296, 0, 140, 56, "ASPECT", fs_aspect_cb, NULL);
    make_button(s_fs_bar, 444, 0, 140, 56, LV_SYMBOL_IMAGE " SNAP", fs_btn_cb, (void *)(intptr_t)2);
    make_button(s_fs_bar, 592, 0, 148, 56, LV_SYMBOL_CLOSE " EXIT", fs_close_cb, NULL);
    s_fs_bar_t = lv_tick_get();
    s_frame_seq = 0;
}

/* ---- advanced settings ---- */

enum { F_STD, F_PLAN, F_RATE, F_DEMOD, F_POL, F_NR, F_PLL, F_WIDTH, F_DEINT, F_ASPECT, F_DEEMPH, F_SYNCAUTO, F_AFC,
       F_OFFSET, F_SYNC, F_HALIGN, F_VALIGN, F_NOTCH, F_SHARP };

static const uint32_t k_rates[] = {1920000, 2048000, 2400000, 2560000, 2880000, 3200000};
static const int k_widths[] = {160, 256, 320, 384, 480, 640, 720};

static int adv_value(int f)
{
    const atv_settings_t *s = &s_set;
    switch (f) {
    case F_STD: return s->std;
    case F_PLAN: return s->plan;
    case F_RATE:
        for (int i = 0; i < 6; i++) {
            if (k_rates[i] == s->rate) {
                return i;
            }
        }
        return 2;
    case F_DEMOD: return s->demod;
    case F_POL: return s->polarity;
    case F_NR: return s->nr;
    case F_PLL: return s->pll;
    case F_WIDTH:
        for (int i = 0; i < 7; i++) {
            if (k_widths[i] == s->width) {
                return i;
            }
        }
        return 2;
    case F_DEINT: return s->deint;
    case F_ASPECT: return s->aspect;
    case F_DEEMPH: return s->deemph_us == 75;
    case F_SYNCAUTO: return s->sync_auto;
    case F_AFC: return s->afc;
    case F_OFFSET: return (int)(s->lo_offset_hz / 25000);
    case F_SYNC: return s->sync_level;
    case F_HALIGN: return (int)lroundf(s->h_align_us * 10.0f);
    case F_VALIGN: return s->v_align;
    case F_NOTCH: return s_rs.notch_auto;
    case F_SHARP: return atv_rx_get_sharpness();
    default: return 0;
    }
}

static void adv_set(int f, int v)
{
    if (f == F_NOTCH) {
        atv_rx_set_notch_auto(v != 0);
        return;
    }
    if (f == F_SHARP) {
        atv_rx_set_sharpness(v);
        return;
    }
    atv_settings_t s = s_set;
    switch (f) {
    case F_STD: s.std = (atv_std_id_t)v; break;
    case F_PLAN:
        s.plan = (atv_plan_t)v;
        s.manual_hz = atv_rx_picture_hz(&s_set);
        s.channel = -1;
        break;
    case F_RATE: s.rate = k_rates[v]; break;
    case F_DEMOD: s.demod = (atv_demod_t)v; break;
    case F_POL: s.polarity = (atv_polarity_t)v; break;
    case F_NR: s.nr = v; break;
    case F_PLL: s.pll = (atv_pll_t)v; break;
    case F_WIDTH: s.width = k_widths[v]; break;
    case F_DEINT: s.deint = (atv_deint_t)v; break;
    case F_ASPECT: s.aspect = (atv_aspect_t)v; break;
    case F_DEEMPH: s.deemph_us = v ? 75 : 50; break;
    case F_SYNCAUTO: s.sync_auto = v; break;
    case F_AFC: s.afc = v; break;
    case F_OFFSET: s.lo_offset_hz = v * 25000; break;
    case F_SYNC: s.sync_level = v; break;
    case F_HALIGN: s.h_align_us = (float)v / 10.0f; break;
    case F_VALIGN: s.v_align = v; break;
    default: break;
    }
    apply(&s);
}

static void adv_dd_cb(lv_event_t *e)
{
    adv_set((int)(intptr_t)lv_event_get_user_data(e), (int)lv_dropdown_get_selected(lv_event_get_target(e)));
}

static void adv_sw_cb(lv_event_t *e)
{
    adv_set((int)(intptr_t)lv_event_get_user_data(e), lv_obj_has_state(lv_event_get_target(e), LV_STATE_CHECKED));
}

static void adv_label_text(int f, int v, char *t, size_t n)
{
    switch (f) {
    case F_OFFSET: snprintf(t, n, "Picture carrier vs. tuner centre: %+d kHz", v * 25); break;
    case F_SYNC: snprintf(t, n, "Sync slicing level: %d %% (tip -> blanking)", v); break;
    case F_HALIGN: snprintf(t, n, "Horizontal alignment: %+.1f us", v / 10.0); break;
    case F_VALIGN: snprintf(t, n, "Vertical alignment: %+d rows", v); break;
    default: t[0] = 0; break;
    }
}

static void adv_sl_cb(lv_event_t *e)
{
    const int f = (int)(intptr_t)lv_event_get_user_data(e);
    lv_obj_t *sl = lv_event_get_target(e);
    const int v = lv_slider_get_value(sl);
    char t[80];
    adv_label_text(f, v, t, sizeof(t));
    lv_label_set_text((lv_obj_t *)lv_obj_get_user_data(sl), t);
    if (lv_event_get_code(e) == LV_EVENT_RELEASED || !lv_obj_has_state(sl, LV_STATE_PRESSED)) {
        adv_set(f, v);
    }
}

static void adv_dd(lv_obj_t *p, int x, int y, const char *label, const char *opts, int f)
{
    lv_obj_t *l = make_label(p, &lv_font_montserrat_14, x, y, label);
    lv_obj_set_style_text_color(l, ui_hex(COL_DIM), 0);
    lv_obj_t *dd = lv_dropdown_create(p);
    lv_dropdown_set_options(dd, opts);
    lv_dropdown_set_selected(dd, (uint32_t)adv_value(f));
    lv_obj_set_pos(dd, x, y + 18);
    lv_obj_set_width(dd, 300);
    lv_obj_add_event_cb(dd, adv_dd_cb, LV_EVENT_VALUE_CHANGED, (void *)(intptr_t)f);
}

static void adv_sw(lv_obj_t *p, int x, int y, const char *label, int f)
{
    lv_obj_t *sw = lv_switch_create(p);
    lv_obj_set_pos(sw, x, y);
    if (adv_value(f)) {
        lv_obj_add_state(sw, LV_STATE_CHECKED);
    }
    lv_obj_add_event_cb(sw, adv_sw_cb, LV_EVENT_VALUE_CHANGED, (void *)(intptr_t)f);
    make_label(p, &lv_font_montserrat_16, x + 66, y + 4, label);
}

static void adv_sl(lv_obj_t *p, int x, int y, int min, int max, int f)
{
    char t[80];
    const int v = adv_value(f);
    adv_label_text(f, v, t, sizeof(t));
    lv_obj_t *l = make_label(p, &lv_font_montserrat_14, x, y, t);
    lv_obj_t *sl = make_slider(p, x + 6, y + 26, 290, min, max, v, adv_sl_cb);
    lv_obj_set_user_data(sl, l);
    lv_obj_remove_event_cb(sl, adv_sl_cb);
    lv_obj_add_event_cb(sl, adv_sl_cb, LV_EVENT_VALUE_CHANGED, (void *)(intptr_t)f);
    lv_obj_add_event_cb(sl, adv_sl_cb, LV_EVENT_RELEASED, (void *)(intptr_t)f);
}

static void adv_cb(lv_event_t *e)
{
    (void)e;
    lv_obj_t *m = make_modal("TV receiver - advanced settings");
    lv_obj_t *p = lv_obj_create(m);
    lv_obj_set_size(p, 1000, 488);
    lv_obj_align(p, LV_ALIGN_TOP_MID, 0, 50);
    lv_obj_set_style_bg_color(p, ui_hex(0x111826), 0);
    lv_obj_set_style_pad_all(p, 8, 0);

    static char std_opts[ATV_STD_COUNT * 12];
    std_opts[0] = 0;
    for (int i = 0; i < ATV_STD_COUNT; i++) {
        strlcat(std_opts, atv_standard((atv_std_id_t)i)->name, sizeof(std_opts));
        if (i + 1 < ATV_STD_COUNT) {
            strlcat(std_opts, "\n", sizeof(std_opts));
        }
    }
    const int c1 = 8, c2 = 330, c3 = 652;
    adv_dd(p, c1, 0, "TV standard (timing + modulation)", std_opts, F_STD);
    adv_dd(p, c1, 64, "Channel plan", "Europe (CCIR)\nOIRT (D/K)\nNorth America", F_PLAN);
    adv_dd(p, c1, 128, "Sample rate (more = sharper, more CPU/USB)",
           "1.920 MS/s\n2.048 MS/s\n2.400 MS/s\n2.560 MS/s\n2.880 MS/s\n3.200 MS/s (drops likely)", F_RATE);
    adv_dd(p, c1, 192, "AM demodulator", "Envelope (robust)\nCoherent (sync-tip PLL)", F_DEMOD);
    adv_dd(p, c1, 256, "Video polarity", "From standard\nNegative (sync = max)\nPositive (SECAM L)", F_POL);
    adv_dd(p, c1, 320, "TV sound de-emphasis", "50 us (Europe)\n75 us (Americas)", F_DEEMPH);
    adv_dd(p, c1, 384, "Sharpness (fine detail boost)", "Off\nLow\nMedium\nHigh", F_SHARP);

    adv_dd(p, c2, 0, "Noise reduction", "Off\nLight (horizontal)\nMedium (horizontal)\nStrong (+ temporal)", F_NR);
    adv_dd(p, c2, 64, "Line PLL (jitter correction)", "Fast\nNormal\nSlow (stable, noisy signals)", F_PLL);
    adv_dd(p, c2, 128, "Decoded pixels per line", "160\n256\n320\n384\n480\n640\n720", F_WIDTH);
    adv_dd(p, c2, 192, "Deinterlacing", "Weave (full frame)\nBob (50 Hz fields)\nField only", F_DEINT);
    adv_dd(p, c2, 256, "Fullscreen aspect", "4:3 original (768x576)\nFit 4:3 (800x600)\nStretch (1024x600)", F_ASPECT);
    adv_sw(p, c2, 332, "AFC (follow the carrier)", F_AFC);
    adv_sw(p, c2, 376, "Remove interference (auto)", F_NOTCH);

    adv_sl(p, c3, 0, -24, 12, F_OFFSET);
    adv_sl(p, c3, 64, 20, 80, F_SYNC);
    adv_sw(p, c3, 124, "Automatic sync levels", F_SYNCAUTO);
    adv_sl(p, c3, 172, -50, 50, F_HALIGN);
    adv_sl(p, c3, 236, -20, 20, F_VALIGN);
    lv_obj_t *note = make_label(p, &lv_font_montserrat_14, c3, 300,
                                "Native detail = sample rate x 52 us\n(125 px at 2.4 MS/s); more pixels\nare interpolated. "
                                "Colour is not\ndecoded (RTL-SDR bandwidth).");
    lv_obj_set_style_text_color(note, ui_hex(COL_DIM), 0);
    make_button(m, (SCR_W - 240) / 2, 544, 240, 50, LV_SYMBOL_OK "  Close", close_parent_cb, NULL);
}

/* ------------------------------------------------------------------ status */

static const char *overlay_text(char *buf, size_t n, bool *hide_img)
{
    *hide_img = false;
    const atv_stats_t *st = &s_rs.st;
    const uint32_t age = lv_tick_get() - s_last_frame_ms;
    if (!s_rs.active) {
        *hide_img = true;
        return LV_SYMBOL_VIDEO "  TV receiver stopped\nPress START (the radio stops while TV runs)";
    }
    if (s_rs.set.av == ATV_AV_AUDIO) {
        *hide_img = true;
        snprintf(buf, n, LV_SYMBOL_AUDIO "  TV SOUND  %.3f MHz\nNo picture: one RTL-SDR receives\nthe picture OR the sound",
                 (s_rs.picture_hz + atv_standard(s_rs.set.std)->rf.sound_offset_mhz * 1e6) / 1e6);
        return buf;
    }
    if (s_rs.scanning) {
        snprintf(buf, n, LV_SYMBOL_REFRESH "  SCANNING  %.2f MHz  (%d / %d)\n%d TV signal(s) found", s_rs.scan_hz / 1e6,
                 s_rs.scan_pos + 1, s_rs.scan_total, s_rs.scan_found);
        return buf;
    }
    if (!s_rs.st_valid) {
        *hide_img = true;
        return "Starting...";
    }
    if (s_last_frame_ms == 0 || age > 1000) {
        *hide_img = true;
        return "NO SIGNAL";
    }
    if (!st->h_lock) {
        return "NO SIGNAL";
    }
    if (!st->v_lock) {
        return "SYNC LOST (vertical)";
    }
    return NULL;
}

void ui_atv_refresh(void)
{
    atv_rx_get_status(&s_rs);
    s_set = s_rs.set;
    radio_snapshot_t rst;
    radio_get_snapshot(&rst);
    const atv_stats_t *st = &s_rs.st;
    char buf[300];

    /* channel */
    if (s_rs.scanning) {
        snprintf(buf, sizeof(buf), "SCAN %.2f MHz", s_rs.scan_hz / 1e6);
    } else if (s_rs.ch_name[0]) {
        snprintf(buf, sizeof(buf), "CH %s  %.3f MHz", s_rs.ch_name, s_rs.picture_hz / 1e6);
    } else {
        snprintf(buf, sizeof(buf), "%.3f MHz", s_rs.picture_hz / 1e6);
    }
    set_text_if_changed(s_ch_lbl, buf);
    snprintf(buf, sizeof(buf), "%s  -  %s%s%s", atv_standard(s_set.std)->name, atv_plan_name(s_set.plan),
             s_rs.preset_name[0] ? "  -  " : "", s_rs.preset_name);
    set_text_if_changed(s_std_lbl, buf);

    /* signal */
    const bool live = s_rs.st_valid && s_rs.set.av == ATV_AV_VIDEO;
    int sig = live ? (int)lroundf(st->tip_dbfs + 40.0f) : 0;
    sig = sig < 0 ? 0 : sig > 40 ? 40 : sig;
    lv_bar_set_value(s_sig_bar, sig, LV_ANIM_OFF);
    if (live) {
        snprintf(buf, sizeof(buf), "%.0f dBFS  SNR %.0f dB  sync %d%%", st->tip_dbfs, st->snr_db,
                 atv_confidence(st));
    } else {
        snprintf(buf, sizeof(buf), "-");
    }
    set_text_if_changed(s_sig_lbl, buf);
    snprintf(buf, sizeof(buf), "%s H-sync  %s V-sync  %s field",
             live && st->h_lock ? "#2ECC71 " LV_SYMBOL_OK "#" : "#E74C3C " LV_SYMBOL_CLOSE "#",
             live && st->v_lock ? "#2ECC71 " LV_SYMBOL_OK "#" : "#E74C3C " LV_SYMBOL_CLOSE "#",
             live && st->field_lock ? "#2ECC71 " LV_SYMBOL_OK "#" : "#E74C3C " LV_SYMBOL_CLOSE "#");
    set_text_if_changed(s_lock_lbl, buf);

    /* buttons */
    button_set_text(s_start_btn, s_rs.active ? LV_SYMBOL_STOP "  STOP" : LV_SYMBOL_PLAY "  START");
    lv_obj_set_style_bg_color(s_start_btn, s_rs.active ? ui_hex(0xC0392B) : ui_palette_main(LV_PALETTE_BLUE), 0);
    button_set_text(s_scan_btn, s_rs.scanning ? LV_SYMBOL_STOP "  STOP SCAN" : LV_SYMBOL_REFRESH "  SCAN");
    snprintf(buf, sizeof(buf), "fine %+.0f kHz", s_set.fine_hz / 1e3);
    set_text_if_changed(s_fine_lbl, buf);
    button_set_text(s_av_btn, s_set.av == ATV_AV_AUDIO ? LV_SYMBOL_VIDEO " PIC" : LV_SYMBOL_AUDIO " SND");
    snprintf(buf, sizeof(buf), "%s", s_set.deint == ATV_DEINT_WEAVE ? "WEAVE" : s_set.deint == ATV_DEINT_BOB ? "BOB" : "FIELD");
    button_set_text(s_deint_btn, buf);

    /* gain / picture controls */
    if (s_set.gain_auto) {
        lv_obj_add_state(s_gain_sw, LV_STATE_CHECKED);
    } else {
        lv_obj_remove_state(s_gain_sw, LV_STATE_CHECKED);
    }
    snprintf(buf, sizeof(buf), "Gain %s %.1f dB", s_set.gain_auto ? "AUTO" : "", (s_set.gain_auto ? s_rs.gain_tenth_db : s_set.gain_tenth_db) / 10.0f);
    set_text_if_changed(s_gain_lbl, buf);
    sync_slider(s_gain_sl, (s_set.gain_auto ? s_rs.gain_tenth_db : s_set.gain_tenth_db) / 10);
    snprintf(buf, sizeof(buf), "Brightness %+d", s_set.brightness);
    set_text_if_changed(s_bri_lbl, buf);
    sync_slider(s_bri_sl, s_set.brightness);
    snprintf(buf, sizeof(buf), "Contrast %d %%", s_set.contrast);
    set_text_if_changed(s_con_lbl, buf);
    sync_slider(s_con_sl, s_set.contrast);

    /* status strip */
    radio_usb_stats_t u;
    radio_get_usb_stats(&u);
    if (s_rs.active) {
        /* two lines that fit under the 640 px picture */
        char usb[32] = "";
        if (rst.usb_overruns || u.ring_drops) {
            snprintf(usb, sizeof(usb), " | USB ovr %u ring %u", (unsigned)rst.usb_overruns, (unsigned)u.ring_drops);
        }
        snprintf(buf, sizeof(buf),
                 "%.1f fps (%.0f shown) | %.3f MS/s (%.3f eff.) | DSP %.0f%% | dropped %u%s\n"
                 "line %.3f us (%+.0f ppm) | field %.1f | carrier %+.1f kHz%s | %.0f>%d px%s",
                 s_rs.fps, s_disp_fps, rst.sample_rate / 1e6, rst.effective_sps / 1e6, rst.dsp_load * 100.0f,
                 (unsigned)s_rs.frames_dropped, usb, st->line_us, st->line_ppm, st->field_lines, s_rs.carrier_err_khz,
                 st->carrier_valid ? "" : "?", st->native_px, st->out_w, s_rs.notch_on && s_rs.notch2_on ? " | NOTCH x2" : s_rs.notch_on || s_rs.notch2_on ? " | NOTCH" : "");
    } else {
        snprintf(buf, sizeof(buf), "Stopped. %s %s, %.2f MS/s, carrier %+d kHz from the tuner centre.",
                 atv_standard(s_set.std)->name, atv_demod_name(s_set.demod), s_set.rate / 1e6,
                 (int)(s_set.lo_offset_hz / 1000));
    }
    set_text_if_changed(s_strip, buf);
    static sdrp_status_t ps; /* large: not on the LVGL task's stack */
    sdrp_get_status(&ps);
    const bool losing = s_rs.active && ps.live_rate == rst.sample_rate && ps.live_delivered_pct > 0.0f &&
                        ps.live_delivered_pct < 97.0f;
    if (losing) {
        snprintf(buf, sizeof(buf), "%s %.3f MS/s: only %.0f %% of the samples arrive - no picture possible. Choose another "
                 "rate (Settings > SDR PERFORMANCE)%s.",
                 LV_SYMBOL_WARNING, rst.sample_rate / 1e6, ps.live_delivered_pct,
                 ps.fallback ? "; the fallback lowers it in a few seconds" : "");
    } else if (s_rs.notch_on && s_rs.notch2_on) {
        snprintf(buf, sizeof(buf), "Interference %.3f + %.3f MHz removed", s_rs.notch_abs_hz / 1e6, s_rs.notch2_abs_hz / 1e6);
    } else if (s_rs.notch_on || s_rs.notch2_on) {
        snprintf(buf, sizeof(buf), "Interference %.3f MHz (%.0f dB) removed",
                 (s_rs.notch_on ? s_rs.notch_abs_hz : s_rs.notch2_abs_hz) / 1e6, s_rs.notch_on ? s_rs.notch_db : s_rs.notch2_db);
    } else if (s_rs.capturing) {
        snprintf(buf, sizeof(buf), "IQ capture %u / %u kB", (unsigned)(s_rs.capture_bytes / 1024),
                 (unsigned)(s_rs.capture_size / 1024));
    } else if (s_rs.last_file[0]) {
        snprintf(buf, sizeof(buf), "Saved: microSD ATV/%s", s_rs.last_file);
    } else {
        snprintf(buf, sizeof(buf), "Tap the picture for fullscreen.");
    }
    set_text_if_changed(s_hint, buf);
    lv_obj_set_style_text_color(s_hint, ui_hex(losing ? 0xFF6B4A : COL_DIM), 0);

    /* overlays */
    bool hide;
    const char *ovl = overlay_text(buf, sizeof(buf), &hide);
    lv_obj_t *targets[2] = {s_vid_ovl, s_fs_ovl};
    for (int i = 0; i < 2; i++) {
        if (!targets[i]) {
            continue;
        }
        if (ovl) {
            set_text_if_changed(targets[i], ovl);
            lv_obj_remove_flag(targets[i], LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(targets[i], LV_OBJ_FLAG_HIDDEN);
        }
    }
    if (hide) {
        lv_obj_add_flag(s_vid_img, LV_OBJ_FLAG_HIDDEN);
        if (s_fs_img) {
            lv_obj_add_flag(s_fs_img, LV_OBJ_FLAG_HIDDEN);
        }
    } else {
        lv_obj_remove_flag(s_vid_img, LV_OBJ_FLAG_HIDDEN);
        if (s_fs_img) {
            lv_obj_remove_flag(s_fs_img, LV_OBJ_FLAG_HIDDEN);
        }
    }
}

/* fullscreen keeps refreshing its overlay even when the tab is not shown */
static void fs_refresh_timer_cb(lv_timer_t *t)
{
    (void)t;
    if (s_fs && !ui_tv_tab_active()) {
        ui_atv_refresh();
    }
}

static void vid_click_cb(lv_event_t *e)
{
    fullscreen_cb(e);
}

/* ------------------------------------------------------------------ build */

static void eq_tv_cb(lv_event_t *e)
{
    (void)e;
    ui_eq_open();
}

void ui_atv_build(lv_obj_t *p)
{
    atv_rx_get_settings(&s_set);
    build_lut(s_set.brightness, s_set.contrast);
    if (!s_vid_buf) { /* kept across ui_rebuild */
        s_vid_buf = alloc_pixels(VID_W, VID_H);
    }

    lv_obj_t *frame = lv_obj_create(p);
    lv_obj_set_pos(frame, 8, 8);
    lv_obj_set_size(frame, VID_W, VID_H);
    lv_obj_set_style_pad_all(frame, 0, 0);
    lv_obj_set_style_border_width(frame, 0, 0);
    lv_obj_set_style_radius(frame, 0, 0);
    lv_obj_set_style_bg_color(frame, lv_color_black(), 0);
    lv_obj_remove_flag(frame, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_event_cb(frame, vid_click_cb, LV_EVENT_CLICKED, NULL);
    memset(&s_vid_dsc, 0, sizeof(s_vid_dsc)); /* a new image object (also after a theme rebuild): set its source again */
    s_vid_img = lv_image_create(frame);
    lv_obj_set_size(s_vid_img, VID_W, VID_H);
    lv_obj_set_pos(s_vid_img, 0, 0);
    lv_obj_remove_flag(s_vid_img, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_flag(s_vid_img, LV_OBJ_FLAG_HIDDEN);
    s_vid_ovl = make_label(frame, &lv_font_montserrat_24, 0, 0, "");
    lv_obj_set_style_text_align(s_vid_ovl, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_bg_color(s_vid_ovl, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(s_vid_ovl, LV_OPA_60, 0);
    lv_obj_set_style_pad_all(s_vid_ovl, 10, 0);
    lv_obj_align(s_vid_ovl, LV_ALIGN_CENTER, 0, 0);

    s_strip = make_label(p, &lv_font_montserrat_14, 8, 494, "");
    lv_obj_set_size(s_strip, VID_W, 38); /* two lines at most, never over the panel or off screen */
    lv_label_set_long_mode(s_strip, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_style_text_color(s_strip, ui_hex(COL_DIM), 0);

    const int x = 660, w = SCR_W - x - 8;
    s_ch_lbl = make_label(p, &lv_font_montserrat_24, x, 6, "");
    lv_obj_set_style_text_color(s_ch_lbl, ui_hex(COL_ACCENT), 0);
    s_std_lbl = make_label(p, &lv_font_montserrat_14, x, 38, "");
    lv_obj_set_width(s_std_lbl, w);
    lv_label_set_long_mode(s_std_lbl, LV_LABEL_LONG_MODE_DOTS);
    s_sig_bar = lv_bar_create(p);
    lv_obj_set_pos(s_sig_bar, x, 62);
    lv_obj_set_size(s_sig_bar, w, 10);
    lv_bar_set_range(s_sig_bar, 0, 40);
    lv_obj_set_style_bg_color(s_sig_bar, ui_hex(0x2ECC71), LV_PART_INDICATOR);
    s_sig_lbl = make_label(p, &lv_font_montserrat_14, x, 76, "");
    s_lock_lbl = make_label(p, &lv_font_montserrat_16, x, 96, "");
    lv_label_set_recolor(s_lock_lbl, true);

    s_start_btn = make_button(p, x, 124, (w - 8) / 2, 50, "", start_cb, NULL);
    s_scan_btn = make_button(p, x + (w + 8) / 2, 124, (w - 8) / 2, 50, "", scan_cb, NULL);
    const int bw = (w - 24) / 4;
    make_button(p, x, 182, bw, 46, LV_SYMBOL_LEFT " CH", ch_cb, (void *)(intptr_t)-1);
    make_button(p, x + bw + 8, 182, bw, 46, "CH " LV_SYMBOL_RIGHT, ch_cb, (void *)(intptr_t)1);
    make_button(p, x + 2 * (bw + 8), 182, bw, 46, "FREQ", freq_cb, NULL);
    make_button(p, x + 3 * (bw + 8), 182, bw, 46, LV_SYMBOL_LIST, list_cb, NULL);

    make_button(p, x, 236, 64, 40, "-", fine_cb, (void *)(intptr_t)-25000);
    s_fine_lbl = make_label(p, &lv_font_montserrat_16, x + 76, 246, "");
    lv_obj_set_width(s_fine_lbl, w - 152);
    lv_obj_set_style_text_align(s_fine_lbl, LV_TEXT_ALIGN_CENTER, 0);
    make_button(p, x + w - 64, 236, 64, 40, "+", fine_cb, (void *)(intptr_t)25000);

    s_gain_lbl = make_label(p, &lv_font_montserrat_16, x, 286, "Gain");
    s_gain_sw = lv_switch_create(p);
    lv_obj_set_pos(s_gain_sw, x + w - 56, 282);
    lv_obj_add_event_cb(s_gain_sw, gain_sw_cb, LV_EVENT_VALUE_CHANGED, NULL);
    s_gain_sl = make_slider(p, x + 6, 316, w - 12, 0, 50, 40, gain_sl_cb);
    s_bri_lbl = make_label(p, &lv_font_montserrat_16, x, 342, "Brightness");
    s_bri_sl = make_slider(p, x + 6, 366, w - 12, -100, 100, 0, bri_cb);
    s_con_lbl = make_label(p, &lv_font_montserrat_16, x, 392, "Contrast");
    s_con_sl = make_slider(p, x + 6, 416, w - 12, 25, 300, 100, con_cb);

    const int sw5 = (w - 20) / 6;
    lv_obj_t *row[6];
    row[0] = make_button(p, x, 446, sw5, 46, LV_SYMBOL_IMAGE, fullscreen_cb, NULL);
    row[1] = make_button(p, x + (sw5 + 4), 446, sw5, 46, "SNAP", snap_cb, NULL);
    row[2] = s_av_btn = make_button(p, x + 2 * (sw5 + 4), 446, sw5, 46, "", av_cb, NULL);
    row[3] = s_deint_btn = make_button(p, x + 3 * (sw5 + 4), 446, sw5, 46, "", deint_cb, NULL);
    row[4] = make_button(p, x + 4 * (sw5 + 4), 446, sw5, 46, "EQ", eq_tv_cb, NULL); /* TV sound equaliser */
    row[5] = make_button(p, x + 5 * (sw5 + 4), 446, sw5, 46, LV_SYMBOL_SETTINGS, adv_cb, NULL);
    for (int i = 0; i < 6; i++) {
        lv_obj_set_style_text_font(lv_obj_get_child(row[i], 0), &lv_font_montserrat_14, 0);
        lv_obj_set_style_pad_hor(row[i], 2, 0);
    }
    s_hint = make_label(p, &lv_font_montserrat_14, x, 500, "");
    lv_obj_set_width(s_hint, w);
    lv_label_set_long_mode(s_hint, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_style_text_color(s_hint, ui_hex(COL_DIM), 0);

    static bool timers;
    if (!timers) { /* once: ui_rebuild builds the tab again */
        timers = true;
        lv_timer_create(video_timer_cb, 20, NULL);
        lv_timer_create(fs_refresh_timer_cb, 250, NULL);
    }
    ui_atv_refresh();
}
