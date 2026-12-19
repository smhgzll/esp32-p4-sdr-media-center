/*
 * 1024 x 600 touch UI for the Waveshare ESP32-P4-WIFI6-Touch-LCD-7B.
 *
 *  [ RADIO | DAB+ | TV | AIRCRAFT | SHIPS | MESSAGES | 433 | SSTV | SETTINGS ]   tab bar
 *
 *  RADIO     frequency / RDS / status, spectrum + waterfall (tap = tune,
 *            drag = fine tune), mode, step, FREQ keypad, band presets, zoom,
 *            waterfall size, touch lock,
 *            VOL / GAIN / SQL
 *  DAB+      ensemble scan, station list, now playing, slideshow, DLS, volume
 *  TV        analog TV picture (ui_atv.c)
 *  AIRCRAFT  ADS-B: aircraft table + radar plot
 *  SHIPS     AIS: vessel table
 *  MESSAGES  decoded RDS / APRS / POCSAG / ACARS / ... log with filters
 *  433 MHz   ISM band monitor (remotes, sensors)
 *  SSTV      slow-scan TV pictures from the microphones or the radio audio
 *  SETTINGS  brightness, ppm, de-emphasis, bias-T, location, USB devices, info
 *
 * Only one dongle: ADS-B / AIS / 433 take over the tuner while running;
 * the radio tab then shows a banner with a "back to radio" button.
 */
#include "ui.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lvgl.h"
#include "src/misc/cache/instance/lv_image_cache.h"
#include "src/display/lv_display_private.h"
#include "esp_heap_caps.h"
#include "esp_cache.h"
#include "esp_log.h"
#include "esp_chip_info.h"
#include "bsp/display.h"
#include "bsp/esp-bsp.h"

#include "radio.h"
#include "audio_out.h"
#include "web_server.h"
#include "msglog.h"
#include "esp_rtl_sdr.h"
#include "dab_sls.h"
#include "usb_info.h"
#include "sstv_rx.h"
#include "cd_player.h"
#include "media.h"
#include "media_usb.h"
#include "sdcard.h"
#include "ui_priv.h"
#include "atv_rx.h"

static const char *TAG = "ui";

#define INFO_H      60
#define SPEC_Y      INFO_H
#define PLOT_H      372                     /* spectrum + waterfall, whatever the split */
#define CTRL_Y      (SPEC_Y + PLOT_H)
#define VIEW_W      SCR_W                   /* spectrum + waterfall, 1 px per FFT bin */
#define VIEW_BIN0   ((DSP_FFT_SIZE - VIEW_W) / 2)
#define EDGE_GUARD  12                      /* px at the bottom of the tuning area, next to the buttons, that ignore a touch */
#define DB_RANGE    70.0f
#define MAX_TICKS   12

#define RADAR_SZ    336
#define RADAR_LBLS  14
#define MAX_AC      64
#define MAX_VES     64
#define LOG_CACHE   160

enum { TAB_RADIO, TAB_DAB, TAB_TV, TAB_ADSB, TAB_AIS, TAB_MEDIA, TAB_MSG, TAB_ISM, TAB_SSTV, TAB_SET, TAB_COUNT };

/* every pixel colour passes the colour theme (ui_theme.c) */
#define RGB565(r, g, b) ui_tint565((uint16_t)((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | ((b) >> 3)))

static lv_obj_t *s_tv;

/* ---- radio tab ---- */
static lv_obj_t *s_freq_lbl, *s_mode_lbl, *s_smeter, *s_smeter_lbl;
static lv_obj_t *s_info1, *s_info2, *s_info3;
static lv_obj_t *s_spec_cv, *s_wf_cv, *s_banner, *s_banner_lbl;
static lv_obj_t *s_mode_bm, *s_step_dd, *s_band_dd;
static lv_obj_t *s_vol_sl, *s_vol_lbl, *s_gain_sl, *s_gain_lbl, *s_auto_sw, *s_sql_sl, *s_sql_lbl;
static lv_obj_t *s_ticks[MAX_TICKS];
static lv_obj_t *s_zoom_in_btn, *s_zoom_out_btn, *s_zoom_lbl, *s_lock_btn, *s_lock_lbl, *s_mono_btn;
static const uint8_t k_wf_h[RADIO_WF_COUNT] = {200, 84, 0};
static int s_spec_h, s_wf_h;        /* current split of PLOT_H */
static int s_shown_wfall = -1;      /* radio_waterfall_t the layout was made for */
static bool s_touch_lock;           /* taps and drags on the spectrum / waterfall do not tune */

/* ---- decoder tabs ---- */
static lv_obj_t *s_adsb_btn, *s_adsb_status, *s_adsb_table, *s_radar_cv, *s_radar_note;
static lv_obj_t *s_radar_lbl[RADAR_LBLS];
static lv_obj_t *s_ais_btn, *s_ais_status, *s_ais_table;
static lv_obj_t *s_ism_btn, *s_ism_status;
static lv_obj_t *s_msg_filter;
static lv_obj_t *s_dab_btn, *s_dab_status, *s_dab_ch_dd, *s_dab_scan_btn, *s_dab_list;
static lv_obj_t *s_dab_now, *s_dab_dls, *s_dab_info;
static lv_obj_t *s_dab_pty, *s_dab_detail, *s_dab_clock, *s_dab_sig_bar, *s_dab_sig_lbl;
static lv_obj_t *s_dab_slide, *s_dab_slide_ph, *s_dab_vol_sl, *s_dab_vol_lbl;
static lv_obj_t *s_dab_btns[DAB_MAX_SERVICES];
static uint32_t s_dab_btn_sid[DAB_MAX_SERVICES];
static int s_dab_nbtns;
static uint32_t s_dab_list_sig = 1;
static dab_ensemble_t *s_dab_ens;
static lv_image_dsc_t s_slide_dsc[2];
static int s_slide_cur = -1;
static uint32_t s_slide_seq;

/* ---- settings tab ---- */
static lv_obj_t *s_bri_sl, *s_bri_lbl, *s_ppm_lbl, *s_deemph_dd, *s_bias_sw, *s_loc_lbl, *s_info_lbl;
static lv_obj_t *s_usb_lbl, *s_route_bm, *s_route_lbl, *s_wifi_lbl;

/* ---- SSTV tab ---- */
static lv_obj_t *s_sstv_img, *s_sstv_ph, *s_sstv_src, *s_sstv_state, *s_sstv_bar, *s_sstv_detail;
static lv_obj_t *s_sstv_level, *s_sstv_gain_sl, *s_sstv_gain_lbl, *s_sstv_mode_dd;
static lv_image_dsc_t s_sstv_dsc[2];
static int s_sstv_dsc_cur = -1;
static uint32_t s_sstv_img_seq, s_sstv_upd_seq;
static int s_sstv_w, s_sstv_h;

/* ---- pixel buffers (PSRAM, cache-line aligned) ---- */
static uint16_t *s_spec_buf, *s_wf_buf, *s_radar_buf;
static uint16_t s_pal[256];
static uint16_t s_fill_grad[PLOT_H];
static float s_db[DSP_FFT_SIZE];
static int16_t s_ytop[VIEW_W];
static float s_floor = -90.0f;
static bool s_floor_init;
static uint32_t s_spec_seq;
static uint32_t s_spec_center, s_spec_rate;
static uint32_t s_wf_center, s_wf_rate;
static uint32_t s_tick_center, s_tick_rate;

/* ---- state mirrored from the radio ---- */
static radio_snapshot_t s_st;
static demod_mode_t s_shown_mode = DEMOD_COUNT;
static int s_shown_gain_count = -1;
static adsb_aircraft_t *s_ac;
static ais_vessel_t *s_ves;

/* touch tracking on the spectrum / waterfall */
static int32_t s_press_x;
static uint32_t s_press_vfo;
static bool s_dragging;
static bool s_press_ok;             /* the press may tune (not locked, not next to the buttons) */

/* ---- message log views ---- */
typedef struct {
    lv_obj_t *cont;
    lv_obj_t *label;
    uint32_t mask;       /* bit per msg_src_t */
    uint32_t clear_seq;  /* hide entries <= this */
    uint32_t shown_seq;  /* newest entry rendered */
} logview_t;

static msg_entry_t *s_log;      /* ring cache, LOG_CACHE entries */
static uint32_t s_log_seq;      /* newest seq in cache */
static logview_t s_msg_view, s_ism_view;
static char *s_log_text;        /* render buffer */
#define LOG_TEXT_MAX (LOG_CACHE * (MSGLOG_TEXT_MAX + 24))

static const uint32_t k_steps[] = {10, 100, 1000, 5000, 6250, 8330, 9000, 10000, 12500, 25000, 50000, 100000, 1000000};
static const char *k_step_opts =
    "10 Hz\n100 Hz\n1 kHz\n5 kHz\n6.25 kHz\n8.33 kHz\n9 kHz\n10 kHz\n12.5 kHz\n25 kHz\n50 kHz\n100 kHz\n1 MHz";

typedef struct {
    const char *name;
    uint32_t hz;
    demod_mode_t mode;
    uint32_t step;
} band_t;

static const band_t k_bands[] = {
    {"FM broadcast + RDS", 100000000, DEMOD_WFM, 100000},
    {"Airband 118-137 AM", 118100000, DEMOD_AM, 25000},
    {"ACARS 131.725 (data)", 131725000, DEMOD_AM, 25000},
    {"ACARS 131.525 (data)", 131525000, DEMOD_AM, 25000},
    {"APRS 144.800 (data)", 144800000, DEMOD_NFM, 12500},
    {"2m ham 145 MHz", 145500000, DEMOD_NFM, 12500},
    {"ISS SSTV 145.800", 145800000, DEMOD_NFM, 12500},
    {"Marine VHF ch16", 156800000, DEMOD_NFM, 25000},
    {"70cm ham 433 MHz", 433500000, DEMOD_NFM, 12500},
    {"PMR446", 446006250, DEMOD_NFM, 12500},
    {"CB 27 MHz", 27185000, DEMOD_AM, 10000},
    {"Shortwave 31m AM", 9500000, DEMOD_AM, 5000},
    {"Mediumwave AM", 999000, DEMOD_AM, 9000},
    {"80m ham LSB", 3700000, DEMOD_LSB, 1000},
    {"40m ham LSB", 7100000, DEMOD_LSB, 1000},
    {"30m ham USB (digital)", 10136000, DEMOD_USB, 1000},
    {"20m ham USB", 14200000, DEMOD_USB, 1000},
    {"17m ham USB", 18130000, DEMOD_USB, 1000},
    {"15m ham USB", 21250000, DEMOD_USB, 1000},
    {"12m ham USB", 24950000, DEMOD_USB, 1000},
    {"10m ham USB", 28500000, DEMOD_USB, 1000},
};

/* ------------------------------------------------------------------------ */
/* Helpers                                                                  */
/* ------------------------------------------------------------------------ */

static void build_fill(void)
{
    for (int r = 0; r < s_spec_h; r++) {
        const float t = (float)r / s_spec_h; /* 0 top .. 1 bottom */
        s_fill_grad[r] = ui_col565(ui_mix_rgb(COL_PLOT_FILL, COL_PLOT_BG, (int)(150 * t)));
    }
}

static void build_palettes(void)
{
    typedef struct { float p; uint8_t r, g, b; } stop_t;
    static const stop_t blue_stops[] = {
        {0.00f, 0, 0, 0},     {0.15f, 0, 0, 90},    {0.35f, 0, 70, 210},
        {0.55f, 0, 210, 210}, {0.72f, 230, 230, 0}, {0.87f, 255, 80, 0},
        {1.00f, 255, 255, 255},
    };
    /* other themes: a palette without blue (black - red - orange - yellow - white), so that weak signals stay
     * visible once the theme takes the blue out */
    static const stop_t fire_stops[] = {
        {0.00f, 0, 0, 0},       {0.15f, 60, 0, 0},     {0.35f, 150, 20, 0},
        {0.55f, 220, 90, 0},    {0.72f, 255, 170, 0},  {0.87f, 255, 225, 90},
        {1.00f, 255, 255, 255},
    };
    /* one-colour themes (Red night, Amber): brightness is all they show, so a grey ramp lifted at the low end */
    static const stop_t grey_stops[] = {
        {0.00f, 0, 0, 0},       {0.15f, 50, 50, 50},   {0.35f, 110, 110, 110},
        {0.55f, 165, 165, 165}, {0.72f, 210, 210, 210}, {0.87f, 240, 240, 240},
        {1.00f, 255, 255, 255},
    };
    const ui_wf_t wf = ui_theme_waterfall();
    const stop_t *stops = wf == UI_WF_CLASSIC ? blue_stops : wf == UI_WF_GREY ? grey_stops : fire_stops;
    for (int i = 0; i < 256; i++) {
        const float t = i / 255.0f;
        int k = 0;
        while (k < 5 && t > stops[k + 1].p) {
            k++;
        }
        const float u = (t - stops[k].p) / (stops[k + 1].p - stops[k].p);
        const uint8_t r = stops[k].r + u * (stops[k + 1].r - stops[k].r);
        const uint8_t g = stops[k].g + u * (stops[k + 1].g - stops[k].g);
        const uint8_t b = stops[k].b + u * (stops[k + 1].b - stops[k].b);
        s_pal[i] = RGB565(r, g, b);
    }
    build_fill();
}

static void fmt_freq(char *out, size_t n, uint32_t hz)
{
    snprintf(out, n, "%u.%03u.%03u", (unsigned)(hz / 1000000), (unsigned)(hz / 1000 % 1000),
             (unsigned)(hz % 1000));
}

static uint32_t snap(uint32_t hz, uint32_t step)
{
    if (step == 0) {
        return hz;
    }
    return (uint32_t)(((uint64_t)hz + step / 2) / step * step);
}

void sync_cache(void *buf, size_t bytes)
{
    /* LVGL may hand canvases to the PPA (DMA) on this board: push CPU writes out. */
    esp_cache_msync(buf, bytes, ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_UNALIGNED);
}

static int step_index(uint32_t step)
{
    for (size_t i = 0; i < sizeof(k_steps) / sizeof(k_steps[0]); i++) {
        if (k_steps[i] == step) {
            return (int)i;
        }
    }
    return -1;
}

void set_text_if_changed(lv_obj_t *l, const char *txt)
{
    if (strcmp(lv_label_get_text(l), txt) != 0) {
        lv_label_set_text(l, txt);
    }
}

void sync_slider(lv_obj_t *sl, int v)
{
    if (sl && !lv_obj_has_state(sl, LV_STATE_PRESSED) && lv_slider_get_value(sl) != v) {
        lv_slider_set_value(sl, v, LV_ANIM_OFF);
    }
}

lv_obj_t *make_label(lv_obj_t *parent, const lv_font_t *font, int x, int y, const char *txt)
{
    lv_obj_t *l = lv_label_create(parent);
    lv_obj_set_style_text_font(l, font, 0);
    lv_obj_set_style_text_color(l, ui_hex(COL_TEXT), 0);
    lv_label_set_text(l, txt);
    lv_obj_set_pos(l, x, y);
    return l;
}

lv_obj_t *make_button(lv_obj_t *parent, int x, int y, int w, int h, const char *txt,
                             lv_event_cb_t cb, void *user)
{
    lv_obj_t *b = lv_button_create(parent);
    lv_obj_set_pos(b, x, y);
    lv_obj_set_size(b, w, h);
    if (cb) {
        lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, user);
    }
    lv_obj_t *l = lv_label_create(b);
    lv_label_set_text(l, txt);
    lv_obj_center(l);
    return b;
}

void button_set_text(lv_obj_t *btn, const char *txt)
{
    lv_obj_t *l = lv_obj_get_child(btn, 0);
    if (l) {
        set_text_if_changed(l, txt);
    }
}

lv_obj_t *make_slider(lv_obj_t *parent, int x, int y, int w, int min, int max, int val,
                             lv_event_cb_t cb)
{
    lv_obj_t *s = lv_slider_create(parent);
    lv_obj_set_pos(s, x, y);
    lv_obj_set_size(s, w, 18);
    lv_slider_set_range(s, min, max);
    lv_slider_set_value(s, val, LV_ANIM_OFF);
    lv_obj_set_ext_click_area(s, 16);
    lv_obj_add_event_cb(s, cb, LV_EVENT_VALUE_CHANGED, NULL);
    return s;
}

uint16_t *alloc_pixels(int w, int h)
{
    uint16_t *b = heap_caps_aligned_calloc(128, 1, (size_t)w * h * 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    assert(b);
    return b;
}

static lv_obj_t *make_table(lv_obj_t *parent, int x, int y, int w, int h, const char *const *cols,
                            const int *widths, int ncols)
{
    lv_obj_t *t = lv_table_create(parent);
    lv_obj_set_pos(t, x, y);
    lv_obj_set_size(t, w, h);
    lv_table_set_column_count(t, ncols);
    lv_table_set_row_count(t, 1);
    for (int c = 0; c < ncols; c++) {
        lv_table_set_column_width(t, c, widths[c]);
        lv_table_set_cell_value(t, 0, c, cols[c]);
    }
    lv_obj_set_style_text_font(t, &ui_font_14, LV_PART_ITEMS);
    lv_obj_set_style_pad_ver(t, 5, LV_PART_ITEMS);
    lv_obj_set_style_pad_hor(t, 6, LV_PART_ITEMS);
    return t;
}

/* ------------------------------------------------------------------------ */
/* Spectrum + waterfall rendering                                           */
/* ------------------------------------------------------------------------ */

/* center and span of the DSP_FFT_SIZE bins; the middle VIEW_W of them are on the screen */
static void update_ticks(uint32_t center, uint32_t span)
{
    if (center == s_tick_center && span == s_tick_rate) {
        return;
    }
    s_tick_center = center;
    s_tick_rate = span;
    static const uint32_t k_tick[] = {1000, 2500, 5000, 10000, 25000, 50000, 100000, 250000, 500000};
    const float hz_per_px = (float)span / DSP_FFT_SIZE;
    size_t t = 0;
    while (t + 1 < sizeof(k_tick) / sizeof(k_tick[0]) && k_tick[t] / hz_per_px < 80.0f) {
        t++;
    }
    const uint32_t tick = k_tick[t];
    const char *fmt = tick % 10000 == 0 ? "%.2f" : tick % 1000 == 0 ? "%.3f" : "%.4f";
    const int64_t lo = (int64_t)center - (int64_t)(VIEW_W / 2 * hz_per_px);
    const int64_t hi = (int64_t)center + (int64_t)(VIEW_W / 2 * hz_per_px);
    int used = 0;
    for (int64_t f = lo <= 0 ? tick : ((lo + tick - 1) / tick) * tick; f < hi && used < MAX_TICKS; f += tick) {
        const int x = (int)((f - lo) / hz_per_px);
        if (x < 28 || x > VIEW_W - 40) {
            continue;
        }
        char txt[16];
        snprintf(txt, sizeof(txt), fmt, f / 1e6);
        lv_label_set_text(s_ticks[used], txt);
        lv_obj_set_pos(s_ticks[used], x - 25, SPEC_Y + s_spec_h - 18);
        lv_obj_remove_flag(s_ticks[used], LV_OBJ_FLAG_HIDDEN);
        used++;
    }
    for (; used < MAX_TICKS; used++) {
        lv_obj_add_flag(s_ticks[used], LV_OBJ_FLAG_HIDDEN);
    }
}

/* Keep the waterfall history under the right frequencies when the view moved or was zoomed. */
static void waterfall_realign(uint32_t center, uint32_t span)
{
    const float hz_per_px = (float)span / DSP_FFT_SIZE;
    if (span != s_wf_rate) {
        uint16_t *row = s_wf_rate ? heap_caps_malloc(VIEW_W * sizeof(uint16_t), MALLOC_CAP_SPIRAM) : NULL;
        int16_t *src = row ? heap_caps_malloc(VIEW_W * sizeof(int16_t), MALLOC_CAP_SPIRAM) : NULL;
        if (src) {
            const float old = (float)s_wf_rate / DSP_FFT_SIZE;
            const float off = (float)((int64_t)center - (int64_t)s_wf_center);
            for (int x = 0; x < VIEW_W; x++) {
                const float o = (off + (x - VIEW_W / 2) * hz_per_px) / old + VIEW_W / 2;
                src[x] = o >= 0 && o < VIEW_W ? (int16_t)o : -1;
            }
            for (int r = 0; r < s_wf_h; r++) {
                uint16_t *px = s_wf_buf + r * VIEW_W;
                memcpy(row, px, VIEW_W * sizeof(uint16_t));
                for (int x = 0; x < VIEW_W; x++) {
                    px[x] = src[x] >= 0 ? row[src[x]] : 0;
                }
            }
        } else {
            memset(s_wf_buf, 0, (size_t)VIEW_W * s_wf_h * sizeof(uint16_t));
        }
        free(src);
        free(row);
    } else if (center != s_wf_center) {
        const int shift = (int)lroundf((float)((int64_t)center - (int64_t)s_wf_center) / hz_per_px);
        for (int r = 0; r < s_wf_h; r++) {
            uint16_t *row = s_wf_buf + r * VIEW_W;
            if (abs(shift) >= VIEW_W) {
                memset(row, 0, VIEW_W * 2);
            } else if (shift > 0) {
                memmove(row, row + shift, (VIEW_W - shift) * 2);
                memset(row + VIEW_W - shift, 0, shift * 2);
            } else if (shift < 0) {
                memmove(row - shift, row, (VIEW_W + shift) * 2);
                memset(row, 0, -shift * 2);
            }
        }
    }
    s_wf_rate = span;
    s_wf_center = center;
}

static void render(uint32_t center, uint32_t span)
{
    const float hz_per_px = (float)span / DSP_FFT_SIZE;
    const float *db = s_db + VIEW_BIN0;
    const int h = s_spec_h;

    /* auto noise floor: the frame mean in dB tracks the floor well because
     * most bins are noise */
    float mean = 0;
    for (int x = 0; x < VIEW_W; x++) {
        mean += db[x];
    }
    mean /= VIEW_W;
    static uint32_t floor_span;
    if (!s_floor_init || span != floor_span) { /* a narrower bin holds less noise: start over after a zoom */
        s_floor = mean;
        s_floor_init = true;
        floor_span = span;
    }
    s_floor += 0.05f * (mean - s_floor);
    const float bottom = s_floor - 8.0f;
    const float scale = 1.0f / DB_RANGE;

    for (int x = 0; x < VIEW_W; x++) {
        float v = (db[x] - bottom) * scale;
        v = v < 0 ? 0 : (v > 1 ? 1 : v);
        s_ytop[x] = (int16_t)((h - 1) - v * (h - 1));
    }

    /* channel overlay (listen app only) */
    const bool listen = s_st.app == RADIO_APP_LISTEN;
    const int vfo_x = listen ? VIEW_W / 2 + (int)lroundf((float)((int64_t)s_st.vfo_hz - (int64_t)center) / hz_per_px)
                             : -1000000;
    const int half_bw = (int)(demod_mode_bandwidth(s_st.mode) / 2 / hz_per_px) + 1;
    int ch_lo = vfo_x - half_bw, ch_hi = vfo_x + half_bw;
    if (s_st.mode == DEMOD_USB) {
        ch_lo = vfo_x;
        ch_hi = vfo_x + 2 * half_bw;
    } else if (s_st.mode == DEMOD_LSB) {
        ch_lo = vfo_x - 2 * half_bw;
        ch_hi = vfo_x;
    }
    /* three stretches of columns: left of the channel, the channel, right of it */
    int edge[4] = {0, ch_lo, ch_hi + 1, VIEW_W};
    for (int i = 1; i < 3; i++) {
        edge[i] = edge[i] < 0 ? 0 : edge[i] > VIEW_W ? VIEW_W : edge[i];
    }

    const uint16_t bg = ui_col565(COL_PLOT_BG), bg_ch = ui_col565(ui_mix_rgb(COL_PLOT_BG, COL_ACCENT, 36)),
                   grid = ui_col565(COL_PLOT_GRID);
    const uint16_t fill_ch = ui_col565(ui_mix_rgb(COL_PLOT_FILL, COL_PLOT_TRACE, 110)),
                   trace = ui_col565(COL_PLOT_TRACE);
    for (int r = 0; r < h; r++) {
        uint16_t *row = s_spec_buf + r * VIEW_W;
        const bool grid_row = (r % (h / 7)) == 0;
        for (int i = 0; i < 3; i++) {
            const uint16_t under = i == 1 ? fill_ch : s_fill_grad[r];
            const uint16_t over = i == 1 ? bg_ch : grid_row ? grid : bg;
            for (int x = edge[i]; x < edge[i + 1]; x++) {
                const int y = s_ytop[x];
                row[x] = r > y ? under : r == y ? trace : over;
            }
        }
    }
    /* the tuner centre, where the dongle has its DC spike */
    const int lo_x = listen ? VIEW_W / 2 + (int)lroundf((float)((int64_t)s_st.center_hz - (int64_t)center) / hz_per_px)
                            : VIEW_W / 2;
    if (lo_x >= 0 && lo_x < VIEW_W) {
        const uint16_t dim = ui_col565(COL_DIM);
        for (int r = 0; r < h; r += 3) {
            s_spec_buf[r * VIEW_W + lo_x] = dim;
        }
    }
    if (vfo_x >= 0 && vfo_x < VIEW_W) {
        const uint16_t mark = ui_col565(COL_BAD);
        for (int r = 0; r < h; r++) {
            s_spec_buf[r * VIEW_W + vfo_x] = mark;
        }
    }
    sync_cache(s_spec_buf, VIEW_W * h * 2);
    lv_obj_invalidate(s_spec_cv);

    if (s_wf_h) {
        waterfall_realign(center, span);
        memmove(s_wf_buf + VIEW_W, s_wf_buf, VIEW_W * (s_wf_h - 1) * 2);
        for (int x = 0; x < VIEW_W; x++) {
            float v = (db[x] - bottom) * scale;
            v = v < 0 ? 0 : (v > 1 ? 1 : v);
            s_wf_buf[x] = s_pal[(int)(v * 255.0f)];
        }
        sync_cache(s_wf_buf, VIEW_W * s_wf_h * 2);
        lv_obj_invalidate(s_wf_cv);
    }

    update_ticks(center, span);
}

/* Split PLOT_H between spectrum and waterfall. */
static void layout_plots(radio_waterfall_t size)
{
    const int old = s_shown_wfall < 0 ? 0 : s_wf_h;
    s_shown_wfall = size;
    s_wf_h = k_wf_h[size];
    s_spec_h = PLOT_H - s_wf_h;
    build_fill();
    const uint16_t bg = ui_col565(COL_PLOT_BG);
    for (int i = 0; i < VIEW_W * s_spec_h; i++) {
        s_spec_buf[i] = bg;
    }
    sync_cache(s_spec_buf, (size_t)VIEW_W * s_spec_h * 2);
    lv_canvas_set_buffer(s_spec_cv, s_spec_buf, VIEW_W, s_spec_h, LV_COLOR_FORMAT_RGB565);
    if (s_wf_h > old) { /* rows that were not scrolled along */
        memset(s_wf_buf + old * VIEW_W, 0, (size_t)VIEW_W * (s_wf_h - old) * 2);
        sync_cache(s_wf_buf, (size_t)VIEW_W * s_wf_h * 2);
    }
    if (s_wf_h) {
        lv_canvas_set_buffer(s_wf_cv, s_wf_buf, VIEW_W, s_wf_h, LV_COLOR_FORMAT_RGB565);
        lv_obj_set_pos(s_wf_cv, 0, SPEC_Y + s_spec_h);
        lv_obj_remove_flag(s_wf_cv, LV_OBJ_FLAG_HIDDEN);
    } else {
        lv_obj_add_flag(s_wf_cv, LV_OBJ_FLAG_HIDDEN);
    }
    s_tick_rate = 0; /* the labels sit at the bottom of the spectrum */
}

/* The spectrum buttons follow the state (which the console can change too). */
static void refresh_plot_tools(void)
{
    if (s_st.waterfall != s_shown_wfall) {
        layout_plots((radio_waterfall_t)s_st.waterfall);
    }
    char buf[8];
    snprintf(buf, sizeof(buf), "%dx", s_st.zoom ? s_st.zoom : 1);
    set_text_if_changed(s_zoom_lbl, buf);
    lv_obj_set_state(s_zoom_in_btn, LV_STATE_DISABLED, s_st.zoom >= DSP_ZOOM_MAX);
    lv_obj_set_state(s_zoom_out_btn, LV_STATE_DISABLED, s_st.zoom <= 1);
    button_set_text(s_lock_btn, s_touch_lock ? "Locked" : "Lock");
    ui_btn_role(s_lock_btn, s_touch_lock ? UI_ROLE_PRIMARY : UI_ROLE_NORMAL);
    if (lv_obj_has_flag(s_lock_lbl, LV_OBJ_FLAG_HIDDEN) == s_touch_lock) {
        lv_obj_set_flag(s_lock_lbl, LV_OBJ_FLAG_HIDDEN, !s_touch_lock);
    }
}

/* ------------------------------------------------------------------------ */
/* Radio tab refresh                                                        */
/* ------------------------------------------------------------------------ */

static void status_line(char *buf, size_t n)
{
    const unsigned eff = s_st.sample_rate ? (unsigned)(100ull * s_st.effective_sps / s_st.sample_rate) : 0;
    snprintf(buf, n, "%u kS/s  eff %u%%  drop %u/%u  DSP %d%%", (unsigned)(s_st.sample_rate / 1000), eff,
             (unsigned)s_st.app_drops, (unsigned)s_st.usb_overruns, (int)(s_st.dsp_load * 100));
}

static void refresh_mono_btn(void)
{
    if (lv_obj_has_flag(s_mono_btn, LV_OBJ_FLAG_HIDDEN) != (s_st.mode != DEMOD_WFM)) {
        lv_obj_set_flag(s_mono_btn, LV_OBJ_FLAG_HIDDEN, s_st.mode != DEMOD_WFM);
    }
    button_set_text(s_mono_btn, s_st.mono ? "Mono" : "Stereo");
    const lv_color_t c = s_st.mono ? ui_hex(COL_TEXT) : s_st.stereo ? ui_hex(COL_OK) : ui_hex(COL_DIM);
    lv_obj_t *l = lv_obj_get_child(s_mono_btn, 0);
    if (!lv_color_eq(lv_obj_get_style_text_color(l, 0), c)) {
        lv_obj_set_style_text_color(l, c, 0);
    }
}

static void refresh_radio(void)
{
    char buf[200];
    fmt_freq(buf, sizeof(buf), s_st.vfo_hz);
    set_text_if_changed(s_freq_lbl, buf);

    const bool fresh = s_st.mode != s_shown_mode;
    if (fresh) {
        s_shown_mode = s_st.mode;
        lv_buttonmatrix_set_button_ctrl(s_mode_bm, s_st.mode, LV_BUTTONMATRIX_CTRL_CHECKED);
        lv_label_set_text(s_mode_lbl, demod_mode_name(s_st.mode));
    }
    static uint32_t shown_step;
    if ((s_st.step_hz != shown_step || fresh) && !lv_dropdown_is_open(s_step_dd)) { /* also set from the web page */
        const int si = step_index(s_st.step_hz);
        if (si >= 0) {
            lv_dropdown_set_selected(s_step_dd, si);
        }
        shown_step = s_st.step_hz;
    }
    refresh_mono_btn();

    /* S-meter */
    const int v = (int)s_st.channel_dbfs;
    lv_bar_set_value(s_smeter, v < -100 ? -100 : (v > 0 ? 0 : v), LV_ANIM_OFF);
    snprintf(buf, sizeof(buf), "%.1f dBFS%s", s_st.channel_dbfs,
             (s_st.squelch_db > RADIO_SQUELCH_OFF && !s_st.squelch_open) ? "  [SQL]" : "");
    set_text_if_changed(s_smeter_lbl, buf);

    /* info block: RDS when available, otherwise device / status */
    rds_info_t rds;
    radio_get_rds(&rds);
    const bool show_rds = s_st.app == RADIO_APP_LISTEN && s_st.mode == DEMOD_WFM && rds.valid;
    switch (s_st.status) {
    case RADIO_STREAMING:
        if (show_rds) {
            snprintf(buf, sizeof(buf), "%s   PI %04X", rds.ps[0] ? rds.ps : "--------", rds.pi);
            set_text_if_changed(s_info1, buf);
            set_text_if_changed(s_info2, rds.rt[0] ? rds.rt : "RDS: waiting for radiotext");
        } else {
            set_text_if_changed(s_info1, s_st.device);
            set_text_if_changed(s_info2, s_st.app == RADIO_APP_LISTEN
                                             ? (s_st.mode == DEMOD_WFM ? "RDS: searching..." : "")
                                             : radio_app_name(s_st.app));
        }
        status_line(buf, sizeof(buf));
        set_text_if_changed(s_info3, buf);
        break;
    case RADIO_STARTING:
        set_text_if_changed(s_info1, "Starting receiver...");
        set_text_if_changed(s_info2, "");
        set_text_if_changed(s_info3, "");
        break;
    case RADIO_FAULT:
        set_text_if_changed(s_info1, "Receiver fault - retrying");
        set_text_if_changed(s_info2, s_st.message);
        set_text_if_changed(s_info3, "");
        break;
    case RADIO_USB_SAFE_MODE:
        set_text_if_changed(s_info1, "USB SAFE MODE");
        set_text_if_changed(s_info2, "Settings > Reset USB guard, then reset");
        set_text_if_changed(s_info3, s_st.message);
        break;
    default:
        set_text_if_changed(s_info1, "No receiver");
        set_text_if_changed(s_info2, "Plug the RTL-SDR into the USB-A port");
        set_text_if_changed(s_info3, s_st.message);
        break;
    }

    /* banner when another app owns the tuner */
    if (s_st.app != RADIO_APP_LISTEN) {
        snprintf(buf, sizeof(buf), "Tuner is in use by %s - radio audio is off", radio_app_name(s_st.app));
        set_text_if_changed(s_banner_lbl, buf);
        lv_obj_remove_flag(s_banner, LV_OBJ_FLAG_HIDDEN);
    } else {
        lv_obj_add_flag(s_banner, LV_OBJ_FLAG_HIDDEN);
    }

    /* gain controls follow the attached dongle */
    if (s_st.gain_count != s_shown_gain_count) {
        s_shown_gain_count = s_st.gain_count;
        if (s_st.gain_count > 1) {
            lv_slider_set_range(s_gain_sl, 0, s_st.gain_count - 1);
            int best = 0;
            for (int i = 0; i < s_st.gain_count; i++) {
                if (abs(s_st.gains[i] - s_st.gain_tenth_db) < abs(s_st.gains[best] - s_st.gain_tenth_db)) {
                    best = i;
                }
            }
            lv_slider_set_value(s_gain_sl, best, LV_ANIM_OFF);
        }
        if (s_st.gain_auto) {
            lv_obj_add_state(s_auto_sw, LV_STATE_CHECKED);
        } else {
            lv_obj_remove_state(s_auto_sw, LV_STATE_CHECKED);
        }
    }
    if (s_st.hf_direct) {
        set_text_if_changed(s_gain_lbl, "Gain HF auto"); /* direct sampling: the tuner is bypassed */
    } else if (!s_st.has_gain) {
        set_text_if_changed(s_gain_lbl, "Gain n/a");
    } else if (s_st.gain_auto) {
        set_text_if_changed(s_gain_lbl, "Gain auto");
    } else {
        snprintf(buf, sizeof(buf), "Gain %.1f", s_st.gain_tenth_db / 10.0f);
        set_text_if_changed(s_gain_lbl, buf);
    }
    snprintf(buf, sizeof(buf), "Vol %d", audio_out_get_volume());
    set_text_if_changed(s_vol_lbl, buf);
    sync_slider(s_vol_sl, audio_out_get_volume());
}

/* ------------------------------------------------------------------------ */
/* Message log views                                                        */
/* ------------------------------------------------------------------------ */

static void log_pull(void)
{
    msg_entry_t tmp[16];
    size_t n;
    while ((n = msglog_read_since(s_log_seq, tmp, 16)) > 0) {
        for (size_t i = 0; i < n; i++) {
            s_log[tmp[i].seq % LOG_CACHE] = tmp[i];
            s_log_seq = tmp[i].seq;
        }
    }
}

static void logview_render(logview_t *v, bool force)
{
    if (!force && v->shown_seq == s_log_seq) {
        return;
    }
    v->shown_seq = s_log_seq;
    size_t len = 0;
    s_log_text[0] = 0;
    const uint32_t oldest = s_log_seq > LOG_CACHE ? s_log_seq - LOG_CACHE + 1 : 1;
    int lines = 0;
    /* newest first */
    for (uint32_t q = s_log_seq; q >= oldest && q > v->clear_seq && q > 0 && lines < 80; q--) {
        const msg_entry_t *e = &s_log[q % LOG_CACHE];
        if (e->seq != q || !(v->mask & (1u << e->src))) {
            continue;
        }
        const uint32_t t = e->t_ms / 1000;
        len += snprintf(s_log_text + len, LOG_TEXT_MAX - len, "%02u:%02u:%02u  %-6s %s\n",
                        (unsigned)(t / 3600), (unsigned)(t / 60 % 60), (unsigned)(t % 60),
                        msglog_src_name(e->src), e->text);
        lines++;
        if (len >= LOG_TEXT_MAX - 8) {
            break;
        }
    }
    if (lines == 0) {
        snprintf(s_log_text, LOG_TEXT_MAX, "(no messages yet)");
    }
    lv_label_set_text(v->label, s_log_text);
}

static void logview_create(logview_t *v, lv_obj_t *parent, int x, int y, int w, int h, uint32_t mask)
{
    v->mask = mask;
    v->cont = lv_obj_create(parent);
    lv_obj_set_pos(v->cont, x, y);
    lv_obj_set_size(v->cont, w, h);
    lv_obj_set_style_pad_all(v->cont, 8, 0);
    v->label = lv_label_create(v->cont);
    lv_obj_set_width(v->label, w - 30);
    lv_label_set_long_mode(v->label, LV_LABEL_LONG_MODE_WRAP);
    lv_obj_set_style_text_font(v->label, &ui_font_14, 0);
    lv_obj_set_style_text_color(v->label, ui_hex(COL_TEXT), 0);
    lv_label_set_text(v->label, "(no messages yet)");
}

static void msg_filter_cb(lv_event_t *e)
{
    const uint32_t id = lv_buttonmatrix_get_selected_button(lv_event_get_target(e));
    static const uint32_t masks[] = {
        0xFFFFFFFFu, 1u << MSG_RDS, 1u << MSG_APRS, 1u << MSG_POCSAG, 1u << MSG_ACARS,
        1u << MSG_ADSB, 1u << MSG_AIS, 1u << MSG_ISM, 1u << MSG_SYS,
    };
    if (id < sizeof(masks) / sizeof(masks[0])) {
        s_msg_view.mask = masks[id];
        logview_render(&s_msg_view, true);
    }
}

static void log_clear_cb(lv_event_t *e)
{
    logview_t *v = lv_event_get_user_data(e);
    v->clear_seq = s_log_seq;
    logview_render(v, true);
}

/* ------------------------------------------------------------------------ */
/* Decoder tabs                                                             */
/* ------------------------------------------------------------------------ */

static void app_btn_cb(lv_event_t *e)
{
    const radio_app_t app = (radio_app_t)(intptr_t)lv_event_get_user_data(e);
    radio_set_app(s_st.app == app ? RADIO_APP_LISTEN : app);
}

static void refresh_app_button(lv_obj_t *btn, lv_obj_t *status, radio_app_t app, const char *start_txt,
                               const char *detail)
{
    char buf[200];
    const bool on = s_st.app == app;
    button_set_text(btn, on ? LV_SYMBOL_STOP "  Stop (back to radio)" : start_txt);
    ui_btn_role(btn, on ? UI_ROLE_DANGER : UI_ROLE_PRIMARY);
    if (!on) {
        snprintf(buf, sizeof(buf), "Stopped. Starting it retunes the dongle (radio audio stops).");
    } else if (s_st.status != RADIO_STREAMING) {
        snprintf(buf, sizeof(buf), "Waiting for receiver...");
    } else {
        snprintf(buf, sizeof(buf), "%s", detail);
    }
    set_text_if_changed(status, buf);
}

static double km_between(double lat1, double lon1, double lat2, double lon2)
{
    const double r = 6371.0, d2r = M_PI / 180.0;
    const double dlat = (lat2 - lat1) * d2r, dlon = (lon2 - lon1) * d2r;
    const double a = sin(dlat / 2) * sin(dlat / 2) +
                     cos(lat1 * d2r) * cos(lat2 * d2r) * sin(dlon / 2) * sin(dlon / 2);
    return 2 * r * atan2(sqrt(a), sqrt(1 - a));
}

static void radar_dot(int cx, int cy, uint16_t c)
{
    for (int dy = -2; dy <= 2; dy++) {
        for (int dx = -2; dx <= 2; dx++) {
            const int x = cx + dx, y = cy + dy;
            if (x >= 0 && x < RADAR_SZ && y >= 0 && y < RADAR_SZ) {
                s_radar_buf[y * RADAR_SZ + x] = c;
            }
        }
    }
}

static void radar_line(int x0, int y0, int x1, int y1, uint16_t c)
{
    const int steps = abs(x1 - x0) > abs(y1 - y0) ? abs(x1 - x0) : abs(y1 - y0);
    for (int i = 0; i <= steps; i++) {
        const int x = x0 + (steps ? (x1 - x0) * i / steps : 0);
        const int y = y0 + (steps ? (y1 - y0) * i / steps : 0);
        if (x >= 0 && x < RADAR_SZ && y >= 0 && y < RADAR_SZ) {
            s_radar_buf[y * RADAR_SZ + x] = c;
        }
    }
}

static void draw_radar(size_t n)
{
    const uint16_t bg = ui_col565(COL_PLOT_BG), ring = ui_col565(ui_mix_rgb(COL_PLOT_GRID, COL_DIM, 80)),
                   me = ui_col565(COL_ACCENT);
    for (int i = 0; i < RADAR_SZ * RADAR_SZ; i++) {
        s_radar_buf[i] = bg;
    }
    const int c = RADAR_SZ / 2;
    const float rmax = c - 4;

    /* reference point: receiver location or centroid of known positions */
    double lat0 = s_st.loc_lat, lon0 = s_st.loc_lon;
    bool have_ref = s_st.loc_valid;
    if (!have_ref) {
        double sl = 0, so = 0;
        int k = 0;
        for (size_t i = 0; i < n; i++) {
            if (s_ac[i].has_pos) {
                sl += s_ac[i].lat;
                so += s_ac[i].lon;
                k++;
            }
        }
        if (k) {
            lat0 = sl / k;
            lon0 = so / k;
            have_ref = true;
        }
    }
    /* range: fit the farthest aircraft, rounded up to 50 km */
    double far = 50;
    for (size_t i = 0; have_ref && i < n; i++) {
        if (s_ac[i].has_pos) {
            const double d = km_between(lat0, lon0, s_ac[i].lat, s_ac[i].lon);
            if (d > far && d < 600) {
                far = d;
            }
        }
    }
    const double range = ceil(far / 50.0) * 50.0;
    for (int k = 1; k <= 4; k++) {
        const float rr = rmax * k / 4;
        for (int a = 0; a < 720; a++) {
            const float t = a * (float)M_PI / 360.0f;
            const int x = c + (int)(rr * cosf(t)), y = c + (int)(rr * sinf(t));
            if (x >= 0 && x < RADAR_SZ && y >= 0 && y < RADAR_SZ) {
                s_radar_buf[y * RADAR_SZ + x] = ring;
            }
        }
    }
    radar_line(c, 4, c, RADAR_SZ - 4, ring);
    radar_line(4, c, RADAR_SZ - 4, c, ring);
    if (s_st.loc_valid) {
        radar_dot(c, c, me);
    }

    int used = 0;
    for (size_t i = 0; have_ref && i < n; i++) {
        const adsb_aircraft_t *a = &s_ac[i];
        if (!a->has_pos) {
            continue;
        }
        const double dx = (a->lon - lon0) * cos(lat0 * M_PI / 180.0) * 111.32;
        const double dy = (a->lat - lat0) * 110.57;
        const int x = c + (int)(dx / range * rmax);
        const int y = c - (int)(dy / range * rmax);
        if (x < 0 || x >= RADAR_SZ || y < 0 || y >= RADAR_SZ) {
            continue;
        }
        /* colour by altitude: low = orange, high = cyan */
        const float h = a->has_alt ? fminf(fmaxf(a->altitude_ft / 40000.0f, 0), 1) : 0.5f;
        const uint16_t col = RGB565((uint8_t)(255 * (1 - h)), (uint8_t)(160 + 90 * h), (uint8_t)(255 * h));
        radar_dot(x, y, col);
        if (a->has_vel) {
            const float t = a->track_deg * (float)M_PI / 180.0f;
            radar_line(x, y, x + (int)(12 * sinf(t)), y - (int)(12 * cosf(t)), col);
        }
        if (used < RADAR_LBLS) {
            lv_label_set_text(s_radar_lbl[used], a->callsign[0] ? a->callsign : "");
            lv_obj_set_pos(s_radar_lbl[used], lv_obj_get_x(s_radar_cv) + x + 5, lv_obj_get_y(s_radar_cv) + y - 16);
            lv_obj_remove_flag(s_radar_lbl[used], LV_OBJ_FLAG_HIDDEN);
            used++;
        }
    }
    for (; used < RADAR_LBLS; used++) {
        lv_obj_add_flag(s_radar_lbl[used], LV_OBJ_FLAG_HIDDEN);
    }
    sync_cache(s_radar_buf, RADAR_SZ * RADAR_SZ * 2);
    lv_obj_invalidate(s_radar_cv);

    char buf[96];
    if (!have_ref) {
        snprintf(buf, sizeof(buf), "No positions yet.\nTip: set your location in SETTINGS.");
    } else {
        snprintf(buf, sizeof(buf), "Rings every %.0f km%s", range / 4,
                 s_st.loc_valid ? " - centre = your location" : "\nCentre = average (set location in SETTINGS)");
    }
    set_text_if_changed(s_radar_note, buf);
}

static void refresh_adsb(void)
{
    uint32_t frames = 0;
    radio_get_decoder_stats(&frames, NULL, NULL);
    const size_t n = radio_get_aircraft(s_ac, MAX_AC);
    char detail[160];
    snprintf(detail, sizeof(detail), "Listening on 1090 MHz:  %u aircraft, %u frames decoded", (unsigned)n,
             (unsigned)frames);
    refresh_app_button(s_adsb_btn, s_adsb_status, RADIO_APP_ADSB, LV_SYMBOL_PLAY "  Start ADS-B", detail);

    lv_table_set_row_count(s_adsb_table, n + 1);
    for (size_t i = 0; i < n; i++) {
        const adsb_aircraft_t *a = &s_ac[i];
        const uint32_t r = i + 1;
        lv_table_set_cell_value_fmt(s_adsb_table, r, 0, "%06X", (unsigned)a->icao);
        lv_table_set_cell_value(s_adsb_table, r, 1, a->callsign[0] ? a->callsign : "-");
        if (a->has_alt) {
            lv_table_set_cell_value_fmt(s_adsb_table, r, 2, "%d", (int)a->altitude_ft);
        } else {
            lv_table_set_cell_value(s_adsb_table, r, 2, "-");
        }
        if (a->has_vel) {
            lv_table_set_cell_value_fmt(s_adsb_table, r, 3, "%.0f", a->speed_kt);
            lv_table_set_cell_value_fmt(s_adsb_table, r, 4, "%.0f", a->track_deg);
            lv_table_set_cell_value_fmt(s_adsb_table, r, 5, "%+d", (int)a->vrate_fpm);
        } else {
            lv_table_set_cell_value(s_adsb_table, r, 3, "-");
            lv_table_set_cell_value(s_adsb_table, r, 4, "-");
            lv_table_set_cell_value(s_adsb_table, r, 5, "-");
        }
        if (a->has_pos && s_st.loc_valid) {
            lv_table_set_cell_value_fmt(s_adsb_table, r, 6, "%.0f",
                                        km_between(s_st.loc_lat, s_st.loc_lon, a->lat, a->lon));
        } else {
            lv_table_set_cell_value(s_adsb_table, r, 6, a->has_pos ? "pos" : "-");
        }
        lv_table_set_cell_value_fmt(s_adsb_table, r, 7, "%u", (unsigned)a->msgs);
    }
    draw_radar(n);
}

static const char *ship_type_name(uint8_t t)
{
    if (t >= 20 && t <= 29) return "WIG";
    if (t == 30) return "Fishing";
    if (t == 31 || t == 32) return "Towing";
    if (t == 33) return "Dredging";
    if (t == 34) return "Diving";
    if (t == 35) return "Military";
    if (t == 36) return "Sailing";
    if (t == 37) return "Pleasure";
    if (t >= 40 && t <= 49) return "High speed";
    if (t == 50) return "Pilot";
    if (t == 51) return "SAR";
    if (t == 52) return "Tug";
    if (t == 53) return "Port tender";
    if (t == 55) return "Law enf.";
    if (t == 58) return "Medical";
    if (t >= 60 && t <= 69) return "Passenger";
    if (t >= 70 && t <= 79) return "Cargo";
    if (t >= 80 && t <= 89) return "Tanker";
    if (t >= 90 && t <= 99) return "Other";
    return "-";
}

static void refresh_ais(void)
{
    uint32_t frames = 0;
    radio_get_decoder_stats(NULL, &frames, NULL);
    const size_t n = radio_get_vessels(s_ves, MAX_VES);
    char detail[160];
    snprintf(detail, sizeof(detail), "Listening on 161.975 + 162.025 MHz:  %u vessels, %u frames", (unsigned)n,
             (unsigned)frames);
    refresh_app_button(s_ais_btn, s_ais_status, RADIO_APP_AIS, LV_SYMBOL_PLAY "  Start AIS", detail);

    lv_table_set_row_count(s_ais_table, n + 1);
    for (size_t i = 0; i < n; i++) {
        const ais_vessel_t *v = &s_ves[i];
        const uint32_t r = i + 1;
        lv_table_set_cell_value_fmt(s_ais_table, r, 0, "%09u", (unsigned)v->mmsi);
        lv_table_set_cell_value(s_ais_table, r, 1, v->name[0] ? v->name : "-");
        if (v->has_pos) {
            lv_table_set_cell_value_fmt(s_ais_table, r, 2, "%.4f", v->lat);
            lv_table_set_cell_value_fmt(s_ais_table, r, 3, "%.4f", v->lon);
        } else {
            lv_table_set_cell_value(s_ais_table, r, 2, "-");
            lv_table_set_cell_value(s_ais_table, r, 3, "-");
        }
        if (v->sog_kt >= 0) {
            lv_table_set_cell_value_fmt(s_ais_table, r, 4, "%.1f", v->sog_kt);
        } else {
            lv_table_set_cell_value(s_ais_table, r, 4, "-");
        }
        if (v->cog_deg >= 0) {
            lv_table_set_cell_value_fmt(s_ais_table, r, 5, "%.0f", v->cog_deg);
        } else {
            lv_table_set_cell_value(s_ais_table, r, 5, "-");
        }
        lv_table_set_cell_value(s_ais_table, r, 6, ship_type_name(v->ship_type));
        if (s_st.loc_valid && v->has_pos) {
            lv_table_set_cell_value_fmt(s_ais_table, r, 7, "%.1f",
                                        km_between(s_st.loc_lat, s_st.loc_lon, v->lat, v->lon));
        } else {
            lv_table_set_cell_value(s_ais_table, r, 7, "-");
        }
    }
}

static void refresh_ism(void)
{
    uint32_t bursts = 0;
    radio_get_decoder_stats(NULL, NULL, &bursts);
    char detail[160];
    snprintf(detail, sizeof(detail), "Watching 433.44 - 434.40 MHz:  %u bursts seen", (unsigned)bursts);
    refresh_app_button(s_ism_btn, s_ism_status, RADIO_APP_ISM, LV_SYMBOL_PLAY "  Start 433 MHz monitor", detail);
}

/* ------------------------------------------------------------------------ */
/* DAB+ tab                                                                 */
/* ------------------------------------------------------------------------ */

static void vol_cb(lv_event_t *e);

static void eq_btn_cb(lv_event_t *e)
{
    (void)e;
    ui_eq_open();
}

/* the equaliser button shown next to every volume control (RADIO, DAB+, Settings; TV in ui_atv.c) */
lv_obj_t *eq_button(lv_obj_t *parent, int x, int y)
{
    lv_obj_t *b = make_button(parent, x, y, 58, 40, "EQ", eq_btn_cb, NULL);
    lv_obj_set_style_text_font(lv_obj_get_child(b, 0), &ui_font_16, 0);
    lv_obj_set_style_pad_hor(b, 2, 0);
    return b;
}

static void dab_service_cb(lv_event_t *e)
{
    const uint32_t sid = (uint32_t)(uintptr_t)lv_event_get_user_data(e);
    radio_dab_play(sid);
}

static void dab_ch_cb(lv_event_t *e)
{
    radio_dab_set_channel((int)lv_dropdown_get_selected(lv_event_get_target(e)));
    s_dab_list_sig = 1;
}

static void dab_scan_cb(lv_event_t *e)
{
    (void)e;
    if (s_st.app != RADIO_APP_DAB) {
        radio_set_app(RADIO_APP_DAB);
        msglog_add(MSG_SYS, "DAB+ receiver starting - press Scan again once it runs");
        return;
    }
    radio_dab_scan();
}

/* MJD + minutes -> local date/time text */
static void dab_time_text(const dab_ensemble_t *ens, char *out, size_t outsz)
{
    if (!ens->time_valid) {
        snprintf(out, outsz, "--:--");
        return;
    }
    int32_t mins = ens->hour * 60 + ens->minute + (ens->ecc_valid ? ens->lto * 30 : 0);
    int32_t mjd = (int32_t)ens->mjd;
    while (mins < 0) {
        mins += 1440;
        mjd--;
    }
    while (mins >= 1440) {
        mins -= 1440;
        mjd++;
    }
    const int yp = (int)((mjd - 15078.2) / 365.25);
    const int mp = (int)((mjd - 14956.1 - (int)(yp * 365.25)) / 30.6001);
    const int day = mjd - 14956 - (int)(yp * 365.25) - (int)(mp * 30.6001);
    const int k = (mp == 14 || mp == 15) ? 1 : 0;
    const int year = yp + k + 1900, mon = mp - 1 - k * 12;
    snprintf(out, outsz, "%02d:%02d   %02d.%02d.%04d", (int)(mins / 60), (int)(mins % 60), day, mon, year);
}

static void dab_protection_text(const dab_subch_t *sc, char *out, size_t outsz)
{
    if (sc->uep) {
        snprintf(out, outsz, "UEP-%d", sc->level);
    } else {
        snprintf(out, outsz, "EEP %d-%c", sc->level, sc->eep_option ? 'B' : 'A');
    }
}

static void dab_show_slide(const dab_slide_t *sl)
{
    const int prev = s_slide_cur;
    if (sl->pixels) {
        const int n = prev == 0 ? 1 : 0;
        lv_image_dsc_t *d = &s_slide_dsc[n];
        memset(d, 0, sizeof(*d));
        d->header.magic = LV_IMAGE_HEADER_MAGIC;
        d->header.cf = LV_COLOR_FORMAT_RGB565;
        d->header.w = sl->w;
        d->header.h = sl->h;
        d->header.stride = (uint32_t)sl->stride_px * 2;
        d->data = (const uint8_t *)sl->pixels;
        d->data_size = (uint32_t)sl->stride_px * 2 * sl->h;
        lv_image_set_src(s_dab_slide, d);
        lv_obj_remove_flag(s_dab_slide, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_dab_slide_ph, LV_OBJ_FLAG_HIDDEN);
        s_slide_cur = n;
    } else {
        lv_image_set_src(s_dab_slide, NULL);
        lv_obj_add_flag(s_dab_slide, LV_OBJ_FLAG_HIDDEN);
        lv_obj_remove_flag(s_dab_slide_ph, LV_OBJ_FLAG_HIDDEN);
        s_slide_cur = -1;
    }
    if (prev >= 0) {
        lv_image_cache_drop(&s_slide_dsc[prev]);
        heap_caps_free((void *)s_slide_dsc[prev].data);
        s_slide_dsc[prev].data = NULL;
    }
}

static void refresh_dab(void)
{
    radio_dab_state_t st;
    dab_rx_status_t rx;
    dabplus_info_t au;
    radio_dab_get(&st, s_dab_ens, &rx, &au);
    const dab_ensemble_t *ens = s_dab_ens;
    const bool on = s_st.app == RADIO_APP_DAB;
    const bool locked = rx.ofdm.sync == DAB_SYNC_LOCKED;
    char buf[400], t[64];

    /* ---- top status line ---- */
    if (st.scanning) {
        snprintf(buf, sizeof(buf), "Scanning %s (%d/%d) - found %d", radio_dab_channel_name(st.scan_pos),
                 st.scan_pos + 1, DAB_NUM_CHANNELS, st.found_count);
    } else if (!locked) {
        snprintf(buf, sizeof(buf), "%s: searching for a DAB signal...", radio_dab_channel_name(st.channel));
    } else {
        snprintf(buf, sizeof(buf), "%s  %s  -  %d station(s)", radio_dab_channel_name(st.channel),
                 ens->valid && ens->label[0] ? ens->label : "(ensemble)", ens->num_services);
    }
    refresh_app_button(s_dab_btn, s_dab_status, RADIO_APP_DAB, LV_SYMBOL_PLAY "  Start DAB+", buf);
    if ((int)lv_dropdown_get_selected(s_dab_ch_dd) != st.channel) {
        lv_dropdown_set_selected(s_dab_ch_dd, st.channel);
    }

    /* ---- station list (rebuilt when it changes) ---- */
    uint32_t sig = 2166136261u ^ (uint32_t)ens->num_services ^ ((uint32_t)st.channel << 24);
    for (int i = 0; i < ens->num_services; i++) {
        const dab_service_t *sv = &ens->services[i];
        sig = (sig ^ sv->sid ^ ((uint32_t)sv->pty << 24) ^ sv->subch.bitrate) * 16777619u;
        for (const char *c = sv->label; *c; c++) {
            sig = (sig ^ (uint8_t)*c) * 16777619u;
        }
    }
    if (sig != s_dab_list_sig) {
        s_dab_list_sig = sig;
        lv_obj_clean(s_dab_list);
        s_dab_nbtns = 0;
        if (ens->num_services == 0) {
            lv_list_add_text(s_dab_list, on ? "Waiting for station list..." : "Press Start DAB+ (or Scan)");
        }
        for (int i = 0; i < ens->num_services && i < DAB_MAX_SERVICES; i++) {
            const dab_service_t *sv = &ens->services[i];
            lv_obj_t *b = lv_list_add_button(s_dab_list, LV_SYMBOL_AUDIO, sv->label[0] ? sv->label : "(no name)");
            lv_obj_add_event_cb(b, dab_service_cb, LV_EVENT_CLICKED, (void *)(uintptr_t)sv->sid);
            lv_obj_t *sub = lv_label_create(b);
            lv_obj_set_style_text_font(sub, &ui_font_14, 0);
            lv_obj_set_style_text_color(sub, ui_hex(COL_DIM), 0);
            if (!sv->is_dabplus) {
                lv_label_set_text(sub, "DAB (MP2) - not supported");
            } else if (sv->subch.bitrate) {
                lv_label_set_text_fmt(sub, "%s%s%u k", dab_pty_name(sv->pty), sv->pty ? "  " : "",
                                      sv->subch.bitrate);
            } else {
                lv_label_set_text(sub, dab_pty_name(sv->pty));
            }
            s_dab_btns[s_dab_nbtns] = b;
            s_dab_btn_sid[s_dab_nbtns++] = sv->sid;
        }
    }
    for (int i = 0; i < s_dab_nbtns; i++) {
        if ((s_dab_btn_sid[i] == st.playing_sid) != lv_obj_has_state(s_dab_btns[i], LV_STATE_CHECKED)) {
            if (s_dab_btn_sid[i] == st.playing_sid) {
                lv_obj_add_state(s_dab_btns[i], LV_STATE_CHECKED);
            } else {
                lv_obj_remove_state(s_dab_btns[i], LV_STATE_CHECKED);
            }
        }
    }

    /* ---- now playing ---- */
    const dab_service_t *cur = NULL;
    for (int i = 0; i < ens->num_services; i++) {
        if (ens->services[i].sid == st.playing_sid) {
            cur = &ens->services[i];
        }
    }
    set_text_if_changed(s_dab_now, !st.playing_sid ? "Tap a station"
                                   : cur ? (cur->label[0] ? cur->label : "(no name)") : "...");
    set_text_if_changed(s_dab_pty, cur && cur->pty ? dab_pty_name(cur->pty) : "");

    const char *codec = !au.asc_len ? "-" : au.sbr ? (au.ps ? "HE-AAC v2" : "HE-AAC") : "AAC-LC";
    char prot[16] = "";
    if (cur && cur->subch_known) {
        dab_protection_text(&cur->subch, prot, sizeof(prot));
    }
    const char *country = ens->ecc_valid ? dab_country_name(ens->ecc, (uint8_t)(ens->eid >> 12)) : NULL;
    snprintf(buf, sizeof(buf),
             "%s  %s  %s\n"
             "%u kbit/s   %s   sub-ch %d\n"
             "SId %04X   %s%s%s",
             codec, au.asc_len ? (au.stereo ? "stereo" : "mono") : "",
             au.output_sample_rate ? (au.output_sample_rate >= 48000 ? "48 kHz" : "32 kHz") : "",
             cur ? cur->subch.bitrate : 0u, prot, cur ? cur->subch.id : -1,
             (unsigned)(st.playing_sid & 0xFFFF), ens->label, country ? " - " : "", country ? country : "");
    set_text_if_changed(s_dab_detail, st.playing_sid ? buf : "");
    dab_time_text(ens, t, sizeof(t));
    set_text_if_changed(s_dab_clock, t);

    /* signal quality: SNR 0..20 dB */
    const int snr = locked ? (int)lroundf(rx.ofdm.snr_db) : 0;
    lv_bar_set_value(s_dab_sig_bar, snr < 0 ? 0 : (snr > 20 ? 20 : snr), LV_ANIM_OFF);
    lv_obj_set_style_bg_color(s_dab_sig_bar,
                              ui_hex(snr >= 12 ? COL_OK : snr >= 7 ? COL_WARN : COL_BAD),
                              LV_PART_INDICATOR);
    snprintf(buf, sizeof(buf), locked ? "SNR %.1f dB" : "no signal", rx.ofdm.snr_db);
    set_text_if_changed(s_dab_sig_lbl, buf);

    /* ---- slideshow ---- */
    dab_slide_t sl;
    if (dab_sls_take(&sl, &s_slide_seq)) {
        dab_show_slide(&sl);
    }

    set_text_if_changed(s_dab_dls, au.dls[0] ? au.dls : "");

    const int vol = audio_out_get_volume();
    sync_slider(s_dab_vol_sl, vol);
    snprintf(buf, sizeof(buf), "Vol %d", vol);
    set_text_if_changed(s_dab_vol_lbl, buf);

    const unsigned fib_pct = rx.fic.fibs ? (unsigned)(100u * rx.fic.fibs_ok / rx.fic.fibs) : 0u;
    snprintf(buf, sizeof(buf),
             "MER %.1f dB  FIB %u%%  offset %.0f Hz  RS fix %u bad %u\n"
             "AU %u / crc %u  AAC err %u drop %u  slides %u/%u",
             rx.ofdm.mer_db, fib_pct, rx.ofdm.freq_offset_hz, (unsigned)au.rs_corrected,
             (unsigned)au.rs_uncorrectable, (unsigned)au.au_ok, (unsigned)au.au_crc_fail,
             (unsigned)st.aac_errors, (unsigned)st.aac_dropped, (unsigned)st.slides_ok,
             (unsigned)st.slides_rx);
    set_text_if_changed(s_dab_info, buf);
}

static void build_dab_tab(lv_obj_t *p)
{
    s_dab_btn = make_button(p, 8, 8, 230, 48, "", app_btn_cb, (void *)(intptr_t)RADIO_APP_DAB);
    s_dab_ch_dd = lv_dropdown_create(p);
    static char opts[DAB_NUM_CHANNELS * 20];
    opts[0] = 0;
    for (int i = 0; i < DAB_NUM_CHANNELS; i++) {
        char o[24];
        snprintf(o, sizeof(o), "%s  %.3f%s", radio_dab_channel_name(i), radio_dab_channel_hz(i) / 1e6,
                 i + 1 < DAB_NUM_CHANNELS ? "\n" : "");
        strlcat(opts, o, sizeof(opts));
    }
    lv_dropdown_set_options_static(s_dab_ch_dd, opts);
    lv_obj_set_pos(s_dab_ch_dd, 246, 10);
    lv_obj_set_width(s_dab_ch_dd, 170);
    lv_obj_add_event_cb(s_dab_ch_dd, dab_ch_cb, LV_EVENT_VALUE_CHANGED, NULL);
    s_dab_scan_btn = make_button(p, 424, 8, 110, 48, LV_SYMBOL_REFRESH " Scan", dab_scan_cb, NULL);
    s_dab_status = make_label(p, &ui_font_16, 546, 22, "");
    lv_obj_set_width(s_dab_status, SCR_W - 554 - 108);
    fav_button(p, SCR_W - 104, 8, 96, 48); /* favourites (stations, songs) */
    lv_label_set_long_mode(s_dab_status, LV_LABEL_LONG_MODE_DOTS);

    s_dab_list = lv_list_create(p);
    lv_obj_set_pos(s_dab_list, 8, 64);
    lv_obj_set_size(s_dab_list, 330, PAGE_H - 72);
    lv_obj_set_style_text_font(s_dab_list, &ui_font_16, 0);

    /* right panel */
    const int bx = 346, bw = SCR_W - bx - 8, bh = PAGE_H - 72;
    lv_obj_t *box = lv_obj_create(p);
    lv_obj_set_pos(box, bx, 64);
    lv_obj_set_size(box, bw, bh);
    lv_obj_set_style_pad_all(box, 10, 0);
    lv_obj_remove_flag(box, LV_OBJ_FLAG_SCROLLABLE);
    const int iw = bw - 20 - 4; /* inner width (minus border) */

    s_dab_now = make_label(box, &ui_font_48, 0, 0, "");
    lv_obj_set_width(s_dab_now, iw);
    lv_label_set_long_mode(s_dab_now, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_style_text_color(s_dab_now, ui_hex(COL_ACCENT), 0);

    /* slideshow frame 320 x 240 */
    lv_obj_t *frame = lv_obj_create(box);
    lv_obj_set_pos(frame, 0, 62);
    lv_obj_set_size(frame, 320, 240);
    lv_obj_set_style_pad_all(frame, 0, 0);
    lv_obj_set_style_border_width(frame, 0, 0);
    lv_obj_set_style_radius(frame, 6, 0);
    lv_obj_set_style_clip_corner(frame, true, 0);
    lv_obj_set_style_bg_color(frame, ui_hex(COL_CARD), 0);
    lv_obj_remove_flag(frame, LV_OBJ_FLAG_SCROLLABLE);
    s_dab_slide_ph = lv_label_create(frame);
    lv_obj_set_style_text_color(s_dab_slide_ph, ui_hex(COL_DIM), 0);
    lv_obj_set_style_text_align(s_dab_slide_ph, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_font(s_dab_slide_ph, &ui_font_20, 0);
    lv_label_set_text(s_dab_slide_ph, LV_SYMBOL_IMAGE "\nNo slideshow");
    lv_obj_center(s_dab_slide_ph);
    s_dab_slide = lv_image_create(frame);
    lv_obj_set_size(s_dab_slide, 320, 240);
    lv_image_set_inner_align(s_dab_slide, LV_IMAGE_ALIGN_CONTAIN);
    lv_obj_center(s_dab_slide);
    lv_obj_add_flag(s_dab_slide, LV_OBJ_FLAG_HIDDEN);
    if (s_slide_cur >= 0 && s_slide_dsc[s_slide_cur].data) { /* rebuilt (theme change): the current slide again */
        lv_image_set_src(s_dab_slide, &s_slide_dsc[s_slide_cur]);
        lv_obj_remove_flag(s_dab_slide, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_dab_slide_ph, LV_OBJ_FLAG_HIDDEN);
    }

    /* info column next to the slide */
    const int cx = 336, cw = iw - cx;
    s_dab_pty = make_label(box, &ui_font_20, cx, 64, "");
    lv_obj_set_width(s_dab_pty, cw);
    lv_label_set_long_mode(s_dab_pty, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_style_text_color(s_dab_pty, ui_hex(COL_WARN), 0);
    s_dab_detail = make_label(box, &ui_font_16, cx, 102, "");
    lv_obj_set_width(s_dab_detail, cw);
    lv_label_set_long_mode(s_dab_detail, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_style_text_line_space(s_dab_detail, 6, 0);
    s_dab_clock = make_label(box, &ui_font_20, cx, 196, "");
    lv_obj_set_style_text_color(s_dab_clock, ui_hex(COL_ACCENT), 0);
    lv_obj_t *sl = make_label(box, &ui_font_14, cx, 240, "Signal");
    lv_obj_set_style_text_color(sl, ui_hex(COL_DIM), 0);
    s_dab_sig_bar = lv_bar_create(box);
    lv_obj_set_pos(s_dab_sig_bar, cx, 262);
    lv_obj_set_size(s_dab_sig_bar, 150, 14);
    lv_bar_set_range(s_dab_sig_bar, 0, 20);
    s_dab_sig_lbl = make_label(box, &ui_font_14, cx + 160, 260, "");

    /* dynamic label */
    s_dab_dls = make_label(box, &ui_font_20, 0, 314, "");
    lv_obj_set_size(s_dab_dls, iw, 78);
    lv_label_set_long_mode(s_dab_dls, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_style_text_color(s_dab_dls, ui_hex(COL_WARN), 0);

    /* bottom: volume + reception details */
    const int by = bh - 20 - 4 - 50;
    s_dab_vol_lbl = make_label(box, &ui_font_16, 0, by + 14, "Vol");
    s_dab_vol_sl = make_slider(box, 76, by + 16, 170, 0, 100, audio_out_get_volume(), vol_cb);
    eq_button(box, 258, by + 2); /* equaliser next to the volume */
    s_dab_info = make_label(box, &ui_font_14, cx, by + 6, "");
    lv_obj_set_style_text_color(s_dab_info, ui_hex(COL_DIM), 0);
    s_dab_list_sig = 1;
}

/* ------------------------------------------------------------------------ */
/* SSTV tab                                                                 */
/* ------------------------------------------------------------------------ */

static void sstv_src_cb(lv_event_t *e)
{
    const uint32_t sel = lv_buttonmatrix_get_selected_button(lv_event_get_target(e));
    if (sel <= SSTV_SRC_RADIO) {
        sstv_rx_set_source((sstv_src_t)sel);
        if (sel == SSTV_SRC_RADIO && s_st.app != RADIO_APP_LISTEN) {
            radio_set_app(RADIO_APP_LISTEN);
        }
    }
}

static void sstv_gain_cb(lv_event_t *e)
{
    sstv_rx_set_mic_gain(lv_slider_get_value(lv_event_get_target(e)));
}

static void sstv_manual_cb(lv_event_t *e)
{
    (void)e;
    sstv_rx_manual((sstv_mode_t)lv_dropdown_get_selected(s_sstv_mode_dd));
}

static void sstv_stop_cb(lv_event_t *e)
{
    (void)e;
    sstv_rx_stop_image();
}

static void sstv_iss_cb(lv_event_t *e)
{
    (void)e;
    radio_set_app(RADIO_APP_LISTEN);
    radio_set_mode(DEMOD_NFM);
    radio_set_step(12500);
    radio_set_vfo(145800000);
    sstv_rx_set_source(SSTV_SRC_RADIO);
    s_shown_mode = DEMOD_COUNT;
}

static void refresh_sstv(void)
{
    sstv_rx_info_t in;
    sstv_rx_get_info(&in);
    const sstv_status_t *st = &in.st;
    char buf[300];

    if ((int)lv_buttonmatrix_get_selected_button(s_sstv_src) != (int)in.source) {
        lv_buttonmatrix_set_button_ctrl(s_sstv_src, in.source, LV_BUTTONMATRIX_CTRL_CHECKED);
        lv_buttonmatrix_set_selected_button(s_sstv_src, in.source);
    }
    sync_slider(s_sstv_gain_sl, in.mic_gain_db);
    snprintf(buf, sizeof(buf), "Mic gain %d dB", in.mic_gain_db);
    set_text_if_changed(s_sstv_gain_lbl, buf);

    /* picture */
    const uint16_t *px = sstv_rx_image();
    if (px && st->have_image &&
        (st->image_seq != s_sstv_img_seq || st->width != s_sstv_w || st->height != s_sstv_h)) {
        s_sstv_img_seq = st->image_seq;
        s_sstv_w = st->width;
        s_sstv_h = st->height;
        const int prev = s_sstv_dsc_cur, n = prev == 0 ? 1 : 0;
        lv_image_dsc_t *d = &s_sstv_dsc[n];
        memset(d, 0, sizeof(*d));
        d->header.magic = LV_IMAGE_HEADER_MAGIC;
        d->header.cf = LV_COLOR_FORMAT_RGB565;
        d->header.w = st->width;
        d->header.h = st->height;
        d->header.stride = st->width * 2;
        d->data = (const uint8_t *)px;
        d->data_size = (uint32_t)st->width * st->height * 2;
        lv_image_set_src(s_sstv_img, d);
        if (prev >= 0) {
            lv_image_cache_drop(&s_sstv_dsc[prev]);
        }
        s_sstv_dsc_cur = n;
        lv_obj_remove_flag(s_sstv_img, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_sstv_ph, LV_OBJ_FLAG_HIDDEN);
    } else if (st->update_seq != s_sstv_upd_seq && s_sstv_dsc_cur >= 0) {
        lv_image_cache_drop(&s_sstv_dsc[s_sstv_dsc_cur]);
        lv_obj_invalidate(s_sstv_img);
    }
    s_sstv_upd_seq = st->update_seq;

    /* state */
    if (in.source == SSTV_SRC_OFF) {
        snprintf(buf, sizeof(buf), "Off");
    } else if (!in.ready) {
        snprintf(buf, sizeof(buf), "Starting...");
    } else if (st->state == SSTV_RECEIVING) {
        snprintf(buf, sizeof(buf), "%s  %d/%d", sstv_mode_name(st->mode), st->lines_done, st->lines_total);
    } else {
        snprintf(buf, sizeof(buf), "Waiting for a picture");
    }
    set_text_if_changed(s_sstv_state, buf);
    lv_bar_set_value(s_sstv_bar, st->lines_total ? 100 * st->lines_done / st->lines_total : 0, LV_ANIM_OFF);

    const int lvl = in.source == SSTV_SRC_OFF ? 0 : (int)lroundf(st->level_dbfs + 70.0f);
    lv_bar_set_value(s_sstv_level, lvl < 0 ? 0 : lvl > 70 ? 70 : lvl, LV_ANIM_OFF);

    const char *src = in.source == SSTV_SRC_MIC ? "microphones" : in.source == SSTV_SRC_RADIO ? "radio audio" : "-";
    size_t o = (size_t)snprintf(buf, sizeof(buf), "Input: %s, %.0f dBFS\nTone: ", src, st->level_dbfs);
    if (st->tone_hz > 0 && in.source != SSTV_SRC_OFF) {
        o += (size_t)snprintf(buf + o, sizeof(buf) - o, "%.0f Hz\n", st->tone_hz);
    } else {
        o += (size_t)snprintf(buf + o, sizeof(buf) - o, "-\n");
    }
    if (st->have_image) {
        o += (size_t)snprintf(buf + o, sizeof(buf) - o, "Slant %+.0f ppm, %d syncs\n", st->slant_ppm, st->syncs);
    }
    o += (size_t)snprintf(buf + o, sizeof(buf) - o, "Pictures: %u", (unsigned)st->images_done);
    if (in.sd_ok) {
        snprintf(buf + o, sizeof(buf) - o, ", %d saved\nmicroSD: %s", in.saved, in.last_file[0] ? in.last_file : "ready");
    } else if (in.ready) {
        snprintf(buf + o, sizeof(buf) - o, "\nNo microSD card: not saved");
    }
    set_text_if_changed(s_sstv_detail, buf);
}

static void build_sstv_tab(lv_obj_t *p)
{
    /* picture, 4:3 */
    lv_obj_t *frame = lv_obj_create(p);
    lv_obj_set_pos(frame, 8, 8);
    lv_obj_set_size(frame, 704, 528);
    lv_obj_set_style_pad_all(frame, 0, 0);
    lv_obj_set_style_border_width(frame, 0, 0);
    lv_obj_set_style_bg_color(frame, ui_hex(COL_CARD), 0);
    lv_obj_remove_flag(frame, LV_OBJ_FLAG_SCROLLABLE);
    s_sstv_ph = lv_label_create(frame);
    lv_obj_set_style_text_color(s_sstv_ph, ui_hex(COL_DIM), 0);
    lv_obj_set_style_text_align(s_sstv_ph, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_font(s_sstv_ph, &ui_font_20, 0);
    lv_label_set_text(s_sstv_ph, LV_SYMBOL_IMAGE "\nSSTV\n\nChoose Mic or Radio.\nPictures start automatically (VIS).");
    lv_obj_center(s_sstv_ph);
    s_sstv_img = lv_image_create(frame);
    lv_obj_set_size(s_sstv_img, 704, 528);
    lv_image_set_inner_align(s_sstv_img, LV_IMAGE_ALIGN_CONTAIN);
    lv_obj_center(s_sstv_img);
    lv_obj_add_flag(s_sstv_img, LV_OBJ_FLAG_HIDDEN);
    if (s_sstv_dsc_cur >= 0 && s_sstv_dsc[s_sstv_dsc_cur].data) { /* rebuilt (theme change): the picture again */
        lv_image_set_src(s_sstv_img, &s_sstv_dsc[s_sstv_dsc_cur]);
        lv_obj_remove_flag(s_sstv_img, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_sstv_ph, LV_OBJ_FLAG_HIDDEN);
    }

    const int x = 724, w = SCR_W - x - 8;
    static const char *src_map[] = {"Off", LV_SYMBOL_AUDIO " Mic", "Radio", ""};
    s_sstv_src = lv_buttonmatrix_create(p);
    lv_buttonmatrix_set_map(s_sstv_src, src_map);
    lv_buttonmatrix_set_button_ctrl_all(s_sstv_src, LV_BUTTONMATRIX_CTRL_CHECKABLE);
    lv_buttonmatrix_set_one_checked(s_sstv_src, true);
    lv_buttonmatrix_set_button_ctrl(s_sstv_src, 0, LV_BUTTONMATRIX_CTRL_CHECKED);
    lv_obj_set_pos(s_sstv_src, x, 8);
    lv_obj_set_size(s_sstv_src, w, 56);
    lv_obj_set_style_pad_all(s_sstv_src, 4, 0);
    lv_obj_add_event_cb(s_sstv_src, sstv_src_cb, LV_EVENT_VALUE_CHANGED, NULL);

    s_sstv_state = make_label(p, &ui_font_16, x, 76, "Off");
    lv_obj_set_width(s_sstv_state, w);
    lv_label_set_long_mode(s_sstv_state, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_style_text_color(s_sstv_state, ui_hex(COL_ACCENT), 0);
    s_sstv_bar = lv_bar_create(p);
    lv_obj_set_pos(s_sstv_bar, x, 106);
    lv_obj_set_size(s_sstv_bar, w, 12);
    lv_bar_set_range(s_sstv_bar, 0, 100);

    lv_obj_t *ll = make_label(p, &ui_font_14, x, 130, "Level");
    lv_obj_set_style_text_color(ll, ui_hex(COL_DIM), 0);
    s_sstv_level = lv_bar_create(p);
    lv_obj_set_pos(s_sstv_level, x + 50, 132);
    lv_obj_set_size(s_sstv_level, w - 50, 12);
    lv_bar_set_range(s_sstv_level, 0, 70);
    lv_obj_set_style_bg_color(s_sstv_level, ui_hex(COL_OK), LV_PART_INDICATOR);

    s_sstv_detail = make_label(p, &ui_font_14, x, 156, "");
    lv_obj_set_width(s_sstv_detail, w);
    lv_label_set_long_mode(s_sstv_detail, LV_LABEL_LONG_MODE_WRAP);

    s_sstv_gain_lbl = make_label(p, &ui_font_16, x, 270, "Mic gain");
    s_sstv_gain_sl = make_slider(p, x + 6, 300, w - 12, 0, 37, 30, sstv_gain_cb);

    lv_obj_t *ml = make_label(p, &ui_font_14, x, 332, "Missed the start? Pick the mode:");
    lv_obj_set_style_text_color(ml, ui_hex(COL_DIM), 0);
    s_sstv_mode_dd = lv_dropdown_create(p);
    static char opts[SSTV_MODE_COUNT * 14];
    opts[0] = 0;
    for (int i = 0; i < SSTV_MODE_COUNT; i++) {
        strlcat(opts, sstv_mode_name((sstv_mode_t)i), sizeof(opts));
        if (i + 1 < SSTV_MODE_COUNT) {
            strlcat(opts, "\n", sizeof(opts));
        }
    }
    lv_dropdown_set_options_static(s_sstv_mode_dd, opts);
    lv_dropdown_set_selected(s_sstv_mode_dd, SSTV_R36);
    lv_obj_set_pos(s_sstv_mode_dd, x, 354);
    lv_obj_set_width(s_sstv_mode_dd, w - 110);
    ui_btn_role(make_button(p, x + w - 102, 352, 102, 44, LV_SYMBOL_PLAY " Start", sstv_manual_cb, NULL), UI_ROLE_PRIMARY);
    make_button(p, x, 408, w, 44, LV_SYMBOL_STOP "  Finish picture now", sstv_stop_cb, NULL);
    make_button(p, x, 462, w, 44, "ISS 145.800 FM (radio)", sstv_iss_cb, NULL);
    lv_obj_t *hint = make_label(p, &ui_font_14, x, 514, "Mic: play SSTV audio near the board.");
    lv_obj_set_style_text_color(hint, ui_hex(COL_DIM), 0);
}

/* ------------------------------------------------------------------------ */
/* Settings tab                                                             */
/* ------------------------------------------------------------------------ */

static const char *usb_speed_name(uint8_t sp)
{
    return sp == 2 ? "High-Speed 480 Mbit/s" : sp == 1 ? "Full-Speed 12 Mbit/s" : "Low-Speed 1.5 Mbit/s";
}

static void fmt_duration(uint32_t ms, char *out, size_t n)
{
    const uint32_t s = ms / 1000;
    snprintf(out, n, "%u:%02u:%02u", (unsigned)(s / 3600), (unsigned)(s / 60 % 60), (unsigned)(s % 60));
}

static void refresh_usb(void)
{
    static usb_info_dev_t devs[USB_INFO_MAX_DEV];
    static char buf[2048];
    bool ok = false;
    const size_t n = usb_info_get(devs, USB_INFO_MAX_DEV, &ok);
    radio_usb_stats_t u;
    radio_get_usb_stats(&u);
    size_t o = 0;
#define OUT(...) o += (size_t)snprintf(buf + o, o < sizeof(buf) ? sizeof(buf) - o : 0, __VA_ARGS__)
    OUT("Port: USB-A host, USB 2.0 High-Speed, 5 V VBUS always on\n");
    if (!ok) {
        OUT(s_st.status == RADIO_USB_SAFE_MODE ? "USB host disabled (safe mode).\n" : "USB host starting...\n");
    } else if (n == 0) {
        OUT("No USB device connected.\n");
    }
    uint32_t total_ma = 0;
    for (size_t i = 0; i < n && o < sizeof(buf); i++) {
        const usb_info_dev_t *d = &devs[i];
        total_ma += d->self_powered ? 0 : d->max_power_ma;
        OUT("\n%s%s%s\n", d->manufacturer, d->manufacturer[0] ? " " : "", d->product[0] ? d->product : "(no name)");
        OUT("   ID %04x:%04x   USB %x.%02x   device rev %x.%02x%s%s\n", d->vid, d->pid, d->bcd_usb >> 8,
            d->bcd_usb & 0xFF, d->bcd_device >> 8, d->bcd_device & 0xFF, d->serial[0] ? "   S/N " : "", d->serial);
        if (d->parent_port) {
            OUT("   address %u, hub port %u, %s\n", d->addr, d->parent_port, usb_speed_name(d->speed));
        } else {
            OUT("   address %u, root port, %s\n", d->addr, usb_speed_name(d->speed));
        }
        OUT("   Power: %s, declares max %u mA%s\n", d->self_powered ? "self-powered" : "bus-powered",
            d->max_power_ma, d->remote_wakeup ? ", remote wake-up" : "");
        OUT("   config %u, %u interface(s), EP0 %u bytes\n", d->config_value, d->num_interfaces, d->mps0);
    }
    if (n > 0) {
        OUT("\nPower from the port: up to %u mA declared (%.2f W at 5 V)\n", (unsigned)total_ma, total_ma * 0.005f);
        OUT("   RTL-SDR sticks typically draw ~0.25-0.3 A while streaming%s.\n",
            s_st.bias_tee ? ", plus the LNA on bias-T" : "");
        OUT("   (no current sensor on this board, so it cannot be measured)\n");
    }
    {
        /* media devices on the same USB host: optical drive (cd_player.c), USB stick (media_usb.c) */
        cd_status_t cs;
        cd_player_get_status(&cs);
        media_usb_status_t ms;
        media_usb_get_status(&ms);
        if (cs.drive) {
            OUT("\nOptical drive: %s - %s%s%s\n", cs.drive_name, cd_state_name(cs.state), cs.message[0] ? ", " : "",
                cs.message);
        } else {
            OUT("\nOptical drive: none (%s)\n", cs.message[0] ? cs.message : "a USB CD / DVD drive plays Audio CDs");
        }
        if (ms.present) {
            OUT("USB storage: %s, %u MB, %s\n", ms.name[0] ? ms.name : "stick", (unsigned)ms.size_mb,
                ms.mounted ? "mounted at /usb" : (ms.error[0] ? ms.error : "not mounted"));
        } else {
            OUT("USB storage: none%s\n", ms.driver ? "" : " (driver not ready)");
        }
    }
    if (s_st.device[0]) {
        OUT("\nSDR driver: %s, profile %s, bias-T %s\n", esp_rtl_sdr_get_version_string(), u.profile,
            s_st.has_bias_tee ? (s_st.bias_tee ? "on" : "off") : "n/a");
    }
    if (u.streaming) {
        char dur[24];
        fmt_duration(u.uptime_ms, dur, sizeof(dur));
        OUT("Stream: %.3f MS/s set, %.3f MS/s actual (%.1f%%), %.2f MB/s\n", u.programmed_sps / 1e6,
            u.effective_sps / 1e6, u.efficiency * 100.0f, u.effective_sps * 2 / 1e6);
        OUT("   %.1f MB in %s, %u transfers, %u errors, %u short\n", (double)u.bytes / 1e6, dur,
            (unsigned)u.transfers, (unsigned)u.transfer_errors, (unsigned)u.short_transfers);
        OUT("   overruns %u, dropped blocks %u, IQ range %u..%u\n", (unsigned)u.overruns, (unsigned)u.ring_drops,
            u.sample_min, u.sample_max);
        OUT("   health: %s%s%s\n", radio_health_name(u.health), u.advice[0] ? " - " : "", u.advice);
    }
#undef OUT
    set_text_if_changed(s_usb_lbl, buf);
}

static void refresh_route(void);
static lv_obj_t *s_night_bm; /* Settings: colour theme dropdown */

static void refresh_settings(void)
{
    refresh_route();
    if (s_night_bm && !lv_dropdown_is_open(s_night_bm) && lv_dropdown_get_selected(s_night_bm) != (uint32_t)ui_theme_get()) {
        lv_dropdown_set_selected(s_night_bm, (uint32_t)ui_theme_get());
    }
    char buf[900];
    snprintf(buf, sizeof(buf), "%d ppm", s_st.ppm);
    set_text_if_changed(s_ppm_lbl, buf);
    if (s_st.loc_valid) {
        snprintf(buf, sizeof(buf), "%.4f, %.4f", s_st.loc_lat, s_st.loc_lon);
    } else {
        snprintf(buf, sizeof(buf), "not set");
    }
    set_text_if_changed(s_loc_lbl, buf);
    lv_obj_set_state(s_bias_sw, LV_STATE_DISABLED, !s_st.has_bias_tee);
    lv_obj_set_state(s_bias_sw, LV_STATE_CHECKED, s_st.bias_tee); /* off again after the dongle was unplugged */

    ui_wifi_status_text(buf, sizeof(buf));
    set_text_if_changed(s_wifi_lbl, buf);

    unsigned under, over;
    audio_out_get_stats(&under, &over);
    esp_chip_info_t chip;
    esp_chip_info(&chip);
    uint32_t af = 0, sf = 0, ib = 0;
    radio_get_decoder_stats(&af, &sf, &ib);
    static const char *status_names[] = {"no device", "starting", "streaming", "fault", "USB safe mode"};
    refresh_usb();
    snprintf(buf, sizeof(buf),
             "Receiver:  %s\n"
             "Status:  %s  (%s)\n"
             "Tuner:  %.3f MHz @ %u S/s, effective %u S/s\n"
             "IQ drops:  app %u, USB overruns %u\n"
             "Audio:  underruns %u, overflows %u\n"
             "DSP load:  %d%% of core 1\n"
             "Decoders:  ADS-B %u frames, AIS %u frames, ISM %u bursts\n"
             "Memory free:  internal %u KB, PSRAM %u KB\n"
             "Chip:  ESP32-P4 rev v%d.%d\n"
             "%s",
             s_st.device[0] ? s_st.device : "-", status_names[s_st.status], radio_app_name(s_st.app),
             s_st.center_hz / 1e6, (unsigned)s_st.sample_rate, (unsigned)s_st.effective_sps,
             (unsigned)s_st.app_drops, (unsigned)s_st.usb_overruns, under, over, (int)(s_st.dsp_load * 100),
             (unsigned)af, (unsigned)sf, (unsigned)ib,
             (unsigned)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024),
             (unsigned)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024), chip.revision / 100,
             chip.revision % 100, s_st.message);
    set_text_if_changed(s_info_lbl, buf);
}

/* ------------------------------------------------------------------------ */
/* Timers                                                                   */
/* ------------------------------------------------------------------------ */

static volatile int s_req_tab = -1;   /* tab switch requested from another task */

static volatile int s_req_page; /* 1 equaliser, 2 Bluetooth, 3 SDR performance, 4 close pages, 5 Wi-Fi, 6 favourites
                                 * (console 'tab ...') */

bool ui_show_tab(const char *name)
{
    static const char *pages[] = {"eq", "bt", "perf", "close", "wifi", "fav", "net", "cd", "player", "files",
                                  "webradio", "queue", "meters", "spectrum", "radiomap"};
    for (int i = 0; i < (int)(sizeof(pages) / sizeof(pages[0])); i++) {
        if (!strcasecmp(name, pages[i])) {
            s_req_page = i + 1; /* done by the LVGL task (slow timer) */
            return true;
        }
    }
    static const char *n[TAB_COUNT] = {"radio", "dab", "tv", "aircraft", "ships", "media", "messages", "433", "sstv",
                                       "settings"};
    for (int i = 0; i < TAB_COUNT; i++) {
        if (!strcasecmp(name, n[i])) {
            s_req_tab = i; /* applied by the LVGL task (slow timer) */
            return true;
        }
    }
    return false;
}

static void tab_changed_cb(lv_event_t *e);

static volatile int s_shot_req;          /* 1 screen, 2 top layer */
static lv_draw_buf_t *volatile s_shot;

void *ui_snapshot(bool top, uint32_t timeout_ms, int *w, int *h, int *stride)
{
    s_shot = NULL;
    s_shot_req = top ? 2 : 1;
    for (uint32_t t = 0; t < timeout_ms && s_shot_req; t += 20) {
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    lv_draw_buf_t *b = s_shot;
    if (!b) {
        return NULL;
    }
    *w = b->header.w;
    *h = b->header.h;
    *stride = b->header.stride;
    return b;
}

void ui_snapshot_free(void *snap)
{
    if (snap) {
        bsp_display_lock(-1);
        lv_draw_buf_destroy((lv_draw_buf_t *)snap);
        bsp_display_unlock();
    }
}

void *ui_snapshot_full(uint32_t timeout_ms, int *w, int *h, int *stride)
{
    s_shot = NULL;
    s_shot_req = 3;
    for (uint32_t t = 0; t < timeout_ms && s_shot_req; t += 20) {
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    lv_draw_buf_t *b = s_shot;
    if (!b) {
        return NULL;
    }
    *w = b->header.w;
    *h = b->header.h;
    *stride = b->header.stride;
    return b;
}

/* the screen with the top layer (pages, status icons) blended over it - what the display shows */
static lv_draw_buf_t *shot_full(void)
{
    lv_draw_buf_t *scr = lv_snapshot_take(lv_screen_active(), LV_COLOR_FORMAT_RGB565);
    if (!scr) {
        return NULL;
    }
    lv_draw_buf_t *top = lv_snapshot_take(lv_layer_top(), LV_COLOR_FORMAT_ARGB8888);
    if (!top) {
        return scr;
    }
    const int w = scr->header.w < top->header.w ? scr->header.w : top->header.w;
    const int h = scr->header.h < top->header.h ? scr->header.h : top->header.h;
    for (int y = 0; y < h; y++) {
        uint16_t *d = (uint16_t *)(scr->data + (size_t)y * scr->header.stride);
        const uint8_t *t = top->data + (size_t)y * top->header.stride;
        for (int x = 0; x < w; x++, t += 4) {
            const uint32_t a = t[3];
            if (a == 0) {
                continue;
            }
            uint32_t r = t[2], g = t[1], bl = t[0];
            if (a < 255) {
                const uint16_t v = d[x];
                const uint32_t r0 = (v >> 8) & 0xF8, g0 = (v >> 3) & 0xFC, b0 = (v << 3) & 0xF8;
                r = (r * a + r0 * (255 - a)) / 255;
                g = (g * a + g0 * (255 - a)) / 255;
                bl = (bl * a + b0 * (255 - a)) / 255;
            }
            d[x] = (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (bl >> 3));
        }
    }
    lv_draw_buf_destroy(top);
    return scr;
}

/* ---- is the panel showing what LVGL drew? (console: fbcheck) ---- */
static volatile int s_fbc_req;

static void fb_check_step(void)
{
    void *fb[3];
    if (!s_fbc_req || lv_display_get_default()->inv_p) { /* something is waiting to be drawn: next time */
        return;
    }
    s_fbc_req = 0;
    lv_draw_buf_t *b = shot_full();
    if (!b || !ui_frame_buffers(fb)) {
        printf("fbcheck: no memory or no frame buffers\n");
        return;
    }
    int best = -1, n_best = INT32_MAX, box[4] = {0};
    uint16_t is = 0, want = 0;
    for (int i = 0; i < 6; i++) {
        const bool turned = i >= 3; /* the adapter may turn the picture by 180 degrees without telling LVGL */
        int n = 0, x1 = SCR_W, y1 = BSP_LCD_V_RES, x2 = -1, y2 = -1;
        uint16_t pi = 0, pw = 0;
        for (int y = 0; y < BSP_LCD_V_RES; y++) {
            const uint16_t *w = (const uint16_t *)(b->data + (size_t)y * b->header.stride);
            const uint16_t *f = (const uint16_t *)fb[i % 3] + (size_t)(turned ? BSP_LCD_V_RES - 1 - y : y) * SCR_W;
            for (int x = 0; x < SCR_W; x++) {
                const uint16_t p = f[turned ? SCR_W - 1 - x : x];
                if (p != w[x]) {
                    pi = p;
                    pw = w[x];
                    n++;
                    x1 = x < x1 ? x : x1;
                    x2 = x > x2 ? x : x2;
                    y1 = y < y1 ? y : y1;
                    y2 = y > y2 ? y : y2;
                }
            }
        }
        if (n < n_best) { /* the newest frame is the one that fits best */
            n_best = n;
            best = i;
            box[0] = x1, box[1] = y1, box[2] = x2, box[3] = y2;
            is = pi;
            want = pw;
        }
    }
    lv_draw_buf_destroy(b);
    printf("fbcheck: buffer %d%s, %d pixels differ", best % 3, best >= 3 ? " (turned)" : "", n_best);
    if (n_best) {
        printf(" in %d,%d - %d,%d (shown %04x, drawn %04x)", box[0], box[1], box[2], box[3], is, want);
    }
    printf("\n");
}

void ui_fb_check(int rounds)
{
    for (int i = 0; i < rounds; i++) {
        s_fbc_req = 1;
        for (int t = 0; t < 100 && s_fbc_req; t++) {
            vTaskDelay(pdMS_TO_TICKS(20));
        }
        vTaskDelay(pdMS_TO_TICKS(170));
    }
}

static void take_shot(void)
{
    fb_check_step();
    if (s_shot_req) {
        s_shot = s_shot_req == 3 ? shot_full()
                                 : lv_snapshot_take(s_shot_req == 2 ? lv_layer_top() : lv_screen_active(),
                                                    LV_COLOR_FORMAT_RGB565);
        s_shot_req = 0;
    }
}

/* ---- remote touch (web page): a second pointer input ---- */
static volatile int16_t s_rt_x, s_rt_y, s_rt_dx, s_rt_dy;
static volatile int s_rt_total = 1;
static volatile int s_rt_reads; /* reads left with the pointer pressed */

static void remote_read(lv_indev_t *indev, lv_indev_data_t *d)
{
    (void)indev;
    const int done = s_rt_total - s_rt_reads;
    d->point.x = s_rt_x + s_rt_dx * done / s_rt_total;
    d->point.y = s_rt_y + s_rt_dy * done / s_rt_total;
    if (s_rt_reads > 0) {
        d->state = LV_INDEV_STATE_PRESSED;
        s_rt_reads--;
    } else {
        d->state = LV_INDEV_STATE_RELEASED;
    }
}

void ui_remote_touch(int x, int y, int hold_ms)
{
    ui_remote_drag(x, y, x, y, hold_ms);
}

void ui_remote_drag(int x, int y, int x2, int y2, int hold_ms)
{
    if (x < 0 || y < 0 || x >= SCR_W || y >= BSP_LCD_V_RES || x2 < 0 || y2 < 0 || x2 >= SCR_W || y2 >= BSP_LCD_V_RES) {
        return;
    }
    /* LVGL turns pointer points by the display rotation (they come from the panel): turn them back */
    lv_display_t *disp = lv_display_get_default();
    if (disp && lv_display_get_rotation(disp) == LV_DISPLAY_ROTATION_180) {
        x = SCR_W - 1 - x;
        y = BSP_LCD_V_RES - 1 - y;
        x2 = SCR_W - 1 - x2;
        y2 = BSP_LCD_V_RES - 1 - y2;
    }
    s_rt_x = (int16_t)x;
    s_rt_y = (int16_t)y;
    s_rt_dx = (int16_t)(x2 - x);
    s_rt_dy = (int16_t)(y2 - y);
    const int reads = hold_ms / 30 < 3 ? 3 : hold_ms / 30;
    s_rt_total = reads;
    s_rt_reads = reads;
}

bool ui_tv_tab_active(void)
{
    return s_tv && lv_tabview_get_tab_active(s_tv) == TAB_TV;
}

static void fast_timer_cb(lv_timer_t *t)
{
    (void)t;
    radio_get_snapshot(&s_st);
    if (lv_tabview_get_tab_active(s_tv) == TAB_MEDIA) {
        ui_media_fast(); /* spectrum strip */
        return;
    }
    if (lv_tabview_get_tab_active(s_tv) != TAB_RADIO) {
        return;
    }
    refresh_plot_tools();
    uint32_t center, rate;
    if (radio_get_view(s_db, &center, &rate, &s_spec_seq)) {
        s_spec_center = center;
        s_spec_rate = rate;
        render(center, rate);
    }
}

static void slow_timer_cb(lv_timer_t *t)
{
    (void)t;
    static int tick;
    tick++;
    take_shot();
    if (s_req_tab >= 0) {
        lv_tabview_set_active(s_tv, (uint32_t)s_req_tab, LV_ANIM_OFF);
        s_req_tab = -1;
        tab_changed_cb(NULL);
    }
    if (s_req_page) {
        switch (s_req_page) {
        case 1:
            ui_eq_open();
            break;
        case 2:
            ui_bt_open();
            break;
        case 3:
            ui_perf_open();
            break;
        case 5:
            ui_wifi_open();
            break;
        case 6:
            ui_fav_open();
            break;
        case 7:
            ui_net_open();
            break;
        case 8:
            ui_cd_open();
            break;
        case 9:
            ui_np_open();
            break;
        case 10:
            ui_files_open(sdcard_mount() ? sdcard_root() : "/usb");
            break;
        case 11:
            ui_webradio_open();
            break;
        case 12:
            ui_np_show(-1, 0);
            break;
        case 13:
            ui_np_show(1, 1);
            break;
        case 14:
            ui_np_show(2, 1);
            break;
        case 15:
            ui_radiomap_open();
            break;
        default: /* close every page (modal) */
            for (int32_t i = (int32_t)lv_obj_get_child_count(lv_layer_top()) - 1; i >= 0; i--) {
                lv_obj_t *c = lv_obj_get_child(lv_layer_top(), i);
                if (lv_obj_has_flag(c, LV_OBJ_FLAG_USER_1)) {
                    lv_obj_delete(c);
                }
            }
            break;
        }
        s_req_page = 0;
    }
    radio_get_snapshot(&s_st);
    log_pull();
    ui_bt_indicator_refresh();
    ui_wifi_indicator_refresh();
    ui_net_indicator_refresh();
    ui_art_poll(); /* cover art of the stream, for every page that shows it */
    web_server_drain(); /* web remote control requests run here, like a touch */
    switch (lv_tabview_get_tab_active(s_tv)) {
    case TAB_RADIO:
        refresh_radio();
        break;
    case TAB_DAB:
        if (tick % 2 == 0) {
            refresh_dab();
        }
        break;
    case TAB_TV:
        ui_atv_refresh();
        break;
    case TAB_ADSB:
        if (tick % 4 == 0) {
            refresh_adsb();
        }
        break;
    case TAB_AIS:
        if (tick % 4 == 0) {
            refresh_ais();
        }
        break;
    case TAB_MEDIA:
        if (tick % 2 == 0) {
            ui_media_refresh();
        }
        break;
    case TAB_MSG:
        logview_render(&s_msg_view, false);
        break;
    case TAB_ISM:
        refresh_ism();
        logview_render(&s_ism_view, false);
        break;
    case TAB_SSTV:
        refresh_sstv();
        break;
    case TAB_SET:
        if (tick % 4 == 0) {
            refresh_settings();
        }
        break;
    default:
        break;
    }
}

static void tab_changed_cb(lv_event_t *e)
{
    (void)e;
    /* a receiver tab: a stopped CD / music player gives the output back, so the radio plays again */
    const uint32_t tab = lv_tabview_get_tab_active(s_tv);
    if (tab != TAB_MEDIA && tab != TAB_MSG && tab != TAB_SET) {
        media_release_if_idle();
    }
    /* refresh the newly shown tab immediately */
    s_shown_mode = DEMOD_COUNT;
    s_shown_gain_count = -1;
    radio_get_snapshot(&s_st);
    log_pull();
    switch (lv_tabview_get_tab_active(s_tv)) {
    case TAB_RADIO: refresh_radio(); break;
    case TAB_DAB: refresh_dab(); break;
    case TAB_TV: ui_atv_refresh(); break;
    case TAB_ADSB: refresh_adsb(); break;
    case TAB_AIS: refresh_ais(); break;
    case TAB_MEDIA: ui_media_refresh(); break;
    case TAB_MSG: logview_render(&s_msg_view, true); break;
    case TAB_ISM: refresh_ism(); logview_render(&s_ism_view, true); break;
    case TAB_SSTV: refresh_sstv(); break;
    case TAB_SET: usb_info_refresh(); refresh_settings(); break;
    default: break;
    }
}

/* ------------------------------------------------------------------------ */
/* Radio tab events                                                         */
/* ------------------------------------------------------------------------ */

static void spectrum_touch_cb(lv_event_t *e)
{
    if (s_st.app != RADIO_APP_LISTEN) {
        return;
    }
    const lv_event_code_t code = lv_event_get_code(e);
    lv_indev_t *indev = lv_indev_active();
    if (!indev) {
        return;
    }
    lv_point_t p;
    lv_indev_get_point(indev, &p);
    const uint32_t rate = s_spec_rate ? s_spec_rate : DSP_IQ_RATE;
    const float hz_per_px = (float)rate / DSP_FFT_SIZE;

    if (code == LV_EVENT_PRESSED) {
        s_press_ok = !s_touch_lock && p.y < TABBAR_H + CTRL_Y - EDGE_GUARD;
        lv_obj_t *dds[2] = {s_step_dd, s_band_dd};
        for (int i = 0; i < 2; i++) {
            if (lv_dropdown_is_open(dds[i])) { /* this touch only puts the list away */
                lv_dropdown_close(dds[i]);
                s_press_ok = false;
            }
        }
        s_press_x = p.x;
        s_press_vfo = s_st.vfo_hz;
        s_dragging = false;
    } else if (!s_press_ok) {
        return;
    } else if (code == LV_EVENT_PRESSING) {
        const int32_t dx = p.x - s_press_x;
        if (!s_dragging && abs(dx) > 12) {
            s_dragging = true;
        }
        if (s_dragging) {
            /* finer when zoomed in, so that the marker still follows the finger */
            const uint32_t fine = (s_st.mode == DEMOD_USB || s_st.mode == DEMOD_LSB) ? (hz_per_px < 120 ? 10 : 100)
                                                                                     : (hz_per_px < 240 ? 100 : 1000);
            radio_set_vfo(snap((uint32_t)((int64_t)s_press_vfo + (int64_t)(dx * hz_per_px)), fine));
        }
    } else if (code == LV_EVENT_RELEASED) {
        const uint32_t center = s_spec_center ? s_spec_center : s_st.center_hz;
        if (!s_dragging && center) {
            const int64_t f = (int64_t)center + (int64_t)((p.x - VIEW_W / 2) * hz_per_px);
            uint32_t step = s_st.step_hz;
            while (step >= 100 && step > rate / 4) {
                step /= 10; /* a step wider than the zoomed view would tune far from the finger */
            }
            if (f > 0) {
                radio_set_vfo(snap((uint32_t)f, step));
            }
        }
        s_dragging = false;
    }
}

static void zoom_cb(lv_event_t *e)
{
    const int z = s_st.zoom ? s_st.zoom : 1;
    radio_set_zoom((intptr_t)lv_event_get_user_data(e) > 0 ? z * 2 : z / 2);
}

static void wfall_cb(lv_event_t *e)
{
    (void)e;
    radio_set_waterfall((radio_waterfall_t)((s_st.waterfall + 1) % RADIO_WF_COUNT));
}

static void mono_cb(lv_event_t *e)
{
    (void)e;
    s_st.mono = !s_st.mono;
    radio_set_mono(s_st.mono);
    refresh_mono_btn();
}

static void lock_cb(lv_event_t *e)
{
    (void)e;
    s_touch_lock = !s_touch_lock;
    refresh_plot_tools();
}

static void mode_cb(lv_event_t *e)
{
    const uint32_t id = lv_buttonmatrix_get_selected_button(lv_event_get_target(e));
    if (id < DEMOD_COUNT) {
        radio_set_app(RADIO_APP_LISTEN);
        radio_set_mode((demod_mode_t)id);
        static const uint32_t def_step[DEMOD_COUNT] = {100000, 12500, 5000, 1000, 1000};
        radio_set_step(def_step[id]);
        const int si = step_index(def_step[id]);
        if (si >= 0) {
            lv_dropdown_set_selected(s_step_dd, si);
        }
        s_shown_mode = (demod_mode_t)id;
        lv_label_set_text(s_mode_lbl, demod_mode_name((demod_mode_t)id));
    }
}

static void step_btn_cb(lv_event_t *e)
{
    radio_set_app(RADIO_APP_LISTEN);
    radio_step((int)(intptr_t)lv_event_get_user_data(e));
}

static void step_dd_cb(lv_event_t *e)
{
    const uint32_t i = lv_dropdown_get_selected(lv_event_get_target(e));
    if (i < sizeof(k_steps) / sizeof(k_steps[0])) {
        radio_set_step(k_steps[i]);
    }
}

static void band_dd_cb(lv_event_t *e)
{
    lv_obj_t *dd = lv_event_get_target(e);
    const uint32_t sel = lv_dropdown_get_selected(dd);
    /* row 0 is a header; returning to it lets the same band be picked again */
    lv_dropdown_set_selected(dd, 0);
    if (sel == 0 || sel > sizeof(k_bands) / sizeof(k_bands[0])) {
        return;
    }
    const band_t *b = &k_bands[sel - 1];
    radio_set_app(RADIO_APP_LISTEN);
    radio_set_mode(b->mode);
    radio_set_step(b->step);
    radio_set_vfo(b->hz);
    s_shown_mode = DEMOD_COUNT; /* force refresh of mode + step widgets */
}

static void vol_cb(lv_event_t *e)
{
    audio_out_set_volume(lv_slider_get_value(lv_event_get_target(e)));
}

static void gain_cb(lv_event_t *e)
{
    const bool autom = lv_obj_has_state(s_auto_sw, LV_STATE_CHECKED);
    int tenth = s_st.gain_tenth_db;
    if (s_st.gain_count > 0) {
        int idx = lv_slider_get_value(s_gain_sl);
        if (idx >= s_st.gain_count) {
            idx = s_st.gain_count - 1;
        }
        tenth = s_st.gains[idx];
    }
    /* moving the slider implies manual gain */
    if (lv_event_get_target(e) == s_gain_sl && autom) {
        lv_obj_remove_state(s_auto_sw, LV_STATE_CHECKED);
        radio_set_gain(false, tenth);
        return;
    }
    radio_set_gain(autom, tenth);
}

static void sql_cb(lv_event_t *e)
{
    const int v = lv_slider_get_value(lv_event_get_target(e));
    const int db = (v <= -120) ? RADIO_SQUELCH_OFF : v;
    radio_set_squelch(db);
    char buf[16];
    if (db <= RADIO_SQUELCH_OFF) {
        snprintf(buf, sizeof(buf), "Off");
    } else {
        snprintf(buf, sizeof(buf), "%d dB", db);
    }
    lv_label_set_text(s_sql_lbl, buf);
}

static void back_to_radio_cb(lv_event_t *e)
{
    (void)e;
    radio_set_app(RADIO_APP_LISTEN);
}

/* ---- modal keypads ---- */

lv_obj_t *ui_top_modal(void)
{
    for (int32_t i = (int32_t)lv_obj_get_child_count(lv_layer_top()) - 1; i >= 0; i--) {
        lv_obj_t *c = lv_obj_get_child(lv_layer_top(), i);
        if (lv_obj_has_flag(c, LV_OBJ_FLAG_USER_1)) {
            return c;
        }
    }
    return NULL;
}

lv_obj_t *make_modal(const char *title)
{
    lv_obj_t *modal = lv_obj_create(lv_layer_top());
    lv_obj_add_flag(modal, LV_OBJ_FLAG_USER_1); /* marks a page for 'tab close' */
    lv_obj_set_style_pad_all(modal, 0, 0); /* children are placed in screen coordinates (no theme padding) */
    lv_obj_set_size(modal, LV_PCT(100), LV_PCT(100));
    lv_obj_set_style_bg_color(modal, ui_hex(COL_BG), 0);
    lv_obj_set_style_bg_opa(modal, LV_OPA_COVER, 0); /* opaque: no alpha blending of the page below */
    lv_obj_set_style_border_width(modal, 0, 0);
    lv_obj_set_style_radius(modal, 0, 0);
    lv_obj_remove_flag(modal, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_t *l = lv_label_create(modal);
    lv_label_set_text(l, title);
    lv_obj_set_style_text_font(l, &ui_font_20, 0);
    lv_obj_set_style_text_color(l, ui_hex(COL_TEXT), 0);
    lv_obj_align(l, LV_ALIGN_TOP_MID, 0, 16);
    return modal;
}

static void freq_kb_cb(lv_event_t *e)
{
    const lv_event_code_t code = lv_event_get_code(e);
    lv_obj_t *kb = lv_event_get_target(e);
    lv_obj_t *modal = lv_event_get_user_data(e);
    if (code == LV_EVENT_READY) {
        const double mhz = atof(lv_textarea_get_text(lv_keyboard_get_textarea(kb)));
        if (mhz > 0.0 && mhz < 2000.0) {
            radio_set_app(RADIO_APP_LISTEN);
            radio_set_vfo((uint32_t)llround(mhz * 1e6));
        }
        lv_obj_delete_async(modal);
    } else if (code == LV_EVENT_CANCEL) {
        lv_obj_delete_async(modal);
    }
}

static void freq_btn_cb(lv_event_t *e)
{
    (void)e;
    lv_obj_t *modal = make_modal("Frequency in MHz   -   " LV_SYMBOL_OK " tune   " LV_SYMBOL_CLOSE " cancel");
    lv_obj_t *ta = lv_textarea_create(modal);
    lv_textarea_set_one_line(ta, true);
    lv_textarea_set_accepted_chars(ta, "0123456789.");
    lv_textarea_set_max_length(ta, 12);
    lv_obj_set_width(ta, 420);
    lv_obj_set_style_text_font(ta, &ui_font_48, 0);
    lv_obj_align(ta, LV_ALIGN_TOP_MID, 0, 56);
    char cur[24];
    snprintf(cur, sizeof(cur), "%.6f", s_st.vfo_hz / 1e6);
    lv_textarea_set_placeholder_text(ta, cur);
    lv_obj_t *kb = lv_keyboard_create(modal);
    lv_keyboard_set_mode(kb, LV_KEYBOARD_MODE_NUMBER);
    lv_keyboard_set_textarea(kb, ta);
    lv_obj_set_size(kb, 700, 360);
    lv_obj_align(kb, LV_ALIGN_BOTTOM_MID, 0, -10);
    lv_obj_add_event_cb(kb, freq_kb_cb, LV_EVENT_READY, modal);
    lv_obj_add_event_cb(kb, freq_kb_cb, LV_EVENT_CANCEL, modal);
}

/* location: two text areas sharing one keyboard */
static lv_obj_t *s_loc_ta_lat, *s_loc_ta_lon;

static void loc_ta_focus_cb(lv_event_t *e)
{
    lv_keyboard_set_textarea(lv_event_get_user_data(e), lv_event_get_target(e));
}

static void loc_kb_cb(lv_event_t *e)
{
    const lv_event_code_t code = lv_event_get_code(e);
    lv_obj_t *kb = lv_event_get_target(e);
    lv_obj_t *modal = lv_event_get_user_data(e);
    if (code == LV_EVENT_READY) {
        if (lv_keyboard_get_textarea(kb) == s_loc_ta_lat) {
            lv_keyboard_set_textarea(kb, s_loc_ta_lon);
            lv_obj_add_state(s_loc_ta_lon, LV_STATE_FOCUSED);
            lv_obj_remove_state(s_loc_ta_lat, LV_STATE_FOCUSED);
            return;
        }
        const char *la = lv_textarea_get_text(s_loc_ta_lat);
        const char *lo = lv_textarea_get_text(s_loc_ta_lon);
        const double lat = atof(la), lon = atof(lo);
        if (la[0] && lo[0] && fabs(lat) <= 90 && fabs(lon) <= 180) {
            radio_set_location(lat, lon, true);
        }
        lv_obj_delete_async(modal);
    } else if (code == LV_EVENT_CANCEL) {
        lv_obj_delete_async(modal);
    }
}

static void loc_btn_cb(lv_event_t *e)
{
    (void)e;
    lv_obj_t *modal = make_modal("Your location (decimal degrees, e.g. 41.0082 / 28.9784)");
    lv_obj_t *kb = lv_keyboard_create(modal);
    s_loc_ta_lat = lv_textarea_create(modal);
    s_loc_ta_lon = lv_textarea_create(modal);
    lv_obj_t *tas[2] = {s_loc_ta_lat, s_loc_ta_lon};
    const char *ph[2] = {"latitude", "longitude"};
    for (int i = 0; i < 2; i++) {
        lv_textarea_set_one_line(tas[i], true);
        lv_textarea_set_accepted_chars(tas[i], "0123456789.-");
        lv_textarea_set_max_length(tas[i], 11);
        lv_textarea_set_placeholder_text(tas[i], ph[i]);
        lv_obj_set_width(tas[i], 300);
        lv_obj_set_style_text_font(tas[i], &ui_font_20, 0);
        lv_obj_align(tas[i], LV_ALIGN_TOP_MID, i == 0 ? -160 : 160, 60);
        lv_obj_add_event_cb(tas[i], loc_ta_focus_cb, LV_EVENT_FOCUSED, kb);
        lv_obj_add_event_cb(tas[i], loc_ta_focus_cb, LV_EVENT_CLICKED, kb);
    }
    if (s_st.loc_valid) {
        char b[24];
        snprintf(b, sizeof(b), "%.4f", s_st.loc_lat);
        lv_textarea_set_text(s_loc_ta_lat, b);
        snprintf(b, sizeof(b), "%.4f", s_st.loc_lon);
        lv_textarea_set_text(s_loc_ta_lon, b);
    }
    lv_keyboard_set_mode(kb, LV_KEYBOARD_MODE_NUMBER);
    lv_keyboard_set_textarea(kb, s_loc_ta_lat);
    lv_obj_set_size(kb, 700, 360);
    lv_obj_align(kb, LV_ALIGN_BOTTOM_MID, 0, -10);
    lv_obj_add_event_cb(kb, loc_kb_cb, LV_EVENT_READY, modal);
    lv_obj_add_event_cb(kb, loc_kb_cb, LV_EVENT_CANCEL, modal);
}

static void loc_clear_cb(lv_event_t *e)
{
    (void)e;
    radio_set_location(0, 0, false);
}

/* ---- settings events ---- */

static void bri_cb(lv_event_t *e)
{
    const int v = lv_slider_get_value(lv_event_get_target(e));
    radio_set_brightness(v);
    char b[16];
    snprintf(b, sizeof(b), "%d %%", v);
    lv_label_set_text(s_bri_lbl, b);
}

static void ppm_cb(lv_event_t *e)
{
    radio_set_ppm(s_st.ppm + (int)(intptr_t)lv_event_get_user_data(e));
    s_st.ppm += (int)(intptr_t)lv_event_get_user_data(e);
    refresh_settings();
}

static void deemph_cb(lv_event_t *e)
{
    radio_set_deemph(lv_dropdown_get_selected(lv_event_get_target(e)) == 0 ? 50 : 75);
}

static void bias_cb(lv_event_t *e)
{
    radio_set_bias_tee(lv_obj_has_state(lv_event_get_target(e), LV_STATE_CHECKED));
}

static void sdr_perf_btn_cb(lv_event_t *e)
{
    (void)e;
    ui_perf_open();
}

static void usbguard_cb(lv_event_t *e)
{
    (void)e;
    radio_reset_usb_guard();
    msglog_add(MSG_SYS, "USB fault guard cleared - press RESET on the board");
}

/* ------------------------------------------------------------------------ */
/* Construction                                                             */
/* ------------------------------------------------------------------------ */

static lv_obj_t *make_canvas(lv_obj_t *parent, uint16_t **buf, int x, int y, int w, int h, bool touch)
{
    if (!*buf) { /* kept across ui_rebuild */
        *buf = alloc_pixels(w, h);
    }
    lv_obj_t *cv = lv_canvas_create(parent);
    lv_canvas_set_buffer(cv, *buf, w, h, LV_COLOR_FORMAT_RGB565);
    lv_obj_set_pos(cv, x, y);
    if (touch) {
        lv_obj_add_flag(cv, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_event_cb(cv, spectrum_touch_cb, LV_EVENT_PRESSED, NULL);
        lv_obj_add_event_cb(cv, spectrum_touch_cb, LV_EVENT_PRESSING, NULL);
        lv_obj_add_event_cb(cv, spectrum_touch_cb, LV_EVENT_RELEASED, NULL);
    }
    return cv;
}

static void build_radio_tab(lv_obj_t *p)
{
    /* info row */
    s_freq_lbl = make_label(p, &ui_font_48, 12, 4, "---.---.---");
    lv_obj_set_style_text_color(s_freq_lbl, ui_hex(COL_TEXT), 0);
    lv_obj_set_style_text_color(make_label(p, &ui_font_16, 340, 30, "MHz"), ui_hex(COL_DIM), 0);
    s_mode_lbl = make_label(p, &ui_font_20, 400, 34, "WFM");
    lv_obj_set_style_text_color(s_mode_lbl, ui_hex(COL_ACCENT), 0);
    /* shows what is heard and switches: "Stereo" is green while a station really plays in stereo */
    s_mono_btn = make_button(p, 392, 4, 74, 28, "Stereo", mono_cb, NULL);
    lv_obj_set_style_pad_all(s_mono_btn, 0, 0);
    lv_obj_set_style_text_font(s_mono_btn, &ui_font_14, 0);
    lv_obj_set_ext_click_area(s_mono_btn, 10);

    s_smeter = lv_bar_create(p);
    lv_obj_set_pos(s_smeter, 480, 10);
    lv_obj_set_size(s_smeter, 220, 16);
    lv_bar_set_range(s_smeter, -100, 0);
    lv_bar_set_value(s_smeter, -100, LV_ANIM_OFF);
    lv_obj_set_style_bg_color(s_smeter, ui_hex(COL_OK), LV_PART_INDICATOR);
    s_smeter_lbl = make_label(p, &ui_font_14, 480, 34, "");

    s_info1 = make_label(p, &ui_font_16, 716, 2, "");
    s_info2 = make_label(p, &ui_font_14, 716, 22, "");
    s_info3 = make_label(p, &ui_font_14, 716, 40, "");
    lv_obj_t *infos[3] = {s_info1, s_info2, s_info3};
    static const int ih[3] = {20, 17, 17}; /* DOTS needs a fixed height, or the text wraps over the next line */
    for (int i = 0; i < 3; i++) {
        lv_obj_set_size(infos[i], 302, ih[i]);
        lv_label_set_long_mode(infos[i], i == 1 ? LV_LABEL_LONG_MODE_SCROLL_CIRCULAR : LV_LABEL_LONG_MODE_DOTS);
    }
    lv_obj_set_style_text_color(s_info1, ui_hex(COL_TEXT), 0);
    lv_obj_set_style_text_color(s_info3, ui_hex(COL_DIM), 0);

    /* spectrum + waterfall */
    s_spec_cv = make_canvas(p, &s_spec_buf, 0, SPEC_Y, VIEW_W, PLOT_H, true); /* buffers for the largest size */
    s_wf_cv = make_canvas(p, &s_wf_buf, 0, SPEC_Y, VIEW_W, k_wf_h[RADIO_WF_NORMAL], true);
    s_shown_wfall = -1; /* clears the history: a rebuild (theme change) must not leave the old colours in it */
    for (int i = 0; i < MAX_TICKS; i++) {
        s_ticks[i] = make_label(p, &ui_font_14, 0, 0, "");
        lv_obj_set_style_text_color(s_ticks[i], ui_hex(COL_TEXT), 0);
        lv_obj_set_style_bg_color(s_ticks[i], ui_hex(COL_PLOT_BG), 0); /* readable over a strong signal too */
        lv_obj_set_style_bg_opa(s_ticks[i], LV_OPA_60, 0);
        lv_obj_set_style_pad_hor(s_ticks[i], 3, 0);
        lv_obj_add_flag(s_ticks[i], LV_OBJ_FLAG_HIDDEN);
    }

    s_lock_lbl = make_label(p, &ui_font_14, 10, SPEC_Y + 8, "Touch tuning is locked");
    lv_obj_set_style_text_color(s_lock_lbl, ui_hex(COL_DIM), 0);

    /* banner shown while ADS-B / AIS / ISM own the tuner */
    s_banner = lv_obj_create(p);
    lv_obj_set_size(s_banner, 620, 110);
    lv_obj_set_pos(s_banner, (VIEW_W - 620) / 2, SPEC_Y + PLOT_H / 2 - 55);
    lv_obj_set_style_bg_color(s_banner, ui_hex(COL_CARD), 0);
    lv_obj_set_style_bg_opa(s_banner, LV_OPA_90, 0);
    lv_obj_remove_flag(s_banner, LV_OBJ_FLAG_SCROLLABLE);
    s_banner_lbl = make_label(s_banner, &ui_font_20, 0, 0, "");
    lv_obj_align(s_banner_lbl, LV_ALIGN_TOP_MID, 0, 0);
    lv_obj_t *bb = make_button(s_banner, 0, 0, 280, 48, LV_SYMBOL_AUDIO "  Back to radio", back_to_radio_cb, NULL);
    ui_btn_role(bb, UI_ROLE_PRIMARY);
    lv_obj_align(bb, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_obj_add_flag(s_banner, LV_OBJ_FLAG_HIDDEN);

    /* row 1; zoom, waterfall and lock are down here and not on the pictures, where a finger beside them would tune */
    const int r1 = CTRL_Y + 6, bh = 50;
    static const char *mode_map[] = {"WFM", "NFM", "AM", "USB", "LSB", ""};
    s_mode_bm = lv_buttonmatrix_create(p);
    lv_buttonmatrix_set_map(s_mode_bm, mode_map);
    lv_buttonmatrix_set_button_ctrl_all(s_mode_bm, LV_BUTTONMATRIX_CTRL_CHECKABLE);
    lv_buttonmatrix_set_one_checked(s_mode_bm, true);
    lv_obj_set_pos(s_mode_bm, 6, r1);
    lv_obj_set_size(s_mode_bm, 288, bh);
    lv_obj_add_event_cb(s_mode_bm, mode_cb, LV_EVENT_VALUE_CHANGED, NULL);

    make_button(p, 300, r1, 46, bh, LV_SYMBOL_LEFT, step_btn_cb, (void *)(intptr_t)-1);
    make_button(p, 350, r1, 46, bh, LV_SYMBOL_RIGHT, step_btn_cb, (void *)(intptr_t)1);

    s_step_dd = lv_dropdown_create(p);
    lv_dropdown_set_options_static(s_step_dd, k_step_opts);
    lv_dropdown_set_dir(s_step_dd, LV_DIR_TOP);
    lv_obj_set_pos(s_step_dd, 402, r1 + 4);
    lv_obj_set_width(s_step_dd, 112);
    lv_obj_set_style_pad_hor(s_step_dd, 8, 0);
    lv_obj_add_event_cb(s_step_dd, step_dd_cb, LV_EVENT_VALUE_CHANGED, NULL);

    lv_obj_t *fb = make_button(p, 520, r1, 58, bh, "Freq", freq_btn_cb, NULL);
    lv_obj_set_style_pad_hor(fb, 0, 0);

    s_band_dd = lv_dropdown_create(p);
    static char band_opts[900];
    strlcpy(band_opts, "-- band presets --\n", sizeof(band_opts));
    for (size_t i = 0; i < sizeof(k_bands) / sizeof(k_bands[0]); i++) {
        strlcat(band_opts, k_bands[i].name, sizeof(band_opts));
        if (i + 1 < sizeof(k_bands) / sizeof(k_bands[0])) {
            strlcat(band_opts, "\n", sizeof(band_opts));
        }
    }
    lv_dropdown_set_options_static(s_band_dd, band_opts);
    lv_dropdown_set_text(s_band_dd, "Band");
    lv_dropdown_set_dir(s_band_dd, LV_DIR_TOP);
    lv_obj_set_pos(s_band_dd, 584, r1 + 4);
    lv_obj_set_width(s_band_dd, 92);
    lv_obj_set_style_pad_hor(s_band_dd, 8, 0);
    lv_obj_set_width(lv_dropdown_get_list(s_band_dd), 232); /* wider than the button: the names need it */
    lv_obj_add_event_cb(s_band_dd, band_dd_cb, LV_EVENT_VALUE_CHANGED, NULL);
    fav_button(p, 682, r1, 76, bh); /* favourites (stations, songs) */

    s_zoom_out_btn = make_button(p, 772, r1, 46, bh, LV_SYMBOL_MINUS, zoom_cb, (void *)(intptr_t)-1);
    s_zoom_lbl = make_label(p, &ui_font_16, 818, r1 + 16, "1x");
    lv_obj_set_width(s_zoom_lbl, 38);
    lv_obj_set_style_text_align(s_zoom_lbl, LV_TEXT_ALIGN_CENTER, 0);
    s_zoom_in_btn = make_button(p, 856, r1, 46, bh, LV_SYMBOL_PLUS, zoom_cb, (void *)(intptr_t)1);
    lv_obj_t *wb = make_button(p, 908, r1, 52, bh, "Water-\nfall", wfall_cb, NULL); /* normal > small > off */
    s_lock_btn = make_button(p, 964, r1, 54, bh, "Lock", lock_cb, NULL);
    lv_obj_t *small[2] = {wb, s_lock_btn};
    for (int i = 0; i < 2; i++) {
        lv_obj_set_style_pad_all(small[i], 0, 0);
        lv_obj_set_style_text_font(small[i], &ui_font_14, 0);
        lv_obj_set_style_text_align(small[i], LV_TEXT_ALIGN_CENTER, 0);
    }
    refresh_plot_tools();

    /* row 2 */
    const int r2 = CTRL_Y + 80;
    s_vol_lbl = make_label(p, &ui_font_16, 10, r2 - 2, "Vol");
    s_vol_sl = make_slider(p, 82, r2, 120, 0, 100, audio_out_get_volume(), vol_cb);
    eq_button(p, 214, r2 - 14); /* equaliser next to the volume */

    s_gain_lbl = make_label(p, &ui_font_16, 280, r2 - 2, "Gain");
    s_gain_sl = make_slider(p, 390, r2, 200, 0, 27, 14, gain_cb);
    s_auto_sw = lv_switch_create(p);
    lv_obj_set_pos(s_auto_sw, 606, r2 - 6);
    lv_obj_set_size(s_auto_sw, 56, 30);
    if (s_st.gain_auto) {
        lv_obj_add_state(s_auto_sw, LV_STATE_CHECKED);
    }
    lv_obj_add_event_cb(s_auto_sw, gain_cb, LV_EVENT_VALUE_CHANGED, NULL);
    make_label(p, &ui_font_14, 668, r2, "Auto");

    make_label(p, &ui_font_16, 730, r2 - 2, "SQL");
    s_sql_sl = make_slider(p, 776, r2, 160, -120, -10,
                           s_st.squelch_db <= RADIO_SQUELCH_OFF ? -120 : s_st.squelch_db, sql_cb);
    s_sql_lbl = make_label(p, &ui_font_14, 950, r2, "Off");
    if (s_st.squelch_db > RADIO_SQUELCH_OFF) {
        char t[16];
        snprintf(t, sizeof(t), "%d dB", s_st.squelch_db);
        lv_label_set_text(s_sql_lbl, t);
    }
    const int si = step_index(s_st.step_hz);
    if (si >= 0) {
        lv_dropdown_set_selected(s_step_dd, si);
    }
}

static void build_adsb_tab(lv_obj_t *p)
{
    s_adsb_btn = make_button(p, 8, 8, 330, 48, "", app_btn_cb, (void *)(intptr_t)RADIO_APP_ADSB);
    s_adsb_status = make_label(p, &ui_font_16, 354, 22, "");
    static const char *const cols[] = {"ICAO", "CALLSIGN", "ALT ft", "SPD kt", "TRK", "V/S fpm", "DIST km", "MSGS"};
    static const int widths[] = {84, 110, 84, 76, 62, 92, 84, 70};
    s_adsb_table = make_table(p, 8, 66, 666, PAGE_H - 74, cols, widths, 8);
    s_radar_cv = make_canvas(p, &s_radar_buf, 682, 66, RADAR_SZ, RADAR_SZ, false);
    for (int i = 0; i < RADAR_LBLS; i++) {
        s_radar_lbl[i] = make_label(p, &ui_font_14, 0, 0, "");
        lv_obj_add_flag(s_radar_lbl[i], LV_OBJ_FLAG_HIDDEN);
    }
    s_radar_note = make_label(p, &ui_font_14, 682, 66 + RADAR_SZ + 8, "");
    lv_obj_set_width(s_radar_note, RADAR_SZ);
    lv_obj_set_style_text_color(s_radar_note, ui_hex(COL_DIM), 0);
    lv_obj_t *tip = make_label(p, &ui_font_14, 682, 66 + RADAR_SZ + 52,
                               "Antenna tip: a vertical wire of 6.9 cm\nis ideal for 1090 MHz.");
    lv_obj_set_style_text_color(tip, ui_hex(COL_DIM), 0);
}

static void build_ais_tab(lv_obj_t *p)
{
    s_ais_btn = make_button(p, 8, 8, 330, 48, "", app_btn_cb, (void *)(intptr_t)RADIO_APP_AIS);
    s_ais_status = make_label(p, &ui_font_16, 354, 22, "");
    static const char *const cols[] = {"MMSI", "NAME", "LAT", "LON", "SOG kn", "COG", "TYPE", "DIST km"};
    static const int widths[] = {120, 250, 110, 110, 90, 70, 130, 100};
    s_ais_table = make_table(p, 8, 66, SCR_W - 16, PAGE_H - 74, cols, widths, 8);
}

static void build_msg_tab(lv_obj_t *p)
{
    static const char *map[] = {"All", "RDS", "APRS", "POCSAG", "ACARS", "ADS-B", "AIS", "433", "System", ""};
    s_msg_filter = lv_buttonmatrix_create(p);
    lv_buttonmatrix_set_map(s_msg_filter, map);
    lv_buttonmatrix_set_button_ctrl_all(s_msg_filter, LV_BUTTONMATRIX_CTRL_CHECKABLE);
    lv_buttonmatrix_set_one_checked(s_msg_filter, true);
    lv_buttonmatrix_set_button_ctrl(s_msg_filter, 0, LV_BUTTONMATRIX_CTRL_CHECKED);
    lv_obj_set_pos(s_msg_filter, 6, 6);
    lv_obj_set_size(s_msg_filter, 860, 52);
    lv_obj_set_style_pad_all(s_msg_filter, 4, 0);
    lv_obj_add_event_cb(s_msg_filter, msg_filter_cb, LV_EVENT_VALUE_CHANGED, NULL);
    make_button(p, 876, 6, 140, 52, LV_SYMBOL_TRASH " Clear", log_clear_cb, &s_msg_view);
    lv_obj_t *hint = make_label(p, &ui_font_14, 10, 64,
                                "RDS: any FM station    APRS: Band > APRS 144.800    ACARS: Band > ACARS 131.725 / 131.525"
                                "    POCSAG: a pager channel in NFM");
    lv_obj_set_style_text_color(hint, ui_hex(COL_DIM), 0);
    logview_create(&s_msg_view, p, 6, 88, SCR_W - 12, PAGE_H - 94, 0xFFFFFFFFu);
}

static void build_ism_tab(lv_obj_t *p)
{
    s_ism_btn = make_button(p, 8, 8, 380, 48, "", app_btn_cb, (void *)(intptr_t)RADIO_APP_ISM);
    s_ism_status = make_label(p, &ui_font_16, 404, 10, "");
    lv_obj_t *hint = make_label(p, &ui_font_14, 404, 34,
                                "Remotes, doorbells, weather sensors. Press a 433 MHz remote near the antenna.");
    lv_obj_set_style_text_color(hint, ui_hex(COL_DIM), 0);
    make_button(p, 876, 66, 140, 44, LV_SYMBOL_TRASH " Clear", log_clear_cb, &s_ism_view);
    logview_create(&s_ism_view, p, 6, 116, SCR_W - 12, PAGE_H - 122, 1u << MSG_ISM);
}

/* output set: three independent toggles (speaker, PCM5102A, Bluetooth), any combination */
static void route_cb(lv_event_t *e)
{
    lv_obj_t *bm = lv_event_get_target(e);
    uint8_t m = 0;
    for (uint32_t i = 0; i < 3; i++) {
        if (lv_buttonmatrix_has_button_ctrl(bm, i, LV_BUTTONMATRIX_CTRL_CHECKED)) {
            m |= (uint8_t)(1u << i);
        }
    }
    if (!m) { /* at least one output stays chosen */
        m = AUDIO_OUT_SPEAKER;
        lv_buttonmatrix_set_button_ctrl(bm, 0, LV_BUTTONMATRIX_CTRL_CHECKED);
    }
    audio_out_set_outputs(m);
}

static void refresh_route(void)
{
    const bool ext = audio_out_ext_detected() || audio_out_get_ext_force();
    if (ext) {
        lv_buttonmatrix_clear_button_ctrl(s_route_bm, 1, LV_BUTTONMATRIX_CTRL_DISABLED);
    } else {
        lv_buttonmatrix_set_button_ctrl(s_route_bm, 1, LV_BUTTONMATRIX_CTRL_DISABLED);
    }
    const uint8_t want = audio_out_get_outputs();
    for (uint32_t i = 0; i < 3; i++) {
        const bool on = (want >> i) & 1;
        if (on != lv_buttonmatrix_has_button_ctrl(s_route_bm, i, LV_BUTTONMATRIX_CTRL_CHECKED)) {
            if (on) {
                lv_buttonmatrix_set_button_ctrl(s_route_bm, i, LV_BUTTONMATRIX_CTRL_CHECKED);
            } else {
                lv_buttonmatrix_clear_button_ctrl(s_route_bm, i, LV_BUTTONMATRIX_CTRL_CHECKED);
            }
        }
    }
    char act[48], buf[112];
    audio_outputs_text(audio_out_get_active_outputs(), act, sizeof(act));
    snprintf(buf, sizeof(buf), "playing: %s%s", act, audio_out_fallback_active() ? " (BT away)" : "");
    set_text_if_changed(s_route_lbl, buf);
}

static void bt_btn_cb(lv_event_t *e)
{
    (void)e;
    ui_bt_open();
}

static void wifi_btn_cb(lv_event_t *e)
{
    (void)e;
    ui_wifi_open();
}

static void theme_cb(lv_event_t *e)
{
    ui_theme_set((int)lv_dropdown_get_selected(lv_event_get_target(e)));
}

static void build_settings_tab(lv_obj_t *p)
{
    int y = 14;
    make_label(p, &ui_font_16, 16, y, "Screen brightness");
    /* colour theme (Night = little blue light), next to the brightness */
    static char theme_opts[96];
    theme_opts[0] = '\0';
    for (int i = 0; i < UI_THEME_COUNT; i++) {
        strlcat(theme_opts, ui_theme_name(i), sizeof(theme_opts));
        if (i + 1 < UI_THEME_COUNT) {
            strlcat(theme_opts, "\n", sizeof(theme_opts));
        }
    }
    s_night_bm = lv_dropdown_create(p);
    lv_dropdown_set_options_static(s_night_bm, theme_opts);
    lv_dropdown_set_selected(s_night_bm, (uint32_t)ui_theme_get());
    lv_obj_set_pos(s_night_bm, 236, y - 8);
    lv_obj_set_width(s_night_bm, 220);
    lv_obj_set_style_text_font(s_night_bm, &ui_font_16, 0);
    lv_obj_add_event_cb(s_night_bm, theme_cb, LV_EVENT_VALUE_CHANGED, NULL);
    s_bri_sl = make_slider(p, 26, y + 36, 320, 5, 100, s_st.brightness, bri_cb);
    char b[16];
    snprintf(b, sizeof(b), "%d %%", s_st.brightness);
    s_bri_lbl = make_label(p, &ui_font_16, 362, y + 34, b);

    y += 76;
    make_label(p, &ui_font_16, 16, y, "Audio output");
    s_route_lbl = make_label(p, &ui_font_14, 160, y + 4, "");
    lv_obj_set_size(s_route_lbl, 296, 18); /* one line: DOTS cuts it instead of wrapping over the buttons */
    lv_label_set_long_mode(s_route_lbl, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_style_text_color(s_route_lbl, ui_hex(COL_DIM), 0);
    static const char *route_map[] = {LV_SYMBOL_VOLUME_MAX " Speaker", LV_SYMBOL_AUDIO " PCM5102A",
                                      LV_SYMBOL_BLUETOOTH " Bluetooth", ""};
    s_route_bm = lv_buttonmatrix_create(p);
    lv_buttonmatrix_set_map(s_route_bm, route_map);
    /* CLICK_TRIG: VALUE_CHANGED comes on release, after the button toggled (without it the event came on press,
     * route_cb read the old state, and the next refresh put the old selection back) */
    lv_buttonmatrix_set_button_ctrl_all(s_route_bm, LV_BUTTONMATRIX_CTRL_CHECKABLE | LV_BUTTONMATRIX_CTRL_CLICK_TRIG);
    for (uint32_t i = 0; i < 3; i++) {
        if ((audio_out_get_outputs() >> i) & 1) {
            lv_buttonmatrix_set_button_ctrl(s_route_bm, i, LV_BUTTONMATRIX_CTRL_CHECKED);
        }
    }
    lv_obj_set_pos(s_route_bm, 16, y + 28);
    lv_obj_set_size(s_route_bm, 340, 44);
    lv_obj_set_style_pad_all(s_route_bm, 3, 0);
    lv_obj_set_style_text_font(s_route_bm, &ui_font_16, 0);
    lv_obj_add_event_cb(s_route_bm, route_cb, LV_EVENT_VALUE_CHANGED, NULL);
    make_button(p, 362, y + 28, 94, 44, "EQ", eq_btn_cb, NULL); /* audio DSP for every source */

    y += 80;
    make_label(p, &ui_font_16, 16, y, "Frequency correction");
    make_button(p, 16, y + 30, 60, 44, LV_SYMBOL_MINUS, ppm_cb, (void *)(intptr_t)-1);
    s_ppm_lbl = make_label(p, &ui_font_16, 96, y + 40, "0 ppm");
    make_button(p, 196, y + 30, 60, 44, LV_SYMBOL_PLUS, ppm_cb, (void *)(intptr_t)1);

    y += 90;
    make_label(p, &ui_font_16, 16, y, "FM de-emphasis");
    s_deemph_dd = lv_dropdown_create(p);
    lv_dropdown_set_options_static(s_deemph_dd, "50 us (Europe / Turkey)\n75 us (Americas)");
    lv_dropdown_set_selected(s_deemph_dd, s_st.deemph_us == 75 ? 1 : 0);
    lv_obj_set_pos(s_deemph_dd, 16, y + 30);
    lv_obj_set_width(s_deemph_dd, 300);
    lv_obj_add_event_cb(s_deemph_dd, deemph_cb, LV_EVENT_VALUE_CHANGED, NULL);

    y += 86;
    make_label(p, &ui_font_16, 16, y, "Bias-T");
    s_bias_sw = lv_switch_create(p);
    lv_obj_set_pos(s_bias_sw, 100, y - 2);
    lv_obj_set_size(s_bias_sw, 60, 30);
    lv_obj_add_event_cb(s_bias_sw, bias_cb, LV_EVENT_VALUE_CHANGED, NULL);
    lv_obj_t *bn = make_label(p, &ui_font_14, 16, y + 32,
                              "For active antennas / LNAs only: 4.5 V on the antenna.");
    lv_obj_set_style_text_color(bn, ui_hex(COL_DIM), 0);

    y += 66;
    make_label(p, &ui_font_16, 16, y, "My location (aircraft / ship distance)");
    s_loc_lbl = make_label(p, &ui_font_16, 16, y + 40, "not set");
    make_button(p, 200, y + 30, 100, 44, "Set", loc_btn_cb, NULL);
    make_button(p, 310, y + 30, 100, 44, "Clear", loc_clear_cb, NULL);

    lv_obj_t *ub = make_button(p, 16, PAGE_H - 58, 132, 46, "Reset USB\nsafe mode", usbguard_cb, NULL);
    lv_obj_set_style_text_font(lv_obj_get_child(ub, 0), &ui_font_14, 0);
    lv_obj_set_style_text_align(lv_obj_get_child(ub, 0), LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_t *pb = make_button(p, 156, PAGE_H - 58, 170, 46, "Performance", sdr_perf_btn_cb, NULL);
    lv_obj_set_style_text_font(lv_obj_get_child(pb, 0), &ui_font_16, 0);
    lv_obj_t *btb = make_button(p, 334, PAGE_H - 58, 122, 46, LV_SYMBOL_BLUETOOTH " Bluetooth", bt_btn_cb, NULL);
    lv_obj_set_style_text_font(lv_obj_get_child(btb, 0), &ui_font_16, 0);

    /* right column: USB devices + system status (scrolls) */
    lv_obj_t *box = lv_obj_create(p);
    lv_obj_set_pos(box, 470, 10);
    lv_obj_set_size(box, SCR_W - 480, PAGE_H - 20);
    lv_obj_set_flex_flow(box, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_row(box, 8, 0);
    /* Wi-Fi: state, address and the page */
    lv_obj_t *wrow = lv_obj_create(box);
    lv_obj_remove_style_all(wrow);
    lv_obj_set_size(wrow, SCR_W - 520, 40);
    lv_obj_remove_flag(wrow, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_t *h0 = make_label(wrow, &ui_font_20, 0, 8, LV_SYMBOL_WIFI "  Wi-Fi");
    lv_obj_set_style_text_color(h0, ui_hex(COL_ACCENT), 0);
    lv_obj_t *wb = make_button(wrow, SCR_W - 520 - 150, 0, 150, 40, LV_SYMBOL_WIFI " Set up", wifi_btn_cb, NULL);
    lv_obj_set_style_text_font(lv_obj_get_child(wb, 0), &ui_font_16, 0);
    s_wifi_lbl = make_label(box, &ui_font_14, 0, 0, "");
    lv_obj_set_width(s_wifi_lbl, SCR_W - 520);
    lv_label_set_long_mode(s_wifi_lbl, LV_LABEL_LONG_MODE_WRAP);
    lv_obj_t *h1 = make_label(box, &ui_font_20, 0, 0, LV_SYMBOL_USB "  USB devices");
    lv_obj_set_style_pad_top(h1, 10, 0);
    lv_obj_set_style_text_color(h1, ui_hex(COL_ACCENT), 0);
    s_usb_lbl = make_label(box, &ui_font_14, 0, 0, "");
    lv_obj_set_width(s_usb_lbl, SCR_W - 520);
    lv_label_set_long_mode(s_usb_lbl, LV_LABEL_LONG_MODE_WRAP);
    lv_obj_t *h2 = make_label(box, &ui_font_20, 0, 0, LV_SYMBOL_SETTINGS "  System");
    lv_obj_set_style_text_color(h2, ui_hex(COL_ACCENT), 0);
    lv_obj_set_style_pad_top(h2, 10, 0);
    s_info_lbl = make_label(box, &ui_font_14, 0, 0, "");
    lv_obj_set_width(s_info_lbl, SCR_W - 520);
    lv_label_set_long_mode(s_info_lbl, LV_LABEL_LONG_MODE_WRAP);
}

/* every tab, with the current colours - at start and again for a theme change */
static void build_ui(void)
{
    build_palettes();
    radio_get_snapshot(&s_st);
    lv_display_t *disp = lv_display_get_default();
    ui_theme_init(disp);

    lv_obj_t *scr = lv_screen_active();
    lv_obj_clean(scr);
    lv_obj_set_style_bg_color(scr, ui_hex(COL_BG), 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);
    lv_obj_remove_flag(scr, LV_OBJ_FLAG_SCROLLABLE);

    s_tv = lv_tabview_create(scr);
    lv_tabview_set_tab_bar_position(s_tv, LV_DIR_TOP);
    lv_tabview_set_tab_bar_size(s_tv, TABBAR_H);
    lv_obj_set_size(s_tv, SCR_W, BSP_LCD_V_RES);
    lv_obj_set_style_bg_color(s_tv, ui_hex(COL_BG), 0);
    lv_obj_t *bar = lv_tabview_get_tab_bar(s_tv);
    lv_obj_set_style_text_font(bar, &ui_font_16, 0);
    lv_obj_set_style_bg_color(bar, ui_hex(COL_BAR), 0);
    lv_obj_set_style_bg_opa(bar, LV_OPA_COVER, 0);
    /* the right end of the bar is the status area (network stream button, Wi-Fi, Bluetooth - on the top layer) */
    lv_obj_set_style_pad_right(bar, UI_STATUS_W, 0);
    /* no swipe between tabs: horizontal drags belong to the spectrum */
    lv_obj_remove_flag(lv_tabview_get_content(s_tv), LV_OBJ_FLAG_SCROLLABLE);

    static const char *names[TAB_COUNT] = {
        LV_SYMBOL_AUDIO " Radio", LV_SYMBOL_AUDIO " DAB+", LV_SYMBOL_VIDEO " TV", LV_SYMBOL_GPS " Aircraft",
        LV_SYMBOL_GPS " Ships", LV_SYMBOL_PLAY " Media", LV_SYMBOL_LIST " Messages", LV_SYMBOL_CHARGE " 433",
        LV_SYMBOL_IMAGE " SSTV", LV_SYMBOL_SETTINGS,
    };
    lv_obj_t *pages[TAB_COUNT];
    for (int i = 0; i < TAB_COUNT; i++) {
        pages[i] = lv_tabview_add_tab(s_tv, names[i]);
        lv_obj_set_style_pad_all(pages[i], 0, 0);
        lv_obj_remove_flag(pages[i], LV_OBJ_FLAG_SCROLLABLE);
    }
    /* Settings: just the gear (room for the status area); the other tabs share the rest */
    lv_obj_t *set_btn = lv_obj_get_child(bar, TAB_SET);
    if (set_btn) {
        lv_obj_set_flex_grow(set_btn, 0);
        lv_obj_set_width(set_btn, 64);
        lv_obj_set_style_text_font(set_btn, &ui_font_20, 0);
    }
    /* ten tabs: each takes room in proportion to its name ("Messages" needs more than "TV") */
    for (int i = 0; i < TAB_SET; i++) {
        lv_obj_t *tb = lv_obj_get_child(bar, i);
        if (tb) {
            lv_point_t sz;
            lv_text_get_size(&sz, names[i], &ui_font_16, 0, 0, LV_COORD_MAX, LV_TEXT_FLAG_NONE);
            lv_obj_set_flex_grow(tb, (uint8_t)((sz.x + 20) / 4));
        }
    }
    build_radio_tab(pages[TAB_RADIO]);
    build_dab_tab(pages[TAB_DAB]);
    ui_atv_build(pages[TAB_TV]);
    build_adsb_tab(pages[TAB_ADSB]);
    build_ais_tab(pages[TAB_AIS]);
    ui_media_build(pages[TAB_MEDIA]);
    build_msg_tab(pages[TAB_MSG]);
    build_ism_tab(pages[TAB_ISM]);
    build_sstv_tab(pages[TAB_SSTV]);
    build_settings_tab(pages[TAB_SET]);
    lv_obj_add_event_cb(s_tv, tab_changed_cb, LV_EVENT_VALUE_CHANGED, NULL);
    refresh_radio();
}

/* esp_lvgl_adapter 4.x (partial refresh with the 180 degree rotation) subtracts a frame's dirty areas from the screen
 * into a fixed stack array of LV_INV_BUF_SIZE * 4 + 4 rectangles without a bounds check. Many small areas in one frame
 * overflow it: on the board 48 separate spectrum bars crashed the LVGL task (2026-12-07). Simulating the adapter's
 * splitting with random areas: at most 61 rectangles for 10 areas, past 132 from about 16. So from the 10th area of a
 * frame on, the frame is redrawn as one full-screen area (nothing left to split). Graphs that change every frame are
 * drawn by one object each (ui_bars_create), so this should stay rare: `s` on the console counts it. */
#define UI_INV_AREAS_MAX 10
static uint32_t s_inv_full;

static void inv_guard_cb(lv_event_t *e)
{
    lv_display_t *d = lv_event_get_current_target(e);
    lv_area_t *a = lv_event_get_param(e);
    /* LVGL also sends this event while rendering, with a probe area, to learn the rounding (get_max_row in
     * lv_refr.c): leave that one alone (widening it made the draw buffer 0 rows high - a crash on the board).
     * Real invalidations are never made while rendering (lv_inv_area asserts it). */
    if (!d || !a || d->rendering_in_progress || d->inv_p < UI_INV_AREAS_MAX) {
        return;
    }
    const int32_t w = lv_display_get_horizontal_resolution(d), h = lv_display_get_vertical_resolution(d);
    for (uint32_t i = 0; i < d->inv_p; i++) {
        const lv_area_t *q = &d->inv_areas[i];
        if (q->x1 <= 0 && q->y1 <= 0 && q->x2 >= w - 1 && q->y2 >= h - 1) {
            *a = *q; /* already a full-screen frame: the area is contained and gets dropped */
            return;
        }
    }
    a->x1 = 0;
    a->y1 = 0;
    a->x2 = w - 1;
    a->y2 = h - 1;
    s_inv_full++;
}

uint32_t ui_full_redraws(void)
{
    return s_inv_full;
}

void ui_create(void)
{
    lv_display_add_event_cb(lv_display_get_default(), inv_guard_cb, LV_EVENT_INVALIDATE_AREA, NULL);
    {
        lv_indev_t *vin = lv_indev_create();
        lv_indev_set_type(vin, LV_INDEV_TYPE_POINTER);
        lv_indev_set_read_cb(vin, remote_read);
        lv_indev_set_display(vin, lv_display_get_default());
    }
    s_ac = heap_caps_calloc(MAX_AC, sizeof(adsb_aircraft_t), MALLOC_CAP_SPIRAM);
    s_ves = heap_caps_calloc(MAX_VES, sizeof(ais_vessel_t), MALLOC_CAP_SPIRAM);
    s_log = heap_caps_calloc(LOG_CACHE, sizeof(msg_entry_t), MALLOC_CAP_SPIRAM);
    s_log_text = heap_caps_malloc(LOG_TEXT_MAX, MALLOC_CAP_SPIRAM);
    s_dab_ens = heap_caps_calloc(1, sizeof(dab_ensemble_t), MALLOC_CAP_SPIRAM);
    assert(s_ac && s_ves && s_log && s_log_text && s_dab_ens);

    ui_theme_load();
    build_ui();
    ui_bt_indicator_create(lv_layer_top()); /* modals open above it */
    ui_wifi_indicator_create(lv_layer_top());
    ui_net_indicator_create(lv_layer_top()); /* network stream button (AirPlay / DLNA) */
    lv_timer_create(fast_timer_cb, 33, NULL);
    lv_timer_create(slow_timer_cb, 250, NULL);
    ESP_LOGI(TAG, "UI ready (%dx%d, %d tabs)", SCR_W, BSP_LCD_V_RES, TAB_COUNT);
}

/* colour theme changed: build every tab again with the new colours, on the same tab */
void ui_rebuild(void)
{
    const uint32_t tab = s_tv ? lv_tabview_get_tab_active(s_tv) : 0;
    build_ui();
    lv_tabview_set_active(s_tv, tab, LV_ANIM_OFF);
    tab_changed_cb(NULL);
    ui_bt_indicator_refresh_force();
    ui_wifi_indicator_refresh_force();
    ESP_LOGI(TAG, "UI rebuilt (theme %s)", ui_theme_name(ui_theme_get()));
}
