/*
 * Full-screen player for whatever holds the audio output. Left: one of four views - cover, VU meters, spectrum
 * analyser (both measured from the audio sent to the outputs: ui_viz_update / media_viz.c) and a turning disc with the
 * clock. Right: the queue (ui_queue.c: music files by folder, the CD's tracks, or what plays). Bottom: title, transport,
 * shuffle / repeat, progress and volume. LVGL task only.
 */
#include <stdio.h>
#include <string.h>
#include <time.h>

#include "audio_out.h"
#include "cd_player.h"
#include "media.h"
#include "media_file.h"
#include "media_viz.h"
#include "net_audio.h"
#include "ui_priv.h"

#define NBARS 48
#define VIEWS 4

enum { V_COVER, V_METERS, V_SPECTRUM, V_DISC };

static lv_obj_t *s_modal, *s_view[VIEWS], *s_seg;
static lv_obj_t *s_title, *s_artist, *s_bar, *s_time, *s_play, *s_src, *s_shuffle, *s_repeat, *s_vol, *s_vol_val;
static lv_obj_t *s_art, *s_art_ph, *s_queue, *s_btn_queue;
static lv_obj_t *s_m_dyn[2], *s_m_val[2];
static struct {
    int16_t rms, peak, hold; /* px from the meter's left edge */
    bool hot;                /* peak hold at full scale */
} s_m[2];
static lv_obj_t *s_s_bars;
static lv_obj_t *s_d_disc, *s_d_clock, *s_d_date;
static lv_timer_t *s_tmr;
static int s_cur = V_COVER;
static bool s_playing;

/* left view area and right queue panel; without the queue the view takes the whole width */
#define V_X      12
#define V_Y      60
#define V_NARROW 460
#define V_WIDE   (SCR_W - 2 * V_X)
#define V_H      416
#define Q_X      (V_X + V_NARROW + 12)
#define Q_W      (SCR_W - Q_X - 12)
static int s_vw = V_NARROW;
static bool s_wide; /* kept between openings */
#define V_W s_vw
#define M_X 36
#define M_W (V_W - M_X - 64)
#define M_H 48
#define S_X 34
#define S_W (V_W - S_X - 6)
#define S_H 320

static void close_cb(lv_event_t *e)
{
    (void)e;
    if (s_modal) {
        lv_obj_delete_async(s_modal);
    }
}

static void deleted_cb(lv_event_t *e)
{
    (void)e;
    if (s_tmr) {
        lv_timer_delete(s_tmr);
        s_tmr = NULL;
    }
    s_modal = NULL;
}

static void show_view(int v)
{
    for (int i = 0; i < VIEWS; i++) {
        if (i == v) {
            lv_obj_remove_flag(s_view[i], LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(s_view[i], LV_OBJ_FLAG_HIDDEN);
        }
    }
    s_cur = v;
    lv_buttonmatrix_set_selected_button(s_seg, (uint32_t)v);
    lv_buttonmatrix_set_button_ctrl(s_seg, (uint32_t)v, LV_BUTTONMATRIX_CTRL_CHECKED);
}

static void seg_cb(lv_event_t *e)
{
    const uint32_t i = lv_buttonmatrix_get_selected_button(lv_event_get_target(e));
    if (i < VIEWS) {
        show_view((int)i);
    }
}

static void shuffle_cb(lv_event_t *e)
{
    (void)e;
    if (media_active() == NET_SRC_CD) {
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
    char b[12];
    snprintf(b, sizeof(b), "%d %%", audio_out_get_volume());
    set_text_if_changed(s_vol_val, b);
}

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

static lv_obj_t *view(void)
{
    lv_obj_t *v = lv_obj_create(s_modal);
    lv_obj_remove_style_all(v);
    lv_obj_set_pos(v, V_X, V_Y);
    lv_obj_set_size(v, V_W, V_H);
    lv_obj_remove_flag(v, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_flag(v, LV_OBJ_FLAG_HIDDEN);
    return v;
}

static lv_obj_t *rect(lv_obj_t *p, int x, int y, int w, int h, uint32_t col)
{
    lv_obj_t *r = lv_obj_create(p);
    lv_obj_remove_style_all(r);
    lv_obj_set_pos(r, x, y);
    lv_obj_set_size(r, w, h);
    lv_obj_set_style_bg_color(r, ui_hex(col), 0);
    lv_obj_set_style_bg_opa(r, LV_OPA_COVER, 0);
    lv_obj_remove_flag(r, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
    return r;
}

/* the moving parts of one level meter, drawn by one object (see ui_bars_create for why) */
static void meter_draw_cb(lv_event_t *e)
{
    lv_obj_t *o = lv_event_get_current_target(e);
    const int c = (int)(intptr_t)lv_event_get_user_data(e);
    lv_layer_t *layer = lv_event_get_layer(e);
    lv_area_t a;
    lv_obj_get_coords(o, &a);
    lv_draw_rect_dsc_t d;
    lv_draw_rect_dsc_init(&d);
    d.bg_opa = LV_OPA_COVER;
    if (s_m[c].rms > 0) {
        d.bg_color = ui_hex(COL_ACCENT);
        const lv_area_t r = {a.x1, a.y1 + 8, a.x1 + s_m[c].rms - 1, a.y2 - 8};
        lv_draw_rect(layer, &d, &r);
    }
    d.bg_color = ui_hex(COL_WARN);
    lv_area_t r = {a.x1 + s_m[c].peak - 1, a.y1, a.x1 + s_m[c].peak + 1, a.y2};
    lv_draw_rect(layer, &d, &r);
    d.bg_color = ui_hex(s_m[c].hot ? COL_BAD : COL_TEXT);
    r.x1 = a.x1 + s_m[c].hold - 1;
    r.x2 = r.x1 + 2;
    lv_draw_rect(layer, &d, &r);
}

static int db_to_x(float db, int w)
{
    /* meter scale: -60 .. 0 dB, linear in dB */
    float v = (db + 60.0f) / 60.0f;
    v = v < 0.0f ? 0.0f : v > 1.0f ? 1.0f : v;
    return (int)(v * (float)w);
}

static void build_cover(lv_obj_t *v)
{
    const int d = V_H - 16;
    lv_obj_t *box = lv_obj_create(v);
    lv_obj_set_pos(box, (V_W - d) / 2, 8);
    lv_obj_set_size(box, d, d);
    lv_obj_set_style_pad_all(box, 0, 0);
    lv_obj_set_style_bg_color(box, ui_hex(COL_CARD), 0);
    lv_obj_set_style_border_width(box, 0, 0);
    lv_obj_remove_flag(box, LV_OBJ_FLAG_SCROLLABLE);
    s_art_ph = make_label(box, &ui_font_48, 0, 0, LV_SYMBOL_AUDIO);
    lv_obj_set_style_text_color(s_art_ph, ui_hex(COL_DIM), 0);
    lv_obj_center(s_art_ph);
    s_art = lv_image_create(box);
    lv_obj_set_size(s_art, d, d);
    lv_obj_center(s_art);
    lv_image_set_inner_align(s_art, LV_IMAGE_ALIGN_CONTAIN);
    lv_obj_add_flag(s_art, LV_OBJ_FLAG_HIDDEN);
    ui_art_bind(s_art, s_art_ph);
}

static void build_meters(lv_obj_t *v)
{
    static const char *const names[2] = {"L", "R"};
    for (int c = 0; c < 2; c++) {
        const int y = 40 + c * 130;
        make_label(v, &ui_font_20, M_X - 28, y + 12, names[c]);
        rect(v, M_X, y, M_W, M_H, COL_PLOT_BG);
        /* the red zone above -6 dB, dimmed */
        lv_obj_t *red = rect(v, M_X + db_to_x(-6.0f, M_W), y, M_W - db_to_x(-6.0f, M_W), M_H, COL_BAD);
        lv_obj_set_style_bg_opa(red, LV_OPA_20, 0);
        s_m_dyn[c] = lv_obj_create(v);
        lv_obj_remove_style_all(s_m_dyn[c]);
        lv_obj_set_pos(s_m_dyn[c], M_X, y);
        lv_obj_set_size(s_m_dyn[c], M_W, M_H);
        lv_obj_remove_flag(s_m_dyn[c], LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_add_event_cb(s_m_dyn[c], meter_draw_cb, LV_EVENT_DRAW_MAIN, (void *)(intptr_t)c);
        memset(&s_m[c], 0, sizeof(s_m[c]));
        s_m_val[c] = make_label(v, &ui_font_16, M_X + M_W + 8, y + 14, "");
    }
    static const int marks[] = {-60, -50, -40, -30, -20, -12, -6, -3, 0};
    for (size_t i = 0; i < sizeof(marks) / sizeof(marks[0]); i++) {
        const int x = M_X + db_to_x((float)marks[i], M_W);
        rect(v, x, 40 + M_H + 2, 1, 130 - M_H - 4, COL_BORDER);
        char b[8];
        snprintf(b, sizeof(b), "%d", marks[i]);
        lv_obj_t *l = make_label(v, &ui_font_14, x - 10, 40 + M_H + 32, b);
        lv_obj_set_style_text_color(l, ui_hex(COL_DIM), 0);
    }
    lv_obj_t *n = make_label(v, &ui_font_14, M_X, 320,
                             "Bar: RMS (300 ms), marker: peak, white: peak hold - dB below full scale, measured after "
                             "the equaliser and before the volume.");
    lv_obj_set_width(n, M_W);
    lv_label_set_long_mode(n, LV_LABEL_LONG_MODE_WRAP);
    lv_obj_set_style_text_color(n, ui_hex(COL_DIM), 0);
}

static void build_spectrum(lv_obj_t *v)
{
    lv_obj_t *area = rect(v, S_X, 8, S_W, S_H, COL_PLOT_BG);
    lv_obj_set_style_radius(area, 6, 0);
    const int bw = S_W / NBARS;
    s_s_bars = ui_bars_create(area, 0, 0, S_W, S_H - 1, NBARS, 2, COL_PLOT_TRACE, COL_TEXT);
    /* dB grid */
    for (int db = -60; db <= 0; db += 12) {
        const int y = 8 + (int)((float)-db / 72.0f * (float)S_H);
        lv_obj_t *g = rect(v, S_X, y, S_W, 1, COL_PLOT_GRID);
        lv_obj_set_style_bg_opa(g, LV_OPA_50, 0);
        char b[8];
        snprintf(b, sizeof(b), "%d", db);
        lv_obj_t *l = make_label(v, &ui_font_14, 2, y - 8, b);
        lv_obj_set_style_text_color(l, ui_hex(COL_DIM), 0);
    }
    /* frequency labels from the band edges */
    const mv_spectrum_t *sp = ui_viz_spectrum();
    if (!sp && ui_viz_update()) {
        sp = ui_viz_spectrum();
    }
    if (sp) {
        static const float fl[] = {50, 100, 200, 500, 1000, 2000, 5000, 10000};
        static const char *const fn[] = {"50", "100", "200", "500", "1k", "2k", "5k", "10k"};
        for (size_t k = 0; k < sizeof(fl) / sizeof(fl[0]); k++) {
            for (int i = 0; i < sp->bands && i < NBARS; i++) {
                if (sp->f_lo[i] >= fl[k]) {
                    lv_obj_t *l = make_label(v, &ui_font_14, S_X + (S_W - NBARS * bw) / 2 + i * bw, S_H + 14, fn[k]);
                    lv_obj_set_style_text_color(l, ui_hex(COL_DIM), 0);
                    break;
                }
            }
        }
    }
    lv_obj_t *n = make_label(v, &ui_font_14, S_X, S_H + 40, "Hz, 2048-point FFT of the audio to the outputs");
    lv_obj_set_style_text_color(n, ui_hex(COL_DIM), 0);
}

static void build_disc(lv_obj_t *v)
{
    s_d_disc = ui_disc_create(v, (V_W - 300) / 2, 4, 300);
    s_d_clock = make_label(v, &ui_font_48, 0, 316, "");
    s_d_date = make_label(v, &ui_font_16, 0, 378, "");
    lv_obj_set_width(s_d_clock, V_W);
    lv_obj_set_width(s_d_date, V_W);
    lv_obj_set_style_text_align(s_d_clock, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_align(s_d_date, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_color(s_d_date, ui_hex(COL_DIM), 0);
}

static void fmt_time(char *b, size_t cap, uint32_t s)
{
    snprintf(b, cap, "%u:%02u", (unsigned)(s / 60), (unsigned)(s % 60));
}

static void refresh_text(void)
{
    net_audio_status_t na;
    net_audio_get_status(&na);
    char b[160];
    if (na.src == NET_SRC_NONE) {
        set_text_if_changed(s_title, "Nothing playing");
        set_text_if_changed(s_artist, "");
        set_text_if_changed(s_time, "");
        set_text_if_changed(s_src, "");
        lv_bar_set_value(s_bar, 0, LV_ANIM_OFF);
        s_playing = false;
    } else {
        set_text_if_changed(s_title, na.title[0] ? na.title : net_src_name(na.src));
        snprintf(b, sizeof(b), "%s%s%s", na.artist, na.artist[0] && na.album[0] ? "  \xC2\xB7  " : "", na.album);
        set_text_if_changed(s_artist, b);
        char t[48] = "";
        if (na.duration_s) {
            char p[16], d[16];
            fmt_time(p, sizeof(p), na.position_s);
            fmt_time(d, sizeof(d), na.duration_s);
            snprintf(t, sizeof(t), "%s / %s", p, d);
            lv_bar_set_range(s_bar, 0, (int32_t)na.duration_s);
            lv_bar_set_value(s_bar, (int32_t)na.position_s, LV_ANIM_OFF);
        } else {
            lv_bar_set_value(s_bar, 0, LV_ANIM_OFF);
        }
        set_text_if_changed(s_time, t);
        s_playing = na.playing && !na.paused;
        /* source and format, top bar */
        int n = snprintf(b, sizeof(b), "%s%s%s", net_src_name(na.src), na.client[0] ? "  \xC2\xB7  " : "", na.client);
        if (na.rate && n < (int)sizeof(b)) {
            snprintf(b + n, sizeof(b) - n, "  \xC2\xB7  %s%s%.1f kHz%s%s", na.codec, na.codec[0] ? " " : "",
                     na.rate / 1000.0f, na.bits ? ", " : "",
                     na.bits == 24 ? "24 bit" : na.bits == 16 ? "16 bit" : na.bits ? "32 bit" : "");
        }
        set_text_if_changed(s_src, b);
    }
    button_set_text(s_play, s_playing ? LV_SYMBOL_PAUSE : LV_SYMBOL_PLAY);
    /* shuffle / repeat belong to the CD and the music files */
    const bool local = na.src == NET_SRC_CD || na.src == NET_SRC_FILE || na.src == NET_SRC_NONE;
    bool sh;
    int rep;
    if (na.src == NET_SRC_CD) {
        cd_status_t cd;
        cd_player_get_status(&cd);
        sh = cd.shuffle;
        rep = cd.repeat;
    } else {
        media_file_status_t mf;
        media_file_get_status(&mf);
        sh = mf.shuffle;
        rep = mf.repeat;
    }
    lv_obj_t *const bs[2] = {s_shuffle, s_repeat};
    for (int i = 0; i < 2; i++) {
        if (local) {
            lv_obj_remove_state(bs[i], LV_STATE_DISABLED);
        } else {
            lv_obj_add_state(bs[i], LV_STATE_DISABLED);
        }
    }
    if (sh && local) {
        lv_obj_add_state(s_shuffle, LV_STATE_CHECKED);
    } else {
        lv_obj_remove_state(s_shuffle, LV_STATE_CHECKED);
    }
    static const char *const rep_txt[] = {LV_SYMBOL_LOOP, LV_SYMBOL_LOOP " All", LV_SYMBOL_LOOP " One"};
    button_set_text(s_repeat, rep_txt[rep >= 0 && rep < 3 ? rep : 0]);
    if (rep && local) {
        lv_obj_add_state(s_repeat, LV_STATE_CHECKED);
    } else {
        lv_obj_remove_state(s_repeat, LV_STATE_CHECKED);
    }
    sync_slider(s_vol, audio_out_get_volume());
    snprintf(b, sizeof(b), "%d %%", audio_out_get_volume());
    set_text_if_changed(s_vol_val, b);
    if (s_cur == V_DISC) {
        const time_t now = time(NULL);
        if (now > 1704067200) { /* the clock is set (NTP over Wi-Fi) */
            struct tm tm;
            localtime_r(&now, &tm);
            char b[32];
            strftime(b, sizeof(b), "%H:%M", &tm);
            set_text_if_changed(s_d_clock, b);
            strftime(b, sizeof(b), "%A, %d %B %Y", &tm);
            set_text_if_changed(s_d_date, b);
        } else {
            char b[32];
            fmt_time(b, sizeof(b), na.position_s);
            set_text_if_changed(s_d_clock, na.src == NET_SRC_NONE ? "" : b);
            set_text_if_changed(s_d_date, "Clock not set (needs Wi-Fi)");
        }
    }
}

static void tmr_cb(lv_timer_t *t)
{
    (void)t;
    static int tick;
    tick++;
    if (tick % 15 == 0) {
        ui_art_poll();
        refresh_text();
    }
    if (tick % 8 == 4) {
        ui_queue_panel_refresh();
    }
    if (ui_top_modal() != s_modal) {
        return; /* a page is open above this view */
    }
    if (s_cur == V_DISC) {
        if (s_playing && (tick & 1)) {
            ui_disc_turn(s_d_disc, 12);
        }
        return;
    }
    if (s_cur != V_METERS && s_cur != V_SPECTRUM) {
        return;
    }
    if (!ui_viz_update()) {
        return;
    }
    if (s_cur == V_METERS) {
        const mv_vu_t *vu = ui_viz_vu();
        for (int c = 0; c < 2; c++) {
            const int16_t rms = (int16_t)db_to_x(vu->rms_db[c], M_W), pk = (int16_t)db_to_x(vu->peak_db[c], M_W),
                          hd = (int16_t)db_to_x(vu->hold_db[c], M_W);
            const bool hot = vu->hold_db[c] > -0.5f;
            if (rms != s_m[c].rms || pk != s_m[c].peak || hd != s_m[c].hold || hot != s_m[c].hot) {
                s_m[c].rms = rms;
                s_m[c].peak = pk;
                s_m[c].hold = hd;
                s_m[c].hot = hot;
                lv_obj_invalidate(s_m_dyn[c]); /* one area per meter */
            }
            if (tick % 5 == 0) {
                char b[16];
                if (vu->rms_db[c] <= MV_FLOOR_DB + 0.1f) {
                    snprintf(b, sizeof(b), "-inf");
                } else {
                    snprintf(b, sizeof(b), "%.1f", vu->rms_db[c]);
                }
                set_text_if_changed(s_m_val[c], b);
            }
        }
    } else {
        const mv_spectrum_t *sp = ui_viz_spectrum();
        int16_t h[NBARS] = {0}, cap[NBARS];
        for (int i = 0; i < NBARS; i++) {
            cap[i] = -1;
        }
        for (int i = 0; i < NBARS && i < sp->bands; i++) {
            float v = (sp->level[i] - MV_FLOOR_DB) / -MV_FLOOR_DB;
            float pk = (sp->peak[i] - MV_FLOOR_DB) / -MV_FLOOR_DB;
            v = v < 0.0f ? 0.0f : v > 1.0f ? 1.0f : v;
            pk = pk < 0.0f ? 0.0f : pk > 1.0f ? 1.0f : pk;
            h[i] = (int16_t)(1 + (int)(v * (S_H - 4)));
            cap[i] = (int16_t)(2 + (int)(pk * (S_H - 4)));
        }
        ui_bars_update(s_s_bars, h, cap);
    }
}

void ui_np_fast(void)
{
}

/* (Re)build the four views at the current width and show or hide the queue. */
static void apply_layout(void)
{
    s_vw = s_wide ? V_WIDE : V_NARROW;
    for (int i = 0; i < VIEWS; i++) {
        if (s_view[i]) {
            lv_obj_delete(s_view[i]);
        }
        s_view[i] = view();
    }
    build_cover(s_view[V_COVER]);
    build_meters(s_view[V_METERS]);
    build_spectrum(s_view[V_SPECTRUM]);
    build_disc(s_view[V_DISC]);
    if (s_wide) {
        lv_obj_add_flag(s_queue, LV_OBJ_FLAG_HIDDEN);
        lv_obj_remove_state(s_btn_queue, LV_STATE_CHECKED);
    } else {
        lv_obj_remove_flag(s_queue, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_state(s_btn_queue, LV_STATE_CHECKED);
    }
    show_view(s_cur);
    refresh_text();
}

static void queue_toggle_cb(lv_event_t *e)
{
    (void)e;
    s_wide = !s_wide;
    apply_layout();
}

void ui_np_open(void)
{
    if (s_modal) {
        return;
    }
    s_modal = make_modal("");
    lv_obj_add_event_cb(s_modal, deleted_cb, LV_EVENT_DELETE, NULL);
    lv_obj_delete(lv_obj_get_child(s_modal, 0));
    static const char *map[] = {"Cover", "Meters", "Spectrum", "Disc", ""};
    s_seg = lv_buttonmatrix_create(s_modal);
    lv_buttonmatrix_set_map(s_seg, map);
    lv_buttonmatrix_set_button_ctrl_all(s_seg, LV_BUTTONMATRIX_CTRL_CHECKABLE);
    lv_buttonmatrix_set_one_checked(s_seg, true);
    lv_obj_set_pos(s_seg, V_X, 8);
    lv_obj_set_size(s_seg, V_NARROW, 44);
    lv_obj_set_style_pad_all(s_seg, 3, 0);
    lv_obj_set_style_text_font(s_seg, &ui_font_16, 0);
    lv_obj_add_event_cb(s_seg, seg_cb, LV_EVENT_VALUE_CHANGED, NULL);
    s_src = make_label(s_modal, &ui_font_14, Q_X + 4, 22, "");
    lv_obj_set_size(s_src, SCR_W - 132 - 132 - Q_X - 8, lv_font_get_line_height(&ui_font_14)); /* one line */
    lv_label_set_long_mode(s_src, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_style_text_color(s_src, ui_hex(COL_DIM), 0);
    /* the queue beside the view, or the view over the whole width (meters, spectrum) */
    s_btn_queue = make_button(s_modal, SCR_W - 132 - 132, 8, 124, 44, LV_SYMBOL_LIST "  Queue", queue_toggle_cb, NULL);
    make_button(s_modal, SCR_W - 132, 8, 120, 44, LV_SYMBOL_DOWN "  Close", close_cb, NULL);
    s_queue = ui_queue_panel_create(s_modal, Q_X, V_Y, Q_W, V_H);

    /* bottom, row 1: what plays | transport | shuffle, repeat */
    const int y1 = V_Y + V_H + 10, y2 = y1 + 62;
    s_title = make_label(s_modal, &ui_font_20, 20, y1 + 2, "");
    s_artist = make_label(s_modal, &ui_font_14, 20, y1 + 32, "");
    lv_obj_set_width(s_title, 520);
    lv_obj_set_width(s_artist, 520);
    lv_label_set_long_mode(s_title, LV_LABEL_LONG_MODE_DOTS);
    lv_label_set_long_mode(s_artist, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_style_text_color(s_artist, ui_hex(COL_DIM), 0);
    const int bx = 556, bw = 84;
    make_button(s_modal, bx, y1, bw, 52, LV_SYMBOL_PREV, prev_cb, NULL);
    s_play = make_button(s_modal, bx + bw + 8, y1, 100, 52, LV_SYMBOL_PLAY, play_cb, NULL);
    ui_btn_role(s_play, UI_ROLE_PRIMARY);
    make_button(s_modal, bx + bw + 116, y1, bw, 52, LV_SYMBOL_NEXT, next_cb, NULL);
    s_shuffle = make_button(s_modal, bx + 2 * bw + 132, y1, 64, 52, LV_SYMBOL_SHUFFLE, shuffle_cb, NULL);
    s_repeat = make_button(s_modal, bx + 2 * bw + 204, y1, SCR_W - 12 - (bx + 2 * bw + 204), 52, LV_SYMBOL_LOOP,
                           repeat_cb, NULL);

    /* row 2: progress and time | volume */
    s_bar = lv_bar_create(s_modal);
    lv_obj_set_pos(s_bar, 20, y2 + 8);
    lv_obj_set_size(s_bar, 410, 6);
    s_time = make_label(s_modal, &ui_font_14, 436, y2, "");
    lv_obj_set_width(s_time, 104);
    lv_obj_set_style_text_align(s_time, LV_TEXT_ALIGN_RIGHT, 0);
    lv_obj_t *vi = make_label(s_modal, &ui_font_16, bx + 4, y2 - 2, LV_SYMBOL_VOLUME_MID);
    lv_obj_set_style_text_color(vi, ui_hex(COL_DIM), 0);
    s_vol = make_slider(s_modal, bx + 40, y2 + 2, SCR_W - 12 - 60 - (bx + 40) - 16, 0, 100, audio_out_get_volume(),
                        vol_cb);
    s_vol_val = make_label(s_modal, &ui_font_14, SCR_W - 12 - 60, y2, "");
    lv_obj_set_width(s_vol_val, 60);
    lv_obj_set_style_text_align(s_vol_val, LV_TEXT_ALIGN_RIGHT, 0);

    for (int i = 0; i < VIEWS; i++) {
        s_view[i] = NULL;
    }
    apply_layout();
    s_tmr = lv_timer_create(tmr_cb, 33, NULL);
}

void ui_queue_open(void)
{
    ui_np_open();
}

void ui_np_show(int view_idx, int wide)
{
    ui_np_open();
    if (wide >= 0 && (bool)wide != s_wide) {
        s_wide = wide;
        apply_layout();
    }
    if (view_idx >= 0 && view_idx < VIEWS) {
        show_view(view_idx);
    }
}
