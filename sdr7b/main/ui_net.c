/*
 * "Now playing" page for network streams (AirPlay, DLNA) and its button on the tab bar. The page opens by itself
 * when such a stream starts (not over the MEDIA tab, which shows it; the CD and music files never open it); HIDE leaves the stream playing (the tab bar button brings the page back), STOP gives the
 * output back to the radio. LVGL task only.
 */
#include <stdio.h>
#include <string.h>

#include "esp_heap_caps.h"
#include "ui_priv.h"
#include "src/misc/cache/instance/lv_image_cache.h"

#include "audio_out.h"
#include "fav.h"
#include "net_audio.h"
#include "ui.h"


static lv_obj_t *s_modal, *s_title, *s_artist, *s_album, *s_src, *s_bar, *s_time, *s_info, *s_vol_sl, *s_vol_lbl;
static lv_obj_t *s_btn; /* tab bar */
static lv_obj_t *s_art, *s_art_ph;
static lv_timer_t *s_tmr;
static uint32_t s_gen = 0xFFFFFFFF;
static net_src_t s_last_src = NET_SRC_NONE;

static void fmt_time(char *b, size_t cap, uint32_t s)
{
    snprintf(b, cap, "%u:%02u", (unsigned)(s / 60), (unsigned)(s % 60));
}

static void refresh(void)
{
    if (!s_modal) {
        return;
    }
    net_audio_status_t st;
    net_audio_get_status(&st);
    if (st.src == NET_SRC_NONE) {
        lv_obj_delete_async(s_modal); /* the stream ended */
        return;
    }
    if (st.gen != s_gen) {
        s_gen = st.gen;
        set_text_if_changed(s_title, st.title[0] ? st.title : (st.playing ? "Playing" : "Waiting for audio..."));
        set_text_if_changed(s_artist, st.artist);
        set_text_if_changed(s_album, st.album);
        char b[96];
        snprintf(b, sizeof(b), "%s  -  %s", net_src_name(st.src), st.client[0] ? st.client : "?");
        set_text_if_changed(s_src, b);
    }
    char b[160];
    if (st.duration_s) {
        lv_bar_set_range(s_bar, 0, (int32_t)st.duration_s);
        lv_bar_set_value(s_bar, (int32_t)st.position_s, LV_ANIM_OFF);
        char p[16], d[16];
        fmt_time(p, sizeof(p), st.position_s);
        fmt_time(d, sizeof(d), st.duration_s);
        snprintf(b, sizeof(b), "%s / %s", p, d);
        lv_obj_remove_flag(s_bar, LV_OBJ_FLAG_HIDDEN);
    } else {
        lv_obj_add_flag(s_bar, LV_OBJ_FLAG_HIDDEN);
        b[0] = '\0';
    }
    set_text_if_changed(s_time, b);
    if (st.volume_db <= -100.0f) {
        snprintf(b, sizeof(b), "%s  -  %u Hz, buffer %u ms, drift %+.0f ppm, sender muted",
                 st.playing ? "playing" : "buffering", (unsigned)st.rate, (unsigned)st.buffered_ms, st.drift_ppm);
    } else {
        snprintf(b, sizeof(b), "%s  -  %u Hz, buffer %u ms, drift %+.0f ppm, sender volume %.0f dB",
                 st.playing ? "playing" : "buffering", (unsigned)st.rate, (unsigned)st.buffered_ms, st.drift_ppm,
                 st.volume_db);
    }
    if (st.underruns) {
        char u[32];
        snprintf(u, sizeof(u), ", %u dropouts", (unsigned)st.underruns);
        strlcat(b, u, sizeof(b));
    }
    set_text_if_changed(s_info, b);
    sync_slider(s_vol_sl, audio_out_get_volume());
    snprintf(b, sizeof(b), "%d %%", audio_out_get_volume());
    set_text_if_changed(s_vol_lbl, b);
}

static void tmr_cb(lv_timer_t *t)
{
    (void)t;
    refresh();
}

static void deleted_cb(lv_event_t *e)
{
    (void)e;
    if (s_tmr) {
        lv_timer_delete(s_tmr);
        s_tmr = NULL;
    }
    s_modal = NULL;
    s_art = s_art_ph = NULL;
}

static void hide_cb(lv_event_t *e)
{
    lv_obj_t *m = lv_event_get_user_data(e);
    if (m) {
        lv_obj_delete_async(m);
    }
}

static void stop_cb(lv_event_t *e)
{
    (void)e;
    net_audio_stop_user();
}

static void song_cb(lv_event_t *e)
{
    (void)e;
    fav_save_song();
}

static void vol_cb(lv_event_t *e)
{
    audio_out_set_volume((int)lv_slider_get_value(lv_event_get_target(e)));
}

void ui_net_open(void)
{
    if (s_modal) {
        return;
    }
    s_modal = make_modal(LV_SYMBOL_AUDIO " Now playing");
    lv_obj_set_style_bg_opa(s_modal, LV_OPA_COVER, 0);
    lv_obj_set_style_bg_color(s_modal, ui_hex(COL_BG), 0);
    lv_obj_add_event_cb(s_modal, deleted_cb, LV_EVENT_DELETE, NULL);
    s_gen = 0xFFFFFFFF;

    /* cover art on the left (scaled to fit), the rest on the right */
    lv_obj_t *box = lv_obj_create(s_modal);
    lv_obj_set_pos(box, 24, 56);
    lv_obj_set_size(box, 400, 400);
    lv_obj_set_style_pad_all(box, 0, 0);
    lv_obj_set_style_bg_color(box, ui_hex(COL_CARD), 0);
    lv_obj_set_style_border_width(box, 0, 0);
    lv_obj_remove_flag(box, LV_OBJ_FLAG_SCROLLABLE);
    s_art_ph = make_label(box, &ui_font_48, 0, 0, LV_SYMBOL_AUDIO);
    lv_obj_set_style_text_color(s_art_ph, ui_hex(COL_DIM), 0);
    lv_obj_center(s_art_ph);
    s_art = lv_image_create(box);
    lv_obj_set_size(s_art, 400, 400);
    lv_obj_center(s_art);
    lv_image_set_inner_align(s_art, LV_IMAGE_ALIGN_CONTAIN);
    lv_obj_add_flag(s_art, LV_OBJ_FLAG_HIDDEN);
    ui_art_bind(s_art, s_art_ph); /* shared with the MEDIA tab (ui_art.c) */

    const int x = 448, w = SCR_W - x - 24;
    s_src = make_label(s_modal, &ui_font_16, x, 60, "");
    lv_obj_set_style_text_color(s_src, ui_hex(COL_ACCENT), 0);
    s_title = make_label(s_modal, &ui_font_48, x, 96, "");
    s_artist = make_label(s_modal, &ui_font_20, x, 162, "");
    s_album = make_label(s_modal, &ui_font_16, x, 202, "");
    lv_obj_t *ls[3] = {s_title, s_artist, s_album};
    for (int i = 0; i < 3; i++) {
        lv_obj_set_width(ls[i], w);
        lv_label_set_long_mode(ls[i], LV_LABEL_LONG_MODE_SCROLL_CIRCULAR);
    }
    lv_obj_set_style_text_color(s_album, ui_hex(COL_DIM), 0);

    s_bar = lv_bar_create(s_modal);
    lv_obj_set_pos(s_bar, x, 252);
    lv_obj_set_size(s_bar, w - 140, 14);
    s_time = make_label(s_modal, &ui_font_16, x + w - 128, 246, "");
    s_info = make_label(s_modal, &ui_font_14, x, 282, "");
    lv_obj_set_width(s_info, w);
    lv_label_set_long_mode(s_info, LV_LABEL_LONG_MODE_WRAP);
    lv_obj_set_style_text_color(s_info, ui_hex(COL_DIM), 0);

    make_label(s_modal, &ui_font_16, x, 348, "Volume");
    s_vol_sl = make_slider(s_modal, x + 100, 350, w - 260, 0, 100, audio_out_get_volume(), vol_cb);
    s_vol_lbl = make_label(s_modal, &ui_font_16, x + w - 144, 344, "");
    eq_button(s_modal, x + w - 64, 332);

    const int bw = (w - 20) / 3;
    ui_btn_role(make_button(s_modal, x, 392, bw, 64, LV_SYMBOL_STOP "  Stop", stop_cb, NULL), UI_ROLE_DANGER);
    make_button(s_modal, x + bw + 10, 392, bw, 64, LV_SYMBOL_SAVE "  Save song", song_cb, NULL);
    make_button(s_modal, x + 2 * (bw + 10), 392, bw, 64, LV_SYMBOL_DOWN "  Hide", hide_cb, s_modal);

    s_tmr = lv_timer_create(tmr_cb, 500, NULL);
    refresh();
}

/* ------------------------------------------------------------------ tab bar button */

static void btn_cb(lv_event_t *e)
{
    (void)e;
    net_audio_status_t st;
    net_audio_get_status(&st);
    if (st.src == NET_SRC_CD || st.src == NET_SRC_FILE) {
        ui_show_tab("media"); /* local media have their page in the MEDIA tab */
    } else {
        ui_net_open();
    }
}

void ui_net_indicator_create(lv_obj_t *parent)
{
    s_btn = lv_button_create(parent);
    lv_obj_set_size(s_btn, 36, 32);
    lv_obj_align(s_btn, LV_ALIGN_TOP_RIGHT, -58, (TABBAR_H - 32) / 2); /* left of Wi-Fi and Bluetooth */
    lv_obj_set_style_pad_all(s_btn, 0, 0);
    lv_obj_set_style_bg_color(s_btn, ui_hex(COL_CONTROL), 0);
    lv_obj_t *l = lv_label_create(s_btn);
    lv_label_set_text(l, LV_SYMBOL_AUDIO);
    lv_obj_set_style_text_font(l, &ui_font_16, 0);
    lv_obj_set_style_text_color(l, ui_hex(COL_OK), 0);
    lv_obj_center(l);
    lv_obj_add_event_cb(s_btn, btn_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_add_flag(s_btn, LV_OBJ_FLAG_HIDDEN);
    s_last_src = NET_SRC_NONE;
}

/** Slow UI timer: show / hide the button, open the page when a network stream starts (AirPlay, DLNA - the CD and
 *  music files are started from the MEDIA tab, which shows them). */
void ui_net_indicator_refresh(void)
{
    if (!s_btn) {
        return;
    }
    net_audio_status_t st;
    net_audio_get_status(&st);
    if (st.src != s_last_src) {
        const bool started = st.src != NET_SRC_NONE;
        if (started) {
            lv_obj_remove_flag(s_btn, LV_OBJ_FLAG_HIDDEN);
            /* a phone / computer started it: show it. Not a stream started on this device (web radio, the world map):
             * the page it was started from stays in front. */
            if ((st.src == NET_SRC_AIRPLAY || st.src == NET_SRC_DLNA) && !ui_media_tab_active() &&
                strcmp(st.client, "this device") != 0) {
                ui_net_open();
            }
        } else {
            lv_obj_add_flag(s_btn, LV_OBJ_FLAG_HIDDEN);
        }
        s_last_src = st.src;
    }
}
