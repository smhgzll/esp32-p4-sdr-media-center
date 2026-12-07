/*
 * Audio CD page: the cover (or a turning disc while there is none), the track list, the transport, and a bottom
 * bar with the equaliser, the outputs, the drive speed, shuffle / repeat, eject and the drive status. The disc
 * drawing (ui_disc_*) is also used by the full-screen player. LVGL task only.
 */
#include <stdio.h>
#include <string.h>

#include "esp_heap_caps.h"
#include "src/misc/cache/instance/lv_image_cache.h"

#include "audio_out.h"
#include "cd_meta.h"
#include "cd_player.h"
#include "media_usb.h"
#include "ui_priv.h"

/* ------------------------------------------------------------------ the disc */

/* a disc from LVGL shapes: body, grooves, printed label with a mark that turns, centre hole */
typedef struct {
    lv_obj_t *root, *mark, *mark2;
    int angle;
} disc_t;

static void disc_deleted_cb(lv_event_t *e)
{
    heap_caps_free(lv_event_get_user_data(e));
}

static lv_obj_t *circle(lv_obj_t *p, int d, uint32_t bg, lv_opa_t bg_opa, uint32_t border, int bw)
{
    lv_obj_t *c = lv_obj_create(p);
    lv_obj_remove_style_all(c);
    lv_obj_set_size(c, d, d);
    lv_obj_set_style_radius(c, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(c, ui_hex(bg), 0);
    lv_obj_set_style_bg_opa(c, bg_opa, 0);
    if (bw) {
        lv_obj_set_style_border_color(c, ui_hex(border), 0);
        lv_obj_set_style_border_width(c, bw, 0);
        lv_obj_set_style_border_opa(c, LV_OPA_60, 0);
    }
    lv_obj_remove_flag(c, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_center(c);
    return c;
}

static lv_obj_t *mark_arc(lv_obj_t *p, int d, int width, uint32_t col, lv_opa_t opa)
{
    lv_obj_t *a = lv_arc_create(p);
    lv_obj_set_size(a, d, d);
    lv_obj_center(a);
    lv_obj_remove_style(a, NULL, LV_PART_KNOB);
    lv_obj_set_style_arc_opa(a, LV_OPA_TRANSP, LV_PART_MAIN);
    lv_obj_set_style_arc_width(a, width, LV_PART_INDICATOR);
    lv_obj_set_style_arc_color(a, ui_hex(col), LV_PART_INDICATOR);
    lv_obj_set_style_arc_opa(a, opa, LV_PART_INDICATOR);
    lv_obj_set_style_arc_rounded(a, false, LV_PART_INDICATOR);
    lv_obj_set_style_pad_all(a, 0, 0);
    lv_obj_set_style_bg_opa(a, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(a, 0, 0);
    lv_arc_set_bg_angles(a, 0, 360);
    lv_arc_set_angles(a, 0, 50);
    lv_obj_remove_flag(a, LV_OBJ_FLAG_CLICKABLE);
    return a;
}

lv_obj_t *ui_disc_create(lv_obj_t *parent, int x, int y, int d)
{
    disc_t *dc = heap_caps_calloc(1, sizeof(disc_t), MALLOC_CAP_SPIRAM);
    lv_obj_t *root = lv_obj_create(parent);
    lv_obj_remove_style_all(root);
    lv_obj_set_pos(root, x, y);
    lv_obj_set_size(root, d, d);
    lv_obj_remove_flag(root, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
    circle(root, d, COL_CONTROL, LV_OPA_COVER, COL_BORDER, 2);
    for (int i = 1; i <= 4; i++) {
        circle(root, d - i * d / 11, COL_CONTROL, LV_OPA_TRANSP, COL_BORDER, 1); /* grooves */
    }
    /* fixed reflections */
    lv_obj_t *r1 = mark_arc(root, d - 8, d / 7, COL_TEXT, LV_OPA_10);
    lv_arc_set_angles(r1, 200, 250);
    lv_obj_t *r2 = mark_arc(root, d - 8, d / 7, COL_TEXT, LV_OPA_10);
    lv_arc_set_angles(r2, 20, 70);
    /* printed label (turns) */
    const int ld = d * 40 / 100;
    circle(root, ld, COL_ACCENT, LV_OPA_40, COL_ACCENT, 0);
    if (dc) {
        dc->root = root;
        dc->mark = mark_arc(root, ld, ld / 5, COL_ACCENT, LV_OPA_COVER);
        dc->mark2 = mark_arc(root, ld - ld / 3, ld / 10, COL_ON_ACCENT, LV_OPA_50);
        lv_obj_set_user_data(root, dc);
        lv_obj_add_event_cb(root, disc_deleted_cb, LV_EVENT_DELETE, dc);
    }
    circle(root, d * 8 / 100, COL_BG, LV_OPA_COVER, COL_BORDER, 1); /* centre hole */
    return root;
}

/** Turn the disc by deg degrees (0 = still). */
void ui_disc_turn(lv_obj_t *disc, int deg)
{
    disc_t *dc = disc ? lv_obj_get_user_data(disc) : NULL;
    if (!dc || !deg) {
        return;
    }
    dc->angle = (dc->angle + deg) % 360;
    lv_arc_set_rotation(dc->mark, dc->angle);
    lv_arc_set_rotation(dc->mark2, (dc->angle + 180) % 360);
}

/* ------------------------------------------------------------------ the page */

static lv_obj_t *s_modal, *s_title, *s_state, *s_disc, *s_cover, *s_list, *s_status;
static lv_obj_t *s_tr_title, *s_tr_artist, *s_bar, *s_pos, *s_len, *s_play;
static lv_obj_t *s_speed_dd, *s_shuffle, *s_repeat, *s_out_bm, *s_eject, *s_files;
static lv_timer_t *s_tmr;
static uint32_t s_list_gen = UINT32_MAX, s_cover_seq;
static int s_list_track = -1;
static lv_image_dsc_t s_cover_dsc;
static cd_track_info_t *s_tracks; /* PSRAM, CD_MAX_TRACKS */
static bool s_playing;

static const int k_speeds[] = {0, 1, 2, 4, 8, 16};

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
    s_disc = s_cover = s_list = NULL;
    if (s_cover_dsc.data) {
        lv_image_cache_drop(&s_cover_dsc);
        heap_caps_free((void *)s_cover_dsc.data);
        s_cover_dsc.data = NULL;
    }
    s_cover_seq = 0; /* the cover is taken again next time */
}

static void cmd_cb(lv_event_t *e)
{
    cd_player_cmd((cd_cmd_t)(intptr_t)lv_event_get_user_data(e), 0);
}

static void track_cb(lv_event_t *e)
{
    lv_obj_t *b = lv_event_get_current_target(e);
    cd_player_cmd(CD_CMD_TRACK, (int)(intptr_t)lv_obj_get_user_data(b));
}

static void speed_cb(lv_event_t *e)
{
    const uint32_t i = lv_dropdown_get_selected(lv_event_get_target(e));
    if (i < sizeof(k_speeds) / sizeof(k_speeds[0])) {
        cd_player_set_speed(k_speeds[i]);
    }
}

static void shuffle_cb(lv_event_t *e)
{
    (void)e;
    cd_status_t s;
    cd_player_get_status(&s);
    cd_player_set_shuffle(!s.shuffle);
}

static void repeat_cb(lv_event_t *e)
{
    (void)e;
    cd_status_t s;
    cd_player_get_status(&s);
    cd_player_set_repeat((cd_repeat_t)((s.repeat + 1) % CD_REPEAT_COUNT));
}

static void files_cb(lv_event_t *e)
{
    (void)e;
    ui_files_open("/cd"); /* the data session (MP3 CD, Enhanced CD extras) */
}

static void rip_cb(lv_event_t *e)
{
    (void)e;
    ui_toast("Ripping to WAV / FLAC is not available in this firmware yet");
}

static void bar_cb(lv_event_t *e)
{
    /* tap on the progress bar: seek there */
    lv_obj_t *bar = lv_event_get_target(e);
    lv_indev_t *in = lv_indev_active();
    if (!in) {
        return;
    }
    lv_point_t p;
    lv_indev_get_point(in, &p);
    lv_area_t a;
    lv_obj_get_coords(bar, &a);
    const int32_t w = lv_area_get_width(&a);
    const int32_t max = lv_bar_get_max_value(bar);
    if (w > 0 && max > 0) {
        cd_player_cmd(CD_CMD_SEEK, (int)((int64_t)(p.x - a.x1) * max / w));
    }
}

static void fmt_time(char *b, size_t cap, uint32_t s)
{
    snprintf(b, cap, "%u:%02u", (unsigned)(s / 60), (unsigned)(s % 60));
}

static void show_cover(const dab_slide_t *sl)
{
    if (s_cover_dsc.data) {
        lv_image_cache_drop(&s_cover_dsc);
        heap_caps_free((void *)s_cover_dsc.data);
        s_cover_dsc.data = NULL;
    }
    if (sl && sl->pixels) {
        memset(&s_cover_dsc, 0, sizeof(s_cover_dsc));
        s_cover_dsc.header.magic = LV_IMAGE_HEADER_MAGIC;
        s_cover_dsc.header.cf = LV_COLOR_FORMAT_RGB565;
        s_cover_dsc.header.w = sl->w;
        s_cover_dsc.header.h = sl->h;
        s_cover_dsc.header.stride = (uint32_t)sl->stride_px * 2;
        s_cover_dsc.data = (const uint8_t *)sl->pixels;
        s_cover_dsc.data_size = (uint32_t)sl->stride_px * 2 * sl->h;
        lv_image_set_src(s_cover, &s_cover_dsc);
        lv_obj_remove_flag(s_cover, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_disc, LV_OBJ_FLAG_HIDDEN);
    } else {
        lv_image_set_src(s_cover, NULL);
        lv_obj_add_flag(s_cover, LV_OBJ_FLAG_HIDDEN);
        lv_obj_remove_flag(s_disc, LV_OBJ_FLAG_HIDDEN);
    }
}

static void rebuild_list(const cd_status_t *st)
{
    lv_obj_clean(s_list);
    const int n = cd_player_get_tracks(s_tracks, CD_MAX_TRACKS);
    if (n == 0) {
        lv_list_add_text(s_list, st->state == CD_ST_NO_DRIVE ? "Connect a USB CD / DVD drive to the USB-A port"
                                 : st->state == CD_ST_LOADING  ? "Reading the disc..."
                                 : st->state == CD_ST_NO_AUDIO ? "Data disc: its music files are under Files (top)"
                                                               : "No audio disc");
        return;
    }
    for (int i = 0; i < n; i++) {
        const cd_track_info_t *t = &s_tracks[i];
        char line[2 * CD_TEXT_LEN + 16];
        if (t->title[0]) {
            snprintf(line, sizeof(line), "%2d   %s%s%s", t->number, t->title, t->artist[0] ? "  -  " : "", t->artist);
        } else {
            snprintf(line, sizeof(line), "%2d   %s", t->number, t->audio ? "Track" : "Data track");
            if (t->audio) {
                char n2[8];
                snprintf(n2, sizeof(n2), " %d", t->number);
                strlcat(line, n2, sizeof(line));
            }
        }
        lv_obj_t *b = lv_list_add_button(s_list, t->number == st->track ? LV_SYMBOL_PLAY : NULL, line);
        lv_obj_set_user_data(b, (void *)(intptr_t)t->number);
        lv_obj_t *lbl = lv_obj_get_child(b, t->number == st->track ? 1 : 0);
        if (lbl) {
            lv_label_set_long_mode(lbl, LV_LABEL_LONG_MODE_DOTS);
            lv_obj_set_flex_grow(lbl, 1);
        }
        char d[12];
        fmt_time(d, sizeof(d), t->len_s);
        lv_obj_t *dl = lv_label_create(b);
        lv_label_set_text(dl, d);
        lv_obj_set_style_text_color(dl, ui_hex(COL_DIM), 0);
        if (t->audio) {
            lv_obj_add_event_cb(b, track_cb, LV_EVENT_CLICKED, NULL);
        } else {
            lv_obj_add_state(b, LV_STATE_DISABLED);
        }
        if (t->number == st->track) {
            lv_obj_add_state(b, LV_STATE_CHECKED);
            lv_obj_scroll_to_view(b, LV_ANIM_OFF);
        }
    }
}

static void refresh(void)
{
    if (!s_modal) {
        return;
    }
    cd_status_t st;
    cd_player_get_status(&st);
    char b[200];
    if (st.album[0] || st.artist[0]) {
        snprintf(b, sizeof(b), "%s%s%s", st.album[0] ? st.album : "Audio CD", st.artist[0] ? "  -  " : "",
                 st.artist);
    } else {
        snprintf(b, sizeof(b), "Audio CD");
    }
    set_text_if_changed(s_title, b);
    snprintf(b, sizeof(b), "%s%s%s", cd_state_name(st.state), st.message[0] ? ": " : "", st.message);
    b[0] = (char)(b[0] >= 'a' && b[0] <= 'z' ? b[0] - 32 : b[0]);
    set_text_if_changed(s_state, b);
    if (st.gen != s_list_gen || st.track != s_list_track) {
        s_list_gen = st.gen;
        s_list_track = st.track;
        rebuild_list(&st);
    }
    dab_slide_t cov;
    if (cd_player_take_cover(&cov, &s_cover_seq)) {
        show_cover(&cov);
    }
    if (st.track) {
        set_text_if_changed(s_tr_title, st.title[0] ? st.title : "Track");
        snprintf(b, sizeof(b), "Track %d of %d%s%s", st.track, st.tracks, st.track_artist[0] ? "  -  " : "",
                 st.track_artist);
        set_text_if_changed(s_tr_artist, b);
        lv_bar_set_range(s_bar, 0, (int32_t)(st.len_s ? st.len_s : 1));
        lv_bar_set_value(s_bar, (int32_t)st.pos_s, LV_ANIM_OFF);
        fmt_time(b, sizeof(b), st.pos_s);
        set_text_if_changed(s_pos, b);
        fmt_time(b, sizeof(b), st.len_s);
        set_text_if_changed(s_len, b);
    } else {
        set_text_if_changed(s_tr_title, st.tracks ? "Ready" : "");
        if (st.tracks) {
            snprintf(b, sizeof(b), "%d tracks, %u:%02u", st.tracks, (unsigned)(st.disc_s / 60),
                     (unsigned)(st.disc_s % 60));
        } else {
            b[0] = 0;
        }
        set_text_if_changed(s_tr_artist, b);
        lv_bar_set_value(s_bar, 0, LV_ANIM_OFF);
        set_text_if_changed(s_pos, "");
        set_text_if_changed(s_len, "");
    }
    s_playing = st.state == CD_ST_PLAYING;
    button_set_text(s_play, s_playing ? LV_SYMBOL_PAUSE : LV_SYMBOL_PLAY);
    /* status line: drive, speed, buffer, reads, text source */
    const char *meta = st.cdtext ? "CD-TEXT" : cd_meta_state_name((cd_meta_state_t)st.meta_state);
    if (st.drive) {
        snprintf(b, sizeof(b), "%s  |  %s%d%s%s  |  buffer %.1f s  |  %u read errors, %u retries  |  text: %s",
                 st.drive_name, st.speed_x ? "" : "max", st.speed_x, st.speed_x ? "x" : "",
                 st.spun_down ? " (stopped)" : "", st.buffer_ms / 1000.0f, (unsigned)st.read_errors,
                 (unsigned)st.retries, meta);
    } else {
        snprintf(b, sizeof(b), "No optical drive. A USB DVD / CD drive (or a SATA drive on a USB bridge) on the "
                               "USB-A port, directly or through a powered hub.");
    }
    set_text_if_changed(s_status, b);
    for (uint32_t i = 0; i < sizeof(k_speeds) / sizeof(k_speeds[0]); i++) {
        if (k_speeds[i] == st.speed_x && lv_dropdown_get_selected(s_speed_dd) != i &&
            !lv_dropdown_is_open(s_speed_dd)) {
            lv_dropdown_set_selected(s_speed_dd, i);
        }
    }
    if (st.shuffle) {
        lv_obj_add_state(s_shuffle, LV_STATE_CHECKED);
    } else {
        lv_obj_remove_state(s_shuffle, LV_STATE_CHECKED);
    }
    static const char *const rep[] = {LV_SYMBOL_LOOP " Repeat", LV_SYMBOL_LOOP " All", LV_SYMBOL_LOOP " One"};
    button_set_text(s_repeat, rep[st.repeat < 3 ? st.repeat : 0]);
    if (st.repeat) {
        lv_obj_add_state(s_repeat, LV_STATE_CHECKED);
    } else {
        lv_obj_remove_state(s_repeat, LV_STATE_CHECKED);
    }
    media_usb_status_t us;
    media_usb_get_status(&us);
    if (us.cd_mounted == lv_obj_has_flag(s_files, LV_OBJ_FLAG_HIDDEN)) { /* change only: it invalidates */
        if (us.cd_mounted) {
            lv_obj_remove_flag(s_files, LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(s_files, LV_OBJ_FLAG_HIDDEN);
        }
    }
    button_set_text(s_eject, st.state == CD_ST_TRAY_OPEN ? LV_SYMBOL_EJECT " Close" : LV_SYMBOL_EJECT " Eject");
    if (st.drive) {
        lv_obj_remove_state(s_eject, LV_STATE_DISABLED);
    } else {
        lv_obj_add_state(s_eject, LV_STATE_DISABLED);
    }
    ui_outputs_sync(s_out_bm);
}

void ui_cd_refresh(void)
{
    refresh();
}

static void tmr_cb(lv_timer_t *t)
{
    (void)t;
    static int tick;
    if (s_playing && s_disc && !lv_obj_has_flag(s_disc, LV_OBJ_FLAG_HIDDEN)) {
        ui_disc_turn(s_disc, 12); /* ~ 0.5 turn per second at 15 frames per second */
    }
    if (++tick % 8 == 0) {
        refresh();
    }
}

void ui_cd_fast(void)
{
}

void ui_cd_open(void)
{
    if (s_modal) {
        return;
    }
    if (!s_tracks) {
        s_tracks = heap_caps_calloc(CD_MAX_TRACKS, sizeof(cd_track_info_t), MALLOC_CAP_SPIRAM);
        if (!s_tracks) {
            return;
        }
    }
    s_list_gen = UINT32_MAX;
    s_list_track = -1;
    s_modal = make_modal("");
    lv_obj_add_event_cb(s_modal, deleted_cb, LV_EVENT_DELETE, NULL);
    lv_obj_delete(lv_obj_get_child(s_modal, 0)); /* own header */

    make_button(s_modal, 12, 8, 110, 44, LV_SYMBOL_LEFT "  Back", close_cb, NULL);
    s_title = make_label(s_modal, &ui_font_20, 140, 18, "");
    lv_obj_set_width(s_title, 470);
    s_files = make_button(s_modal, 624, 8, 120, 44, LV_SYMBOL_DIRECTORY " Files", files_cb, NULL);
    lv_obj_add_flag(s_files, LV_OBJ_FLAG_HIDDEN);
    lv_label_set_long_mode(s_title, LV_LABEL_LONG_MODE_DOTS);
    s_state = make_label(s_modal, &ui_font_16, 752, 20, "");
    lv_obj_set_width(s_state, SCR_W - 752 - 16);
    lv_obj_set_style_text_align(s_state, LV_TEXT_ALIGN_RIGHT, 0);
    lv_label_set_long_mode(s_state, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_style_text_color(s_state, ui_hex(COL_ACCENT), 0);

    /* left: cover or disc, the track heard, transport */
    const int lx = 24, lw = 300;
    s_disc = ui_disc_create(s_modal, lx, 64, lw);
    s_cover = lv_image_create(s_modal);
    lv_obj_set_pos(s_cover, lx, 64);
    lv_obj_set_size(s_cover, lw, lw);
    lv_image_set_inner_align(s_cover, LV_IMAGE_ALIGN_CONTAIN);
    lv_obj_add_flag(s_cover, LV_OBJ_FLAG_HIDDEN);
    s_cover_seq = 0;

    s_tr_title = make_label(s_modal, &ui_font_20, lx, 376, "");
    s_tr_artist = make_label(s_modal, &ui_font_14, lx, 404, "");
    lv_obj_set_width(s_tr_title, lw);
    lv_obj_set_width(s_tr_artist, lw);
    lv_label_set_long_mode(s_tr_title, LV_LABEL_LONG_MODE_SCROLL_CIRCULAR);
    lv_label_set_long_mode(s_tr_artist, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_style_text_color(s_tr_artist, ui_hex(COL_DIM), 0);
    s_bar = lv_bar_create(s_modal);
    lv_obj_set_pos(s_bar, lx, 432);
    lv_obj_set_size(s_bar, lw, 10);
    lv_obj_add_flag(s_bar, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_ext_click_area(s_bar, 14);
    lv_obj_add_event_cb(s_bar, bar_cb, LV_EVENT_CLICKED, NULL);
    s_pos = make_label(s_modal, &ui_font_14, lx, 448, "");
    s_len = make_label(s_modal, &ui_font_14, lx + lw - 80, 448, "");
    lv_obj_set_width(s_len, 80);
    lv_obj_set_style_text_align(s_len, LV_TEXT_ALIGN_RIGHT, 0);
    const int bw = (lw - 3 * 8) / 4;
    make_button(s_modal, lx, 474, bw, 56, LV_SYMBOL_PREV, cmd_cb, (void *)(intptr_t)CD_CMD_PREV);
    s_play = make_button(s_modal, lx + bw + 8, 474, bw, 56, LV_SYMBOL_PLAY, cmd_cb,
                         (void *)(intptr_t)CD_CMD_PLAY_PAUSE);
    ui_btn_role(s_play, UI_ROLE_PRIMARY);
    make_button(s_modal, lx + 2 * (bw + 8), 474, bw, 56, LV_SYMBOL_NEXT, cmd_cb, (void *)(intptr_t)CD_CMD_NEXT);
    make_button(s_modal, lx + 3 * (bw + 8), 474, bw, 56, LV_SYMBOL_STOP, cmd_cb, (void *)(intptr_t)CD_CMD_STOP);

    /* right: track list and the status line */
    const int rx = lx + lw + 24, rw = SCR_W - rx - 16;
    s_list = lv_list_create(s_modal);
    lv_obj_set_pos(s_list, rx, 64);
    lv_obj_set_size(s_list, rw, 440);
    lv_obj_set_style_text_font(s_list, &ui_font_16, 0);
    s_status = make_label(s_modal, &ui_font_14, rx, 512, "");
    lv_obj_set_width(s_status, rw);
    lv_label_set_long_mode(s_status, LV_LABEL_LONG_MODE_WRAP);
    lv_obj_set_style_text_color(s_status, ui_hex(COL_DIM), 0);

    /* bottom bar: EQ, outputs, speed, shuffle, repeat, rip, eject */
    const int y = 544;
    eq_button(s_modal, lx, y + 2);
    s_out_bm = ui_outputs_create(s_modal, lx + 68, y, 332, 44);
    s_speed_dd = lv_dropdown_create(s_modal);
    lv_dropdown_set_options_static(s_speed_dd, "Speed: max\nSpeed: 1x\nSpeed: 2x\nSpeed: 4x\nSpeed: 8x\nSpeed: 16x");
    lv_dropdown_set_dir(s_speed_dd, LV_DIR_TOP);
    lv_obj_set_pos(s_speed_dd, lx + 412, y);
    lv_obj_set_width(s_speed_dd, 150);
    lv_obj_add_event_cb(s_speed_dd, speed_cb, LV_EVENT_VALUE_CHANGED, NULL);
    s_shuffle = make_button(s_modal, lx + 572, y, 116, 44, LV_SYMBOL_SHUFFLE " Shuffle", shuffle_cb, NULL);
    s_repeat = make_button(s_modal, lx + 696, y, 108, 44, LV_SYMBOL_LOOP " Repeat", repeat_cb, NULL);
    lv_obj_t *rip = make_button(s_modal, lx + 812, y, 70, 44, "Rip", rip_cb, NULL);
    lv_obj_set_style_text_color(rip, ui_hex(COL_DIM), 0);
    s_eject = make_button(s_modal, lx + 890, y, SCR_W - (lx + 890) - 16, 44, LV_SYMBOL_EJECT " Eject", cmd_cb,
                          (void *)(intptr_t)CD_CMD_EJECT);

    s_tmr = lv_timer_create(tmr_cb, 66, NULL);
    refresh();
}
