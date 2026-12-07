/*
 * Favourites page: stations in named lists (tap to select, tap again to play) and saved songs.
 * LVGL task only; changes go to fav.c, which writes NVS.
 */
#include <stdio.h>
#include <string.h>
#include <time.h>

#include "esp_heap_caps.h"
#include "ui_priv.h"

#include "fav.h"
#include "radio.h"


static lv_obj_t *s_modal, *s_view_bm, *s_list_dd, *s_list, *s_cur_lbl, *s_side_st, *s_side_sg, *s_move_dd;
static lv_obj_t *s_btn_play, *s_btn_up, *s_btn_down, *s_btn_ren, *s_btn_del, *s_btn_move, *s_btn_add, *s_btn_song;
static lv_obj_t *s_btn_sdel, *s_btn_lren, *s_btn_ldel;
static lv_timer_t *s_tmr;
static fav_stations_t *s_fs; /* PSRAM copies */
static fav_songs_t *s_fg;
static int s_view;  /* 0 stations, 1 songs */
static int s_lsel;  /* list shown */
static int s_sel = -1;
static uint32_t s_gen = 0xFFFFFFFF;
static int s_cur_idx = -2;
static char s_list_opts[FAV_MAX_LISTS * (FAV_LIST_NAME_LEN + 1) + 8];
static int s_list_map[FAV_MAX_LISTS]; /* dropdown row -> list index */

/* ------------------------------------------------------------------ text input dialog */

typedef void (*text_done_t)(const char *text);
static text_done_t s_text_done;
static lv_obj_t *s_text_modal, *s_text_ta;

static void text_close(void)
{
    if (s_text_modal) {
        lv_obj_delete_async(s_text_modal);
        s_text_modal = s_text_ta = NULL;
    }
}

static void text_kb_cb(lv_event_t *e)
{
    if (lv_event_get_code(e) == LV_EVENT_READY && s_text_done) {
        s_text_done(lv_textarea_get_text(s_text_ta));
    }
    text_close();
}

static void text_input(const char *title, const char *initial, int max, text_done_t done)
{
    if (s_text_modal) {
        return;
    }
    s_text_done = done;
    s_text_modal = make_modal(title);
    lv_obj_set_style_bg_opa(s_text_modal, LV_OPA_COVER, 0);
    lv_obj_set_style_bg_color(s_text_modal, ui_hex(COL_BG), 0);
    s_text_ta = lv_textarea_create(s_text_modal);
    lv_textarea_set_one_line(s_text_ta, true);
    lv_textarea_set_max_length(s_text_ta, (uint32_t)max);
    lv_textarea_set_text(s_text_ta, initial ? initial : "");
    lv_obj_set_width(s_text_ta, 640);
    lv_obj_set_style_text_font(s_text_ta, &ui_font_20, 0);
    lv_obj_align(s_text_ta, LV_ALIGN_TOP_MID, 0, 60);
    lv_obj_add_state(s_text_ta, LV_STATE_FOCUSED);
    lv_obj_t *kb = lv_keyboard_create(s_text_modal);
    lv_keyboard_set_mode(kb, LV_KEYBOARD_MODE_TEXT_LOWER);
    lv_keyboard_set_textarea(kb, s_text_ta);
    lv_obj_set_size(kb, SCR_W - 20, 360);
    lv_obj_align(kb, LV_ALIGN_BOTTOM_MID, 0, -8);
    lv_obj_add_event_cb(kb, text_kb_cb, LV_EVENT_READY, NULL);
    lv_obj_add_event_cb(kb, text_kb_cb, LV_EVENT_CANCEL, NULL);
}

/* ------------------------------------------------------------------ helpers */

static void set_enabled(lv_obj_t *o, bool on)
{
    if (on) {
        lv_obj_remove_state(o, LV_STATE_DISABLED);
    } else {
        lv_obj_add_state(o, LV_STATE_DISABLED);
    }
}

static void set_checked(lv_obj_t *o, bool on)
{
    if (on != lv_obj_has_state(o, LV_STATE_CHECKED)) {
        if (on) {
            lv_obj_add_state(o, LV_STATE_CHECKED);
        } else {
            lv_obj_remove_state(o, LV_STATE_CHECKED);
        }
    }
}

static void where_text(const fav_station_t *s, char *b, size_t cap)
{
    if (s->kind == FAV_DAB) {
        snprintf(b, cap, "DAB+ %s", radio_dab_channel_name(s->dab_ch));
    } else if (s->hz >= 30000000) {
        snprintf(b, cap, "%.3f MHz %s", s->hz / 1e6, demod_mode_name((demod_mode_t)s->mode));
    } else {
        snprintf(b, cap, "%.1f kHz %s", s->hz / 1e3, demod_mode_name((demod_mode_t)s->mode));
    }
}

/* ------------------------------------------------------------------ list */

static void item_cb(lv_event_t *e)
{
    const int i = (int)(intptr_t)lv_event_get_user_data(e);
    const bool again = i == s_sel;
    s_sel = i;
    for (uint32_t k = 0; k < lv_obj_get_child_count(s_list); k++) {
        lv_obj_t *c = lv_obj_get_child(s_list, (int32_t)k);
        set_checked(c, (int)(intptr_t)lv_obj_get_user_data(c) == s_sel);
    }
    if (again && s_view == 0) {
        fav_play(i);
    }
}

static void rebuild_lists_dd(void)
{
    s_list_opts[0] = '\0';
    int row = 0, sel_row = 0;
    for (int i = 0; i < FAV_MAX_LISTS; i++) {
        if (!s_fs->lists[i][0]) {
            continue;
        }
        if (row) {
            strlcat(s_list_opts, "\n", sizeof(s_list_opts));
        }
        strlcat(s_list_opts, s_fs->lists[i], sizeof(s_list_opts));
        if (i == s_lsel) {
            sel_row = row;
        }
        s_list_map[row++] = i;
    }
    for (int r = row; r < FAV_MAX_LISTS; r++) {
        s_list_map[r] = -1;
    }
    if (!s_fs->lists[s_lsel][0]) {
        s_lsel = 0;
        sel_row = 0;
    }
    lv_dropdown_set_options_static(s_list_dd, s_list_opts);
    lv_dropdown_set_selected(s_list_dd, (uint32_t)sel_row);
    lv_dropdown_set_options_static(s_move_dd, s_list_opts);
    lv_dropdown_set_text(s_move_dd, "Move to");
}

static void rebuild(void)
{
    fav_get_stations(s_fs);
    fav_get_songs(s_fg);
    rebuild_lists_dd();
    lv_obj_clean(s_list);
    s_cur_idx = fav_current_index();
    if (s_view == 0) {
        int shown = 0;
        for (uint32_t i = 0; i < s_fs->n; i++) {
            const fav_station_t *st = &s_fs->s[i];
            if (st->list != s_lsel) {
                continue;
            }
            char where[40], line[96];
            where_text(st, where, sizeof(where));
            snprintf(line, sizeof(line), "%s%s\n%s", st->name, (int)i == s_cur_idx ? "   " LV_SYMBOL_AUDIO " playing" : "",
                     where);
            lv_obj_t *b = lv_list_add_button(s_list, st->kind == FAV_DAB ? LV_SYMBOL_LIST : LV_SYMBOL_AUDIO, line);
            lv_obj_set_user_data(b, (void *)(intptr_t)i);
            lv_obj_add_flag(b, LV_OBJ_FLAG_CHECKABLE);
            lv_obj_remove_flag(b, LV_OBJ_FLAG_CLICK_FOCUSABLE);
            lv_obj_add_event_cb(b, item_cb, LV_EVENT_CLICKED, (void *)(intptr_t)i);
            lv_obj_set_style_text_font(b, &ui_font_16, 0);
            lv_obj_set_style_text_color(b, ui_hex((int)i == s_cur_idx ? COL_OK : COL_TEXT), 0);
            set_checked(b, (int)i == s_sel);
            shown++;
        }
        if (!shown) {
            lv_list_add_text(s_list, "Empty - tune to a station and press Add what plays");
        }
        if (s_sel >= 0 && ((uint32_t)s_sel >= s_fs->n || s_fs->s[s_sel].list != s_lsel)) {
            s_sel = -1;
        }
    } else {
        for (uint32_t i = 0; i < s_fg->n; i++) {
            const fav_song_t *sg = &s_fg->s[i];
            char when[32] = "", line[160];
            if (sg->when) {
                time_t t = (time_t)sg->when;
                struct tm tm;
                localtime_r(&t, &tm);
                strftime(when, sizeof(when), "%d.%m.%Y %H:%M", &tm);
            }
            snprintf(line, sizeof(line), "%s\n%s%s%s", sg->text, sg->station, sg->station[0] && when[0] ? "  -  " : "",
                     when);
            lv_obj_t *b = lv_list_add_button(s_list, LV_SYMBOL_AUDIO, line);
            lv_obj_set_user_data(b, (void *)(intptr_t)i);
            lv_obj_add_flag(b, LV_OBJ_FLAG_CHECKABLE);
            lv_obj_remove_flag(b, LV_OBJ_FLAG_CLICK_FOCUSABLE);
            lv_obj_add_event_cb(b, item_cb, LV_EVENT_CLICKED, (void *)(intptr_t)i);
            lv_obj_set_style_text_font(b, &ui_font_16, 0);
            lv_label_set_long_mode(lv_obj_get_child(b, 1), LV_LABEL_LONG_MODE_WRAP);
            set_checked(b, (int)i == s_sel);
        }
        if (!s_fg->n) {
            lv_list_add_text(s_list, "No songs yet - press Save song while a station shows a title");
        }
        if (s_sel >= (int)s_fg->n) {
            s_sel = -1;
        }
    }
}

static void refresh(void)
{
    if (!s_modal) {
        return;
    }
    if (fav_gen() != s_gen || fav_current_index() != s_cur_idx) {
        s_gen = fav_gen();
        rebuild();
    }
    const bool stations = s_view == 0;
    if (stations) {
        lv_obj_remove_flag(s_side_st, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_side_sg, LV_OBJ_FLAG_HIDDEN);
    } else {
        lv_obj_add_flag(s_side_st, LV_OBJ_FLAG_HIDDEN);
        lv_obj_remove_flag(s_side_sg, LV_OBJ_FLAG_HIDDEN);
    }
    const bool sel = s_sel >= 0;
    set_enabled(s_btn_play, stations && sel);
    set_enabled(s_btn_up, stations && sel);
    set_enabled(s_btn_down, stations && sel);
    set_enabled(s_btn_ren, stations && sel);
    set_enabled(s_btn_del, stations && sel);
    set_enabled(s_move_dd, stations && sel && fav_list_count(s_fs) > 1);
    set_enabled(s_btn_lren, stations);
    set_enabled(s_btn_ldel, stations && s_lsel > 0);
    set_enabled(s_btn_sdel, !stations && sel);

    char b[200];
    if (stations) {
        fav_station_t cur;
        if (fav_current_station(&cur)) {
            char where[40];
            where_text(&cur, where, sizeof(where));
            snprintf(b, sizeof(b), "Playing: %s (%s)%s", cur.name, where, s_cur_idx >= 0 ? " - in favourites" : "");
        } else {
            snprintf(b, sizeof(b), "Playing: nothing to save (radio or DAB+ only)");
        }
        set_enabled(s_btn_add, fav_current_station(&cur) && s_cur_idx < 0);
    } else {
        char text[FAV_SONG_LEN], st[FAV_NAME_LEN];
        const bool np = fav_now_playing(text, sizeof(text), st, sizeof(st));
        snprintf(b, sizeof(b), "Now: %s", np ? text : "(no title from the station)");
        set_enabled(s_btn_song, np);
    }
    set_text_if_changed(s_cur_lbl, b);
}

static void tmr_cb(lv_timer_t *t)
{
    (void)t;
    refresh();
}

/* ------------------------------------------------------------------ actions */

static void view_cb(lv_event_t *e)
{
    const uint32_t v = lv_buttonmatrix_get_selected_button(lv_event_get_target(e));
    if (v > 1 || (int)v == s_view) {
        return;
    }
    s_view = (int)v;
    s_sel = -1;
    if (s_view) {
        lv_obj_add_flag(s_list_dd, LV_OBJ_FLAG_HIDDEN);
    } else {
        lv_obj_remove_flag(s_list_dd, LV_OBJ_FLAG_HIDDEN);
    }
    rebuild();
    refresh();
}

static void list_dd_cb(lv_event_t *e)
{
    const uint32_t row = lv_dropdown_get_selected(lv_event_get_target(e));
    if (row < FAV_MAX_LISTS && s_list_map[row] >= 0) {
        s_lsel = s_list_map[row];
        s_sel = -1;
        rebuild();
    }
}

static void add_cb(lv_event_t *e)
{
    (void)e;
    const int i = fav_add_current(s_lsel);
    if (i >= 0) {
        s_sel = i;
    }
}

static void play_cb(lv_event_t *e)
{
    (void)e;
    fav_play(s_sel);
}

static void move_cb(lv_event_t *e)
{
    const int dir = (int)(intptr_t)lv_event_get_user_data(e);
    if (s_sel < 0) {
        return;
    }
    /* the entry swaps places: follow it */
    fav_get_stations(s_fs);
    const fav_station_t me = s_fs->s[s_sel];
    if (fav_move_entry(s_sel, dir)) {
        fav_get_stations(s_fs);
        s_sel = fav_find(s_fs, &me);
    }
}

static void rename_done(const char *t)
{
    if (s_sel >= 0) {
        fav_rename_entry(s_sel, t);
    }
}

static void ren_cb(lv_event_t *e)
{
    (void)e;
    if (s_sel >= 0 && (uint32_t)s_sel < s_fs->n) {
        text_input("Station name", s_fs->s[s_sel].name, FAV_NAME_LEN - 1, rename_done);
    }
}

static void del_cb(lv_event_t *e)
{
    (void)e;
    if (fav_delete(s_sel)) {
        s_sel = -1;
    }
}

static void move_dd_cb(lv_event_t *e)
{
    const uint32_t row = lv_dropdown_get_selected(lv_event_get_target(e));
    if (s_sel >= 0 && row < FAV_MAX_LISTS && s_list_map[row] >= 0) {
        fav_set_list(s_sel, s_list_map[row]);
        s_sel = -1;
    }
    lv_dropdown_set_text(s_move_dd, "Move to");
}

static void newlist_done(const char *t)
{
    const int i = fav_list_create(t);
    if (i >= 0) {
        s_lsel = i;
        s_sel = -1;
    }
}

static void newlist_cb(lv_event_t *e)
{
    (void)e;
    text_input("New list name", "", FAV_LIST_NAME_LEN - 1, newlist_done);
}

static void lren_done(const char *t)
{
    fav_list_set_name(s_lsel, t);
}

static void lren_cb(lv_event_t *e)
{
    (void)e;
    text_input("List name", s_fs->lists[s_lsel], FAV_LIST_NAME_LEN - 1, lren_done);
}

static void ldel_cb(lv_event_t *e)
{
    (void)e;
    if (fav_list_remove(s_lsel)) { /* its stations go to the first list */
        s_lsel = 0;
        s_sel = -1;
    }
}

static void song_cb(lv_event_t *e)
{
    (void)e;
    fav_save_song();
}

static void sdel_cb(lv_event_t *e)
{
    (void)e;
    if (fav_song_remove(s_sel)) {
        s_sel = -1;
    }
}

static void deleted_cb(lv_event_t *e)
{
    (void)e;
    if (s_tmr) {
        lv_timer_delete(s_tmr);
        s_tmr = NULL;
    }
    text_close();
    s_modal = NULL;
}

static void close_cb(lv_event_t *e)
{
    lv_obj_t *m = lv_event_get_user_data(e);
    if (m) {
        lv_obj_delete_async(m);
    }
}

void ui_fav_open(void)
{
    if (s_modal) {
        return;
    }
    if (!s_fs) {
        s_fs = heap_caps_calloc(1, sizeof(*s_fs), MALLOC_CAP_SPIRAM);
        s_fg = heap_caps_calloc(1, sizeof(*s_fg), MALLOC_CAP_SPIRAM);
        if (!s_fs || !s_fg) {
            return;
        }
    }
    s_modal = make_modal(LV_SYMBOL_LIST " Favourites");
    lv_obj_set_style_bg_opa(s_modal, LV_OPA_COVER, 0);
    lv_obj_set_style_bg_color(s_modal, ui_hex(COL_BG), 0);
    lv_obj_add_event_cb(s_modal, deleted_cb, LV_EVENT_DELETE, NULL);
    s_gen = 0xFFFFFFFF;
    s_sel = -1;

    static const char *views[] = {"Stations", "Songs", ""};
    s_view_bm = lv_buttonmatrix_create(s_modal);
    lv_buttonmatrix_set_map(s_view_bm, views);
    lv_buttonmatrix_set_button_ctrl_all(s_view_bm, LV_BUTTONMATRIX_CTRL_CHECKABLE);
    lv_buttonmatrix_set_one_checked(s_view_bm, true);
    lv_buttonmatrix_set_button_ctrl(s_view_bm, (uint32_t)s_view, LV_BUTTONMATRIX_CTRL_CHECKED);
    lv_obj_set_pos(s_view_bm, 12, 46);
    lv_obj_set_size(s_view_bm, 300, 46);
    lv_obj_set_style_pad_all(s_view_bm, 3, 0);
    lv_obj_set_style_text_font(s_view_bm, &ui_font_16, 0);
    lv_obj_add_event_cb(s_view_bm, view_cb, LV_EVENT_VALUE_CHANGED, NULL);

    s_list_dd = lv_dropdown_create(s_modal);
    lv_obj_set_pos(s_list_dd, 324, 50);
    lv_obj_set_width(s_list_dd, 328);
    lv_obj_add_event_cb(s_list_dd, list_dd_cb, LV_EVENT_VALUE_CHANGED, NULL);
    if (s_view) {
        lv_obj_add_flag(s_list_dd, LV_OBJ_FLAG_HIDDEN);
    }

    s_cur_lbl = make_label(s_modal, &ui_font_14, 12, 100, "");
    lv_obj_set_width(s_cur_lbl, 640);
    lv_label_set_long_mode(s_cur_lbl, LV_LABEL_LONG_MODE_DOTS);

    s_list = lv_list_create(s_modal);
    lv_obj_set_pos(s_list, 12, 124);
    lv_obj_set_size(s_list, 640, 464);

    const int x = 664, w = SCR_W - x - 12, hw = (w - 6) / 2;
    /* stations column */
    s_side_st = lv_obj_create(s_modal);
    lv_obj_remove_style_all(s_side_st);
    lv_obj_set_pos(s_side_st, x, 46);
    lv_obj_set_size(s_side_st, w, 490);
    s_btn_add = make_button(s_side_st, 0, 0, w, 50, LV_SYMBOL_PLUS "  Add what plays", add_cb, NULL);
    s_btn_play = make_button(s_side_st, 0, 60, w, 50, LV_SYMBOL_PLAY "  Play", play_cb, NULL);
    ui_btn_role(s_btn_play, UI_ROLE_PRIMARY);
    s_btn_up = make_button(s_side_st, 0, 120, hw, 44, LV_SYMBOL_UP, move_cb, (void *)(intptr_t)-1);
    s_btn_down = make_button(s_side_st, hw + 6, 120, hw, 44, LV_SYMBOL_DOWN, move_cb, (void *)(intptr_t)1);
    s_btn_ren = make_button(s_side_st, 0, 170, hw, 44, "Rename", ren_cb, NULL);
    s_btn_del = make_button(s_side_st, hw + 6, 170, hw, 44, LV_SYMBOL_TRASH "  Delete", del_cb, NULL);
    ui_btn_role(s_btn_del, UI_ROLE_DANGER);
    lv_obj_set_style_text_font(lv_obj_get_child(s_btn_del, 0), &ui_font_14, 0);
    s_move_dd = lv_dropdown_create(s_side_st);
    lv_obj_set_pos(s_move_dd, 0, 222);
    lv_obj_set_width(s_move_dd, w);
    lv_obj_add_event_cb(s_move_dd, move_dd_cb, LV_EVENT_VALUE_CHANGED, NULL);
    s_btn_move = s_move_dd;
    lv_obj_t *lh = make_label(s_side_st, &ui_font_14, 0, 290, "Lists");
    lv_obj_set_style_text_color(lh, ui_hex(COL_DIM), 0);
    make_button(s_side_st, 0, 312, w, 44, LV_SYMBOL_PLUS "  New list", newlist_cb, NULL);
    s_btn_lren = make_button(s_side_st, 0, 362, hw, 44, "Rename", lren_cb, NULL);
    s_btn_ldel = make_button(s_side_st, hw + 6, 362, hw, 44, "Delete", ldel_cb, NULL);
    ui_btn_role(s_btn_ldel, UI_ROLE_DANGER);
    lv_obj_t *hint = make_label(s_side_st, &ui_font_14, 0, 414,
                                "Tap to select, tap again to play.");
    lv_obj_set_width(hint, w);
    lv_label_set_long_mode(hint, LV_LABEL_LONG_MODE_WRAP);
    lv_obj_set_style_text_color(hint, ui_hex(COL_DIM), 0);

    /* songs column */
    s_side_sg = lv_obj_create(s_modal);
    lv_obj_remove_style_all(s_side_sg);
    lv_obj_set_pos(s_side_sg, x, 46);
    lv_obj_set_size(s_side_sg, w, 490);
    s_btn_song = make_button(s_side_sg, 0, 0, w, 50, LV_SYMBOL_SAVE "  Save song", song_cb, NULL);
    ui_btn_role(s_btn_song, UI_ROLE_PRIMARY);
    s_btn_sdel = make_button(s_side_sg, 0, 60, w, 44, LV_SYMBOL_TRASH "  Delete", sdel_cb, NULL);
    ui_btn_role(s_btn_sdel, UI_ROLE_DANGER);
    lv_obj_t *sh = make_label(s_side_sg, &ui_font_14, 0, 120,
                              "Save song keeps what the station shows now (RDS radiotext / DAB+ label) with the "
                              "station and the time.");
    lv_obj_set_width(sh, w);
    lv_label_set_long_mode(sh, LV_LABEL_LONG_MODE_WRAP);
    lv_obj_set_style_text_color(sh, ui_hex(COL_DIM), 0);

    make_button(s_modal, x, 544, w, 44, LV_SYMBOL_CLOSE "  Close", close_cb, s_modal);
    (void)s_btn_move;

    s_tmr = lv_timer_create(tmr_cb, 500, NULL);
    rebuild();
    refresh();
}

/** "FAV" button for the radio / DAB+ screens. */
static void fav_btn_cb(lv_event_t *e)
{
    (void)e;
    ui_fav_open();
}

lv_obj_t *fav_button(lv_obj_t *parent, int x, int y, int w, int h)
{
    lv_obj_t *b = make_button(parent, x, y, w, h, LV_SYMBOL_LIST " Fav", fav_btn_cb, NULL);
    lv_obj_set_style_text_font(lv_obj_get_child(b, 0), &ui_font_16, 0);
    return b;
}
