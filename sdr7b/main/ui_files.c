/*
 * File browser of the MEDIA tab (microSD card, USB stick, data CD) and the web radio station list.
 * Listing reads the file system in the LVGL task (a folder at a time, at most BROWSE_MAX entries shown).
 * LVGL task only.
 */
#include <stdio.h>
#include <string.h>

#include "esp_heap_caps.h"

#include "media.h"
#include "media_file.h"
#include "media_usb.h"
#include "sdcard.h"
#include "ui_priv.h"
#include "wifi_manager.h"

#define BROWSE_MAX 300

static lv_obj_t *s_modal, *s_path, *s_list, *s_up;
static media_dirent_t *s_ents; /* PSRAM */
static int s_n;
static char s_dir[256], s_root[32];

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
    s_modal = NULL;
    heap_caps_free(s_ents);
    s_ents = NULL;
}

static void show_dir(void);

static void entry_cb(lv_event_t *e)
{
    const int i = (int)(intptr_t)lv_obj_get_user_data(lv_event_get_current_target(e));
    if (i < 0 || i >= s_n) {
        return;
    }
    char p[300];
    snprintf(p, sizeof(p), "%s/%s", s_dir, s_ents[i].name);
    if (s_ents[i].dir) {
        if (strlen(p) < sizeof(s_dir)) {
            snprintf(s_dir, sizeof(s_dir), "%s", p);
            show_dir();
        } else {
            ui_toast("Path too long");
        }
        return;
    }
    if (s_ents[i].kind == MF_KIND_UNSUPPORTED_AUDIO) {
        ui_toast("This format is not supported (WAV, AIFF, FLAC, MP3 and AAC / ADTS are)");
        return;
    }
    if (media_file_play(p, 0)) {
        lv_obj_delete_async(s_modal);
    }
}

static void up_cb(lv_event_t *e)
{
    (void)e;
    if (!strcmp(s_dir, s_root)) {
        return;
    }
    char *sl = strrchr(s_dir, '/');
    if (sl && sl != s_dir) {
        *sl = 0;
        show_dir();
    }
}

static void play_folder_cb(lv_event_t *e)
{
    (void)e;
    bool any = false;
    for (int i = 0; i < s_n; i++) {
        any |= s_ents[i].dir || media_kind_playable(s_ents[i].kind); /* subfolders are played too */
    }
    if (!any) {
        ui_toast("No playable files in this folder");
        return;
    }
    if (media_file_play(s_dir, 0)) {
        lv_obj_delete_async(s_modal);
    }
}

static void resume_cb(lv_event_t *e)
{
    (void)e;
    if (media_file_resume()) {
        lv_obj_delete_async(s_modal);
    } else {
        ui_toast("Nothing to resume");
    }
}

static void show_dir(void)
{
    lv_obj_clean(s_list);
    bool more = false;
    s_n = media_file_list_dir(s_dir, s_ents, BROWSE_MAX, &more);
    set_text_if_changed(s_path, s_dir);
    if (!strcmp(s_dir, s_root)) {
        lv_obj_add_state(s_up, LV_STATE_DISABLED);
    } else {
        lv_obj_remove_state(s_up, LV_STATE_DISABLED);
    }
    if (s_n < 0) {
        lv_list_add_text(s_list, "Cannot read this folder");
        s_n = 0;
        return;
    }
    if (s_n == 0) {
        lv_list_add_text(s_list, "No folders, music files or playlists here");
    }
    for (int i = 0; i < s_n; i++) {
        const media_dirent_t *d = &s_ents[i];
        const char *icon = d->dir ? LV_SYMBOL_DIRECTORY
                           : d->kind == MF_KIND_M3U ? LV_SYMBOL_LIST
                           : d->kind == MF_KIND_UNSUPPORTED_AUDIO ? LV_SYMBOL_FILE
                                                                  : LV_SYMBOL_AUDIO;
        lv_obj_t *b = lv_list_add_button(s_list, icon, d->name);
        lv_obj_set_user_data(b, (void *)(intptr_t)i);
        lv_obj_add_event_cb(b, entry_cb, LV_EVENT_CLICKED, NULL);
        lv_obj_t *l = lv_obj_get_child(b, 1);
        if (l) {
            lv_label_set_long_mode(l, LV_LABEL_LONG_MODE_DOTS);
            lv_obj_set_flex_grow(l, 1);
        }
        if (!d->dir) {
            lv_obj_t *k = lv_label_create(b);
            lv_label_set_text(k, d->kind == MF_KIND_UNSUPPORTED_AUDIO ? "not supported" : media_kind_name(d->kind));
            lv_obj_set_style_text_color(k, ui_hex(COL_DIM), 0);
            lv_obj_set_style_text_font(k, &ui_font_14, 0);
        }
    }
    if (more) {
        char t[64];
        snprintf(t, sizeof(t), "Only the first %d entries are shown", BROWSE_MAX);
        lv_list_add_text(s_list, t);
    }
}

void ui_files_open(const char *dir)
{
    if (s_modal) {
        return;
    }
    s_ents = heap_caps_malloc(sizeof(media_dirent_t) * BROWSE_MAX, MALLOC_CAP_SPIRAM);
    if (!s_ents) {
        ui_toast("Out of memory");
        return;
    }
    snprintf(s_dir, sizeof(s_dir), "%s", dir);
    snprintf(s_root, sizeof(s_root), "%s", dir);
    s_modal = make_modal("");
    lv_obj_add_event_cb(s_modal, deleted_cb, LV_EVENT_DELETE, NULL);
    lv_obj_delete(lv_obj_get_child(s_modal, 0));
    make_button(s_modal, 12, 8, 110, 44, LV_SYMBOL_LEFT "  Back", close_cb, NULL);
    s_up = make_button(s_modal, 130, 8, 90, 44, LV_SYMBOL_UP " Up", up_cb, NULL);
    s_path = make_label(s_modal, &ui_font_16, 236, 20, "");
    lv_obj_set_width(s_path, SCR_W - 236 - 340);
    lv_label_set_long_mode(s_path, LV_LABEL_LONG_MODE_DOTS);
    make_button(s_modal, SCR_W - 330, 8, 130, 44, LV_SYMBOL_REFRESH " Resume", resume_cb, NULL);
    ui_btn_role(make_button(s_modal, SCR_W - 192, 8, 180, 44, LV_SYMBOL_PLAY "  Play all", play_folder_cb, NULL),
                UI_ROLE_PRIMARY);
    s_list = lv_list_create(s_modal);
    lv_obj_set_pos(s_list, 12, 62);
    lv_obj_set_size(s_list, SCR_W - 24, BSP_LCD_V_RES - 74);
    lv_obj_set_style_text_font(s_list, &ui_font_16, 0);
    show_dir();
}

void ui_files_open_at(const char *dir)
{
    const char *root = !dir                        ? (sdcard_mount() ? sdcard_root() : MEDIA_USB_MOUNT)
                       : !strncmp(dir, "/cd", 3)   ? "/cd"
                       : !strncmp(dir, "/usb", 4)  ? MEDIA_USB_MOUNT
                                                   : sdcard_root();
    ui_files_open(root);
    if (s_modal && dir && !strncmp(dir, root, strlen(root)) && strlen(dir) < sizeof(s_dir) && strcmp(dir, root)) {
        snprintf(s_dir, sizeof(s_dir), "%s", dir); /* open at that folder */
        show_dir();
    }
}

/* ------------------------------------------------------------------ web radio */

static lv_obj_t *s_wr_modal, *s_wr_list, *s_wr_note;

static void wr_close_cb(lv_event_t *e)
{
    (void)e;
    if (s_wr_modal) {
        lv_obj_delete_async(s_wr_modal);
    }
}

static void wr_deleted_cb(lv_event_t *e)
{
    (void)e;
    s_wr_modal = NULL;
}

static void wr_play_cb(lv_event_t *e)
{
    const int i = (int)(intptr_t)lv_obj_get_user_data(lv_event_get_current_target(e));
    if (!wifi_manager_connected()) {
        ui_toast("Web radio needs Wi-Fi (Settings - Wi-Fi)");
        return;
    }
    if (media_webradio_play(i)) {
        lv_obj_delete_async(s_wr_modal);
    } else {
        ui_toast("Could not start this stream");
    }
}

static void wr_fill(void)
{
    lv_obj_clean(s_wr_list);
    const int n = media_webradio_count();
    for (int i = 0; i < n; i++) {
        media_station_t st;
        if (!media_webradio_get(i, &st)) {
            continue;
        }
        lv_obj_t *b = lv_list_add_button(s_wr_list, LV_SYMBOL_AUDIO, st.name);
        lv_obj_set_user_data(b, (void *)(intptr_t)i);
        lv_obj_add_event_cb(b, wr_play_cb, LV_EVENT_CLICKED, NULL);
        lv_obj_t *u = lv_label_create(b);
        lv_label_set_text(u, st.url);
        lv_label_set_long_mode(u, LV_LABEL_LONG_MODE_DOTS);
        lv_obj_set_width(u, 420);
        lv_obj_set_style_text_color(u, ui_hex(COL_DIM), 0);
        lv_obj_set_style_text_font(u, &ui_font_14, 0);
    }
    set_text_if_changed(s_wr_note, media_webradio_from_card()
                                       ? "Stations from /sdcard/sdr7b/webradio.m3u"
                                       : "Built-in examples. Your own list: /sdcard/sdr7b/webradio.m3u "
                                         "(#EXTINF:-1,Name then the http(s) stream URL; MP3, AAC or FLAC streams)");
}

static void wr_reload_cb(lv_event_t *e)
{
    (void)e;
    media_webradio_load();
    wr_fill();
}

void ui_webradio_open(void)
{
    if (s_wr_modal) {
        return;
    }
    s_wr_modal = make_modal("Web radio");
    lv_obj_add_event_cb(s_wr_modal, wr_deleted_cb, LV_EVENT_DELETE, NULL);
    make_button(s_wr_modal, 12, 8, 110, 44, LV_SYMBOL_LEFT "  Back", wr_close_cb, NULL);
    make_button(s_wr_modal, SCR_W - 152, 8, 140, 44, LV_SYMBOL_REFRESH " Reload", wr_reload_cb, NULL);
    s_wr_list = lv_list_create(s_wr_modal);
    lv_obj_set_pos(s_wr_list, 12, 62);
    lv_obj_set_size(s_wr_list, SCR_W - 24, BSP_LCD_V_RES - 62 - 56);
    lv_obj_set_style_text_font(s_wr_list, &ui_font_16, 0);
    s_wr_note = make_label(s_wr_modal, &ui_font_14, 16, BSP_LCD_V_RES - 44, "");
    lv_obj_set_width(s_wr_note, SCR_W - 32);
    lv_label_set_long_mode(s_wr_note, LV_LABEL_LONG_MODE_WRAP);
    lv_obj_set_style_text_color(s_wr_note, ui_hex(COL_DIM), 0);
    wr_fill();
}
