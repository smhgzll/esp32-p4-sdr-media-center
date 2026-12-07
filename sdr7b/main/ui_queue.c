/*
 * Queue panel of the full-screen player (ui_np.c), following what holds the audio output:
 *   music files - the queue: files under a header per folder (a file named "Artist - Title" in the folder "Artist"
 *                 shows as "Title"), or the list of its folders (Folders button); tap a file to play it, a folder
 *                 to jump to it
 *   audio CD    - the track list; tap a track to play it
 *   others      - what plays (AirPlay, DLNA, web radio have no queue here)
 * The lists are ui_vlist objects: 185 files are read in a few ms, 2000 are fine. One panel at a time. LVGL task only.
 */
#include <stdio.h>
#include <string.h>
#include <strings.h>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "cd_player.h"
#include "media.h"
#include "media_file.h"
#include "net_audio.h"
#include "ui_priv.h"

#define ROW_H  48
#define HEAD_H 56
#define QNAME  112 /* bytes of a cached display name */

enum { M_NONE, M_FILES, M_FOLDERS, M_CD, M_INFO };

typedef struct {
    int start, count; /* queue entries */
    int row;          /* header row in the file list */
    char name[96];
} group_t;

static lv_obj_t *s_box, *s_title, *s_sub, *s_btn_folders, *s_btn_files;
static lv_obj_t *s_info, *s_i_src, *s_i_title, *s_i_artist, *s_i_album, *s_i_fmt;
static ui_vlist_t s_list;
static int s_mode = M_NONE;

/* file queue */
static char (*s_name)[QNAME]; /* display name of each queue entry (PSRAM) */
static uint16_t *s_grp;       /* group of each queue entry */
static int32_t *s_rows;       /* file rows: >= 0 queue entry, < 0 header of group -1 - v */
static group_t *s_g;
static int s_n = -1, s_ng, s_nrows;
static int s_cur = -1;        /* entry heard, or just tapped */
static int s_tap = -1;        /* entry tapped, until the player reports it */
static uint32_t s_tap_ms;
static char s_qname[64];

/* audio CD */
static cd_track_info_t *s_tr; /* PSRAM */
static int s_tr_n, s_cd_track;
static uint32_t s_cd_gen = UINT32_MAX;

static const char *nice_name(const char *qname)
{
    return !strcmp(qname, "cd") ? "Data CD" : !strcmp(qname, "usb") ? "USB stick"
           : !strcmp(qname, "sdcard")                               ? "SD card"
           : qname[0]                                               ? qname
                                                                    : "Queue";
}

static void dir_of(const char *path, char *out, size_t cap)
{
    snprintf(out, cap, "%s", path);
    char *sl = strrchr(out, '/');
    if (sl) {
        *sl = 0;
    }
}

static void fmt_time(char *b, size_t cap, uint32_t s)
{
    if (s >= 3600) {
        snprintf(b, cap, "%u:%02u:%02u", (unsigned)(s / 3600), (unsigned)(s / 60 % 60), (unsigned)(s % 60));
    } else {
        snprintf(b, cap, "%u:%02u", (unsigned)(s / 60), (unsigned)(s % 60));
    }
}

/* ------------------------------------------------------------------ file queue data */

static void files_free(void)
{
    heap_caps_free(s_name);
    heap_caps_free(s_grp);
    heap_caps_free(s_rows);
    heap_caps_free(s_g);
    s_name = NULL;
    s_grp = NULL;
    s_rows = NULL;
    s_g = NULL;
    s_n = -1;
    s_ng = 0;
    s_nrows = 0;
}

static int row_of(int qi)
{
    if (qi < 0 || qi >= s_n || !s_grp) {
        return -1;
    }
    if (s_ng <= 1) {
        return qi; /* one folder: no header rows */
    }
    const group_t *g = &s_g[s_grp[qi]];
    return g->row + 1 + (qi - g->start);
}

/* Read the queue: folders (runs of files from one folder) and short display names. */
static void files_build(void)
{
    const int64_t t0 = esp_timer_get_time();
    media_file_status_t st;
    media_file_get_status(&st);
    files_free();
    snprintf(s_qname, sizeof(s_qname), "%s", st.queue_name);
    const int n = st.count;
    s_n = n > 0 ? n : 0;
    if (n <= 0) {
        return;
    }
    s_name = heap_caps_malloc((size_t)n * QNAME, MALLOC_CAP_SPIRAM);
    s_grp = heap_caps_malloc((size_t)n * sizeof(uint16_t), MALLOC_CAP_SPIRAM);
    s_g = heap_caps_malloc((size_t)n * sizeof(group_t), MALLOC_CAP_SPIRAM);
    s_rows = heap_caps_malloc((size_t)n * 2 * sizeof(int32_t), MALLOC_CAP_SPIRAM);
    if (!s_name || !s_grp || !s_g || !s_rows) {
        files_free();
        s_n = n; /* not rebuilt on every refresh */
        return;
    }
    char path[256], dir[256], prev[256], root[256];
    /* pass 1: the folder all files are under */
    root[0] = 0;
    for (int i = 0; i < n; i++) {
        if (!media_file_queue_path(i, path, sizeof(path))) {
            path[0] = 0;
        }
        dir_of(path, dir, sizeof(dir));
        if (i == 0) {
            snprintf(root, sizeof(root), "%s", dir);
            continue;
        }
        size_t rl = strlen(root);
        while (rl && !(strncmp(dir, root, rl) == 0 && (dir[rl] == 0 || dir[rl] == '/'))) {
            char *sl = strrchr(root, '/');
            rl = sl ? (size_t)(sl - root) : 0;
            root[rl] = 0;
        }
    }
    /* pass 2: runs of one folder */
    int ng = 0;
    prev[0] = 0;
    for (int i = 0; i < n; i++) {
        if (!media_file_queue_path(i, path, sizeof(path))) {
            path[0] = 0;
        }
        dir_of(path, dir, sizeof(dir));
        if (i == 0 || strcmp(dir, prev)) {
            group_t *g = &s_g[ng++];
            g->start = i;
            g->count = 0;
            const size_t rl = strlen(root);
            if (!strcmp(dir, root) || strlen(dir) <= rl) {
                snprintf(g->name, sizeof(g->name), "%s", nice_name(st.queue_name));
            } else {
                size_t o = 0; /* path under the common folder, "a / b" */
                for (const char *c = dir + rl + 1; *c && o + 4 < sizeof(g->name); c++) {
                    if (*c == '/') {
                        memcpy(g->name + o, " / ", 3);
                        o += 3;
                    } else {
                        g->name[o++] = *c;
                    }
                }
                g->name[o] = 0;
            }
            snprintf(prev, sizeof(prev), "%s", dir);
        }
        s_g[ng - 1].count++;
        s_grp[i] = (uint16_t)(ng - 1);
    }
    /* a playlist mixing folders file by file: one list */
    if (ng > 1 && n >= 8 && ng > n / 2) {
        ng = 1;
        s_g[0].start = 0;
        s_g[0].count = n;
        snprintf(s_g[0].name, sizeof(s_g[0].name), "%s", nice_name(st.queue_name));
        memset(s_grp, 0, (size_t)n * sizeof(uint16_t));
    }
    /* pass 3: names without the extension, "Folder - " dropped under that folder's header */
    for (int i = 0; i < n; i++) {
        if (!media_file_queue_path(i, path, sizeof(path))) {
            path[0] = 0;
        }
        const char *b = strrchr(path, '/');
        b = b ? b + 1 : path;
        char *nm = s_name[i];
        snprintf(nm, QNAME, "%s", b);
        char *dot = strrchr(nm, '.');
        if (dot && dot != nm && strlen(dot) <= 5) {
            *dot = 0;
        }
        if (ng > 1) {
            dir_of(path, dir, sizeof(dir));
            const char *f = strrchr(dir, '/');
            f = f ? f + 1 : dir;
            const size_t fl = strlen(f);
            if (fl && !strncasecmp(nm, f, fl) && !strncmp(nm + fl, " - ", 3) && nm[fl + 3]) {
                memmove(nm, nm + fl + 3, strlen(nm + fl + 3) + 1);
            }
        }
    }
    int k = 0;
    for (int g = 0; g < ng; g++) {
        if (ng > 1) {
            s_g[g].row = k;
            s_rows[k++] = -1 - g;
        } else {
            s_g[g].row = -1;
        }
        for (int i = 0; i < s_g[g].count; i++) {
            s_rows[k++] = s_g[g].start + i;
        }
    }
    s_ng = ng;
    s_nrows = k;
    ESP_LOGI("ui_queue", "%d files in %d folders read in %d ms", n, ng, (int)((esp_timer_get_time() - t0) / 1000));
}

/* ------------------------------------------------------------------ drawing */

static void draw_mark(lv_layer_t *layer, const lv_area_t *r, bool cur, bool pressed, bool view)
{
    if (cur || pressed || view) {
        ui_vlist_fill(layer, pressed ? COL_PRESSED : COL_CONTROL, r->x1 + 6, r->y1 + 3, r->x2 - 6, r->y2 - 3, 8);
    }
    if (cur) {
        ui_vlist_fill(layer, COL_ACCENT, r->x1 + 6, r->y1 + 10, r->x1 + 9, r->y2 - 10, 2);
    }
}

static void files_draw(ui_vlist_t *v, int row, lv_layer_t *layer, const lv_area_t *r, bool pressed)
{
    (void)v;
    const int32_t q = s_rows[row];
    if (q < 0) { /* folder header */
        const group_t *g = &s_g[-1 - q];
        char cnt[24];
        snprintf(cnt, sizeof(cnt), "%d %s", g->count, g->count == 1 ? "song" : "songs");
        ui_vlist_text(layer, &ui_font_16, COL_DIM, LV_TEXT_ALIGN_LEFT, r->x1 + 16, r->x1 + 40, r, LV_SYMBOL_DIRECTORY);
        ui_vlist_text(layer, &ui_font_16, COL_TEXT, LV_TEXT_ALIGN_LEFT, r->x1 + 46, r->x2 - 104, r, g->name);
        ui_vlist_text(layer, &ui_font_14, COL_DIM, LV_TEXT_ALIGN_RIGHT, r->x2 - 100, r->x2 - 16, r, cnt);
        ui_vlist_fill(layer, COL_BORDER, r->x1 + 12, r->y2 - 1, r->x2 - 12, r->y2, 0);
        return;
    }
    const bool cur = q == s_cur;
    draw_mark(layer, r, cur, pressed, false);
    char num[12];
    snprintf(num, sizeof(num), "%d", s_ng > 1 ? (int)q - s_g[s_grp[q]].start + 1 : (int)q + 1);
    if (cur) {
        ui_vlist_text(layer, &ui_font_16, COL_ACCENT, LV_TEXT_ALIGN_RIGHT, r->x1 + 14, r->x1 + 50, r, LV_SYMBOL_PLAY);
    } else {
        ui_vlist_text(layer, &ui_font_14, COL_DIM, LV_TEXT_ALIGN_RIGHT, r->x1 + 14, r->x1 + 50, r, num);
    }
    ui_vlist_text(layer, &ui_font_16, cur ? COL_ACCENT : COL_TEXT, LV_TEXT_ALIGN_LEFT, r->x1 + 64, r->x2 - 16, r,
                  s_name[q]);
}

static void folders_draw(ui_vlist_t *v, int row, lv_layer_t *layer, const lv_area_t *r, bool pressed)
{
    (void)v;
    const group_t *g = &s_g[row];
    const bool playing = s_cur >= g->start && s_cur < g->start + g->count;
    draw_mark(layer, r, playing, pressed, false);
    char cnt[24];
    snprintf(cnt, sizeof(cnt), "%d %s", g->count, g->count == 1 ? "song" : "songs");
    ui_vlist_text(layer, &ui_font_16, playing ? COL_ACCENT : COL_DIM, LV_TEXT_ALIGN_LEFT, r->x1 + 18, r->x1 + 42, r,
                  LV_SYMBOL_DIRECTORY);
    ui_vlist_text(layer, &ui_font_16, playing ? COL_ACCENT : COL_TEXT, LV_TEXT_ALIGN_LEFT, r->x1 + 50, r->x2 - 104,
                  r, g->name);
    ui_vlist_text(layer, &ui_font_14, COL_DIM, LV_TEXT_ALIGN_RIGHT, r->x2 - 100, r->x2 - 16, r, cnt);
}

static void cd_draw(ui_vlist_t *v, int row, lv_layer_t *layer, const lv_area_t *r, bool pressed)
{
    (void)v;
    const cd_track_info_t *t = &s_tr[row];
    const bool cur = t->number == s_cd_track;
    draw_mark(layer, r, cur, pressed && t->audio, false);
    char num[12], len[16], name[CD_TEXT_LEN + 16];
    snprintf(num, sizeof(num), "%d", t->number);
    if (cur) {
        ui_vlist_text(layer, &ui_font_16, COL_ACCENT, LV_TEXT_ALIGN_RIGHT, r->x1 + 14, r->x1 + 50, r, LV_SYMBOL_PLAY);
    } else {
        ui_vlist_text(layer, &ui_font_14, COL_DIM, LV_TEXT_ALIGN_RIGHT, r->x1 + 14, r->x1 + 50, r, num);
    }
    if (t->title[0]) {
        snprintf(name, sizeof(name), "%s", t->title);
    } else {
        snprintf(name, sizeof(name), t->audio ? "Track %d" : "Data track %d", t->number);
    }
    fmt_time(len, sizeof(len), t->len_s);
    ui_vlist_text(layer, &ui_font_16, cur ? COL_ACCENT : t->audio ? COL_TEXT : COL_DIM, LV_TEXT_ALIGN_LEFT, r->x1 + 64,
                  r->x2 - 80, r, name);
    ui_vlist_text(layer, &ui_font_14, COL_DIM, LV_TEXT_ALIGN_RIGHT, r->x2 - 76, r->x2 - 16, r, len);
}

static void draw_row(ui_vlist_t *v, int row, lv_layer_t *layer, const lv_area_t *r, bool pressed)
{
    if (s_mode == M_FILES && s_rows && row < s_nrows) {
        files_draw(v, row, layer, r, pressed);
    } else if (s_mode == M_FOLDERS && s_g && row < s_ng) {
        folders_draw(v, row, layer, r, pressed);
    } else if (s_mode == M_CD && s_tr && row < s_tr_n) {
        cd_draw(v, row, layer, r, pressed);
    }
}

/* ------------------------------------------------------------------ taps */

static void set_mode(int m);

static void click(ui_vlist_t *v, int row)
{
    (void)v;
    if (s_mode == M_FILES && s_rows && row < s_nrows) {
        const int32_t q = s_rows[row];
        if (q < 0) {
            set_mode(M_FOLDERS); /* a header: pick another folder */
            return;
        }
        media_file_cmd(MF_CMD_INDEX, (int)q);
        s_cur = (int)q; /* shown at once; the player confirms within a second */
        s_tap = (int)q;
        s_tap_ms = lv_tick_get();
        lv_obj_invalidate(s_list.obj);
    } else if (s_mode == M_FOLDERS && s_g && row < s_ng) {
        set_mode(M_FILES);
        ui_vlist_show_row(&s_list, s_g[row].row, true, false);
    } else if (s_mode == M_CD && s_tr && row < s_tr_n && s_tr[row].audio) {
        cd_player_cmd(CD_CMD_TRACK, s_tr[row].number);
        s_cd_track = s_tr[row].number;
        lv_obj_invalidate(s_list.obj);
    }
}

static void folders_cb(lv_event_t *e)
{
    (void)e;
    set_mode(s_mode == M_FOLDERS ? M_FILES : M_FOLDERS);
}

static void files_cb(lv_event_t *e)
{
    (void)e;
    media_file_status_t st;
    media_file_get_status(&st);
    char dir[256];
    dir_of(st.path, dir, sizeof(dir));
    ui_files_open_at(dir[0] ? dir : NULL);
}

/* ------------------------------------------------------------------ modes */

static void show(lv_obj_t *o, bool on)
{
    if (on == lv_obj_has_flag(o, LV_OBJ_FLAG_HIDDEN)) {
        if (on) {
            lv_obj_remove_flag(o, LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(o, LV_OBJ_FLAG_HIDDEN);
        }
    }
}

static void set_mode(int m)
{
    s_mode = m;
    show(s_list.obj, m != M_INFO);
    show(s_info, m == M_INFO);
    show(s_btn_folders, m == M_FILES || m == M_FOLDERS);
    show(s_btn_files, m == M_FILES || m == M_FOLDERS);
    if (m == M_FILES || m == M_FOLDERS) {
        if (s_ng > 1) {
            lv_obj_remove_state(s_btn_folders, LV_STATE_DISABLED);
        } else {
            lv_obj_add_state(s_btn_folders, LV_STATE_DISABLED);
        }
        button_set_text(s_btn_folders, m == M_FOLDERS ? LV_SYMBOL_AUDIO "  Songs" : LV_SYMBOL_LIST "  Folders");
    }
    s_list.empty = m == M_CD ? "No audio disc" : "The queue is empty: pick music under Files";
    ui_vlist_set_count(&s_list, m == M_FILES ? s_nrows : m == M_FOLDERS ? s_ng : m == M_CD ? s_tr_n : 0);
    if (m == M_FILES) {
        ui_vlist_show_row(&s_list, row_of(s_cur), false, false);
    } else if (m == M_FOLDERS && s_cur >= 0 && s_grp) {
        ui_vlist_show_row(&s_list, s_grp[s_cur], false, false);
    } else if (m == M_CD) {
        for (int i = 0; i < s_tr_n; i++) {
            if (s_tr[i].number == s_cd_track) {
                ui_vlist_show_row(&s_list, i, false, false);
            }
        }
    }
}

static void refresh_files(bool entered)
{
    media_file_status_t st;
    media_file_get_status(&st);
    if (entered || st.count != s_n || strcmp(st.queue_name, s_qname)) {
        files_build(); /* another queue */
        s_cur = st.index;
        s_tap = -1;
        set_mode(M_FILES);
    }
    char t[96];
    set_text_if_changed(s_title, nice_name(st.queue_name));
    if (s_ng > 1) {
        snprintf(t, sizeof(t), "%d %s in %d folders", st.count, st.count == 1 ? "song" : "songs", s_ng);
    } else {
        snprintf(t, sizeof(t), "%d %s", st.count, st.count == 1 ? "song" : "songs");
    }
    if (st.index >= 0) {
        const size_t l = strlen(t);
        snprintf(t + l, sizeof(t) - l, "  \xC2\xB7  playing %d", st.index + 1);
    }
    set_text_if_changed(s_sub, st.count ? t : "Empty");
    int cur = st.index;
    if (s_tap >= 0) {
        if (cur == s_tap || lv_tick_elaps(s_tap_ms) > 4000) {
            s_tap = -1;
        } else {
            cur = s_tap; /* the player is still opening the file tapped */
        }
    }
    if (cur != s_cur) {
        /* follow the player to the next file when the one heard was in view */
        const bool follow = s_mode == M_FILES && ui_vlist_row_visible(&s_list, row_of(s_cur));
        s_cur = cur;
        lv_obj_invalidate(s_list.obj);
        if (follow) {
            ui_vlist_show_row(&s_list, row_of(cur), false, true);
        }
    }
}

static void refresh_cd(bool entered)
{
    cd_status_t cd;
    cd_player_get_status(&cd);
    if (entered || cd.gen != s_cd_gen) {
        s_cd_gen = cd.gen;
        if (!s_tr) {
            s_tr = heap_caps_malloc(sizeof(cd_track_info_t) * CD_MAX_TRACKS, MALLOC_CAP_SPIRAM);
        }
        s_tr_n = s_tr ? cd_player_get_tracks(s_tr, CD_MAX_TRACKS) : 0;
        s_cd_track = cd.track;
        set_mode(M_CD);
    }
    char t[96], d[16];
    set_text_if_changed(s_title, cd.album[0] ? cd.album : "Audio CD");
    fmt_time(d, sizeof(d), cd.disc_s);
    snprintf(t, sizeof(t), "%s%s%d tracks  \xC2\xB7  %s", cd.artist, cd.artist[0] ? "  \xC2\xB7  " : "", cd.tracks,
             d);
    set_text_if_changed(s_sub, cd.tracks ? t : cd.message);
    if (cd.track != s_cd_track) {
        const int old = s_cd_track;
        s_cd_track = cd.track;
        lv_obj_invalidate(s_list.obj);
        for (int i = 0; i < s_tr_n; i++) {
            if (s_tr[i].number == old && ui_vlist_row_visible(&s_list, i)) {
                for (int j = 0; j < s_tr_n; j++) {
                    if (s_tr[j].number == cd.track) {
                        ui_vlist_show_row(&s_list, j, false, true);
                    }
                }
            }
        }
    }
}

static void refresh_info(bool entered, const net_audio_status_t *na)
{
    if (entered) {
        set_mode(M_INFO);
    }
    set_text_if_changed(s_title, na->src == NET_SRC_NONE ? "Nothing playing" : net_src_name(na->src));
    set_text_if_changed(s_sub, na->src == NET_SRC_NONE ? "The radio plays while no source holds the output"
                               : media_webradio_playing() ? "Web radio: a live stream"
                                                          : "Sent from another device: no queue here");
    set_text_if_changed(s_i_src, na->client);
    set_text_if_changed(s_i_title, na->title);
    set_text_if_changed(s_i_artist, na->artist);
    set_text_if_changed(s_i_album, na->album);
    char b[96] = "";
    if (na->src != NET_SRC_NONE && na->rate) {
        snprintf(b, sizeof(b), "%s%s%.1f kHz%s%s", na->codec, na->codec[0] ? ", " : "", na->rate / 1000.0f,
                 na->bits ? ", " : "", na->bits == 24 ? "24 bit" : na->bits == 16 ? "16 bit" : na->bits ? "32 bit" : "");
    }
    set_text_if_changed(s_i_fmt, b);
}

void ui_queue_panel_refresh(void)
{
    if (!s_box) {
        return;
    }
    net_audio_status_t na;
    net_audio_get_status(&na);
    media_file_status_t mf;
    media_file_get_status(&mf);
    int want;
    if (na.src == NET_SRC_CD) {
        want = M_CD;
    } else if (na.src == NET_SRC_FILE || (na.src == NET_SRC_NONE && mf.count > 0)) {
        want = M_FILES;
    } else {
        want = M_INFO;
    }
    const bool entered = want == M_FILES ? (s_mode != M_FILES && s_mode != M_FOLDERS) : want != s_mode;
    if (want == M_FILES) {
        refresh_files(entered && s_n < 0);
        if (entered && s_n >= 0) {
            set_mode(M_FILES);
        }
    } else if (want == M_CD) {
        refresh_cd(entered);
    } else {
        refresh_info(entered, &na);
    }
}

static void deleted_cb(lv_event_t *e)
{
    (void)e;
    s_box = NULL;
    s_mode = M_NONE;
    files_free();
    heap_caps_free(s_tr);
    s_tr = NULL;
    s_tr_n = 0;
    s_cd_gen = UINT32_MAX;
}

lv_obj_t *ui_queue_panel_create(lv_obj_t *parent, int x, int y, int w, int h)
{
    s_box = lv_obj_create(parent);
    lv_obj_set_pos(s_box, x, y);
    lv_obj_set_size(s_box, w, h);
    lv_obj_set_style_pad_all(s_box, 0, 0);
    lv_obj_set_style_border_width(s_box, 0, 0);
    lv_obj_set_style_radius(s_box, 10, 0);
    lv_obj_set_style_bg_color(s_box, ui_hex(COL_CARD), 0);
    lv_obj_remove_flag(s_box, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_event_cb(s_box, deleted_cb, LV_EVENT_DELETE, NULL);

    s_title = make_label(s_box, &ui_font_16, 16, 8, "");
    s_sub = make_label(s_box, &ui_font_14, 16, 32, "");
    lv_obj_set_style_text_color(s_sub, ui_hex(COL_DIM), 0);
    lv_obj_set_width(s_title, w - 16 - 196);
    lv_obj_set_width(s_sub, w - 16 - 196);
    lv_label_set_long_mode(s_title, LV_LABEL_LONG_MODE_DOTS);
    lv_label_set_long_mode(s_sub, LV_LABEL_LONG_MODE_DOTS);
    s_btn_folders = make_button(s_box, w - 188, 8, 120, 40, LV_SYMBOL_LIST "  Folders", folders_cb, NULL);
    s_btn_files = make_button(s_box, w - 60, 8, 52, 40, LV_SYMBOL_DIRECTORY, files_cb, NULL);

    ui_vlist_create(&s_list, s_box, ROW_H, draw_row, click);
    lv_obj_set_pos(s_list.obj, 0, HEAD_H);
    lv_obj_set_size(s_list.obj, w, h - HEAD_H);

    /* what plays, for the sources without a queue */
    s_info = lv_obj_create(s_box);
    lv_obj_remove_style_all(s_info);
    lv_obj_set_pos(s_info, 0, HEAD_H);
    lv_obj_set_size(s_info, w, h - HEAD_H);
    lv_obj_remove_flag(s_info, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);
    s_i_src = make_label(s_info, &ui_font_14, 16, 16, "");
    lv_obj_set_style_text_color(s_i_src, ui_hex(COL_ACCENT), 0);
    s_i_title = make_label(s_info, &ui_font_20, 16, 44, "");
    s_i_artist = make_label(s_info, &ui_font_16, 16, 106, "");
    s_i_album = make_label(s_info, &ui_font_14, 16, 136, "");
    s_i_fmt = make_label(s_info, &ui_font_14, 16, 162, "");
    lv_obj_t *ls[5] = {s_i_src, s_i_title, s_i_artist, s_i_album, s_i_fmt};
    for (int i = 0; i < 5; i++) {
        lv_obj_set_width(ls[i], w - 32);
        lv_label_set_long_mode(ls[i], i == 1 ? LV_LABEL_LONG_MODE_WRAP : LV_LABEL_LONG_MODE_DOTS);
        if (i >= 3) {
            lv_obj_set_style_text_color(ls[i], ui_hex(COL_DIM), 0);
        }
    }
    lv_obj_set_height(s_i_title, 2 * lv_font_get_line_height(&ui_font_20));

    s_mode = M_NONE;
    s_n = -1;
    s_cd_gen = UINT32_MAX;
    s_qname[0] = 0;
    ui_queue_panel_refresh();
    return s_box;
}
