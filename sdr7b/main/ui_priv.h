/*
 * Helpers shared by the UI files (ui.c builds the tab view, ui_atv.c the TV tab).
 * LVGL task only.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "lvgl.h"
#include "bsp/display.h"
#include "media_viz.h"

#define SCR_W       BSP_LCD_H_RES
#define TABBAR_H    46
#define UI_STATUS_W 96 /* status icons at the right end of the tab bar */
#define PAGE_H      (BSP_LCD_V_RES - TABBAR_H)
/* semantic colours of the theme (ui_theme.c), resolved by ui_hex() / ui_col565() */
typedef enum {
    UI_C_BG,
    UI_C_BAR,
    UI_C_CARD,
    UI_C_CONTROL,
    UI_C_PRESSED,
    UI_C_BORDER,
    UI_C_TEXT,
    UI_C_DIM,
    UI_C_ACCENT,
    UI_C_ON_ACCENT,
    UI_C_OK,
    UI_C_WARN,
    UI_C_BAD,
    UI_C_PLOT_BG,
    UI_C_PLOT_GRID,
    UI_C_PLOT_TRACE,
    UI_C_PLOT_FILL,
    UI_C_COUNT
} ui_color_t;
#define UI_TOKEN(i)   (0x01000000u | (i))
#define COL_BG        UI_TOKEN(UI_C_BG)
#define COL_BAR       UI_TOKEN(UI_C_BAR)
#define COL_CARD      UI_TOKEN(UI_C_CARD)
#define COL_CONTROL   UI_TOKEN(UI_C_CONTROL)
#define COL_PRESSED   UI_TOKEN(UI_C_PRESSED)
#define COL_BORDER    UI_TOKEN(UI_C_BORDER)
#define COL_TEXT      UI_TOKEN(UI_C_TEXT)
#define COL_DIM       UI_TOKEN(UI_C_DIM)
#define COL_ACCENT    UI_TOKEN(UI_C_ACCENT)
#define COL_ON_ACCENT UI_TOKEN(UI_C_ON_ACCENT)
#define COL_OK        UI_TOKEN(UI_C_OK)
#define COL_WARN      UI_TOKEN(UI_C_WARN)
#define COL_BAD       UI_TOKEN(UI_C_BAD)
#define COL_PLOT_BG   UI_TOKEN(UI_C_PLOT_BG)
#define COL_PLOT_GRID UI_TOKEN(UI_C_PLOT_GRID)
#define COL_PLOT_TRACE UI_TOKEN(UI_C_PLOT_TRACE)
#define COL_PLOT_FILL UI_TOKEN(UI_C_PLOT_FILL)

/* type scale: 14 captions, 16 body and controls, 20 headings, 48 large values. Montserrat with
 * Latin Extended fallbacks (Turkish and other European letters). */
extern lv_font_t ui_font_14, ui_font_16, ui_font_20, ui_font_48;

void sync_cache(void *buf, size_t bytes);
void set_text_if_changed(lv_obj_t *l, const char *txt);
void sync_slider(lv_obj_t *sl, int v);
lv_obj_t *make_label(lv_obj_t *parent, const lv_font_t *font, int x, int y, const char *txt);
lv_obj_t *make_button(lv_obj_t *parent, int x, int y, int w, int h, const char *txt, lv_event_cb_t cb, void *user);
void button_set_text(lv_obj_t *btn, const char *txt);
lv_obj_t *make_slider(lv_obj_t *parent, int x, int y, int w, int min, int max, int val, lv_event_cb_t cb);
uint16_t *alloc_pixels(int w, int h);
/** The page (modal) shown on top, NULL = none. Animations under it are skipped: they would only cost drawing time. */
lv_obj_t *ui_top_modal(void);
lv_obj_t *make_modal(const char *title);
/** The TV tab is the visible tab. */
bool ui_tv_tab_active(void);

/* ui_perf.c */
void ui_perf_open(void);

/* ui_theme.c: themes (0 Graphite, 1 Nord, 2 Mocha, 3 Tokyo Night, 4 Night (low blue), 5 Red night); set: LVGL task
 * or under the display lock. */
#define UI_THEME_COUNT 6
#define UI_THEME_NIGHT 4
#define UI_THEME_RED   5
typedef enum {
    UI_WF_CLASSIC, /* black - blue - cyan - yellow - red */
    UI_WF_FIRE,    /* without blue */
    UI_WF_GREY,    /* brightness only (one-colour theme) */
} ui_wf_t;
void ui_theme_load(void);
int ui_theme_get(void);
void ui_theme_set(int theme);
const char *ui_theme_name(int theme);
int ui_theme_find(const char *name);
ui_wf_t ui_theme_waterfall(void);
lv_color_t ui_hex(uint32_t rgb);
lv_color_t ui_palette_main(lv_palette_t p);
uint32_t ui_tint_rgb(uint32_t rgb);
uint16_t ui_tint565(uint16_t v);
/** A theme colour (or any 0xRRGGBB) as RGB565, for canvases. */
uint16_t ui_col565(uint32_t col);
/** a towards b by t256 / 256 (theme colours resolved). */
uint32_t ui_mix_rgb(uint32_t a, uint32_t b, int t256);
/** Button roles: neutral (default), the main action of a page, a stopping / destructive one. Cheap to repeat. */
typedef enum {
    UI_ROLE_NORMAL,
    UI_ROLE_PRIMARY,
    UI_ROLE_DANGER,
} ui_role_t;
void ui_btn_role(lv_obj_t *b, ui_role_t role);
void ui_theme_init(lv_display_t *disp);
/** Rebuild every tab with the current colours (ui.c, LVGL task). */
void ui_rebuild(void);

/* ui_eq.c */
void ui_eq_open(void);
/** "EQ" button that opens the equaliser (next to a volume control). */
lv_obj_t *eq_button(lv_obj_t *parent, int x, int y);

/* ui_bt.c */
void ui_bt_open(void);
void ui_bt_indicator_create(lv_obj_t *parent);
void ui_bt_indicator_refresh(void);
void ui_bt_indicator_refresh_force(void);

/* ui_wifi.c */
void ui_wifi_open(void);
void ui_wifi_status_text(char *b, size_t cap);
void ui_wifi_indicator_create(lv_obj_t *parent);
void ui_wifi_indicator_refresh(void);
void ui_wifi_indicator_refresh_force(void);

/* ui_fav.c */
void ui_fav_open(void);
/** "FAV" button that opens the favourites page. */
lv_obj_t *fav_button(lv_obj_t *parent, int x, int y, int w, int h);

/* ui_net.c: network stream "now playing" page and its tab bar button */
void ui_net_open(void);
void ui_net_indicator_create(lv_obj_t *parent);
void ui_net_indicator_refresh(void);

/* ui_art.c: cover art of the stream that plays, shared by the pages (images follow it until deleted) */
void ui_art_bind(lv_obj_t *img, lv_obj_t *placeholder);
bool ui_art_present(void);
void ui_art_poll(void);

/* ui_media.c: MEDIA tab; ui_cd.c: Audio CD page; ui_files.c: file browser, web radio list; ui_np.c: full screen */
void ui_media_build(lv_obj_t *page);
void ui_media_refresh(void);
void ui_media_fast(void);
bool ui_media_tab_active(void);
void ui_cd_open(void);
void ui_cd_refresh(void);
void ui_cd_fast(void);
void ui_files_open(const char *dir);
/** File browser at dir (its mount is the top; NULL = the card or the USB stick). */
void ui_files_open_at(const char *dir);
/** The play queue: opens the full-screen player, which shows it (ui_np.c). */
void ui_queue_open(void);

/* ---- long lists drawn by one object, only the rows in view (ui_vlist.c) */
typedef struct ui_vlist ui_vlist_t;
struct ui_vlist {
    lv_obj_t *obj, *spacer;
    int n, pressed, row_h;
    const char *empty; /* shown when there are no rows */
    void (*draw_row)(ui_vlist_t *v, int row, lv_layer_t *layer, const lv_area_t *r, bool pressed);
    void (*click)(ui_vlist_t *v, int row);
};
void ui_vlist_create(ui_vlist_t *v, lv_obj_t *parent, int row_h,
                     void (*draw_row)(ui_vlist_t *, int, lv_layer_t *, const lv_area_t *, bool),
                     void (*click)(ui_vlist_t *, int));
void ui_vlist_set_count(ui_vlist_t *v, int n);
int ui_vlist_row_at(const ui_vlist_t *v, int32_t y_screen);
/** Scroll row into view (top = to the top of the list). */
void ui_vlist_show_row(ui_vlist_t *v, int row, bool top, bool anim);
bool ui_vlist_row_visible(const ui_vlist_t *v, int row);
/** Row helpers: text cut with an ellipsis to x1..x2, centred in the row; a filled rectangle. */
void ui_vlist_text(lv_layer_t *layer, const lv_font_t *font, uint32_t col, lv_text_align_t align, int32_t x1,
                   int32_t x2, const lv_area_t *row, const char *txt);
void ui_vlist_fill(lv_layer_t *layer, uint32_t col, int32_t x1, int32_t y1, int32_t x2, int32_t y2, int radius);

/* ---- queue panel of the full-screen player (ui_queue.c) */
lv_obj_t *ui_queue_panel_create(lv_obj_t *parent, int x, int y, int w, int h);
void ui_queue_panel_refresh(void);
void ui_webradio_open(void);
/* the world's radio stations on a map (ui_radiomap.c) */
void ui_radiomap_open(void);
void ui_np_open(void);
/** Full-screen player with view 0 cover, 1 meters, 2 spectrum, 3 disc (-1 = keep); wide 1 = without the queue
 *  (0 with it, -1 keep). */
void ui_np_show(int view_idx, int wide);
void ui_np_fast(void);
/** Output toggles (speaker / PCM5102A / Bluetooth) as a button matrix; refresh with ui_outputs_sync(). */
lv_obj_t *ui_outputs_create(lv_obj_t *parent, int x, int y, int w, int h);
void ui_outputs_sync(lv_obj_t *bm);
/** Small toast at the bottom of the screen. */
void ui_toast(const char *text);
/** Visualiser (ui_media.c): reads the newest output audio, runs the spectrum and the VU meters. false = no memory. */
bool ui_viz_update(void);
const mv_spectrum_t *ui_viz_spectrum(void);
const mv_vu_t *ui_viz_vu(void);
/** A drawn disc (ui_cd.c) that turns by deg per call. */
/* A bar graph drawn by ONE object (ui_media.c), invalidated as one area per update. Many small objects that change
 * every frame (48 bars) overflowed a fixed list in the display adapter's partial-refresh path (180 degree rotation)
 * and crashed the LVGL task on the board. h[] / cap[] are heights in px from the bottom (cap < 0: no peak cap). */
#define UI_BARS_MAX 64
lv_obj_t *ui_bars_create(lv_obj_t *parent, int x, int y, int w, int h, int n, int gap, uint32_t col, uint32_t cap_col);
void ui_bars_update(lv_obj_t *bars, const int16_t *h, const int16_t *cap);
lv_obj_t *ui_disc_create(lv_obj_t *parent, int x, int y, int d);
void ui_disc_turn(lv_obj_t *disc, int deg);

/* ui_atv.c */
void ui_atv_build(lv_obj_t *page);
void ui_atv_refresh(void);
