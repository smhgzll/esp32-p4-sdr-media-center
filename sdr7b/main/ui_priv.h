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

#define SCR_W       BSP_LCD_H_RES
#define TABBAR_H    46
#define PAGE_H      (BSP_LCD_V_RES - TABBAR_H)
#define COL_TEXT    0xDDE6F0
#define COL_DIM     0x8A97A8
#define COL_ACCENT  0x7FE3FF
#define COL_WARN    0xFFC857

void sync_cache(void *buf, size_t bytes);
void set_text_if_changed(lv_obj_t *l, const char *txt);
void sync_slider(lv_obj_t *sl, int v);
lv_obj_t *make_label(lv_obj_t *parent, const lv_font_t *font, int x, int y, const char *txt);
lv_obj_t *make_button(lv_obj_t *parent, int x, int y, int w, int h, const char *txt, lv_event_cb_t cb, void *user);
void button_set_text(lv_obj_t *btn, const char *txt);
lv_obj_t *make_slider(lv_obj_t *parent, int x, int y, int w, int min, int max, int val, lv_event_cb_t cb);
uint16_t *alloc_pixels(int w, int h);
lv_obj_t *make_modal(const char *title);
/** The TV tab is the visible tab. */
bool ui_tv_tab_active(void);

/* ui_perf.c */
void ui_perf_open(void);

/* ui_theme.c: colour themes (0 Blue, 1 Warm, 2 Night (low blue), 3 Red night, 4 Amber); set: LVGL task or under
 * the display lock. Every UI colour goes through these so that a theme can change it. */
#define UI_THEME_COUNT 5
void ui_theme_load(void);
int ui_theme_get(void);
void ui_theme_set(int theme);
const char *ui_theme_name(int theme);
int ui_theme_find(const char *name);
lv_color_t ui_hex(uint32_t rgb);
lv_color_t ui_palette_main(lv_palette_t p);
uint32_t ui_tint_rgb(uint32_t rgb);
uint16_t ui_tint565(uint16_t v);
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

/* ui_atv.c */
void ui_atv_build(lv_obj_t *page);
void ui_atv_refresh(void);
