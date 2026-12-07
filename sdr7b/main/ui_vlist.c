/*
 * Long lists drawn by ONE object that paints only the rows in view (queue, CD tracks, radio stations).
 * A widget per row took seconds to build for a 2000-file queue and slowed every scroll; this builds nothing per row.
 * Rows have a fixed height; an empty child of the full height gives LVGL the scroll range, so scrolling, momentum
 * and the scroll bar are LVGL's own. LVGL task only.
 */
#include <stdio.h>
#include <string.h>

#include "ui_priv.h"

/* Copy src, cut with an ellipsis to fit maxw pixels (one pass over the glyph widths). */
static void fit_text(const lv_font_t *font, const char *src, int32_t maxw, char *out, size_t cap)
{
    const int32_t ell = lv_font_get_glyph_width(font, 0x2026, 0);
    int32_t w = 0;
    size_t i = 0, cut = 0;
    bool over = false;
    while (src[i]) {
        size_t j = i + 1;
        while (src[j] && ((uint8_t)src[j] & 0xC0) == 0x80) {
            j++;
        }
        uint32_t c = (uint8_t)src[i];
        if (c >= 0xC0) { /* UTF-8 lead byte */
            const size_t len = j - i;
            c &= len == 2 ? 0x1F : len == 3 ? 0x0F : 0x07;
            for (size_t k = i + 1; k < j; k++) {
                c = c << 6 | ((uint8_t)src[k] & 0x3F);
            }
        }
        w += lv_font_get_glyph_width(font, c, 0);
        if (w + ell <= maxw) {
            cut = j;
        }
        if (w > maxw) {
            over = true;
            break;
        }
        i = j;
    }
    if (!over) {
        snprintf(out, cap, "%s", src);
        return;
    }
    while (cut > 0 && src[cut - 1] == ' ') {
        cut--;
    }
    if (cut + 4 > cap) {
        cut = cap - 4;
    }
    memcpy(out, src, cut);
    memcpy(out + cut, "\xE2\x80\xA6", 4);
}

void ui_vlist_text(lv_layer_t *layer, const lv_font_t *font, uint32_t col, lv_text_align_t align, int32_t x1,
                   int32_t x2, const lv_area_t *row, const char *txt)
{
    if (!txt || !txt[0] || x2 <= x1) {
        return;
    }
    char buf[200];
    fit_text(font, txt, x2 - x1 + 1, buf, sizeof(buf));
    lv_draw_label_dsc_t d;
    lv_draw_label_dsc_init(&d);
    d.font = font;
    d.color = ui_hex(col);
    d.text = buf;
    d.text_local = 1;
    d.align = align;
    const int32_t lh = lv_font_get_line_height(font);
    lv_area_t a = {x1, row->y1 + (lv_area_get_height(row) - lh) / 2, x2, 0};
    a.y2 = a.y1 + lh - 1;
    lv_draw_label(layer, &d, &a);
}

void ui_vlist_fill(lv_layer_t *layer, uint32_t col, int32_t x1, int32_t y1, int32_t x2, int32_t y2, int radius)
{
    lv_draw_rect_dsc_t d;
    lv_draw_rect_dsc_init(&d);
    d.bg_color = ui_hex(col);
    d.bg_opa = LV_OPA_COVER;
    d.radius = radius;
    const lv_area_t a = {x1, y1, x2, y2};
    lv_draw_rect(layer, &d, &a);
}

int ui_vlist_row_at(const ui_vlist_t *v, int32_t y_screen)
{
    lv_area_t a;
    lv_obj_get_coords(v->obj, &a);
    const int32_t y = y_screen - a.y1 + lv_obj_get_scroll_y(v->obj);
    if (y < 0) {
        return -1;
    }
    const int r = (int)(y / v->row_h);
    return r < v->n ? r : -1;
}

static void invalidate_row(ui_vlist_t *v, int row)
{
    if (row < 0 || row >= v->n) {
        return;
    }
    lv_area_t a;
    lv_obj_get_coords(v->obj, &a);
    a.y1 = a.y1 - lv_obj_get_scroll_y(v->obj) + row * v->row_h;
    a.y2 = a.y1 + v->row_h - 1;
    lv_obj_invalidate_area(v->obj, &a);
}

static void event_cb(lv_event_t *e)
{
    ui_vlist_t *v = lv_event_get_user_data(e);
    const lv_event_code_t code = lv_event_get_code(e);
    if (code == LV_EVENT_DRAW_MAIN) {
        lv_layer_t *layer = lv_event_get_layer(e);
        lv_area_t a;
        lv_obj_get_coords(v->obj, &a);
        const int32_t sy = lv_obj_get_scroll_y(v->obj);
        for (int row = sy > 0 ? (int)(sy / v->row_h) : 0; row < v->n; row++) {
            lv_area_t r = {a.x1, a.y1 - sy + row * v->row_h, a.x2, 0};
            if (r.y1 > a.y2) {
                break;
            }
            r.y2 = r.y1 + v->row_h - 1;
            v->draw_row(v, row, layer, &r, row == v->pressed);
        }
        if (v->n == 0 && v->empty && v->empty[0]) {
            const lv_area_t r = {a.x1, a.y1 + 8, a.x2, a.y1 + 8 + v->row_h - 1};
            ui_vlist_text(layer, &ui_font_16, COL_DIM, LV_TEXT_ALIGN_CENTER, a.x1 + 16, a.x2 - 16, &r, v->empty);
        }
    } else if (code == LV_EVENT_PRESSED) {
        lv_point_t p;
        lv_indev_get_point(lv_indev_active(), &p);
        invalidate_row(v, v->pressed);
        v->pressed = ui_vlist_row_at(v, p.y);
        invalidate_row(v, v->pressed);
    } else if (code == LV_EVENT_RELEASED || code == LV_EVENT_PRESS_LOST || code == LV_EVENT_SCROLL_BEGIN) {
        invalidate_row(v, v->pressed);
        v->pressed = -1;
    } else if (code == LV_EVENT_CLICKED) {
        lv_point_t p;
        lv_indev_get_point(lv_indev_active(), &p);
        const int row = ui_vlist_row_at(v, p.y);
        if (row >= 0 && v->click) {
            v->click(v, row);
        }
    }
}

void ui_vlist_create(ui_vlist_t *v, lv_obj_t *parent, int row_h,
                     void (*draw_row)(ui_vlist_t *, int, lv_layer_t *, const lv_area_t *, bool),
                     void (*click)(ui_vlist_t *, int))
{
    v->obj = lv_obj_create(parent);
    lv_obj_set_style_pad_all(v->obj, 0, 0);
    lv_obj_set_style_border_width(v->obj, 0, 0);
    lv_obj_set_style_radius(v->obj, 10, 0);
    lv_obj_set_style_bg_color(v->obj, ui_hex(COL_CARD), 0);
    lv_obj_set_style_bg_opa(v->obj, LV_OPA_COVER, 0);
    lv_obj_set_scroll_dir(v->obj, LV_DIR_VER);
    lv_obj_add_event_cb(v->obj, event_cb, LV_EVENT_ALL, v);
    v->spacer = lv_obj_create(v->obj);
    lv_obj_remove_style_all(v->spacer);
    lv_obj_remove_flag(v->spacer, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_size(v->spacer, 1, 1);
    v->row_h = row_h;
    v->draw_row = draw_row;
    v->click = click;
    v->n = 0;
    v->pressed = -1;
    v->empty = NULL;
}

void ui_vlist_set_count(ui_vlist_t *v, int n)
{
    v->n = n;
    v->pressed = -1;
    lv_obj_set_height(v->spacer, n > 0 ? n * v->row_h : 1);
    lv_obj_invalidate(v->obj);
}

void ui_vlist_show_row(ui_vlist_t *v, int row, bool top, bool anim)
{
    if (row < 0 || row >= v->n) {
        return;
    }
    lv_obj_update_layout(v->obj);
    const int32_t sy = lv_obj_get_scroll_y(v->obj), h = lv_obj_get_height(v->obj);
    const int32_t y = row * v->row_h;
    if (!top && y >= sy && y + v->row_h <= sy + h) {
        return; /* already in view */
    }
    lv_obj_scroll_to_y(v->obj, top ? y : (y - 2 * v->row_h > 0 ? y - 2 * v->row_h : 0), anim ? LV_ANIM_ON : LV_ANIM_OFF);
}

bool ui_vlist_row_visible(const ui_vlist_t *v, int row)
{
    const int32_t sy = lv_obj_get_scroll_y(v->obj), h = lv_obj_get_height(v->obj);
    return row >= 0 && row * v->row_h + v->row_h > sy && row * v->row_h < sy + h;
}
