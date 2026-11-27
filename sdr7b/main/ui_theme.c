/*
 * Colour themes. Every colour of the UI goes through ui_hex() / ui_palette_main() (widgets), RGB565() in ui.c /
 * ui_atv.c (spectrum, waterfall palette, radar, the TV grey table) and a child theme that gives every widget the
 * theme's text colour - so a theme costs nothing per frame. A theme is a colour matrix applied once to each colour;
 * switching rebuilds the UI in place (ui_rebuild, deferred with lv_async_call). Decoded pictures (DAB+ slideshow,
 * SSTV) keep their colours.
 */
#include <stdint.h>
#include <string.h>
#include <strings.h>

#include "nvs.h"
#include "ui_priv.h"

/* rows R, G, B of the matrix in 1/256 */
typedef struct {
    const char *name;
    int16_t m[3][3];
} ui_theme_def_t;

static const ui_theme_def_t s_themes[UI_THEME_COUNT] = {
    {"Blue", {{256, 0, 0}, {0, 256, 0}, {0, 0, 256}}},
    {"Warm", {{256, 0, 0}, {0, 224, 0}, {0, 0, 128}}},                    /* blue x 1/2 */
    {"Night (low blue)", {{256, 0, 0}, {0, 192, 0}, {0, 0, 48}}},         /* blue x 0.19 */
    {"Red night", {{77, 151, 28}, {6, 12, 2}, {0, 0, 0}}},                /* brightness in red only */
    {"Amber", {{77, 151, 28}, {50, 98, 18}, {8, 16, 3}}},                 /* brightness in amber */
};

static volatile uint8_t s_level; /* theme index */
static lv_theme_t *s_theme;
static lv_style_t s_text_style;

const char *ui_theme_name(int i)
{
    return i >= 0 && i < UI_THEME_COUNT ? s_themes[i].name : "?";
}

int ui_theme_find(const char *name)
{
    for (int i = 0; i < UI_THEME_COUNT; i++) {
        if (!strncasecmp(name, s_themes[i].name, strlen(name))) {
            return i;
        }
    }
    return -1;
}

static inline uint32_t clamp255(int32_t v)
{
    return v < 0 ? 0 : v > 255 ? 255 : (uint32_t)v;
}

uint32_t ui_tint_rgb(uint32_t rgb)
{
    const uint8_t t = s_level;
    if (!t || t >= UI_THEME_COUNT) {
        return rgb & 0xFFFFFFu;
    }
    const int16_t(*m)[3] = s_themes[t].m;
    const int32_t r = (rgb >> 16) & 0xFF, g = (rgb >> 8) & 0xFF, b = rgb & 0xFF;
    return clamp255((m[0][0] * r + m[0][1] * g + m[0][2] * b) >> 8) << 16 |
           clamp255((m[1][0] * r + m[1][1] * g + m[1][2] * b) >> 8) << 8 |
           clamp255((m[2][0] * r + m[2][1] * g + m[2][2] * b) >> 8);
}

uint16_t ui_tint565(uint16_t v)
{
    if (!s_level) {
        return v;
    }
    const uint32_t r = (v >> 11) & 31, g = (v >> 5) & 63, b = v & 31;
    const uint32_t o = ui_tint_rgb((r << 3 | r >> 2) << 16 | (g << 2 | g >> 4) << 8 | (b << 3 | b >> 2));
    return (uint16_t)(((o >> 8) & 0xF800) | ((o >> 5) & 0x07E0) | ((o & 0xFF) >> 3));
}

lv_color_t ui_hex(uint32_t rgb)
{
    return lv_color_hex(ui_tint_rgb(rgb));
}

lv_color_t ui_palette_main(lv_palette_t p)
{
    return lv_color_hex(ui_tint_rgb(lv_color_to_u32(lv_palette_main(p))));
}

/* child theme: the tinted text colour on every widget (the default theme's white text is the brightest blue) */
static void theme_apply(lv_theme_t *th, lv_obj_t *obj)
{
    LV_UNUSED(th);
    if (s_level) {
        lv_obj_add_style(obj, &s_text_style, 0);
    }
}

void ui_theme_init(lv_display_t *disp)
{
    lv_theme_t *base = lv_theme_default_init(disp, ui_palette_main(LV_PALETTE_BLUE), ui_palette_main(LV_PALETTE_CYAN),
                                             true, &lv_font_montserrat_20);
    if (!s_theme) {
        s_theme = lv_theme_create();
        lv_style_init(&s_text_style);
    }
    if (!s_theme) {
        lv_display_set_theme(disp, base);
        return;
    }
    lv_style_set_text_color(&s_text_style, ui_hex(0xEEEEEE));
    lv_theme_copy(s_theme, base); /* fonts and colours of the base theme */
    lv_theme_set_parent(s_theme, base);
    lv_theme_set_apply_cb(s_theme, theme_apply);
    lv_display_set_theme(disp, s_theme);
}

void ui_theme_load(void)
{
    nvs_handle_t h;
    uint8_t v = 0;
    if (nvs_open("ui", NVS_READONLY, &h) == ESP_OK) {
        nvs_get_u8(h, "theme", &v);
        nvs_close(h);
    }
    s_level = v < UI_THEME_COUNT ? v : 0;
}

int ui_theme_get(void)
{
    return s_level;
}

static void rebuild_cb(void *arg)
{
    LV_UNUSED(arg);
    ui_rebuild();
}

/* LVGL task (or under the display lock) */
void ui_theme_set(int level)
{
    if (level < 0 || level >= UI_THEME_COUNT || level == s_level) {
        return;
    }
    s_level = (uint8_t)level;
    nvs_handle_t h;
    if (nvs_open("ui", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, "theme", s_level);
        nvs_commit(h);
        nvs_close(h);
    }
    lv_async_call(rebuild_cb, NULL); /* not from inside the event of a widget that the rebuild deletes */
}
