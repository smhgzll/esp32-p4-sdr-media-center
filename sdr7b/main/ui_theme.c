/*
 * Themes: one semantic colour palette per theme and one look for every widget.
 *
 * Colours: the UI uses tokens (COL_BG, COL_CARD, COL_ACCENT...) through ui_hex(); a theme is a table of colours, so
 * it costs nothing per frame. Other colours (plots, warnings) also pass through ui_hex() / ui_tint565(), which the
 * two night themes use to take the blue out (a colour matrix applied once per colour).
 * Widgets: a child of the LVGL default theme restyles buttons, sliders, switches, lists, tabs... so that pages need
 * no colours of their own: neutral buttons, one accent for what is selected or the main action.
 * Typography: one scale - 14 captions, 16 body and controls, 20 headings, 48 large values; ui_font_* are LVGL's
 * Montserrat with Latin Extended fallbacks (fonts/).
 * Switching a theme rebuilds the UI in place (ui_rebuild, deferred with lv_async_call). Decoded pictures (DAB+
 * slideshow, SSTV, cover art) keep their colours.
 *
 * Palettes: "Nord" (nordtheme, MIT), "Mocha" (Catppuccin, MIT), "Tokyo Night" (folke/tokyonight.nvim, Apache-2.0).
 */
#include <stdint.h>
#include <string.h>
#include <strings.h>

#include "nvs.h"
#include "ui_priv.h"

/* ------------------------------------------------------------------ fonts */

LV_FONT_DECLARE(ui_latin_14);
LV_FONT_DECLARE(ui_latin_16);
LV_FONT_DECLARE(ui_latin_20);
LV_FONT_DECLARE(ui_latin_48);

lv_font_t ui_font_14, ui_font_16, ui_font_20, ui_font_48;

static void fonts_init(void)
{
    static bool done;
    if (done) {
        return;
    }
    done = true;
    ui_font_14 = lv_font_montserrat_14;
    ui_font_14.fallback = &ui_latin_14;
    ui_font_16 = lv_font_montserrat_16;
    ui_font_16.fallback = &ui_latin_16;
    ui_font_20 = lv_font_montserrat_20;
    ui_font_20.fallback = &ui_latin_20;
    ui_font_48 = lv_font_montserrat_48;
    ui_font_48.fallback = &ui_latin_48;
}

/* ------------------------------------------------------------------ palettes */

typedef struct {
    const char *name;
    uint32_t c[UI_C_COUNT];
    int16_t m[3][3]; /* colour matrix in 1/256 (identity, except the night themes) */
    ui_wf_t wf;      /* waterfall colours */
} theme_t;

#define IDENTITY {{256, 0, 0}, {0, 256, 0}, {0, 0, 256}}

/* order: BG, BAR, CARD, CONTROL, PRESSED, BORDER, TEXT, DIM, ACCENT, ON_ACCENT, OK, WARN, BAD,
 *        PLOT_BG, PLOT_GRID, PLOT_TRACE, PLOT_FILL */
/* near-black values chosen to stay neutral in RGB565 (5/6/5 bits turn many dark greys greenish) */
#define GRAPHITE                                                                                                     \
    {0x101014, 0x18181C, 0x18181C, 0x282830, 0x383842, 0x303038, 0xE8E8EC, 0x9094A0, 0xF0A438, 0x181008, 0x48C488,   \
     0xF0C848, 0xF06058, 0x08080A, 0x202026, 0xFFD8A0, 0xC88028}

static const theme_t s_themes[UI_THEME_COUNT] = {
    {"Graphite", GRAPHITE, IDENTITY, UI_WF_CLASSIC},
    {"Nord",
     {0x2E3440, 0x272C36, 0x3B4252, 0x434C5E, 0x4C566A, 0x4C566A, 0xECEFF4, 0xA7B0C0, 0x88C0D0, 0x2E3440, 0xA3BE8C,
      0xEBCB8B, 0xBF616A, 0x272C36, 0x3B4252, 0xE5E9F0, 0x5E81AC},
     IDENTITY, UI_WF_CLASSIC},
    {"Mocha",
     {0x1E1E2E, 0x181825, 0x181825, 0x313244, 0x45475A, 0x313244, 0xCDD6F4, 0x9399B2, 0xCBA6F7, 0x11111B, 0xA6E3A1,
      0xF9E2AF, 0xF38BA8, 0x11111B, 0x26263A, 0xE6DCFA, 0x7E62A8},
     IDENTITY, UI_WF_CLASSIC},
    {"Tokyo Night",
     {0x1A1B26, 0x16161E, 0x16161E, 0x292E42, 0x414868, 0x292E42, 0xC0CAF5, 0x7A83A8, 0x7AA2F7, 0x16161E, 0x9ECE6A,
      0xE0AF68, 0xF7768E, 0x16161E, 0x232534, 0xB4F9F8, 0x3D59A1},
     IDENTITY, UI_WF_CLASSIC},
    {"Night (low blue)", GRAPHITE, {{256, 0, 0}, {0, 192, 0}, {0, 0, 48}}, UI_WF_FIRE},
    {"Red night", GRAPHITE, {{77, 151, 28}, {6, 12, 2}, {0, 0, 0}}, UI_WF_GREY},
};

static volatile uint8_t s_level; /* theme index */

const char *ui_theme_name(int i)
{
    return i >= 0 && i < UI_THEME_COUNT ? s_themes[i].name : "?";
}

int ui_theme_find(const char *name)
{
    if (!strcasecmp(name, "red")) {
        return UI_THEME_RED;
    }
    for (int i = 0; i < UI_THEME_COUNT; i++) {
        if (!strncasecmp(name, s_themes[i].name, strlen(name))) {
            return i;
        }
    }
    return -1;
}

ui_wf_t ui_theme_waterfall(void)
{
    return s_themes[s_level].wf;
}

static inline uint32_t clamp255(int32_t v)
{
    return v < 0 ? 0 : v > 255 ? 255 : (uint32_t)v;
}

uint32_t ui_tint_rgb(uint32_t rgb)
{
    const theme_t *th = &s_themes[s_level < UI_THEME_COUNT ? s_level : 0];
    if ((rgb >> 24) == 1) {
        rgb = th->c[(rgb & 0xFF) % UI_C_COUNT]; /* a token (COL_*) */
    }
    if (th->m[0][0] == 256 && th->m[1][1] == 256 && th->m[2][2] == 256) {
        return rgb & 0xFFFFFFu;
    }
    const int16_t(*m)[3] = th->m;
    const int32_t r = (rgb >> 16) & 0xFF, g = (rgb >> 8) & 0xFF, b = rgb & 0xFF;
    return clamp255((m[0][0] * r + m[0][1] * g + m[0][2] * b) >> 8) << 16 |
           clamp255((m[1][0] * r + m[1][1] * g + m[1][2] * b) >> 8) << 8 |
           clamp255((m[2][0] * r + m[2][1] * g + m[2][2] * b) >> 8);
}

static uint16_t to565(uint32_t o)
{
    return (uint16_t)(((o >> 8) & 0xF800) | ((o >> 5) & 0x07E0) | ((o & 0xFF) >> 3));
}

uint16_t ui_tint565(uint16_t v)
{
    const uint32_t r = (v >> 11) & 31, g = (v >> 5) & 63, b = v & 31;
    return to565(ui_tint_rgb((r << 3 | r >> 2) << 16 | (g << 2 | g >> 4) << 8 | (b << 3 | b >> 2)));
}

uint16_t ui_col565(uint32_t col)
{
    return to565(ui_tint_rgb(col));
}

uint32_t ui_mix_rgb(uint32_t a, uint32_t b, int t256)
{
    const uint32_t x = ui_tint_rgb(a), y = ui_tint_rgb(b);
    uint32_t out = 0;
    for (int s = 0; s < 24; s += 8) {
        const int32_t p = (int32_t)((x >> s) & 0xFF), q = (int32_t)((y >> s) & 0xFF);
        out |= clamp255(p + ((q - p) * t256 >> 8)) << s;
    }
    return out;
}

lv_color_t ui_hex(uint32_t rgb)
{
    return lv_color_hex(ui_tint_rgb(rgb));
}

lv_color_t ui_palette_main(lv_palette_t p)
{
    return lv_color_hex(ui_tint_rgb(lv_color_to_u32(lv_palette_main(p)) & 0xFFFFFFu));
}

/* ------------------------------------------------------------------ widget styles */

enum {
    S_BASE,      /* text colour for anything that draws text */
    S_SCREEN,
    S_PLAIN,     /* tab view, tab bar, pages */
    S_CARD,      /* containers */
    S_BTN,
    S_BTN_PR,
    S_BTN_CK,
    S_BTN_DIS,
    S_TAB,
    S_TAB_CK,
    S_TAB_PR,
    S_SEG,       /* button matrix (segmented control) */
    S_SEG_ITEM,
    S_SEG_CK,
    S_SEG_PR,
    S_TRACK,
    S_FILL,
    S_KNOB,
    S_FIELD,     /* dropdown, text area */
    S_FIELD_FOC,
    S_POPUP,     /* dropdown list */
    S_POPUP_SEL,
    S_LIST,
    S_ROW,
    S_ROW_PR,
    S_ROW_CK,
    S_CAPTION,   /* list headings */
    S_KB,
    S_KEY,
    S_KEY_CK,
    S_MSGBOX,
    S_TABLE_CELL,
    S_CHECK,
    S_CHECK_CK,
    S_CURSOR,
    S_N
};

static lv_style_t s_st[S_N];
static bool s_st_init;

static void box(lv_style_t *s, uint32_t bg, uint32_t border, int bw, int radius)
{
    lv_style_set_bg_color(s, ui_hex(bg));
    lv_style_set_bg_opa(s, LV_OPA_COVER);
    lv_style_set_bg_grad_dir(s, LV_GRAD_DIR_NONE);
    lv_style_set_border_color(s, ui_hex(border));
    lv_style_set_border_width(s, bw);
    lv_style_set_radius(s, radius);
    lv_style_set_shadow_width(s, 0);
    lv_style_set_outline_width(s, 0);
}

static void styles_init(void)
{
    for (int i = 0; i < S_N; i++) {
        if (s_st_init) {
            lv_style_reset(&s_st[i]);
        } else {
            lv_style_init(&s_st[i]);
        }
    }
    s_st_init = true;
    lv_style_t *s;
#define ST(i) (s = &s_st[i])
    ST(S_BASE);
    lv_style_set_text_color(s, ui_hex(COL_TEXT));

    ST(S_SCREEN);
    box(s, COL_BG, COL_BG, 0, 0);
    lv_style_set_text_color(s, ui_hex(COL_TEXT));
    lv_style_set_text_font(s, &ui_font_16);

    ST(S_PLAIN);
    box(s, COL_BG, COL_BG, 0, 0);

    ST(S_CARD);
    box(s, COL_CARD, COL_BORDER, 1, 10);
    lv_style_set_text_color(s, ui_hex(COL_TEXT));

    ST(S_BTN);
    box(s, COL_CONTROL, COL_BORDER, 1, 8);
    lv_style_set_text_color(s, ui_hex(COL_TEXT));
    lv_style_set_pad_hor(s, 10);
    ST(S_BTN_PR);
    lv_style_set_bg_color(s, ui_hex(COL_PRESSED));
    lv_style_set_border_color(s, ui_hex(COL_PRESSED));
    lv_style_set_transform_width(s, 0);
    lv_style_set_transform_height(s, 0);
    lv_style_set_color_filter_opa(s, 0);
    ST(S_BTN_CK);
    lv_style_set_bg_color(s, ui_hex(COL_ACCENT));
    lv_style_set_border_color(s, ui_hex(COL_ACCENT));
    lv_style_set_text_color(s, ui_hex(COL_ON_ACCENT));
    ST(S_BTN_DIS); /* a disabled button looks neutral whatever its role */
    lv_style_set_bg_color(s, ui_hex(COL_CONTROL));
    lv_style_set_border_color(s, ui_hex(COL_BORDER));
    lv_style_set_text_color(s, ui_hex(COL_DIM));
    lv_style_set_bg_opa(s, LV_OPA_50);
    lv_style_set_border_opa(s, LV_OPA_50);
    lv_style_set_text_opa(s, LV_OPA_60);
    lv_style_set_color_filter_opa(s, 0);

    ST(S_TAB);
    box(s, COL_BAR, COL_ACCENT, 0, 0);
    lv_style_set_bg_opa(s, LV_OPA_TRANSP);
    lv_style_set_text_color(s, ui_hex(COL_DIM));
    lv_style_set_pad_hor(s, 2);
    ST(S_TAB_CK);
    lv_style_set_bg_opa(s, LV_OPA_TRANSP);
    lv_style_set_text_color(s, ui_hex(COL_TEXT));
    lv_style_set_border_color(s, ui_hex(COL_ACCENT));
    lv_style_set_border_width(s, 3);
    lv_style_set_border_side(s, LV_BORDER_SIDE_BOTTOM);
    ST(S_TAB_PR);
    lv_style_set_bg_color(s, ui_hex(COL_CONTROL));
    lv_style_set_bg_opa(s, LV_OPA_COVER);

    ST(S_SEG);
    box(s, COL_CARD, COL_BORDER, 1, 10);
    lv_style_set_pad_all(s, 3);
    lv_style_set_pad_gap(s, 3);
    ST(S_SEG_ITEM);
    box(s, COL_CARD, COL_CARD, 0, 7);
    lv_style_set_text_color(s, ui_hex(COL_DIM));
    ST(S_SEG_CK);
    lv_style_set_bg_color(s, ui_hex(COL_ACCENT));
    lv_style_set_text_color(s, ui_hex(COL_ON_ACCENT));
    ST(S_SEG_PR);
    lv_style_set_bg_color(s, ui_hex(COL_PRESSED));

    ST(S_TRACK);
    box(s, COL_PRESSED, COL_PRESSED, 0, LV_RADIUS_CIRCLE);
    ST(S_FILL);
    box(s, COL_ACCENT, COL_ACCENT, 0, LV_RADIUS_CIRCLE);
    ST(S_KNOB);
    box(s, COL_TEXT, COL_TEXT, 0, LV_RADIUS_CIRCLE);

    ST(S_FIELD);
    box(s, COL_CONTROL, COL_BORDER, 1, 8);
    lv_style_set_text_color(s, ui_hex(COL_TEXT));
    ST(S_FIELD_FOC);
    lv_style_set_border_color(s, ui_hex(COL_ACCENT));
    lv_style_set_outline_width(s, 0);
    ST(S_POPUP);
    box(s, COL_CONTROL, COL_BORDER, 1, 8);
    lv_style_set_text_color(s, ui_hex(COL_TEXT));
    lv_style_set_text_line_space(s, 14);
    ST(S_POPUP_SEL);
    lv_style_set_bg_color(s, ui_hex(COL_ACCENT));
    lv_style_set_text_color(s, ui_hex(COL_ON_ACCENT));

    ST(S_LIST);
    box(s, COL_CARD, COL_BORDER, 1, 10);
    lv_style_set_text_color(s, ui_hex(COL_TEXT));
    lv_style_set_pad_all(s, 4);
    lv_style_set_pad_row(s, 2);
    ST(S_ROW);
    box(s, COL_CARD, COL_BORDER, 1, 6);
    lv_style_set_border_side(s, LV_BORDER_SIDE_BOTTOM);
    lv_style_set_text_color(s, ui_hex(COL_TEXT));
    lv_style_set_pad_ver(s, 10);
    lv_style_set_pad_column(s, 12);
    ST(S_ROW_PR);
    lv_style_set_bg_color(s, ui_hex(COL_CONTROL));
    lv_style_set_color_filter_opa(s, 0);
    ST(S_ROW_CK);
    lv_style_set_bg_color(s, ui_hex(COL_PRESSED));
    lv_style_set_border_color(s, ui_hex(COL_ACCENT));
    ST(S_CAPTION);
    box(s, COL_CARD, COL_CARD, 0, 0);
    lv_style_set_text_color(s, ui_hex(COL_DIM));

    ST(S_KB);
    box(s, COL_BAR, COL_BORDER, 1, 10);
    lv_style_set_pad_all(s, 6);
    lv_style_set_pad_gap(s, 5);
    ST(S_KEY);
    box(s, COL_CONTROL, COL_CONTROL, 0, 6);
    lv_style_set_text_color(s, ui_hex(COL_TEXT));
    ST(S_KEY_CK);
    lv_style_set_bg_color(s, ui_hex(COL_PRESSED));
    lv_style_set_text_color(s, ui_hex(COL_TEXT));

    ST(S_MSGBOX);
    box(s, COL_CARD, COL_BORDER, 1, 12);
    lv_style_set_text_color(s, ui_hex(COL_TEXT));
    lv_style_set_bg_opa(s, LV_OPA_COVER);

    ST(S_TABLE_CELL);
    lv_style_set_bg_opa(s, LV_OPA_TRANSP);
    lv_style_set_text_color(s, ui_hex(COL_TEXT));
    lv_style_set_border_color(s, ui_hex(COL_BORDER));
    lv_style_set_border_width(s, 1);
    lv_style_set_border_side(s, LV_BORDER_SIDE_BOTTOM);

    ST(S_CHECK);
    box(s, COL_CONTROL, COL_BORDER, 1, 4);
    ST(S_CHECK_CK);
    lv_style_set_bg_color(s, ui_hex(COL_ACCENT));
    lv_style_set_border_color(s, ui_hex(COL_ACCENT));

    ST(S_CURSOR);
    lv_style_set_border_color(s, ui_hex(COL_ACCENT));
#undef ST
}

static void add(lv_obj_t *o, int style, lv_style_selector_t sel)
{
    lv_obj_add_style(o, &s_st[style], sel);
}

/* the child theme: runs after the default theme for every new object */
static void theme_apply(lv_theme_t *th, lv_obj_t *obj)
{
    LV_UNUSED(th);
    const lv_obj_class_t *cl = lv_obj_get_class(obj);
    lv_obj_t *par = lv_obj_get_parent(obj);
    if (cl == &lv_label_class) {
        return; /* inherits its parent's text colour (button labels: on the accent too) */
    }
    if (cl == &lv_obj_class) {
        if (!par) {
            add(obj, S_SCREEN, 0);
        } else if (lv_obj_check_type(par, &lv_tabview_class) ||
                   (lv_obj_get_parent(par) && lv_obj_check_type(lv_obj_get_parent(par), &lv_tabview_class))) {
            add(obj, S_PLAIN, 0); /* tab bar, content, pages */
            add(obj, S_BASE, 0);
        } else {
            add(obj, S_CARD, 0);
        }
        return;
    }
    if (cl == &lv_tabview_class) {
        add(obj, S_PLAIN, 0);
        return;
    }
    if (cl == &lv_button_class || cl == &lv_msgbox_footer_button_class || cl == &lv_msgbox_header_button_class) {
        lv_obj_t *gp = par ? lv_obj_get_parent(par) : NULL;
        if (gp && lv_obj_check_type(gp, &lv_tabview_class)) {
            add(obj, S_TAB, 0);
            add(obj, S_TAB_CK, LV_STATE_CHECKED);
            add(obj, S_TAB_PR, LV_STATE_PRESSED);
            return;
        }
        add(obj, S_BTN, 0);
        add(obj, S_BTN_PR, LV_STATE_PRESSED);
        add(obj, S_BTN_CK, LV_STATE_CHECKED);
        add(obj, S_BTN_DIS, LV_STATE_DISABLED);
        return;
    }
    if (cl == &lv_buttonmatrix_class) {
        add(obj, S_SEG, 0);
        add(obj, S_SEG_ITEM, LV_PART_ITEMS);
        add(obj, S_SEG_CK, LV_PART_ITEMS | LV_STATE_CHECKED);
        add(obj, S_SEG_PR, LV_PART_ITEMS | LV_STATE_PRESSED);
        add(obj, S_BTN_DIS, LV_PART_ITEMS | LV_STATE_DISABLED);
        return;
    }
    if (cl == &lv_slider_class || cl == &lv_bar_class) {
        add(obj, S_TRACK, LV_PART_MAIN);
        add(obj, S_FILL, LV_PART_INDICATOR);
        if (cl == &lv_slider_class) {
            add(obj, S_KNOB, LV_PART_KNOB);
        }
        return;
    }
    if (cl == &lv_switch_class) {
        add(obj, S_TRACK, LV_PART_MAIN);
        add(obj, S_FILL, LV_PART_INDICATOR | LV_STATE_CHECKED);
        add(obj, S_KNOB, LV_PART_KNOB);
        return;
    }
    if (cl == &lv_dropdown_class) {
        add(obj, S_FIELD, 0);
        add(obj, S_BTN_PR, LV_STATE_PRESSED);
        add(obj, S_BTN_DIS, LV_STATE_DISABLED);
        return;
    }
    if (cl == &lv_dropdownlist_class) {
        add(obj, S_POPUP, 0);
        add(obj, S_POPUP_SEL, LV_PART_SELECTED | LV_STATE_CHECKED);
        add(obj, S_POPUP_SEL, LV_PART_SELECTED | LV_STATE_PRESSED);
        return;
    }
    if (cl == &lv_textarea_class) {
        add(obj, S_FIELD, 0);
        add(obj, S_FIELD_FOC, LV_STATE_FOCUSED);
        add(obj, S_CURSOR, LV_PART_CURSOR | LV_STATE_FOCUSED);
        return;
    }
    if (cl == &lv_list_class) {
        add(obj, S_LIST, 0);
        return;
    }
    if (cl == &lv_list_button_class) {
        add(obj, S_ROW, 0);
        add(obj, S_ROW_PR, LV_STATE_PRESSED);
        add(obj, S_ROW_CK, LV_STATE_CHECKED);
        add(obj, S_BTN_DIS, LV_STATE_DISABLED);
        return;
    }
    if (cl == &lv_list_text_class) {
        add(obj, S_CAPTION, 0);
        return;
    }
    if (cl == &lv_keyboard_class) {
        add(obj, S_KB, 0);
        add(obj, S_KEY, LV_PART_ITEMS);
        add(obj, S_KEY_CK, LV_PART_ITEMS | LV_STATE_CHECKED);
        add(obj, S_KEY_CK, LV_PART_ITEMS | LV_STATE_PRESSED);
        return;
    }
    if (cl == &lv_msgbox_class) {
        add(obj, S_MSGBOX, 0);
        return;
    }
    if (cl == &lv_msgbox_header_class || cl == &lv_msgbox_footer_class || cl == &lv_msgbox_content_class) {
        add(obj, S_BASE, 0);
        return;
    }
    if (cl == &lv_table_class) {
        add(obj, S_LIST, 0);
        add(obj, S_TABLE_CELL, LV_PART_ITEMS);
        return;
    }
    if (cl == &lv_checkbox_class) {
        add(obj, S_BASE, 0);
        add(obj, S_CHECK, LV_PART_INDICATOR);
        add(obj, S_CHECK_CK, LV_PART_INDICATOR | LV_STATE_CHECKED);
        return;
    }
    if (cl == &lv_chart_class) {
        add(obj, S_CARD, 0);
        return;
    }
}

void ui_theme_init(lv_display_t *disp)
{
    static lv_theme_t *s_theme;
    fonts_init();
    styles_init();
    lv_theme_t *base = lv_theme_default_init(disp, ui_hex(COL_ACCENT), ui_hex(COL_ACCENT), true, &ui_font_16);
    if (!s_theme) {
        s_theme = lv_theme_create();
    }
    if (!s_theme) {
        lv_display_set_theme(disp, base);
        return;
    }
    lv_theme_copy(s_theme, base); /* fonts and colours of the base theme */
    lv_theme_set_parent(s_theme, base);
    lv_theme_set_apply_cb(s_theme, theme_apply);
    lv_display_set_theme(disp, s_theme);
    lv_obj_report_style_change(NULL);
}

/* ------------------------------------------------------------------ button roles */

void ui_btn_role(lv_obj_t *b, ui_role_t role)
{
    /* the role is remembered in user flags, so refresh loops may call this every time */
    static const lv_obj_flag_t flag[3] = {LV_OBJ_FLAG_USER_2, LV_OBJ_FLAG_USER_3, LV_OBJ_FLAG_USER_4};
    if (lv_obj_has_flag(b, flag[role])) {
        return;
    }
    lv_obj_remove_flag(b, LV_OBJ_FLAG_USER_2 | LV_OBJ_FLAG_USER_3 | LV_OBJ_FLAG_USER_4);
    lv_obj_add_flag(b, flag[role]);
    lv_obj_remove_local_style_prop(b, LV_STYLE_BG_COLOR, 0);
    lv_obj_remove_local_style_prop(b, LV_STYLE_BORDER_COLOR, 0);
    lv_obj_remove_local_style_prop(b, LV_STYLE_TEXT_COLOR, 0);
    lv_obj_remove_local_style_prop(b, LV_STYLE_BG_COLOR, LV_STATE_PRESSED);
    if (role == UI_ROLE_PRIMARY) {
        lv_obj_set_style_bg_color(b, ui_hex(COL_ACCENT), 0);
        lv_obj_set_style_border_color(b, ui_hex(COL_ACCENT), 0);
        lv_obj_set_style_text_color(b, ui_hex(COL_ON_ACCENT), 0);
        lv_obj_set_style_bg_color(b, ui_hex(ui_mix_rgb(COL_ACCENT, COL_BG, 64)), LV_STATE_PRESSED);
    } else if (role == UI_ROLE_DANGER) {
        lv_obj_set_style_bg_color(b, ui_hex(ui_mix_rgb(COL_CONTROL, COL_BAD, 36)), 0);
        lv_obj_set_style_border_color(b, ui_hex(ui_mix_rgb(COL_BORDER, COL_BAD, 140)), 0);
        lv_obj_set_style_text_color(b, ui_hex(COL_BAD), 0);
    }
}

/* ------------------------------------------------------------------ preference */

void ui_theme_load(void)
{
    nvs_handle_t h;
    uint8_t v = 0, old = 0;
    if (nvs_open("ui", NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_u8(h, "theme2", &v) != ESP_OK && nvs_get_u8(h, "theme", &old) == ESP_OK) {
            /* the older list: Blue, Warm, Night (low blue), Red night, Amber - keep the night choices */
            v = old == 3 ? UI_THEME_RED : old == 2 || old == 4 ? UI_THEME_NIGHT : 0;
        }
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
        nvs_set_u8(h, "theme2", s_level);
        nvs_commit(h);
        nvs_close(h);
    }
    lv_async_call(rebuild_cb, NULL); /* not from inside the event of a widget that the rebuild deletes */
}
