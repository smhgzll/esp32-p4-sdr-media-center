/*
 * Equaliser page (Settings > Audio output > EQ): 10 band sliders, preamp, presets, limiter and the response curve.
 * Every change goes to the audio path at once (audio_out_eq_set); it is stored in NVS when a slider is released or
 * a switch / preset changes. LVGL task only.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "ui_priv.h"

#include "audio_eq.h"
#include "audio_out.h"

#define CURVE_PTS 64
#define FS 48000

static lv_obj_t *s_modal, *s_en_sw, *s_auto_sw, *s_lim_sw, *s_preset_dd, *s_chart, *s_info;
static lv_obj_t *s_sl[AEQ_BANDS + 1], *s_val[AEQ_BANDS + 1]; /* [0] = preamp */
static lv_chart_series_t *s_ser;
static lv_timer_t *s_tmr;
static aeq_settings_t s_s;
static float s_freqs[CURVE_PTS];
static char s_preset_opts[512];

static void update_curve(void)
{
    float db[CURVE_PTS];
    aeq_curve(&s_s, FS, s_freqs, db, CURVE_PTS);
    const float pre = aeq_preamp_db(&s_s, FS);
    for (int i = 0; i < CURVE_PTS; i++) {
        const float v = s_s.enabled ? db[i] + pre : 0.0f;
        lv_chart_set_value_by_id(s_chart, s_ser, (uint32_t)i, (int32_t)(v * 10.0f));
    }
    lv_chart_refresh(s_chart);
}

static void update_labels(void)
{
    char b[24];
    const float pre = aeq_preamp_db(&s_s, FS);
    snprintf(b, sizeof(b), "%+.1f", pre);
    set_text_if_changed(s_val[0], b);
    for (int i = 0; i < AEQ_BANDS; i++) {
        snprintf(b, sizeof(b), "%+.1f", s_s.gain_db[i]);
        set_text_if_changed(s_val[i + 1], b);
    }
    if (s_s.auto_preamp) {
        lv_obj_add_state(s_sl[0], LV_STATE_DISABLED);
        sync_slider(s_sl[0], (int)(pre * 2.0f));
    } else {
        lv_obj_remove_state(s_sl[0], LV_STATE_DISABLED);
    }
}

static void info_refresh(void)
{
    char b[200];
    snprintf(b, sizeof(b), "Preamp %+.1f dB (%s)  -  limiter %s, %lu limited blocks  -  curve = net gain  -  all sources, all outputs",
             aeq_preamp_db(&s_s, FS), s_s.auto_preamp ? "auto" : "manual", s_s.limiter ? "on" : "off",
             (unsigned long)audio_out_eq_limiter_events());
    set_text_if_changed(s_info, b);
}

static void apply(bool save)
{
    audio_out_eq_set(&s_s, save);
    update_labels();
    update_curve();
    info_refresh();
}

static void sync_widgets(void)
{
    sync_slider(s_sl[0], (int)(s_s.preamp_db * 2.0f));
    for (int i = 0; i < AEQ_BANDS; i++) {
        sync_slider(s_sl[i + 1], (int)(s_s.gain_db[i] * 2.0f));
    }
    lv_dropdown_set_selected(s_preset_dd, s_s.preset >= 0 ? (uint32_t)s_s.preset : (uint32_t)aeq_preset_count);
    if (s_s.enabled) {
        lv_obj_add_state(s_en_sw, LV_STATE_CHECKED);
    } else {
        lv_obj_remove_state(s_en_sw, LV_STATE_CHECKED);
    }
    if (s_s.auto_preamp) {
        lv_obj_add_state(s_auto_sw, LV_STATE_CHECKED);
    } else {
        lv_obj_remove_state(s_auto_sw, LV_STATE_CHECKED);
    }
    if (s_s.limiter) {
        lv_obj_add_state(s_lim_sw, LV_STATE_CHECKED);
    } else {
        lv_obj_remove_state(s_lim_sw, LV_STATE_CHECKED);
    }
}

static void slider_cb(lv_event_t *e)
{
    const int i = (int)(intptr_t)lv_event_get_user_data(e);
    const lv_event_code_t code = lv_event_get_code(e);
    const float v = (float)lv_slider_get_value(lv_event_get_target(e)) / 2.0f;
    if (i == 0) {
        s_s.preamp_db = v;
    } else {
        s_s.gain_db[i - 1] = v;
        if (s_s.preset >= 0) {
            s_s.preset = -1;
            lv_dropdown_set_selected(s_preset_dd, (uint32_t)aeq_preset_count);
        }
        if (!s_s.enabled) { /* moving a slider means: I want the EQ */
            s_s.enabled = true;
            lv_obj_add_state(s_en_sw, LV_STATE_CHECKED);
        }
    }
    apply(code == LV_EVENT_RELEASED);
}

static void sw_cb(lv_event_t *e)
{
    lv_obj_t *t = lv_event_get_target(e);
    const bool on = lv_obj_has_state(t, LV_STATE_CHECKED);
    if (t == s_en_sw) {
        s_s.enabled = on;
    } else if (t == s_auto_sw) {
        s_s.auto_preamp = on;
        if (!on) {
            s_s.preamp_db = aeq_auto_preamp_db(&s_s, FS); /* start the manual preamp where auto was */
            sync_slider(s_sl[0], (int)(s_s.preamp_db * 2.0f));
        }
    } else if (t == s_lim_sw) {
        s_s.limiter = on;
    }
    apply(true);
}

static void preset_cb(lv_event_t *e)
{
    const uint32_t sel = lv_dropdown_get_selected(lv_event_get_target(e));
    if ((int)sel < aeq_preset_count) {
        aeq_apply_preset(&s_s, (int)sel);
        s_s.enabled = true;
        sync_widgets();
        apply(true);
    }
}

static void reset_cb(lv_event_t *e)
{
    (void)e;
    const bool on = s_s.enabled;
    aeq_default(&s_s);
    s_s.enabled = on;
    sync_widgets();
    apply(true);
}

static void close_cb(lv_event_t *e)
{
    (void)e;
    if (s_modal) {
        lv_obj_delete_async(s_modal);
    }
}

static void tmr_cb(lv_timer_t *t)
{
    (void)t;
    info_refresh();
}

static void deleted_cb(lv_event_t *e)
{
    (void)e;
    if (s_tmr) {
        lv_timer_delete(s_tmr);
        s_tmr = NULL;
    }
    s_modal = NULL;
}

static lv_obj_t *labeled_switch(lv_obj_t *p, int x, int y, const char *txt)
{
    lv_obj_t *l = make_label(p, &lv_font_montserrat_16, x, y + 4, txt);
    (void)l;
    lv_obj_t *sw = lv_switch_create(p);
    lv_obj_set_pos(sw, x + (int)strlen(txt) * 9 + 12, y);
    lv_obj_add_event_cb(sw, sw_cb, LV_EVENT_VALUE_CHANGED, NULL);
    return sw;
}

void ui_eq_open(void)
{
    if (s_modal) {
        return;
    }
    audio_out_eq_get(&s_s);
    for (int i = 0; i < CURVE_PTS; i++) {
        s_freqs[i] = 20.0f * powf(1000.0f, (float)i / (CURVE_PTS - 1)); /* 20 Hz .. 20 kHz, log */
    }
    s_modal = make_modal("Equaliser - every source, every output");
    lv_obj_set_style_bg_opa(s_modal, LV_OPA_COVER, 0); /* opaque: it can open over the Bluetooth page */
    lv_obj_set_style_bg_color(s_modal, ui_hex(0x0A0F18), 0);
    lv_obj_add_event_cb(s_modal, deleted_cb, LV_EVENT_DELETE, NULL);

    s_en_sw = labeled_switch(s_modal, 12, 50, "EQ");
    s_preset_opts[0] = '\0';
    for (int i = 0; i < aeq_preset_count; i++) {
        strlcat(s_preset_opts, aeq_presets[i].name, sizeof(s_preset_opts));
        strlcat(s_preset_opts, "\n", sizeof(s_preset_opts));
    }
    strlcat(s_preset_opts, "Custom", sizeof(s_preset_opts));
    s_preset_dd = lv_dropdown_create(s_modal);
    lv_dropdown_set_options_static(s_preset_dd, s_preset_opts);
    lv_obj_set_pos(s_preset_dd, 120, 44);
    lv_obj_set_width(s_preset_dd, 270);
    lv_obj_add_event_cb(s_preset_dd, preset_cb, LV_EVENT_VALUE_CHANGED, NULL);
    s_auto_sw = labeled_switch(s_modal, 410, 50, "Auto preamp");
    s_lim_sw = labeled_switch(s_modal, 610, 50, "Limiter");
    make_button(s_modal, 772, 42, 110, 44, LV_SYMBOL_REFRESH " FLAT", reset_cb, NULL);
    make_button(s_modal, 890, 42, 122, 44, LV_SYMBOL_CLOSE " CLOSE", close_cb, NULL);

    /* response curve: +-15 dB, 20 Hz .. 20 kHz */
    s_chart = lv_chart_create(s_modal);
    lv_obj_set_pos(s_chart, 12, 98);
    lv_obj_set_size(s_chart, SCR_W - 24, 150);
    lv_chart_set_type(s_chart, LV_CHART_TYPE_LINE);
    lv_chart_set_point_count(s_chart, CURVE_PTS);
    lv_chart_set_axis_range(s_chart, LV_CHART_AXIS_PRIMARY_Y, -150, 150);
    lv_chart_set_div_line_count(s_chart, 7, 11);
    lv_obj_set_style_size(s_chart, 0, 0, LV_PART_INDICATOR);
    lv_obj_set_style_line_width(s_chart, 3, LV_PART_ITEMS);
    s_ser = lv_chart_add_series(s_chart, ui_hex(COL_ACCENT), LV_CHART_AXIS_PRIMARY_Y);
    lv_obj_t *ax = make_label(s_modal, &lv_font_montserrat_14, 16, 100, "+15 dB");
    lv_obj_set_style_text_color(ax, ui_hex(COL_DIM), 0);
    ax = make_label(s_modal, &lv_font_montserrat_14, 16, 228, "-15 dB");
    lv_obj_set_style_text_color(ax, ui_hex(COL_DIM), 0);

    /* sliders: preamp + 10 bands, half-dB steps */
    static const char *names[AEQ_BANDS + 1] = {"PRE", "31", "62", "125", "250", "500", "1k", "2k", "4k", "8k", "16k"};
    const int colw = (SCR_W - 24) / (AEQ_BANDS + 1);
    for (int i = 0; i <= AEQ_BANDS; i++) {
        const int cx = 12 + i * colw + colw / 2;
        s_val[i] = make_label(s_modal, &lv_font_montserrat_14, cx - 20, 258, "");
        lv_obj_set_width(s_val[i], 40);
        lv_obj_set_style_text_align(s_val[i], LV_TEXT_ALIGN_CENTER, 0);
        s_sl[i] = lv_slider_create(s_modal);
        lv_obj_set_size(s_sl[i], 22, 232);
        lv_obj_set_pos(s_sl[i], cx - 11, 282);
        if (i == 0) {
            lv_slider_set_range(s_sl[i], (int32_t)(AEQ_PREAMP_MIN * 2), (int32_t)(AEQ_PREAMP_MAX * 2));
        } else {
            lv_slider_set_range(s_sl[i], (int32_t)(-AEQ_GAIN_MAX * 2), (int32_t)(AEQ_GAIN_MAX * 2));
        }
        lv_obj_add_event_cb(s_sl[i], slider_cb, LV_EVENT_VALUE_CHANGED, (void *)(intptr_t)i);
        lv_obj_add_event_cb(s_sl[i], slider_cb, LV_EVENT_RELEASED, (void *)(intptr_t)i);
        lv_obj_t *n = make_label(s_modal, &lv_font_montserrat_16, cx - 24, 524, names[i]);
        lv_obj_set_width(n, 48);
        lv_obj_set_style_text_align(n, LV_TEXT_ALIGN_CENTER, 0);
        if (i == 0) {
            lv_obj_set_style_text_color(n, ui_hex(COL_DIM), 0);
        }
    }
    s_info = make_label(s_modal, &lv_font_montserrat_14, 12, 560, "");
    lv_obj_set_width(s_info, SCR_W - 24);
    lv_label_set_long_mode(s_info, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_style_text_color(s_info, ui_hex(COL_DIM), 0);

    sync_widgets();
    update_labels();
    update_curve();
    info_refresh();
    s_tmr = lv_timer_create(tmr_cb, 1000, NULL);
}
