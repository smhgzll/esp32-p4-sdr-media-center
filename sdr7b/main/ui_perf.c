/*
 * SDR PERFORMANCE panel (Settings): live stream figures, sample-rate
 * benchmark results, rate mode, adaptive fallback.
 */
#include <stdio.h>
#include <string.h>

#include "ui_priv.h"
#include "esp_heap_caps.h"

#include "radio.h"
#include "sdr_perf.h"
#include "atv_rx.h"

static lv_obj_t *s_modal, *s_info, *s_table, *s_mode_bm, *s_fb_sw, *s_rate_dd;
static lv_timer_t *s_tmr;
static char s_opts[SDRP_NRATES * 28];

/* manual rate list: each rate with its benchmark result, e.g. "3.000  (unstable)" */
static void build_rate_options(const sdrp_status_t *st)
{
    char o[SDRP_NRATES * 28] = "";
    for (int i = 0; i < SDRP_NRATES; i++) {
        const sdrp_result_t *x = &st->res[i];
        const sdrp_class_t c = x->raw >= SDRP_UNSTABLE ? (sdrp_class_t)x->raw
                               : x->dsp != SDRP_UNTESTED ? (sdrp_class_t)x->dsp
                                                         : (sdrp_class_t)x->raw;
        char e[28];
        snprintf(e, sizeof(e), "%.3f%s%s%s%s", sdrp_rates()[i] / 1e6, c != SDRP_UNTESTED ? "  (" : "",
                 c != SDRP_UNTESTED ? sdrp_class_name(c) : "", c != SDRP_UNTESTED ? ")" : "", i + 1 < SDRP_NRATES ? "\n" : "");
        strlcat(o, e, sizeof(o));
    }
    if (strcmp(o, s_opts) != 0) {
        const uint32_t sel = lv_dropdown_get_selected(s_rate_dd);
        memcpy(s_opts, o, sizeof(s_opts));
        lv_dropdown_set_options_static(s_rate_dd, s_opts);
        lv_dropdown_set_selected(s_rate_dd, sel);
    }
}

static void refresh(void)
{
    if (!s_modal) {
        return;
    }
    sdrp_status_t st;
    sdrp_get_status(&st);
    radio_snapshot_t rs;
    radio_get_snapshot(&rs);
    radio_usb_stats_t u;
    radio_get_usb_stats(&u);
    float c0, c1;
    sdrp_core_load(&c0, &c1);
    uint32_t requested = rs.sample_rate;
    if (rs.app == RADIO_APP_ATV) {
        atv_settings_t a;
        atv_rx_get_settings(&a);
        requested = sdrp_atv_rate(a.rate);
    } else if (rs.app == RADIO_APP_BENCH) {
        requested = sdrp_bench_rate();
    }
    char ver[24];
    if (st.verified_rate) {
        snprintf(ver, sizeof(ver), "%.3f MS/s", st.verified_rate / 1e6);
    } else {
        snprintf(ver, sizeof(ver), "none yet");
    }
    char live[48] = "";
    if (st.live_rate && st.live_rate == rs.sample_rate && st.live_delivered_pct > 0.0f) {
        snprintf(live, sizeof(live), ", %.1f %% of the samples arrive", st.live_delivered_pct);
    }
    char buf[640];
    snprintf(buf, sizeof(buf),
             "%s: requested %.3f, programmed %.3f, effective %.3f MS/s%s  -  USB %.2f MB/s\n"
             "USB errors %u, short %u, overruns %u, ring drops %u, app drops %u  -  DSP %.0f%%, CPU0 %.0f%%, CPU1 %.0f%%\n"
             "Free RAM: internal %u kB, PSRAM %u kB  -  mode %s, fallback %s%s\n"
             "Highest verified stable: %s  -  benchmark: %s",
             radio_app_name(rs.app), requested / 1e6, rs.sample_rate / 1e6, rs.effective_sps / 1e6, live,
             rs.effective_sps * 2.0 / 1e6, (unsigned)u.transfer_errors, (unsigned)u.short_transfers,
             (unsigned)u.overruns, (unsigned)u.ring_drops, (unsigned)rs.app_drops, rs.dsp_load * 100.0f, c0 * 100.0f,
             c1 * 100.0f, (unsigned)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024),
             (unsigned)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024), sdrp_mode_name(st.mode),
             st.fallback ? "on" : "off", st.fallback_rate ? " (active: rate capped)" : "", ver, st.state);
    set_text_if_changed(s_info, buf);

    const uint32_t *r = sdrp_rates();
    for (int i = 0; i < SDRP_NRATES; i++) {
        const sdrp_result_t *x = &st.res[i];
        char c[32];
        snprintf(c, sizeof(c), "%.3f%s", r[i] / 1e6, st.running && st.cur_rate == r[i] ? " <" : "");
        lv_table_set_cell_value(s_table, (uint32_t)i + 1, 0, c);
        lv_table_set_cell_value(s_table, (uint32_t)i + 1, 1, sdrp_class_name((sdrp_class_t)x->raw));
        snprintf(c, sizeof(c), "%s%s", sdrp_class_name((sdrp_class_t)x->dsp), x->extended_ok ? " +90s" : "");
        lv_table_set_cell_value(s_table, (uint32_t)i + 1, 2, c);
        if (x->seconds) {
            snprintf(c, sizeof(c), "%.2f %%", x->delivered_pct);
        } else {
            snprintf(c, sizeof(c), "-");
        }
        lv_table_set_cell_value(s_table, (uint32_t)i + 1, 3, c);
        if (x->seconds) {
            snprintf(c, sizeof(c), "%u / %u / %u", (unsigned)x->gaps, (unsigned)x->app_drops, (unsigned)x->overruns);
        } else {
            snprintf(c, sizeof(c), "-");
        }
        lv_table_set_cell_value(s_table, (uint32_t)i + 1, 4, c);
        if (x->dsp_load > 0.0f) {
            snprintf(c, sizeof(c), "%.0f %%", x->dsp_load * 100.0f);
        } else {
            snprintf(c, sizeof(c), "-");
        }
        lv_table_set_cell_value(s_table, (uint32_t)i + 1, 5, c);
    }
    if (!lv_dropdown_is_open(s_rate_dd)) {
        build_rate_options(&st);
    }
    if ((int)lv_buttonmatrix_get_selected_button(s_mode_bm) != (int)st.mode) {
        lv_buttonmatrix_set_button_ctrl(s_mode_bm, (uint32_t)st.mode, LV_BUTTONMATRIX_CTRL_CHECKED);
        lv_buttonmatrix_set_selected_button(s_mode_bm, (uint32_t)st.mode);
    }
    if (st.fallback != lv_obj_has_state(s_fb_sw, LV_STATE_CHECKED)) {
        if (st.fallback) {
            lv_obj_add_state(s_fb_sw, LV_STATE_CHECKED);
        } else {
            lv_obj_remove_state(s_fb_sw, LV_STATE_CHECKED);
        }
    }
}

static void tmr_cb(lv_timer_t *t)
{
    (void)t;
    refresh();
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

static void run_cb(lv_event_t *e)
{
    sdrp_benchmark_start(lv_event_get_user_data(e) != NULL);
}

static void cancel_cb(lv_event_t *e)
{
    (void)e;
    sdrp_benchmark_stop();
}

static void reset_cb(lv_event_t *e)
{
    (void)e;
    sdrp_reset_profile();
}

static void close_cb(lv_event_t *e)
{
    (void)e;
    if (s_modal) {
        lv_obj_delete_async(s_modal);
    }
}

static void mode_cb(lv_event_t *e)
{
    const uint32_t sel = lv_buttonmatrix_get_selected_button(lv_event_get_target(e));
    if (sel < SDRP_MODE_COUNT) {
        sdrp_set_mode((sdrp_mode_t)sel);
    }
}

static void fb_cb(lv_event_t *e)
{
    sdrp_set_fallback(lv_obj_has_state(lv_event_get_target(e), LV_STATE_CHECKED));
}

static void rate_cb(lv_event_t *e)
{
    const uint32_t i = lv_dropdown_get_selected(lv_event_get_target(e));
    if (i < SDRP_NRATES) {
        sdrp_set_manual_rate(sdrp_rates()[i]);
    }
}

void ui_perf_open(void)
{
    if (s_modal) {
        return;
    }
    s_modal = make_modal("SDR performance - sample rate");
    lv_obj_add_event_cb(s_modal, deleted_cb, LV_EVENT_DELETE, NULL);
    s_info = make_label(s_modal, &lv_font_montserrat_14, 8, 44, "");
    lv_obj_set_width(s_info, SCR_W - 16);

    static const char *const cols[6] = {"MS/s", "raw IQ", "with decoder", "delivered", "gaps/drops/ovr", "DSP"};
    static const int widths[6] = {110, 120, 170, 120, 170, 90};
    s_table = lv_table_create(s_modal);
    lv_obj_set_pos(s_table, 8, 130);
    lv_obj_set_size(s_table, 800, 390);
    lv_table_set_column_count(s_table, 6);
    lv_table_set_row_count(s_table, SDRP_NRATES + 1);
    for (int c = 0; c < 6; c++) {
        lv_table_set_column_width(s_table, c, widths[c]);
        lv_table_set_cell_value(s_table, 0, c, cols[c]);
    }
    lv_obj_set_style_text_font(s_table, &lv_font_montserrat_14, LV_PART_ITEMS);
    lv_obj_set_style_pad_ver(s_table, 4, LV_PART_ITEMS);

    const int x = 818, w = SCR_W - x - 8;
    make_button(s_modal, x, 130, w, 44, LV_SYMBOL_PLAY " RUN", run_cb, NULL);
    make_button(s_modal, x, 180, w, 44, "EXTENDED 90 s", run_cb, (void *)1);
    make_button(s_modal, x, 230, w, 44, LV_SYMBOL_STOP " CANCEL", cancel_cb, NULL);
    static const char *modes[] = {"STD", "PERF", "MAN", ""};
    s_mode_bm = lv_buttonmatrix_create(s_modal);
    lv_buttonmatrix_set_map(s_mode_bm, modes);
    lv_buttonmatrix_set_button_ctrl_all(s_mode_bm, LV_BUTTONMATRIX_CTRL_CHECKABLE);
    lv_buttonmatrix_set_one_checked(s_mode_bm, true);
    lv_obj_set_pos(s_mode_bm, x, 284);
    lv_obj_set_size(s_mode_bm, w, 50);
    lv_obj_set_style_text_font(s_mode_bm, &lv_font_montserrat_14, 0);
    lv_obj_set_style_pad_all(s_mode_bm, 3, 0);
    lv_obj_add_event_cb(s_mode_bm, mode_cb, LV_EVENT_VALUE_CHANGED, NULL);
    s_rate_dd = lv_dropdown_create(s_modal);
    s_opts[0] = 0;
    {
        static sdrp_status_t st0;
        sdrp_get_status(&st0);
        build_rate_options(&st0);
        int sel = 5;
        for (int i = 0; i < SDRP_NRATES; i++) {
            if (sdrp_rates()[i] == (st0.mode == SDRP_MANUAL && st0.manual_rate ? st0.manual_rate : SDRP_STANDARD_RATE)) {
                sel = i;
            }
        }
        lv_dropdown_set_selected(s_rate_dd, (uint32_t)sel);
    }
    lv_obj_set_pos(s_rate_dd, x, 342);
    lv_obj_set_width(s_rate_dd, w);
    lv_obj_add_event_cb(s_rate_dd, rate_cb, LV_EVENT_VALUE_CHANGED, NULL);
    s_fb_sw = lv_switch_create(s_modal);
    lv_obj_set_pos(s_fb_sw, x, 398);
    lv_obj_add_event_cb(s_fb_sw, fb_cb, LV_EVENT_VALUE_CHANGED, NULL);
    make_label(s_modal, &lv_font_montserrat_14, x + 60, 402, "fallback");
    make_button(s_modal, x, 440, w, 40, "RESET PROFILE", reset_cb, NULL);
    make_button(s_modal, x, 490, w, 40, LV_SYMBOL_CLOSE " CLOSE", close_cb, NULL);
    lv_obj_t *note = make_label(s_modal, &lv_font_montserrat_14, 8, 530,
                                "Benchmark: every rate with raw IQ, then with the TV decoder on the TV channel; STD = TV "
                                "panel rate, PERF = verified, MAN = list.");
    lv_obj_set_style_text_color(note, ui_hex(COL_DIM), 0);
    s_tmr = lv_timer_create(tmr_cb, 500, NULL);
    refresh();
}
