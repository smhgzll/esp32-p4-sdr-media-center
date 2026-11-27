/*
 * Bluetooth audio pages (Settings > BLUETOOTH) and the Bluetooth indicator on the tab bar.
 *
 * Everything here only queues requests to the Bluetooth manager and shows its status snapshots: scans and
 * connections run on the manager's task, the UI never waits for them. LVGL task only.
 */
#include <stdio.h>
#include <string.h>

#include "ui_priv.h"

#include "audio_out.h"
#include "audio_route.h"
#include "bt_firmware.h"
#include "bt_manager.h"

#define COL_OK 0x6BE675
#define COL_BAD 0xFF6B4A
#define COL_BLUE 0x4A9DFF

static lv_obj_t *s_modal, *s_en_sw, *s_mode_bm, *s_rc_sw, *s_status, *s_list, *s_conn, *s_vol_sl, *s_vol_lbl,
    *s_fb_dd, *s_btn_scan, *s_btn_conn, *s_btn_disc, *s_btn_forget;
static lv_timer_t *s_tmr;
static int s_sel = -1;
static uint32_t s_list_gen = 0xFFFFFFFF;
static bt_status_t s_st;
static bt_device_t s_devs[BT_MAX_DEVICES];
static int s_ndevs;
static int s_pending_mode = -1, s_pending_connect = -1;

/* firmware page */
static lv_obj_t *s_fw, *s_fw_info, *s_fw_install, *s_fw_diag;
static lv_timer_t *s_fw_tmr;

static lv_obj_t *s_ind; /* tab bar indicator */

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

typedef void (*confirm_fn)(void);
static confirm_fn s_confirm_fn;

static void confirm_cb(lv_event_t *e)
{
    lv_obj_t *mb = lv_event_get_user_data(e);
    const bool yes = lv_obj_get_user_data(lv_event_get_target(e)) != NULL;
    if (yes && s_confirm_fn) {
        s_confirm_fn();
    }
    s_confirm_fn = NULL;
    lv_msgbox_close(mb);
}

static void ask(const char *title, const char *text, const char *yes, confirm_fn fn)
{
    s_confirm_fn = fn;
    lv_obj_t *mb = lv_msgbox_create(NULL);
    lv_msgbox_add_title(mb, title);
    lv_msgbox_add_text(mb, text);
    lv_obj_t *b1 = lv_msgbox_add_footer_button(mb, yes);
    lv_obj_set_user_data(b1, (void *)1);
    lv_obj_add_event_cb(b1, confirm_cb, LV_EVENT_CLICKED, mb);
    lv_obj_t *b2 = lv_msgbox_add_footer_button(mb, "Cancel");
    lv_obj_set_user_data(b2, NULL);
    lv_obj_add_event_cb(b2, confirm_cb, LV_EVENT_CLICKED, mb);
    lv_obj_set_width(mb, 640);
}

static void caps_text(const bt_device_t *d, char *b, size_t cap)
{
    const uint8_t c = d->caps;
    if (c & BT_CAP_LE_AUDIO) {
        snprintf(b, cap, "LE Audio");
    } else if (c & BT_CAP_CLASSIC_AUDIO) {
        snprintf(b, cap, "Classic A2DP");
    } else if (c & BT_CAP_HID) {
        snprintf(b, cap, "HID (not supported yet)");
    } else if (c & BT_CAP_AUDIO_HINT) {
        snprintf(b, cap, "BLE, no LE Audio - try Classic");
    } else {
        snprintf(b, cap, d->transport == BT_MODE_CLASSIC ? "Classic, not audio" : "BLE device, unknown");
    }
}

/* ------------------------------------------------------------------ main page */

static void dev_cb(lv_event_t *e)
{
    s_sel = (int)(intptr_t)lv_event_get_user_data(e);
    for (uint32_t i = 0; i < lv_obj_get_child_count(s_list); i++) {
        lv_obj_t *c = lv_obj_get_child(s_list, (int32_t)i);
        set_checked(c, (int)(intptr_t)lv_obj_get_user_data(c) == s_sel);
    }
}

static void rebuild_list(void)
{
    s_ndevs = bt_manager_get_devices(s_devs, BT_MAX_DEVICES);
    lv_obj_clean(s_list);
    if (s_sel >= s_ndevs) {
        s_sel = -1;
    }
    if (s_ndevs == 0) {
        lv_list_add_text(s_list, s_st.mode == BT_MODE_STANDARD ? "Choose LE AUDIO or CLASSIC AUDIO, then SCAN"
                                                               : "No devices yet - put yours in pairing mode, SCAN");
        return;
    }
    for (int i = 0; i < s_ndevs; i++) {
        const bt_device_t *d = &s_devs[i];
        char caps[40], line[128], rssi[16] = "";
        caps_text(d, caps, sizeof(caps));
        if (d->rssi) {
            snprintf(rssi, sizeof(rssi), "  %d dBm", d->rssi);
        }
        snprintf(line, sizeof(line), "%s%s\n%s%s%s", d->name, d->connected ? "   " LV_SYMBOL_OK " connected" : "",
                 caps, rssi, d->bonded ? "  -  saved" : "");
        lv_obj_t *b = lv_list_add_button(s_list, d->usable ? LV_SYMBOL_AUDIO : LV_SYMBOL_CLOSE, line);
        lv_obj_set_user_data(b, (void *)(intptr_t)i);
        lv_obj_add_flag(b, LV_OBJ_FLAG_CHECKABLE);
        lv_obj_remove_flag(b, LV_OBJ_FLAG_CLICK_FOCUSABLE);
        lv_obj_add_event_cb(b, dev_cb, LV_EVENT_CLICKED, (void *)(intptr_t)i);
        lv_obj_set_style_text_font(b, &lv_font_montserrat_16, 0);
        lv_obj_set_style_text_color(b, ui_hex(d->usable ? COL_TEXT : COL_DIM), 0);
        set_checked(b, i == s_sel);
    }
}

static void refresh(void)
{
    if (!s_modal) {
        return;
    }
    bt_manager_get_status(&s_st);
    if (s_st.list_gen != s_list_gen) {
        s_list_gen = s_st.list_gen;
        rebuild_list();
    }
    set_checked(s_en_sw, s_st.enabled);
    set_checked(s_rc_sw, s_st.auto_reconnect);
    if (!lv_buttonmatrix_has_button_ctrl(s_mode_bm, (uint32_t)s_st.mode, LV_BUTTONMATRIX_CTRL_CHECKED)) {
        lv_buttonmatrix_set_button_ctrl(s_mode_bm, (uint32_t)s_st.mode, LV_BUTTONMATRIX_CTRL_CHECKED);
    }
    const bool on = s_st.enabled && s_st.state != BT_ST_DISABLED;
    const bool busy = bt_state_busy(s_st.state);
    set_enabled(s_btn_scan, on && !busy && s_st.mode != BT_MODE_STANDARD);
    set_enabled(s_btn_conn, on && !busy && s_sel >= 0);
    set_enabled(s_btn_disc, on && (bt_state_linked(s_st.state) || s_st.state == BT_ST_RECONNECTING));
    set_enabled(s_btn_forget, on && !busy && s_sel >= 0 && s_sel < s_ndevs && s_devs[s_sel].bonded);
    if (lv_slider_get_value(s_vol_sl) != s_st.volume && !lv_obj_has_state(s_vol_sl, LV_STATE_PRESSED)) {
        lv_slider_set_value(s_vol_sl, s_st.volume, LV_ANIM_OFF);
    }
    char b[640];
    snprintf(b, sizeof(b), "%d %%", s_st.volume);
    set_text_if_changed(s_vol_lbl, b);
    if (!lv_dropdown_is_open(s_fb_dd) && lv_dropdown_get_selected(s_fb_dd) != (uint32_t)audio_out_get_fallback()) {
        lv_dropdown_set_selected(s_fb_dd, (uint32_t)audio_out_get_fallback());
    }

    char outs[48];
    audio_outputs_text(audio_out_get_active_outputs(), outs, sizeof(outs));
    snprintf(b, sizeof(b),
             "State: %s   -   C6 link %s, C6 firmware %s   -   LE Audio %s, Classic %s%s\n"
             "Audio now: %s%s\n%s",
             bt_state_name(s_st.state), s_st.transport_up ? "up" : s_st.transport_init ? "down" : "off",
             s_st.c6_version[0] ? s_st.c6_version : "?", s_st.le_supported ? "yes" : "no",
             s_st.classic_supported ? "yes (experimental)" : "no",
             s_st.restart_needed ? "   -   restart to apply fully" : "", outs,
             audio_out_fallback_active() ? "  (Bluetooth device away: fallback)" : "", s_st.msg);
    set_text_if_changed(s_status, b);
    lv_obj_set_style_text_color(s_status,
                                ui_hex(s_st.state == BT_ST_ERROR ? COL_WARN : COL_TEXT), 0);

    if (s_st.dev_name[0] && bt_state_linked(s_st.state)) {
        const bt_sink_stats_t *k = &s_st.sink;
        char bat[24] = "", rssi[20] = "";
        if (s_st.battery_pct >= 0) {
            snprintf(bat, sizeof(bat), ", battery %d %%", s_st.battery_pct);
        }
        if (s_st.rssi) {
            snprintf(rssi, sizeof(rssi), ", %d dBm", s_st.rssi);
        }
        snprintf(b, sizeof(b),
                 LV_SYMBOL_BLUETOOTH " %s  -  %s%s%s\n"
                 "%s %lu Hz %s, ~%lu kbit/s, %s\n"
                 "Buffer %lu / %lu ms (peak %lu), drift %+.0f ppm, est. latency %lu ms\n"
                 "Packets %lu, lost %lu (%.2f %%), underruns %lu, overruns %lu, latency cuts %lu",
                 s_st.dev_name, s_st.transport_name ? s_st.transport_name : "", bat, rssi,
                 s_st.codec ? s_st.codec : "?", (unsigned long)s_st.sample_rate, s_st.channels == 2 ? "stereo" : "mono",
                 (unsigned long)s_st.bitrate_kbps, s_st.codec_cfg, (unsigned long)k->queue_ms,
                 (unsigned long)k->queue_cap_ms, (unsigned long)k->queue_peak_ms, k->drift_ppm,
                 (unsigned long)k->est_latency_ms, (unsigned long)s_st.pkts_sent, (unsigned long)s_st.pkts_lost,
                 s_st.pkt_loss_pct, (unsigned long)k->underruns, (unsigned long)k->overruns,
                 (unsigned long)k->stale_drops);
    } else {
        snprintf(b, sizeof(b), "No audio device connected.\n"
                               "Bluetooth audio needs the experimental ESP32-C6 firmware - see C6 FIRMWARE.\n"
                               "Classic A2DP is software Bluetooth on a BLE radio: expect devices that do not work.");
    }
    set_text_if_changed(s_conn, b);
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

static void close_cb(lv_event_t *e)
{
    lv_obj_t *m = lv_event_get_user_data(e);
    if (m) {
        lv_obj_delete_async(m);
    }
}

static void en_cb(lv_event_t *e)
{
    bt_manager_set_enabled(lv_obj_has_state(lv_event_get_target(e), LV_STATE_CHECKED));
}

static void rc_cb(lv_event_t *e)
{
    bt_manager_set_auto_reconnect(lv_obj_has_state(lv_event_get_target(e), LV_STATE_CHECKED));
}

static void do_mode_force(void)
{
    if (s_pending_mode >= 0) {
        bt_manager_set_mode((bt_mode_t)s_pending_mode, true);
    }
    s_pending_mode = -1;
}

static void mode_cb(lv_event_t *e)
{
    const uint32_t sel = lv_buttonmatrix_get_selected_button(lv_event_get_target(e));
    if (sel >= BT_MODE_COUNT || (int)sel == (int)s_st.mode) {
        return;
    }
    if (bt_state_linked(s_st.state)) {
        s_pending_mode = (int)sel;
        lv_buttonmatrix_set_button_ctrl(s_mode_bm, (uint32_t)s_st.mode, LV_BUTTONMATRIX_CTRL_CHECKED);
        char t[160];
        snprintf(t, sizeof(t), "%s is connected. Switching to %s disconnects it.", s_st.dev_name,
                 bt_mode_name((bt_mode_t)sel));
        ask("Change Bluetooth mode", t, "Disconnect and switch", do_mode_force);
        return;
    }
    bt_manager_set_mode((bt_mode_t)sel, false);
}

static void scan_cb(lv_event_t *e)
{
    (void)e;
    s_sel = -1;
    bt_manager_scan();
}

static void do_connect_force(void)
{
    if (s_pending_connect >= 0) {
        bt_manager_connect(s_pending_connect, true);
    }
    s_pending_connect = -1;
}

static void conn_cb(lv_event_t *e)
{
    (void)e;
    if (s_sel < 0 || s_sel >= s_ndevs) {
        return;
    }
    const bt_device_t *d = &s_devs[s_sel];
    if (bt_state_linked(s_st.state) || d->transport != s_st.mode) {
        s_pending_connect = s_sel;
        char t[200];
        snprintf(t, sizeof(t), "%s%s%s%s", bt_state_linked(s_st.state) ? s_st.dev_name : "",
                 bt_state_linked(s_st.state) ? " will be disconnected. " : "",
                 d->transport != s_st.mode ? "The mode changes to " : "",
                 d->transport != s_st.mode ? bt_mode_name(d->transport) : "");
        ask("Connect", t, "Connect", do_connect_force);
        return;
    }
    bt_manager_connect(s_sel, false);
}

static void disc_cb(lv_event_t *e)
{
    (void)e;
    bt_manager_disconnect();
}

static int s_forget_idx = -1;
static void do_forget(void)
{
    bt_manager_forget(s_forget_idx);
}

static void forget_cb(lv_event_t *e)
{
    (void)e;
    if (s_sel < 0 || s_sel >= s_ndevs) {
        return;
    }
    s_forget_idx = s_sel;
    char t[120];
    snprintf(t, sizeof(t), "Delete the pairing key of %s? It has to be paired again.", s_devs[s_sel].name);
    ask("Forget device", t, "Forget", do_forget);
}

static void vol_cb(lv_event_t *e)
{
    bt_manager_set_volume((int)lv_slider_get_value(lv_event_get_target(e)));
}

static void fb_cb(lv_event_t *e)
{
    audio_out_set_fallback((audio_fallback_t)lv_dropdown_get_selected(lv_event_get_target(e)));
}

static void fw_open(void);

static void fw_btn_cb(lv_event_t *e)
{
    (void)e;
    fw_open();
}

void ui_bt_open(void)
{
    if (s_modal) {
        return;
    }
    s_modal = make_modal(LV_SYMBOL_BLUETOOTH " Bluetooth audio (experimental)");
    lv_obj_set_style_bg_opa(s_modal, LV_OPA_COVER, 0);
    lv_obj_set_style_bg_color(s_modal, ui_hex(0x0A0F18), 0);
    lv_obj_add_event_cb(s_modal, deleted_cb, LV_EVENT_DELETE, NULL);
    s_list_gen = 0xFFFFFFFF;
    s_sel = -1;

    /* top row */
    make_label(s_modal, &lv_font_montserrat_16, 12, 56, "Bluetooth");
    s_en_sw = lv_switch_create(s_modal);
    lv_obj_set_pos(s_en_sw, 104, 52);
    lv_obj_add_event_cb(s_en_sw, en_cb, LV_EVENT_VALUE_CHANGED, NULL);
    static const char *modes[] = {"STANDARD", "LE AUDIO", "CLASSIC AUDIO", ""};
    s_mode_bm = lv_buttonmatrix_create(s_modal);
    lv_buttonmatrix_set_map(s_mode_bm, modes);
    lv_buttonmatrix_set_button_ctrl_all(s_mode_bm, LV_BUTTONMATRIX_CTRL_CHECKABLE);
    lv_buttonmatrix_set_one_checked(s_mode_bm, true);
    lv_obj_set_pos(s_mode_bm, 180, 44);
    lv_obj_set_size(s_mode_bm, 470, 46);
    lv_obj_set_style_pad_all(s_mode_bm, 3, 0);
    lv_obj_set_style_text_font(s_mode_bm, &lv_font_montserrat_16, 0);
    lv_obj_add_event_cb(s_mode_bm, mode_cb, LV_EVENT_VALUE_CHANGED, NULL);
    make_label(s_modal, &lv_font_montserrat_16, 668, 56, "Auto-reconnect");
    s_rc_sw = lv_switch_create(s_modal);
    lv_obj_set_pos(s_rc_sw, 800, 52);
    lv_obj_add_event_cb(s_rc_sw, rc_cb, LV_EVENT_VALUE_CHANGED, NULL);

    s_status = make_label(s_modal, &lv_font_montserrat_14, 12, 98, "");
    lv_obj_set_width(s_status, SCR_W - 24);
    lv_label_set_long_mode(s_status, LV_LABEL_LONG_MODE_WRAP);

    /* device list */
    s_list = lv_list_create(s_modal);
    lv_obj_set_pos(s_list, 12, 160);
    lv_obj_set_size(s_list, 640, 300);

    /* right column */
    const int x = 664, w = SCR_W - x - 12;
    s_btn_scan = make_button(s_modal, x, 160, w, 44, LV_SYMBOL_REFRESH " SCAN", scan_cb, NULL);
    s_btn_conn = make_button(s_modal, x, 210, (w - 6) / 2, 44, "CONNECT", conn_cb, NULL);
    s_btn_disc = make_button(s_modal, x + (w + 6) / 2, 210, (w - 6) / 2, 44, "DISCONNECT", disc_cb, NULL);
    lv_obj_set_style_text_font(lv_obj_get_child(s_btn_disc, 0), &lv_font_montserrat_14, 0);
    s_btn_forget = make_button(s_modal, x, 260, (w - 6) / 2, 44, "FORGET", forget_cb, NULL);
    make_button(s_modal, x + (w + 6) / 2, 260, (w - 6) / 2, 44, "C6 FIRMWARE", fw_btn_cb, NULL);
    lv_obj_set_style_text_font(lv_obj_get_child(lv_obj_get_child(s_modal, -1), 0), &lv_font_montserrat_14, 0);
    make_label(s_modal, &lv_font_montserrat_14, x, 316, "Bluetooth volume");
    s_vol_lbl = make_label(s_modal, &lv_font_montserrat_14, x + w - 50, 316, "");
    s_vol_sl = make_slider(s_modal, x + 8, 344, w - 16, 0, 100, 80, vol_cb);
    make_label(s_modal, &lv_font_montserrat_14, x, 374, "When the device is away:");
    s_fb_dd = lv_dropdown_create(s_modal);
    lv_dropdown_set_options_static(s_fb_dd, "Silence, reconnect\nMute, no reconnect\nOn-board speaker\nPCM5102A");
    lv_obj_set_pos(s_fb_dd, x, 396);
    lv_obj_set_width(s_fb_dd, w);
    lv_obj_add_event_cb(s_fb_dd, fb_cb, LV_EVENT_VALUE_CHANGED, NULL);
    make_button(s_modal, x, 450, w, 40, LV_SYMBOL_CLOSE " CLOSE", close_cb, s_modal);

    s_conn = make_label(s_modal, &lv_font_montserrat_14, 12, 470, "");
    lv_obj_set_width(s_conn, 640);
    lv_label_set_long_mode(s_conn, LV_LABEL_LONG_MODE_WRAP);

    s_tmr = lv_timer_create(tmr_cb, 400, NULL);
    refresh();
}

/* ------------------------------------------------------------------ firmware page */

static void fw_refresh(void)
{
    if (!s_fw) {
        return;
    }
    bt_status_t st;
    bt_manager_get_status(&st);
    const c6_image_info_t *ii = bt_fw_image_info();
    char b[900];
    int n = snprintf(b, sizeof(b),
                     "Running on the ESP32-C6: %s   (SDIO link %s)\n"
                     "Capabilities: LE Audio (CIS) %s, Classic over BLE radio (Soft-BR) %s, HCI %s\n"
                     "Carried experimental firmware: %s %s (ESP-IDF %s, %lu bytes) - %s\n"
                     "Wi-Fi: this firmware does not use Wi-Fi; the experimental C6 image keeps esp_hosted Wi-Fi.\n"
                     "Recovery: UART on the H4 socket (IO9 / GND / RXD / TXD); verified backup confirmed: %s\n",
                     st.c6_version[0] ? st.c6_version : "unknown",
                     st.transport_up ? "up" : st.transport_init ? "down" : "off - switch Bluetooth on",
                     st.le_supported ? "yes" : "no", st.classic_supported ? "yes" : "no",
                     st.probe.done ? (st.probe.hci_ok ? "answers" : "no answer") : "not probed",
                     ii->present ? ii->project : "none", ii->version, ii->idf, (unsigned long)ii->size,
                     ii->hash_ok ? "integrity verified (SHA-256)" : (ii->error ? ii->error : "?"),
                     bt_fw_recovery_confirmed() ? "YES" : "no");
    if (st.fw_checked) {
        n += snprintf(b + n, sizeof(b) - (size_t)n, "\nCompatibility: %s%s\n",
                      st.fw_verdict.install_allowed ? "PASSED - installation possible" : "NOT PASSED",
                      st.fw_verdict.already_running ? " (already running this version)" : "");
        for (int i = 0; i < st.fw_verdict.nblockers && n < (int)sizeof(b) - 2; i++) {
            n += snprintf(b + n, sizeof(b) - (size_t)n, "  - %s\n", st.fw_verdict.blockers[i]);
        }
    } else {
        n += snprintf(b + n, sizeof(b) - (size_t)n, "\nCompatibility: not checked yet\n");
    }
    if (st.fw_progress >= 0 && n < (int)sizeof(b)) {
        snprintf(b + n, sizeof(b) - (size_t)n, "\nINSTALLING: %d %% - do not switch off\n", st.fw_progress);
    }
    set_text_if_changed(s_fw_info, b);
    set_enabled(s_fw_install, st.fw_checked && st.fw_verdict.install_allowed && st.fw_progress < 0);
}

static void fw_tmr_cb(lv_timer_t *t)
{
    (void)t;
    fw_refresh();
}

static void fw_deleted_cb(lv_event_t *e)
{
    (void)e;
    if (s_fw_tmr) {
        lv_timer_delete(s_fw_tmr);
        s_fw_tmr = NULL;
    }
    s_fw = NULL;
}

static void fw_check_cb(lv_event_t *e)
{
    (void)e;
    bt_manager_fw_check();
}

static void do_install(void)
{
    bt_manager_fw_install("INSTALL");
}

static void fw_install_cb(lv_event_t *e)
{
    (void)e;
    ask("Install EXPERIMENTAL C6 firmware",
        "This replaces the firmware of the ESP32-C6 (the board's Wi-Fi / Bluetooth chip) with the experimental "
        "LE Audio + Classic firmware, over SDIO. It runs on trial and returns to the previous firmware by itself if "
        "it fails. If it breaks the SDIO link, only the UART on the H4 socket can repair it - with your backup. "
        "Other firmware for this board that uses Wi-Fi may need a matching esp_hosted version afterwards.",
        "Install", do_install);
}

static void do_backup_ok(void)
{
    bt_fw_set_recovery_confirmed(true);
    bt_manager_fw_check();
}

static void fw_backup_cb(lv_event_t *e)
{
    (void)e;
    ask("Confirm C6 backup",
        "Confirm only if you have read the complete 4 MB flash of the ESP32-C6 over the H4 UART with esptool, "
        "verified the file (read twice, same SHA-256) and kept it (docs/BLUETOOTH.md). Without it the original "
        "firmware cannot be restored.",
        "I have a verified backup", do_backup_ok);
}

static void fw_restore_cb(lv_event_t *e)
{
    (void)e;
    set_text_if_changed(s_fw_diag,
                        "Restore original C6 firmware: not possible over SDIO (the P4 does not have the original image; "
                        "automatic rollback covers only the trial of a new image).\nFrom your backup over the H4 UART: "
                        "IO9 to GND, console 'bt c6 reset' (Bluetooth off since boot), then\nesptool --chip esp32c6 -p "
                        "<PORT> -b 460800 --before no_reset write_flash 0 c6_backup.bin, release IO9, 'bt c6 reset'.");
}

static void fw_diag_cb(lv_event_t *e)
{
    (void)e;
    bt_status_t st;
    bt_manager_get_status(&st);
    char b[420];
    snprintf(b, sizeof(b),
             "HCI version %u, manufacturer 0x%04X, LMP subversion 0x%04X, LE features %02X%02X%02X%02X%02X%02X%02X%02X\n"
             "esp_hosted host 1.4.0 (patched) on SDMMC slot 1, 4-bit, 40 MHz; C6 EN = GPIO54\n"
             "Sink: queue %lu ms, underruns %lu, overruns %lu - full log: console 'bt diag'",
             st.probe.hci_version, st.probe.manufacturer, st.probe.lmp_subversion, st.probe.le_features[7],
             st.probe.le_features[6], st.probe.le_features[5], st.probe.le_features[4], st.probe.le_features[3],
             st.probe.le_features[2], st.probe.le_features[1], st.probe.le_features[0],
             (unsigned long)st.sink.queue_ms, (unsigned long)st.sink.underruns, (unsigned long)st.sink.overruns);
    set_text_if_changed(s_fw_diag, b);
}

static void fw_open(void)
{
    if (s_fw) {
        return;
    }
    s_fw = make_modal("ESP32-C6 firmware (Bluetooth audio)");
    lv_obj_set_style_bg_opa(s_fw, LV_OPA_COVER, 0); /* opens over the Bluetooth page */
    lv_obj_set_style_bg_color(s_fw, ui_hex(0x0A0F18), 0);
    lv_obj_add_event_cb(s_fw, fw_deleted_cb, LV_EVENT_DELETE, NULL);
    s_fw_info = make_label(s_fw, &lv_font_montserrat_14, 12, 52, "");
    lv_obj_set_width(s_fw_info, 700);
    lv_label_set_long_mode(s_fw_info, LV_LABEL_LONG_MODE_WRAP);
    const int x = 724, w = SCR_W - x - 12;
    make_button(s_fw, x, 52, w, 46, "CHECK COMPATIBILITY", fw_check_cb, NULL);
    lv_obj_set_style_text_font(lv_obj_get_child(lv_obj_get_child(s_fw, -1), 0), &lv_font_montserrat_14, 0);
    make_button(s_fw, x, 104, w, 46, "CONFIRM C6 BACKUP...", fw_backup_cb, NULL);
    lv_obj_set_style_text_font(lv_obj_get_child(lv_obj_get_child(s_fw, -1), 0), &lv_font_montserrat_14, 0);
    s_fw_install = make_button(s_fw, x, 156, w, 46, "INSTALL EXPERIMENTAL", fw_install_cb, NULL);
    lv_obj_set_style_text_font(lv_obj_get_child(s_fw_install, 0), &lv_font_montserrat_14, 0);
    lv_obj_set_style_bg_color(s_fw_install, ui_hex(0xB0402A), 0);
    make_button(s_fw, x, 208, w, 46, "RESTORE ORIGINAL", fw_restore_cb, NULL);
    lv_obj_set_style_text_font(lv_obj_get_child(lv_obj_get_child(s_fw, -1), 0), &lv_font_montserrat_14, 0);
    make_button(s_fw, x, 260, w, 46, "VIEW DIAGNOSTICS", fw_diag_cb, NULL);
    lv_obj_set_style_text_font(lv_obj_get_child(lv_obj_get_child(s_fw, -1), 0), &lv_font_montserrat_14, 0);
    make_button(s_fw, x, 312, w, 46, LV_SYMBOL_CLOSE " CLOSE", close_cb, s_fw);
    s_fw_diag = make_label(s_fw, &lv_font_montserrat_14, 12, 420, "");
    lv_obj_set_width(s_fw_diag, SCR_W - 24);
    lv_label_set_long_mode(s_fw_diag, LV_LABEL_LONG_MODE_WRAP);
    lv_obj_set_style_text_color(s_fw_diag, ui_hex(COL_DIM), 0);
    set_enabled(s_fw_install, false);
    s_fw_tmr = lv_timer_create(fw_tmr_cb, 500, NULL);
    fw_refresh();
}

/* ------------------------------------------------------------------ indicator */

void ui_bt_indicator_create(lv_obj_t *parent)
{
    s_ind = lv_label_create(parent);
    lv_label_set_text(s_ind, LV_SYMBOL_BLUETOOTH);
    lv_obj_set_style_text_font(s_ind, &lv_font_montserrat_16, 0);
    lv_obj_align(s_ind, LV_ALIGN_TOP_RIGHT, -4, 2);
    lv_obj_remove_flag(s_ind, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_flag(s_ind, LV_OBJ_FLAG_HIDDEN);
}

static int s_ind_last = -2;

void ui_bt_indicator_refresh_force(void)
{
    s_ind_last = -2; /* colours changed (night mode) */
    ui_bt_indicator_refresh();
}

void ui_bt_indicator_refresh(void)
{
    bt_manager_service(); /* NVS writes of the Bluetooth manager happen here (internal stack) */
    if (!s_ind) {
        return;
    }
    int last = s_ind_last;
    bt_status_t st;
    bt_manager_get_status(&st);
    int v = !st.enabled ? -1 : (int)st.state;
    if (v == last) {
        return;
    }
    s_ind_last = v;
    if (v < 0) {
        lv_obj_add_flag(s_ind, LV_OBJ_FLAG_HIDDEN);
        return;
    }
    lv_obj_remove_flag(s_ind, LV_OBJ_FLAG_HIDDEN);
    uint32_t c = COL_DIM;
    switch (st.state) {
    case BT_ST_STREAMING:
        c = COL_OK;
        break;
    case BT_ST_CONNECTED:
        c = COL_ACCENT;
        break;
    case BT_ST_ERROR:
        c = COL_BAD;
        break;
    case BT_ST_RECONNECTING:
    case BT_ST_SCANNING:
    case BT_ST_CONNECTING:
    case BT_ST_PAIRING:
    case BT_ST_FW_UPDATE:
        c = COL_WARN;
        break;
    case BT_ST_READY:
        c = COL_BLUE;
        break;
    default:
        break;
    }
    lv_obj_set_style_text_color(s_ind, ui_hex(c), 0);
}
