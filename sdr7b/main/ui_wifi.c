/*
 * Wi-Fi page (Settings > WI-FI), the password / hidden-network keyboards and the Wi-Fi indicator on the tab bar.
 *
 * Everything here only queues requests to the Wi-Fi manager and shows its status snapshots: scans and connections
 * run on the manager's task, the UI never waits for them. LVGL task only.
 */
#include "esp_attr.h"
#include <stdio.h>
#include <string.h>

#include "ui_priv.h"

#include "wifi_manager.h"
#include "raop.h"
#include "dlna.h"


typedef struct {
    char ssid[WIFI_SSID_MAX + 1];
    int8_t rssi;
    uint8_t channel, sec, flags;
    bool in_range;
} entry_t;

#define MAX_ENTRIES (WIFI_MAX_APS + WIFI_MAX_SAVED)

static lv_obj_t *s_modal, *s_en_sw, *s_status, *s_list, *s_info, *s_btn_scan, *s_btn_conn, *s_btn_disc,
    *s_btn_forget, *s_btn_hidden, *s_ap_sw, *s_dl_sw;
static lv_timer_t *s_tmr;
static EXT_RAM_BSS_ATTR entry_t s_ent[MAX_ENTRIES];
static int s_nent, s_sel = -1;
static uint32_t s_list_gen = 0xFFFFFFFF, s_col_last;
static wifi_status_t s_st;

/* password / hidden network dialog */
static lv_obj_t *s_pw, *s_pw_ssid_ta, *s_pw_ta, *s_pw_kb, *s_pw_save, *s_pw_err;
static char s_pw_ssid[WIFI_SSID_MAX + 1];
static uint8_t s_pw_sec;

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

static const char *signal_word(int rssi)
{
    static const char *w[5] = {"very weak", "weak", "fair", "good", "excellent"};
    return w[wifi_rssi_bars(rssi)];
}

static void info_box(const char *title, const char *text)
{
    lv_obj_t *mb = lv_msgbox_create(NULL);
    lv_msgbox_add_title(mb, title);
    lv_msgbox_add_text(mb, text);
    lv_msgbox_add_close_button(mb);
    lv_obj_set_width(mb, 560);
}

/** One line for the Settings tab: state, network, address. */
void ui_wifi_status_text(char *b, size_t cap)
{
    wifi_status_t st;
    wifi_manager_get_status(&st);
    if (!st.enabled) {
        snprintf(b, cap, "%s", st.crash_guard ? "Off (the last start ended in a reset)" : "Off");
    } else if (st.state == WIFI_ST_CONNECTED) {
        snprintf(b, cap, "%s  -  %s  (%s)\nRemote control: http://%s/", st.ssid, st.ip, signal_word(st.rssi), st.ip);
    } else if (st.state == WIFI_ST_CONNECTING || st.state == WIFI_ST_RECONNECTING) {
        snprintf(b, cap, "%s %s...", st.state == WIFI_ST_CONNECTING ? "Connecting to" : "Waiting for",
                 st.ssid[0] ? st.ssid : "a saved network");
    } else {
        snprintf(b, cap, "%s", st.msg[0] ? st.msg : wifi_state_name(st.state));
    }
}

/* ------------------------------------------------------------------ password dialog */

static void pw_close(void)
{
    if (s_pw) {
        if (s_pw_ta) {
            lv_textarea_set_text(s_pw_ta, ""); /* no password left in the widget's buffer */
        }
        lv_obj_delete_async(s_pw);
        s_pw = s_pw_ta = s_pw_ssid_ta = s_pw_kb = s_pw_save = s_pw_err = NULL;
    }
}

static void pw_submit(void)
{
    const char *ssid = s_pw_ssid_ta ? lv_textarea_get_text(s_pw_ssid_ta) : s_pw_ssid;
    const char *pass = lv_textarea_get_text(s_pw_ta);
    const char *why = "";
    if (!wifi_ssid_ok(ssid)) {
        lv_label_set_text(s_pw_err, "Type the network name (1-32 characters)");
        return;
    }
    /* hidden network: security unknown - an empty password means an open network */
    const wifi_sec_t sec = s_pw_ssid_ta ? (pass[0] ? WIFI_SEC_OTHER : WIFI_SEC_OPEN) : (wifi_sec_t)s_pw_sec;
    if (!wifi_pass_ok(sec, pass, &why)) {
        lv_label_set_text(s_pw_err, why);
        return;
    }
    const bool save = lv_obj_has_state(s_pw_save, LV_STATE_CHECKED);
    wifi_manager_connect(ssid, pass, save);
    pw_close();
}

static void pw_kb_cb(lv_event_t *e)
{
    const lv_event_code_t code = lv_event_get_code(e);
    if (code == LV_EVENT_READY) {
        /* hidden network: OK on the name moves to the password */
        if (s_pw_ssid_ta && lv_keyboard_get_textarea(s_pw_kb) == s_pw_ssid_ta) {
            lv_keyboard_set_textarea(s_pw_kb, s_pw_ta);
            lv_obj_add_state(s_pw_ta, LV_STATE_FOCUSED);
            lv_obj_remove_state(s_pw_ssid_ta, LV_STATE_FOCUSED);
            return;
        }
        pw_submit();
    } else if (code == LV_EVENT_CANCEL) {
        pw_close();
    }
}

static void pw_btn_cb(lv_event_t *e)
{
    if (lv_event_get_user_data(e)) {
        pw_submit();
    } else {
        pw_close();
    }
}

static void pw_show_cb(lv_event_t *e)
{
    lv_obj_t *b = lv_event_get_target(e);
    const bool show = lv_obj_has_state(b, LV_STATE_CHECKED);
    lv_textarea_set_password_mode(s_pw_ta, !show);
    button_set_text(b, show ? LV_SYMBOL_EYE_OPEN : LV_SYMBOL_EYE_CLOSE);
}

static void pw_focus_cb(lv_event_t *e)
{
    lv_keyboard_set_textarea(s_pw_kb, lv_event_get_target(e));
}

/* ssid NULL: hidden network (name typed too) */
static void pw_open(const char *ssid, wifi_sec_t sec)
{
    if (s_pw) {
        return;
    }
    char title[96];
    if (ssid) {
        snprintf(title, sizeof(title), "Password for %s (%s)", ssid, wifi_sec_name(sec));
        snprintf(s_pw_ssid, sizeof(s_pw_ssid), "%s", ssid);
    } else {
        snprintf(title, sizeof(title), "Hidden network: name and password");
        s_pw_ssid[0] = '\0';
    }
    s_pw_sec = (uint8_t)sec;
    s_pw = make_modal(title);
    lv_obj_set_style_bg_opa(s_pw, LV_OPA_COVER, 0);
    lv_obj_set_style_bg_color(s_pw, ui_hex(COL_BG), 0);
    s_pw_kb = lv_keyboard_create(s_pw);

    int y = 56;
    if (!ssid) {
        make_label(s_pw, &ui_font_16, 24, y + 12, "Name");
        s_pw_ssid_ta = lv_textarea_create(s_pw);
        lv_textarea_set_one_line(s_pw_ssid_ta, true);
        lv_textarea_set_max_length(s_pw_ssid_ta, WIFI_SSID_MAX);
        lv_textarea_set_placeholder_text(s_pw_ssid_ta, "network name (SSID)");
        lv_obj_set_pos(s_pw_ssid_ta, 120, y);
        lv_obj_set_width(s_pw_ssid_ta, 600);
        lv_obj_set_style_text_font(s_pw_ssid_ta, &ui_font_20, 0);
        lv_obj_add_event_cb(s_pw_ssid_ta, pw_focus_cb, LV_EVENT_FOCUSED, NULL);
        lv_obj_add_event_cb(s_pw_ssid_ta, pw_focus_cb, LV_EVENT_CLICKED, NULL);
        y += 62;
    }
    make_label(s_pw, &ui_font_16, 24, y + 12, "Password");
    s_pw_ta = lv_textarea_create(s_pw);
    lv_textarea_set_one_line(s_pw_ta, true);
    lv_textarea_set_password_mode(s_pw_ta, true);
    lv_textarea_set_password_show_time(s_pw_ta, 800);
    lv_textarea_set_max_length(s_pw_ta, WIFI_PASS_MAX);
    lv_textarea_set_placeholder_text(s_pw_ta, ssid ? "password" : "empty for an open network");
    lv_obj_set_pos(s_pw_ta, 120, y);
    lv_obj_set_width(s_pw_ta, 600);
    lv_obj_set_style_text_font(s_pw_ta, &ui_font_20, 0);
    lv_obj_add_event_cb(s_pw_ta, pw_focus_cb, LV_EVENT_FOCUSED, NULL);
    lv_obj_add_event_cb(s_pw_ta, pw_focus_cb, LV_EVENT_CLICKED, NULL);

    lv_obj_t *eye = make_button(s_pw, 730, y, 60, 48, LV_SYMBOL_EYE_CLOSE, pw_show_cb, NULL);
    lv_obj_add_flag(eye, LV_OBJ_FLAG_CHECKABLE);
    lv_obj_remove_event_cb(eye, pw_show_cb); /* make_button registered it for CLICKED: use VALUE_CHANGED */
    lv_obj_add_event_cb(eye, pw_show_cb, LV_EVENT_VALUE_CHANGED, NULL);
    make_button(s_pw, 800, y, 100, 48, "Join", pw_btn_cb, (void *)1);
    ui_btn_role(lv_obj_get_child(s_pw, -1), UI_ROLE_PRIMARY);
    make_button(s_pw, 908, y, 104, 48, "Cancel", pw_btn_cb, NULL);

    s_pw_save = lv_checkbox_create(s_pw);
    lv_checkbox_set_text(s_pw_save, "Remember this network");
    lv_obj_add_state(s_pw_save, LV_STATE_CHECKED);
    lv_obj_set_pos(s_pw_save, 120, y + 58);
    lv_obj_set_style_text_font(s_pw_save, &ui_font_16, 0);
    lv_obj_set_style_text_color(s_pw_save, ui_hex(COL_TEXT), 0);
    s_pw_err = make_label(s_pw, &ui_font_16, 420, y + 60, "");
    lv_obj_set_style_text_color(s_pw_err, ui_hex(COL_WARN), 0);

    lv_keyboard_set_mode(s_pw_kb, LV_KEYBOARD_MODE_TEXT_LOWER);
    lv_keyboard_set_textarea(s_pw_kb, s_pw_ssid_ta ? s_pw_ssid_ta : s_pw_ta);
    lv_obj_add_state(s_pw_ssid_ta ? s_pw_ssid_ta : s_pw_ta, LV_STATE_FOCUSED);
    lv_obj_set_size(s_pw_kb, SCR_W - 20, 330);
    lv_obj_align(s_pw_kb, LV_ALIGN_BOTTOM_MID, 0, -8);
    lv_obj_add_event_cb(s_pw_kb, pw_kb_cb, LV_EVENT_READY, NULL);
    lv_obj_add_event_cb(s_pw_kb, pw_kb_cb, LV_EVENT_CANCEL, NULL);
}

/* ------------------------------------------------------------------ main page */

static void build_entries(void)
{
    static EXT_RAM_BSS_ATTR wifi_ap_t aps[WIFI_MAX_APS];
    static EXT_RAM_BSS_ATTR char saved[WIFI_MAX_SAVED][WIFI_SSID_MAX + 1];
    const int n = wifi_manager_get_aps(aps, WIFI_MAX_APS);
    s_nent = 0;
    for (int i = 0; i < n && s_nent < MAX_ENTRIES; i++) {
        entry_t *e = &s_ent[s_nent++];
        memcpy(e->ssid, aps[i].ssid, sizeof(e->ssid));
        e->rssi = aps[i].rssi;
        e->channel = aps[i].channel;
        e->sec = aps[i].sec;
        e->flags = aps[i].flags;
        e->in_range = true;
    }
    /* saved networks the scan did not see (to forget them, or to join a hidden one) */
    const int ns = wifi_manager_get_saved(saved, WIFI_MAX_SAVED);
    for (int i = 0; i < ns && s_nent < MAX_ENTRIES; i++) {
        bool seen = false;
        for (int k = 0; k < n; k++) {
            if (!strcmp(aps[k].ssid, saved[i])) {
                seen = true;
                break;
            }
        }
        if (seen) {
            continue;
        }
        entry_t *e = &s_ent[s_nent++];
        memset(e, 0, sizeof(*e));
        memcpy(e->ssid, saved[i], sizeof(e->ssid));
        e->flags = WIFI_AP_SAVED;
        if (s_st.state == WIFI_ST_CONNECTED && !strcmp(s_st.ssid, saved[i])) {
            e->flags |= WIFI_AP_CONNECTED; /* hidden network we are on */
            e->in_range = true;
            e->rssi = s_st.rssi;
        }
    }
}

static void do_connect_sel(void);

static void ent_cb(lv_event_t *e)
{
    const int i = (int)(intptr_t)lv_event_get_user_data(e);
    const bool again = i == s_sel;
    s_sel = i;
    for (uint32_t k = 0; k < lv_obj_get_child_count(s_list); k++) {
        lv_obj_t *c = lv_obj_get_child(s_list, (int32_t)k);
        set_checked(c, (int)(intptr_t)lv_obj_get_user_data(c) == s_sel);
    }
    if (again) {
        do_connect_sel(); /* second tap on the same network: join */
    }
}

static void rebuild_list(void)
{
    build_entries();
    lv_obj_clean(s_list);
    if (s_sel >= s_nent) {
        s_sel = -1;
    }
    if (s_nent == 0) {
        lv_list_add_text(s_list, !s_st.enabled ? "Switch Wi-Fi on, then Scan" : "No networks yet - Scan");
        return;
    }
    for (int i = 0; i < s_nent; i++) {
        const entry_t *d = &s_ent[i];
        char line[160];
        if (d->in_range) {
            char ch[16] = "";
            if (d->channel) {
                snprintf(ch, sizeof(ch), ", ch %u", d->channel);
            }
            snprintf(line, sizeof(line), "%s%s\n%s, %d dBm  -  %s%s%s", d->ssid,
                     (d->flags & WIFI_AP_CONNECTED) ? "   " LV_SYMBOL_OK " connected" : "", signal_word(d->rssi),
                     d->rssi, d->channel ? wifi_sec_name((wifi_sec_t)d->sec) : "hidden", ch,
                     (d->flags & WIFI_AP_SAVED) ? "  -  saved" : "");
        } else {
            snprintf(line, sizeof(line), "%s\nsaved - not in range (or hidden)", d->ssid);
        }
        const bool usable = d->in_range || (d->flags & WIFI_AP_SAVED);
        lv_obj_t *b = lv_list_add_button(s_list, (d->flags & WIFI_AP_CONNECTED) ? LV_SYMBOL_OK : LV_SYMBOL_WIFI, line);
        lv_obj_set_user_data(b, (void *)(intptr_t)i);
        lv_obj_add_flag(b, LV_OBJ_FLAG_CHECKABLE);
        lv_obj_remove_flag(b, LV_OBJ_FLAG_CLICK_FOCUSABLE);
        lv_obj_add_event_cb(b, ent_cb, LV_EVENT_CLICKED, (void *)(intptr_t)i);
        lv_obj_set_style_text_font(b, &ui_font_16, 0);
        uint32_t col = COL_TEXT;
        if (!d->in_range) {
            col = COL_DIM;
        } else if (d->flags & WIFI_AP_CONNECTED) {
            col = COL_OK;
        } else if (d->sec == WIFI_SEC_ENTERPRISE) {
            col = COL_DIM;
        }
        lv_obj_set_style_text_color(b, ui_hex(usable ? col : COL_DIM), 0);
        set_checked(b, i == s_sel);
    }
}

static void refresh(void)
{
    if (!s_modal) {
        return;
    }
    wifi_manager_get_status(&s_st);
    set_checked(s_en_sw, s_st.enabled);
    if (s_st.list_gen != s_list_gen) {
        s_list_gen = s_st.list_gen;
        rebuild_list();
    }
    const bool on = s_st.enabled && s_st.state != WIFI_ST_OFF && s_st.state != WIFI_ST_STARTING &&
                    s_st.state != WIFI_ST_ERROR;
    const bool busy = s_st.state == WIFI_ST_SCANNING;
    set_enabled(s_btn_scan, on && !busy && s_st.state != WIFI_ST_CONNECTING);
    const entry_t *sel = (s_sel >= 0 && s_sel < s_nent) ? &s_ent[s_sel] : NULL;
    set_enabled(s_btn_conn, on && sel && !(sel->flags & WIFI_AP_CONNECTED));
    set_enabled(s_btn_disc, on && (s_st.state == WIFI_ST_CONNECTED || s_st.state == WIFI_ST_CONNECTING ||
                                   s_st.state == WIFI_ST_RECONNECTING));
    set_enabled(s_btn_forget, sel && (sel->flags & WIFI_AP_SAVED));
    set_enabled(s_btn_hidden, on);

    char b[256];
    snprintf(b, sizeof(b), "%s%s%s", wifi_state_name(s_st.state), s_st.msg[0] ? "  -  " : "", s_st.msg);
    set_text_if_changed(s_status, b);
    const uint32_t col = s_st.state == WIFI_ST_ERROR ? COL_BAD : s_st.state == WIFI_ST_CONNECTED ? COL_OK : COL_DIM;
    if (col != s_col_last) {
        s_col_last = col;
        lv_obj_set_style_text_color(s_status, ui_hex(col), 0);
    }

    if (s_st.state == WIFI_ST_CONNECTED) {
        snprintf(b, sizeof(b),
                 "Network:  %s\nSignal:  %s, %d dBm, ch %u\nSecurity:  %s\nAddress:  %s\nGateway:  %s\n"
                 "Remote control:\n  http://%s/\n  http://%s.local/",
                 s_st.ssid, signal_word(s_st.rssi), s_st.rssi, s_st.channel, wifi_sec_name((wifi_sec_t)s_st.sec),
                 s_st.ip, s_st.gw, s_st.ip, s_st.hostname);
    } else if (s_st.state == WIFI_ST_RECONNECTING) {
        snprintf(b, sizeof(b), "Next attempt in %u s\n%s%s", (unsigned)s_st.next_retry_s,
                 s_st.last_reason ? "Last: " : "", s_st.last_reason ? wifi_reason_text(s_st.last_reason) : "");
    } else {
        snprintf(b, sizeof(b), "%s%s%s", s_st.mac[0] ? "MAC:  " : "", s_st.mac,
                 s_st.c6_shared ? "\nThe C6 radio is shared with Bluetooth" : "");
    }
    set_text_if_changed(s_info, b);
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
    pw_close();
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
    wifi_manager_set_enabled(lv_obj_has_state(lv_event_get_target(e), LV_STATE_CHECKED));
}

static void ap_cb(lv_event_t *e)
{
    raop_set_enabled(lv_obj_has_state(lv_event_get_target(e), LV_STATE_CHECKED));
}

static void dl_cb(lv_event_t *e)
{
    dlna_set_enabled(lv_obj_has_state(lv_event_get_target(e), LV_STATE_CHECKED));
}

static void scan_cb(lv_event_t *e)
{
    (void)e;
    s_sel = -1;
    wifi_manager_scan();
}

static void do_connect_sel(void)
{
    if (s_sel < 0 || s_sel >= s_nent) {
        return;
    }
    const entry_t *d = &s_ent[s_sel];
    if (d->flags & WIFI_AP_CONNECTED) {
        return;
    }
    if (d->flags & WIFI_AP_SAVED) {
        wifi_manager_connect(d->ssid, NULL, false); /* saved password */
        return;
    }
    if (d->sec == WIFI_SEC_ENTERPRISE) {
        info_box("Wi-Fi", "802.1X (Enterprise) networks are not supported.");
        return;
    }
    if (!wifi_sec_needs_pass((wifi_sec_t)d->sec)) {
        wifi_manager_connect(d->ssid, "", true); /* open network */
        return;
    }
    pw_open(d->ssid, (wifi_sec_t)d->sec);
}

static void conn_cb(lv_event_t *e)
{
    (void)e;
    do_connect_sel();
}

static void disc_cb(lv_event_t *e)
{
    (void)e;
    wifi_manager_disconnect();
}

static char s_forget[WIFI_SSID_MAX + 1];

static void forget_confirm_cb(lv_event_t *e)
{
    lv_obj_t *mb = lv_event_get_user_data(e);
    if (lv_obj_get_user_data(lv_event_get_target(e))) {
        wifi_manager_forget(s_forget);
    }
    lv_msgbox_close(mb);
}

static void forget_cb(lv_event_t *e)
{
    (void)e;
    if (s_sel < 0 || s_sel >= s_nent || !(s_ent[s_sel].flags & WIFI_AP_SAVED)) {
        return;
    }
    snprintf(s_forget, sizeof(s_forget), "%s", s_ent[s_sel].ssid);
    char t[120];
    snprintf(t, sizeof(t), "Delete the saved password of %s?", s_forget);
    lv_obj_t *mb = lv_msgbox_create(NULL);
    lv_msgbox_add_title(mb, "Forget network");
    lv_msgbox_add_text(mb, t);
    lv_obj_t *b1 = lv_msgbox_add_footer_button(mb, "Forget");
    lv_obj_set_user_data(b1, (void *)1);
    lv_obj_add_event_cb(b1, forget_confirm_cb, LV_EVENT_CLICKED, mb);
    lv_obj_t *b2 = lv_msgbox_add_footer_button(mb, "Cancel");
    lv_obj_set_user_data(b2, NULL);
    lv_obj_add_event_cb(b2, forget_confirm_cb, LV_EVENT_CLICKED, mb);
    lv_obj_set_width(mb, 560);
}

static void hidden_cb(lv_event_t *e)
{
    (void)e;
    pw_open(NULL, WIFI_SEC_OTHER);
}

void ui_wifi_open(void)
{
    if (s_modal) {
        return;
    }
    s_modal = make_modal(LV_SYMBOL_WIFI " Wi-Fi");
    lv_obj_set_style_bg_opa(s_modal, LV_OPA_COVER, 0);
    lv_obj_set_style_bg_color(s_modal, ui_hex(COL_BG), 0);
    lv_obj_add_event_cb(s_modal, deleted_cb, LV_EVENT_DELETE, NULL);
    s_list_gen = 0xFFFFFFFF;
    s_col_last = 0;
    s_sel = -1;

    make_label(s_modal, &ui_font_16, 12, 56, "Wi-Fi");
    s_en_sw = lv_switch_create(s_modal);
    lv_obj_set_pos(s_en_sw, 70, 52);
    lv_obj_add_event_cb(s_en_sw, en_cb, LV_EVENT_VALUE_CHANGED, NULL);
    s_status = make_label(s_modal, &ui_font_14, 150, 58, "");
    lv_obj_set_width(s_status, SCR_W - 162);
    lv_label_set_long_mode(s_status, LV_LABEL_LONG_MODE_DOTS);

    s_list = lv_list_create(s_modal);
    lv_obj_set_pos(s_list, 12, 96);
    lv_obj_set_size(s_list, 640, 492);

    const int x = 664, w = SCR_W - x - 12, hw = (w - 6) / 2;
    s_btn_scan = make_button(s_modal, x, 96, w, 44, LV_SYMBOL_REFRESH "  Scan", scan_cb, NULL);
    s_btn_conn = make_button(s_modal, x, 146, hw, 44, "Connect", conn_cb, NULL);
    ui_btn_role(s_btn_conn, UI_ROLE_PRIMARY);
    s_btn_disc = make_button(s_modal, x + hw + 6, 146, hw, 44, "Disconnect", disc_cb, NULL);
    lv_obj_set_style_text_font(lv_obj_get_child(s_btn_disc, 0), &ui_font_14, 0);
    s_btn_forget = make_button(s_modal, x, 196, hw, 44, "Forget", forget_cb, NULL);
    ui_btn_role(s_btn_forget, UI_ROLE_DANGER);
    s_btn_hidden = make_button(s_modal, x + hw + 6, 196, hw, 44, "Hidden...", hidden_cb, NULL);
    lv_obj_set_style_text_font(lv_obj_get_child(s_btn_hidden, 0), &ui_font_14, 0);

    s_info = make_label(s_modal, &ui_font_16, x, 256, "");
    lv_obj_set_width(s_info, w);
    lv_label_set_long_mode(s_info, LV_LABEL_LONG_MODE_WRAP);
    make_label(s_modal, &ui_font_16, x, 424, "AirPlay (iPhone, Mac)");
    s_ap_sw = lv_switch_create(s_modal);
    lv_obj_set_pos(s_ap_sw, x + w - 64, 420);
    raop_status_t rs;
    raop_get_status(&rs);
    if (rs.enabled) {
        lv_obj_add_state(s_ap_sw, LV_STATE_CHECKED);
    }
    lv_obj_add_event_cb(s_ap_sw, ap_cb, LV_EVENT_VALUE_CHANGED, NULL);
    make_label(s_modal, &ui_font_16, x, 462, "DLNA (Android, PC)");
    s_dl_sw = lv_switch_create(s_modal);
    lv_obj_set_pos(s_dl_sw, x + w - 64, 458);
    dlna_status_t ds;
    dlna_get_status(&ds);
    if (ds.enabled) {
        lv_obj_add_state(s_dl_sw, LV_STATE_CHECKED);
    }
    lv_obj_add_event_cb(s_dl_sw, dl_cb, LV_EVENT_VALUE_CHANGED, NULL);
    lv_obj_t *hint = make_label(s_modal, &ui_font_14, x, 500,
                                "Tap a network to select it, tap again to join.");
    lv_obj_add_flag(hint, LV_OBJ_FLAG_HIDDEN); /* room for the switches; the list says it too */
    lv_obj_set_width(hint, w);
    lv_label_set_long_mode(hint, LV_LABEL_LONG_MODE_WRAP);
    lv_obj_set_style_text_color(hint, ui_hex(COL_DIM), 0);
    make_button(s_modal, x, 544, w, 44, LV_SYMBOL_CLOSE "  Close", close_cb, s_modal);

    s_tmr = lv_timer_create(tmr_cb, 400, NULL);
    refresh();
    /* the first visit with Wi-Fi on and no list yet: look around */
    if (s_st.enabled && s_nent == 0 && (s_st.state == WIFI_ST_IDLE || s_st.state == WIFI_ST_CONNECTED)) {
        wifi_manager_scan();
    }
}

/* ------------------------------------------------------------------ indicator */

void ui_wifi_indicator_create(lv_obj_t *parent)
{
    s_ind = lv_label_create(parent);
    lv_label_set_text(s_ind, LV_SYMBOL_WIFI);
    lv_obj_set_style_text_font(s_ind, &ui_font_16, 0);
    lv_obj_align(s_ind, LV_ALIGN_TOP_RIGHT, -32, (TABBAR_H - 18) / 2); /* left of the Bluetooth icon */
    lv_obj_remove_flag(s_ind, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_flag(s_ind, LV_OBJ_FLAG_HIDDEN);
}

static int s_ind_last = -2;

void ui_wifi_indicator_refresh_force(void)
{
    s_ind_last = -2;
    ui_wifi_indicator_refresh();
}

void ui_wifi_indicator_refresh(void)
{
    wifi_manager_service(); /* NVS writes of the Wi-Fi manager happen here (internal stack) */
    if (!s_ind) {
        return;
    }
    wifi_status_t st;
    wifi_manager_get_status(&st);
    const int v = !st.enabled ? -1 : (int)st.state;
    if (v == s_ind_last) {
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
    case WIFI_ST_CONNECTED:
        c = COL_OK;
        break;
    case WIFI_ST_ERROR:
        c = COL_BAD;
        break;
    case WIFI_ST_CONNECTING:
    case WIFI_ST_RECONNECTING:
    case WIFI_ST_STARTING:
    case WIFI_ST_SCANNING:
        c = COL_WARN;
        break;
    default:
        break;
    }
    lv_obj_set_style_text_color(s_ind, ui_hex(c), 0);
}
