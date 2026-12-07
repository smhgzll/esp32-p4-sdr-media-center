/*
 * Wi-Fi manager - see wifi_manager.h.
 *
 * The worker ("wifi_mgr", core 0, prio 5, PSRAM stack) exists only after the first switch-on. It makes every
 * blocking call (C6 link start, esp_wifi_* RPCs to the C6) and follows the station through the events, which the
 * event handler (default event loop task) only records. The worker never writes flash (its stack is in PSRAM):
 * the saved networks and the preferences are written by wifi_manager_service() from the UI timer.
 */
#include "wifi_manager.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "esp_event.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_netif_sntp.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "nvs.h"

#include "esp_hosted_cyberdeck.h"

#include "bt_manager.h"
#include "c6_link.h"
#include "msglog.h"

static const char *TAG = "wifi_mgr";

/* Internal RAM needed before the C6 link / lwIP start. Measured on the Waveshare 7B: see docs/WIFI.md. */
#define MIN_FREE_INTERNAL (40 * 1024)
#define CONNECT_TIMEOUT_MS 20000
#define SCAN_TIMEOUT_MS 12000
#define RSSI_POLL_MS 5000
#define AUTH_FAIL_LIMIT 2      /* wrong-password reports before a saved network is given up */
#define USER_RETRIES 2         /* quick retries of a connection the user asked for */
#define HOSTNAME "sdr7b"

typedef enum {
    CMD_ENABLE,
    CMD_DISABLE,
    CMD_SCAN,
    CMD_CONNECT,
    CMD_DISCONNECT,
    CMD_FORGET,
} cmd_t;

typedef struct {
    cmd_t cmd;
} msg_t;

/* event bits (handler -> worker) */
#define EV_START BIT0
#define EV_ASSOC BIT1
#define EV_DISC BIT2
#define EV_SCAN BIT3
#define EV_GOT_IP BIT4
#define EV_LOST_IP BIT5
#define EV_ALL (EV_START | EV_ASSOC | EV_DISC | EV_SCAN | EV_GOT_IP | EV_LOST_IP)

static QueueHandle_t s_q;
static TaskHandle_t s_worker;
static StaticEventGroup_t s_eg_buf;
static EventGroupHandle_t s_eg;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

static wifi_status_t s_st;      /* under s_mux */
static wifi_saved_t *s_saved;   /* PSRAM, under s_mux */
static wifi_ap_t *s_aps;        /* PSRAM, under s_mux */
static int s_naps;
static wifi_ap_record_t *s_recs; /* PSRAM, worker only */

static volatile bool s_enabled;
static volatile bool s_prefs_dirty, s_saved_dirty, s_try_clear, s_crash_guard_tripped;

/* request handed to the worker (under s_mux) */
static struct {
    char ssid[WIFI_SSID_MAX + 1];
    char pass[WIFI_PASS_MAX + 1];
    bool has_pass, save;
} s_req;
static char s_forget_ssid[WIFI_SSID_MAX + 1];

/* worker state */
static bool s_stack_up, s_wifi_up;
static esp_netif_t *s_netif;
static struct {
    char ssid[WIFI_SSID_MAX + 1];
    char pass[WIFI_PASS_MAX + 1];
    bool save;     /* store when it works */
    bool user;     /* asked for now (not an automatic reconnect) */
    int saved_idx; /* saved entry being tried, -1 = none */
} s_cur;
static uint32_t s_deadline, s_next_retry, s_attempts, s_auth_fails, s_skip_mask, s_last_rssi_poll, s_ip_since;
static uint32_t s_rpc_fails;
static bool s_user_disc, s_ignore_disc;
static volatile uint16_t s_ev_reason;
static volatile int8_t s_ev_rssi;
static volatile uint8_t s_ev_channel, s_ev_auth;
static volatile uint32_t s_ev_last; /* last of EV_DISC / EV_GOT_IP, to order them */
static esp_netif_ip_info_t s_ev_ip;

#define MAX_IP_CBS 4
static wifi_ip_cb_t s_ip_cbs[MAX_IP_CBS];

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

const char *wifi_state_name(wifi_state_t s)
{
    static const char *n[WIFI_ST_COUNT] = {"off", "starting", "on, not connected", "scanning", "connecting",
                                           "connected", "reconnecting", "error"};
    return (unsigned)s < WIFI_ST_COUNT ? n[s] : "?";
}

static void set_msg(const char *fmt, ...)
{
    char b[sizeof(s_st.msg)];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(b, sizeof(b), fmt, ap);
    va_end(ap);
    portENTER_CRITICAL(&s_mux);
    memcpy(s_st.msg, b, sizeof(b));
    s_st.gen++;
    portEXIT_CRITICAL(&s_mux);
    ESP_LOGI(TAG, "%s", b);
}

static void set_state(wifi_state_t st)
{
    portENTER_CRITICAL(&s_mux);
    s_st.state = st;
    s_st.gen++;
    portEXIT_CRITICAL(&s_mux);
}

static wifi_state_t get_state(void)
{
    return s_st.state;
}

static void bump_list(void)
{
    portENTER_CRITICAL(&s_mux);
    s_st.list_gen++;
    s_st.gen++;
    portEXIT_CRITICAL(&s_mux);
}

/* ------------------------------------------------------------------ preferences (internal-stack tasks only) */

static void set_try_flag(bool on)
{
    nvs_handle_t h;
    if (nvs_open("wifi", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, "try", on ? 1 : 0);
        nvs_commit(h);
        nvs_close(h);
    }
}

static void prefs_save(void)
{
    nvs_handle_t h;
    if (nvs_open("wifi", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, "on", s_enabled ? 1 : 0);
        nvs_commit(h);
        nvs_close(h);
    }
}

static void saved_save(void)
{
    /* copy to internal RAM first: the flash write runs with the cache off */
    wifi_saved_t *t = heap_caps_malloc(sizeof(*t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!t) {
        s_saved_dirty = true; /* try again later */
        return;
    }
    portENTER_CRITICAL(&s_mux);
    *t = *s_saved;
    portEXIT_CRITICAL(&s_mux);
    nvs_handle_t h;
    if (nvs_open("wifi", NVS_READWRITE, &h) == ESP_OK) {
        if (t->n) {
            nvs_set_blob(h, "nets", t, sizeof(*t));
        } else {
            nvs_erase_key(h, "nets");
        }
        nvs_commit(h);
        nvs_close(h);
    }
    memset(t, 0, sizeof(*t)); /* passwords */
    heap_caps_free(t);
}

static void prefs_load(void)
{
    nvs_handle_t h;
    if (nvs_open("wifi", NVS_READONLY, &h) != ESP_OK) {
        return;
    }
    uint8_t v;
    if (nvs_get_u8(h, "on", &v) == ESP_OK) {
        s_enabled = v != 0;
    }
    if (nvs_get_u8(h, "try", &v) == ESP_OK && v && s_enabled) {
        s_enabled = false; /* crash guard: the last start ended in a reset */
        s_crash_guard_tripped = true;
    }
    size_t len = sizeof(*s_saved);
    if (nvs_get_blob(h, "nets", s_saved, &len) != ESP_OK || len != sizeof(*s_saved) || !wifi_saved_sanitize(s_saved)) {
        wifi_saved_init(s_saved);
    }
    nvs_close(h);
}

void wifi_manager_service(void)
{
    if (!s_q) {
        return;
    }
    if (s_prefs_dirty) {
        s_prefs_dirty = false;
        prefs_save();
    }
    if (s_saved_dirty) {
        s_saved_dirty = false;
        saved_save();
    }
    if (s_try_clear) {
        s_try_clear = false;
        set_try_flag(false);
    }
}

/* ------------------------------------------------------------------ events (default event loop task) */

static void on_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    if (base == WIFI_EVENT) {
        switch (id) {
        case WIFI_EVENT_STA_START:
            xEventGroupSetBits(s_eg, EV_START);
            break;
        case WIFI_EVENT_STA_CONNECTED: {
            const wifi_event_sta_connected_t *e = data;
            if (e) {
                s_ev_channel = e->channel;
                s_ev_auth = (uint8_t)e->authmode;
            }
            xEventGroupSetBits(s_eg, EV_ASSOC);
            break;
        }
        case WIFI_EVENT_STA_DISCONNECTED: {
            const wifi_event_sta_disconnected_t *e = data;
            s_ev_reason = e ? e->reason : 0;
            s_ev_rssi = e ? e->rssi : 0;
            s_ev_last = EV_DISC;
            xEventGroupSetBits(s_eg, EV_DISC);
            break;
        }
        case WIFI_EVENT_SCAN_DONE:
            xEventGroupSetBits(s_eg, EV_SCAN);
            break;
        default:
            break;
        }
    } else if (base == IP_EVENT) {
        if (id == IP_EVENT_STA_GOT_IP) {
            const ip_event_got_ip_t *e = data;
            if (e) {
                s_ev_ip = e->ip_info;
            }
            s_ev_last = EV_GOT_IP;
            xEventGroupSetBits(s_eg, EV_GOT_IP);
        } else if (id == IP_EVENT_STA_LOST_IP) {
            xEventGroupSetBits(s_eg, EV_LOST_IP);
        }
    }
}

/* ------------------------------------------------------------------ helpers */

static wifi_sec_t sec_of(wifi_auth_mode_t a)
{
    switch (a) {
    case WIFI_AUTH_OPEN:
        return WIFI_SEC_OPEN;
    case WIFI_AUTH_WEP:
        return WIFI_SEC_WEP;
    case WIFI_AUTH_WPA_PSK:
    case WIFI_AUTH_WPA_WPA2_PSK:
        return WIFI_SEC_WPA;
    case WIFI_AUTH_WPA2_PSK:
        return WIFI_SEC_WPA2;
    case WIFI_AUTH_WPA3_PSK:
    case WIFI_AUTH_WPA2_WPA3_PSK:
    case WIFI_AUTH_WPA3_EXT_PSK:
    case WIFI_AUTH_WPA3_EXT_PSK_MIXED_MODE:
        return WIFI_SEC_WPA3;
    case WIFI_AUTH_OWE:
        return WIFI_SEC_OWE;
    case WIFI_AUTH_ENTERPRISE:
    case WIFI_AUTH_WPA3_ENT_192:
    case WIFI_AUTH_WPA3_ENTERPRISE:
    case WIFI_AUTH_WPA2_WPA3_ENTERPRISE:
        return WIFI_SEC_ENTERPRISE;
    default:
        return WIFI_SEC_OTHER;
    }
}

static void call_ip_cbs(bool up, const char *ip)
{
    for (int i = 0; i < MAX_IP_CBS; i++) {
        if (s_ip_cbs[i]) {
            s_ip_cbs[i](up, ip);
        }
    }
}

static void clear_ip(void)
{
    portENTER_CRITICAL(&s_mux);
    s_st.ip[0] = s_st.gw[0] = s_st.netmask[0] = s_st.dns[0] = '\0';
    s_st.rssi = 0;
    s_st.gen++;
    portEXIT_CRITICAL(&s_mux);
}

static void wipe_cur(void)
{
    memset(&s_cur, 0, sizeof(s_cur));
    s_cur.saved_idx = -1;
}

/* ------------------------------------------------------------------ bring-up */

static esp_err_t stack_up(void)
{
    if (s_stack_up) {
        return ESP_OK;
    }
    esp_err_t err = esp_netif_init();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        return err;
    }
    err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        return err;
    }
    s_netif = esp_netif_create_default_wifi_sta();
    if (!s_netif) {
        return ESP_ERR_NO_MEM;
    }
    esp_netif_set_hostname(s_netif, HOSTNAME);
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_event, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_event, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_LOST_IP, on_event, NULL));
    s_stack_up = true;
    return ESP_OK;
}

static esp_err_t wifi_up(void)
{
    if (s_wifi_up) {
        return ESP_OK;
    }
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    esp_err_t err = esp_wifi_init(&cfg);
    if (err != ESP_OK) {
        return err;
    }
    esp_wifi_set_storage(WIFI_STORAGE_RAM); /* the P4 keeps the passwords, the C6 writes nothing */
    err = esp_wifi_set_mode(WIFI_MODE_STA);
    if (err == ESP_OK) {
        xEventGroupClearBits(s_eg, EV_START);
        err = esp_wifi_start();
    }
    if (err != ESP_OK) {
        esp_wifi_deinit();
        return err;
    }
    xEventGroupWaitBits(s_eg, EV_START, pdTRUE, pdFALSE, pdMS_TO_TICKS(3000));
    /* Without Bluetooth the station listens all the time: modem sleep makes the access point hold packets back and
     * deliver them in bursts (AirPlay audio arrived late / was lost). With Bluetooth the C6 needs modem sleep for its
     * radio sharing. */
    if (!bt_manager_enabled()) {
        const esp_err_t pe = esp_wifi_set_ps(WIFI_PS_NONE);
        ESP_LOGI(TAG, "power save off: %s", esp_err_to_name(pe));
    }
    uint8_t mac[6];
    if (esp_wifi_get_mac(WIFI_IF_STA, mac) == ESP_OK) {
        portENTER_CRITICAL(&s_mux);
        snprintf(s_st.mac, sizeof(s_st.mac), "%02X:%02X:%02X:%02X:%02X:%02X", mac[0], mac[1], mac[2], mac[3], mac[4],
                 mac[5]);
        portEXIT_CRITICAL(&s_mux);
    }
    s_wifi_up = true;
    return ESP_OK;
}

static void wifi_down(void)
{
    if (!s_wifi_up) {
        return;
    }
    s_ignore_disc = true;
    esp_wifi_disconnect();
    esp_wifi_stop();
    esp_wifi_deinit();
    s_wifi_up = false;
    xEventGroupClearBits(s_eg, EV_ALL);
    s_ignore_disc = false;
}

/* ------------------------------------------------------------------ connection */

static void attempt(void)
{
    wifi_config_t c;
    memset(&c, 0, sizeof(c));
    memcpy(c.sta.ssid, s_cur.ssid, strnlen(s_cur.ssid, sizeof(c.sta.ssid)));
    memcpy(c.sta.password, s_cur.pass, strnlen(s_cur.pass, sizeof(c.sta.password)));
    c.sta.threshold.authmode = WIFI_AUTH_OPEN; /* any security: the network decides */
    c.sta.pmf_cfg.capable = true;
    c.sta.sae_pwe_h2e = WPA3_SAE_PWE_BOTH;
    c.sta.scan_method = WIFI_ALL_CHANNEL_SCAN;
    c.sta.sort_method = WIFI_CONNECT_AP_BY_SIGNAL;
    xEventGroupClearBits(s_eg, EV_DISC | EV_GOT_IP | EV_ASSOC);
    esp_err_t err = esp_wifi_set_config(WIFI_IF_STA, &c);
    memset(&c, 0, sizeof(c));
    if (err == ESP_OK) {
        err = esp_wifi_connect();
    }
    portENTER_CRITICAL(&s_mux);
    memcpy(s_st.ssid, s_cur.ssid, sizeof(s_st.ssid));
    s_st.state = WIFI_ST_CONNECTING;
    s_st.gen++;
    portEXIT_CRITICAL(&s_mux);
    s_deadline = now_ms() + CONNECT_TIMEOUT_MS;
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "connect request failed: %s", esp_err_to_name(err));
        s_deadline = now_ms(); /* handled as a failed attempt by poll() */
    }
}

/* drop the current association quietly (no retry for the event it causes) */
static void quiet_disconnect(void)
{
    if (get_state() == WIFI_ST_CONNECTED || get_state() == WIFI_ST_CONNECTING) {
        s_ignore_disc = true;
        xEventGroupClearBits(s_eg, EV_DISC);
        esp_wifi_disconnect();
        xEventGroupWaitBits(s_eg, EV_DISC, pdTRUE, pdFALSE, pdMS_TO_TICKS(1500));
        s_ignore_disc = false;
        if (get_state() == WIFI_ST_CONNECTED) {
            call_ip_cbs(false, "");
        }
    }
    clear_ip();
}

static bool start_saved(int idx, bool user)
{
    if (idx < 0) {
        return false;
    }
    wipe_cur();
    portENTER_CRITICAL(&s_mux);
    const bool ok = (uint32_t)idx < s_saved->n;
    if (ok) {
        memcpy(s_cur.ssid, s_saved->c[idx].ssid, sizeof(s_cur.ssid));
        memcpy(s_cur.pass, s_saved->c[idx].pass, sizeof(s_cur.pass));
    }
    portEXIT_CRITICAL(&s_mux);
    if (!ok) {
        return false;
    }
    s_cur.saved_idx = idx;
    s_cur.user = user;
    s_auth_fails = 0;
    set_msg("Connecting to %s...", s_cur.ssid);
    attempt();
    return true;
}

static int do_scan_inner(void)
{
    xEventGroupClearBits(s_eg, EV_SCAN);
    wifi_scan_config_t sc;
    memset(&sc, 0, sizeof(sc));
    sc.show_hidden = false;
    sc.scan_type = WIFI_SCAN_TYPE_ACTIVE;
    esp_err_t err = esp_wifi_scan_start(&sc, false);
    if (err != ESP_OK) {
        set_msg("Scan refused (%s)", esp_err_to_name(err));
        return -1;
    }
    const EventBits_t b = xEventGroupWaitBits(s_eg, EV_SCAN, pdTRUE, pdFALSE, pdMS_TO_TICKS(SCAN_TIMEOUT_MS));
    if (!(b & EV_SCAN)) {
        esp_wifi_scan_stop();
        set_msg("Scan timed out");
        return -1;
    }
    uint16_t found = 0;
    err = esp_wifi_scan_get_ap_num(&found);
    ESP_LOGI(TAG, "scan: %u access points (%s)", found, esp_err_to_name(err));
    uint16_t n = found < WIFI_MAX_APS ? found : WIFI_MAX_APS;
    memset(s_recs, 0, WIFI_MAX_APS * sizeof(wifi_ap_record_t));
    if (n > 0) {
        /* esp_hosted answers "no AP" with an error: ask only for what is there */
        err = esp_wifi_scan_get_ap_records(&n, s_recs);
        if (err != ESP_OK) {
            set_msg("Scan results not read (%s)", esp_err_to_name(err));
            return -1;
        }
    } else {
        esp_wifi_clear_ap_list();
    }
    wifi_ap_t raw[WIFI_MAX_APS];
    for (int i = 0; i < n && i < WIFI_MAX_APS; i++) {
        memset(&raw[i], 0, sizeof(raw[i]));
        memcpy(raw[i].ssid, s_recs[i].ssid, WIFI_SSID_MAX);
        raw[i].ssid[WIFI_SSID_MAX] = '\0';
        raw[i].rssi = s_recs[i].rssi;
        raw[i].channel = s_recs[i].primary;
        raw[i].sec = (uint8_t)sec_of(s_recs[i].authmode);
    }
    wifi_ap_t merged[WIFI_MAX_APS];
    const int m = wifi_aps_merge(raw, n < WIFI_MAX_APS ? n : WIFI_MAX_APS, merged, WIFI_MAX_APS);
    portENTER_CRITICAL(&s_mux);
    wifi_aps_mark(merged, m, s_saved, s_st.state == WIFI_ST_CONNECTED ? s_st.ssid : NULL);
    memcpy(s_aps, merged, (size_t)m * sizeof(wifi_ap_t));
    s_naps = m;
    s_st.scans++;
    portEXIT_CRITICAL(&s_mux);
    bump_list();
    return m;
}

/* the best saved network in range (scans first); -1 = none */
static int pick_saved(void)
{
    if (s_saved->n == 0) {
        return -1;
    }
    const wifi_state_t was = get_state();
    set_state(WIFI_ST_SCANNING);
    const int m = do_scan_inner();
    set_state(was);
    portENTER_CRITICAL(&s_mux);
    const int idx = m >= 0 ? wifi_pick_saved(s_saved, s_aps, s_naps, s_skip_mask) : wifi_pick_saved(s_saved, NULL, 0, s_skip_mask);
    portEXIT_CRITICAL(&s_mux);
    return idx;
}

static void go_idle(void)
{
    set_state(WIFI_ST_IDLE);
    portENTER_CRITICAL(&s_mux);
    s_st.next_retry_s = 0;
    portEXIT_CRITICAL(&s_mux);
}

static void schedule_retry(void)
{
    s_next_retry = now_ms() + wifi_backoff_ms(s_attempts);
    portENTER_CRITICAL(&s_mux);
    s_st.state = WIFI_ST_RECONNECTING;
    s_st.next_retry_s = wifi_backoff_ms(s_attempts) / 1000;
    s_st.gen++;
    portEXIT_CRITICAL(&s_mux);
    s_attempts++;
}

/* an attempt ended without an address */
static void attempt_failed(uint16_t reason)
{
    portENTER_CRITICAL(&s_mux);
    s_st.last_reason = reason;
    portEXIT_CRITICAL(&s_mux);
    const char *why = reason ? wifi_reason_text(reason) : "no answer";
    if (wifi_reason_is_auth(reason)) {
        s_auth_fails++;
        /* a password typed now: no retry; a saved one: twice (a single report can be a glitch) */
        if (s_cur.user || s_auth_fails >= AUTH_FAIL_LIMIT) {
            if (s_cur.saved_idx >= 0 && s_cur.saved_idx < 32) {
                s_skip_mask |= 1u << s_cur.saved_idx;
            }
            esp_wifi_disconnect();
            set_msg("%s: %s", s_cur.ssid, why);
            msglog_add(MSG_SYS, "Wi-Fi: %s - %s", s_cur.ssid, why);
            /* another saved network in range? */
            if (!s_cur.user) {
                const int idx = pick_saved();
                if (idx >= 0 && start_saved(idx, false)) {
                    return;
                }
            }
            wipe_cur();
            go_idle();
            return;
        }
    }
    if (s_cur.user && s_attempts >= USER_RETRIES) {
        esp_wifi_disconnect();
        if (s_cur.saved_idx < 0) {
            set_msg("%s: %s", s_cur.ssid, why);
            wipe_cur(); /* a new network (or a new password) that did not work: nothing kept */
            go_idle();
            return;
        }
        s_cur.user = false; /* a saved network: keep trying in the background */
    }
    set_msg("%s: %s - retrying", s_cur.ssid, why);
    schedule_retry();
}

/* the clock (saved songs, DAB-less clocks): once per boot, SNTP keeps it in sync afterwards */
static void time_sync_start(void)
{
    static bool started;
    if (started || !CONFIG_SDR7B_NTP_SERVER[0]) {
        return;
    }
    started = true;
    setenv("TZ", CONFIG_SDR7B_TZ, 1);
    tzset();
    esp_sntp_config_t cfg = ESP_NETIF_SNTP_DEFAULT_CONFIG(CONFIG_SDR7B_NTP_SERVER);
    cfg.start = true;
    if (esp_netif_sntp_init(&cfg) != ESP_OK) {
        ESP_LOGW(TAG, "SNTP did not start");
    }
}

static void got_ip(void)
{
    esp_netif_ip_info_t ip = s_ev_ip;
    char ips[16], gws[16], nms[16], dns[16] = "";
    esp_ip4addr_ntoa(&ip.ip, ips, sizeof(ips));
    esp_ip4addr_ntoa(&ip.gw, gws, sizeof(gws));
    esp_ip4addr_ntoa(&ip.netmask, nms, sizeof(nms));
    esp_netif_dns_info_t d;
    if (s_netif && esp_netif_get_dns_info(s_netif, ESP_NETIF_DNS_MAIN, &d) == ESP_OK) {
        esp_ip4addr_ntoa(&d.ip.u_addr.ip4, dns, sizeof(dns));
    }
    wifi_ap_record_t ap;
    const bool have_ap = esp_wifi_sta_get_ap_info(&ap) == ESP_OK;
    s_ip_since = now_ms();
    s_attempts = 0;
    s_auth_fails = 0;
    s_skip_mask = 0;
    s_rpc_fails = 0;
    s_last_rssi_poll = now_ms();
    const bool save = s_cur.save;
    portENTER_CRITICAL(&s_mux);
    snprintf(s_st.ip, sizeof(s_st.ip), "%s", ips);
    snprintf(s_st.gw, sizeof(s_st.gw), "%s", gws);
    snprintf(s_st.netmask, sizeof(s_st.netmask), "%s", nms);
    snprintf(s_st.dns, sizeof(s_st.dns), "%s", dns);
    memcpy(s_st.ssid, s_cur.ssid, sizeof(s_st.ssid));
    if (have_ap) {
        s_st.rssi = ap.rssi;
        s_st.channel = ap.primary;
        s_st.sec = (uint8_t)sec_of(ap.authmode);
    } else {
        s_st.channel = s_ev_channel;
        s_st.sec = (uint8_t)sec_of((wifi_auth_mode_t)s_ev_auth);
    }
    s_st.last_reason = 0;
    s_st.next_retry_s = 0;
    s_st.connects++;
    s_st.state = WIFI_ST_CONNECTED;
    if (save) {
        wifi_saved_put(s_saved, s_cur.ssid, s_cur.pass);
    } else {
        wifi_saved_touch(s_saved, s_cur.ssid);
    }
    /* the saved entry is now the first one */
    s_cur.saved_idx = wifi_saved_find(s_saved, s_cur.ssid);
    s_cur.save = false;
    wifi_aps_mark(s_aps, s_naps, s_saved, s_st.ssid);
    s_st.list_gen++;
    s_st.gen++;
    portEXIT_CRITICAL(&s_mux);
    s_saved_dirty = true;
    s_cur.user = false;
    set_msg("Connected to %s - %s", s_cur.ssid, ips);
    msglog_add(MSG_SYS, "Wi-Fi: connected to %s, %s", s_cur.ssid, ips);
    time_sync_start();
    call_ip_cbs(true, ips);
}

static void link_lost(uint16_t reason)
{
    portENTER_CRITICAL(&s_mux);
    s_st.link_losses++;
    s_st.last_reason = reason;
    portEXIT_CRITICAL(&s_mux);
    clear_ip();
    call_ip_cbs(false, "");
    msglog_add(MSG_SYS, "Wi-Fi: lost %s (%s)", s_cur.ssid, wifi_reason_text(reason));
    s_attempts = 0;
    if (wifi_reason_is_auth(reason)) {
        attempt_failed(reason);
        return;
    }
    set_msg("Lost %s (%s) - reconnecting", s_cur.ssid, wifi_reason_text(reason));
    schedule_retry();
}

/* ------------------------------------------------------------------ requests (worker) */

static void do_enable(void)
{
    if (get_state() != WIFI_ST_OFF && get_state() != WIFI_ST_ERROR) {
        return;
    }
    set_state(WIFI_ST_STARTING);
    if (!c6_link_is_up()) {
        set_msg("Connecting to the ESP32-C6 over SDIO...");
    }
    char why[96];
    esp_err_t err = c6_link_up(MIN_FREE_INTERNAL, 15000, why, sizeof(why));
    if (err != ESP_OK) {
        set_msg("%s%s", why, err == ESP_ERR_NO_MEM ? " - restart the board to use Wi-Fi" : "");
        set_state(WIFI_ST_ERROR);
        s_try_clear = true;
        return;
    }
    const size_t before = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    err = stack_up();
    if (err == ESP_OK) {
        set_msg("Starting the Wi-Fi station...");
        err = wifi_up();
    }
    s_try_clear = true;
    if (err != ESP_OK) {
        set_msg("Wi-Fi start failed (%s)", esp_err_to_name(err));
        set_state(WIFI_ST_ERROR);
        return;
    }
    ESP_LOGI(TAG, "Wi-Fi on: internal heap %u KB free (was %u KB)",
             (unsigned)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024), (unsigned)(before / 1024));
    go_idle();
    s_user_disc = false;
    s_skip_mask = 0;
    s_attempts = 0;
    const int idx = pick_saved();
    if (idx >= 0) {
        start_saved(idx, false);
    } else {
        set_msg(s_saved->n ? "Wi-Fi on - no saved network in range" : "Wi-Fi on - choose a network");
        if (s_saved->n) {
            /* keep looking for the saved ones */
            wipe_cur();
            s_cur.saved_idx = -1;
            schedule_retry();
        }
    }
}

static void do_disable(void)
{
    if (get_state() == WIFI_ST_OFF) {
        return;
    }
    if (get_state() == WIFI_ST_CONNECTED) {
        call_ip_cbs(false, "");
    }
    wifi_down();
    clear_ip();
    wipe_cur();
    portENTER_CRITICAL(&s_mux);
    s_st.ssid[0] = '\0';
    s_st.next_retry_s = 0;
    s_naps = 0;
    s_st.list_gen++;
    portEXIT_CRITICAL(&s_mux);
    set_state(WIFI_ST_OFF);
    set_msg("Wi-Fi off%s", s_stack_up ? " (lwIP memory is released at the next restart)" : "");
}

static void do_scan(void)
{
    const wifi_state_t st = get_state();
    if (st == WIFI_ST_OFF || st == WIFI_ST_STARTING || st == WIFI_ST_ERROR) {
        set_msg("Switch Wi-Fi on first");
        return;
    }
    if (st == WIFI_ST_CONNECTING) {
        set_msg("Busy connecting - scan again in a moment");
        return;
    }
    set_state(WIFI_ST_SCANNING);
    set_msg("Scanning...");
    const int m = do_scan_inner();
    set_state(st);
    if (m >= 0) {
        set_msg("%d network%s found", m, m == 1 ? "" : "s");
    }
}

static void do_connect(void)
{
    const wifi_state_t st = get_state();
    if (st == WIFI_ST_OFF || st == WIFI_ST_STARTING || st == WIFI_ST_ERROR) {
        set_msg("Switch Wi-Fi on first");
        return;
    }
    char ssid[WIFI_SSID_MAX + 1], pass[WIFI_PASS_MAX + 1];
    bool has_pass, save;
    portENTER_CRITICAL(&s_mux);
    memcpy(ssid, s_req.ssid, sizeof(ssid));
    memcpy(pass, s_req.pass, sizeof(pass));
    has_pass = s_req.has_pass;
    save = s_req.save;
    memset(&s_req, 0, sizeof(s_req));
    const int saved_idx = wifi_saved_find(s_saved, ssid);
    if (!has_pass && saved_idx >= 0) {
        memcpy(pass, s_saved->c[saved_idx].pass, sizeof(pass));
    }
    portEXIT_CRITICAL(&s_mux);
    if (!wifi_ssid_ok(ssid)) {
        set_msg("No network name");
        return;
    }
    quiet_disconnect();
    wipe_cur();
    memcpy(s_cur.ssid, ssid, sizeof(s_cur.ssid));
    memcpy(s_cur.pass, pass, sizeof(s_cur.pass));
    memset(pass, 0, sizeof(pass));
    s_cur.save = save || (has_pass && saved_idx >= 0); /* a new password for a saved network replaces it */
    s_cur.user = true;
    s_cur.saved_idx = has_pass ? -1 : saved_idx;
    s_user_disc = false;
    s_attempts = 0;
    s_auth_fails = 0;
    s_skip_mask = 0;
    set_msg("Connecting to %s...", ssid);
    attempt();
}

static void do_disconnect(void)
{
    const wifi_state_t st = get_state();
    if (st == WIFI_ST_OFF || st == WIFI_ST_STARTING || st == WIFI_ST_ERROR) {
        return;
    }
    s_user_disc = true;
    quiet_disconnect();
    wipe_cur();
    portENTER_CRITICAL(&s_mux);
    s_st.ssid[0] = '\0';
    wifi_aps_mark(s_aps, s_naps, s_saved, NULL);
    s_st.list_gen++;
    portEXIT_CRITICAL(&s_mux);
    go_idle();
    set_msg("Disconnected (reconnects at the next switch-on or when you pick a network)");
}

static void do_forget(void)
{
    char ssid[WIFI_SSID_MAX + 1];
    portENTER_CRITICAL(&s_mux);
    memcpy(ssid, s_forget_ssid, sizeof(ssid));
    const bool found = wifi_saved_del(s_saved, ssid);
    wifi_aps_mark(s_aps, s_naps, s_saved, s_st.state == WIFI_ST_CONNECTED ? s_st.ssid : NULL);
    s_st.list_gen++;
    portEXIT_CRITICAL(&s_mux);
    if (!found) {
        set_msg("%s is not saved", ssid);
        return;
    }
    s_saved_dirty = true;
    s_skip_mask = 0; /* indices moved */
    if (!strncmp(s_cur.ssid, ssid, sizeof(ssid))) {
        const wifi_state_t st = get_state();
        if (st == WIFI_ST_CONNECTED || st == WIFI_ST_CONNECTING || st == WIFI_ST_RECONNECTING) {
            quiet_disconnect();
            wipe_cur();
            portENTER_CRITICAL(&s_mux);
            s_st.ssid[0] = '\0';
            portEXIT_CRITICAL(&s_mux);
            go_idle();
        }
    } else if (s_cur.saved_idx >= 0) {
        s_cur.saved_idx = wifi_saved_find(s_saved, s_cur.ssid);
    }
    set_msg("Forgot %s", ssid);
}

/* ------------------------------------------------------------------ worker */

static void handle_ip(void)
{
    const wifi_state_t st = get_state();
    if (st == WIFI_ST_CONNECTING || st == WIFI_ST_RECONNECTING) {
        got_ip();
    }
}

static void handle_disc(void)
{
    if (s_ignore_disc || s_user_disc) {
        return;
    }
    const uint16_t r = s_ev_reason;
    const wifi_state_t st = get_state();
    if (st == WIFI_ST_CONNECTED) {
        link_lost(r);
    } else if (st == WIFI_ST_CONNECTING) {
        attempt_failed(r);
    }
}

static void poll(void)
{
    const uint32_t now = now_ms();
    const EventBits_t b = xEventGroupClearBits(s_eg, EV_DISC | EV_GOT_IP | EV_LOST_IP | EV_ASSOC);
    const wifi_state_t st = get_state();
    if (st == WIFI_ST_OFF || st == WIFI_ST_STARTING) {
        return;
    }
    const bool disc = (b & EV_DISC) != 0, ip = (b & EV_GOT_IP) != 0;
    /* both in one round (100 ms): handle them in the order they came */
    if (disc && ip && s_ev_last == EV_GOT_IP) {
        handle_disc();
        handle_ip();
    } else {
        if (ip) {
            handle_ip();
        }
        if (disc) {
            handle_disc();
        }
    }
    if ((b & EV_LOST_IP) && get_state() == WIFI_ST_CONNECTED) {
        link_lost(0);
    }

    const wifi_state_t s2 = get_state();
    if (s2 == WIFI_ST_CONNECTING && (int32_t)(now - s_deadline) >= 0) {
        esp_wifi_disconnect();
        xEventGroupClearBits(s_eg, EV_DISC);
        attempt_failed(0);
    } else if (s2 == WIFI_ST_RECONNECTING && (int32_t)(now - s_next_retry) >= 0) {
        if (s_cur.ssid[0] && (s_attempts % 3 != 0 || s_saved->n <= 1)) {
            set_msg("Reconnecting to %s (attempt %u)...", s_cur.ssid, (unsigned)s_attempts);
            attempt();
        } else {
            /* every third try (or nothing chosen yet): look for any saved network in range */
            const int idx = pick_saved();
            if (idx >= 0) {
                const uint32_t a = s_attempts;
                start_saved(idx, false);
                s_attempts = a;
            } else {
                set_msg("No saved network in range - looking again in %u s",
                        (unsigned)(wifi_backoff_ms(s_attempts) / 1000));
                schedule_retry();
            }
        }
    } else if (s2 == WIFI_ST_CONNECTED && now - s_last_rssi_poll >= RSSI_POLL_MS) {
        s_last_rssi_poll = now;
        wifi_ap_record_t ap;
        const esp_err_t err = esp_wifi_sta_get_ap_info(&ap);
        if (err == ESP_OK) {
            s_rpc_fails = 0;
            portENTER_CRITICAL(&s_mux);
            s_st.rssi = ap.rssi;
            s_st.channel = ap.primary;
            s_st.gen++;
            portEXIT_CRITICAL(&s_mux);
        } else if (err == ESP_ERR_WIFI_NOT_CONNECT) {
            link_lost(0); /* the event was missed */
        } else if (++s_rpc_fails >= 3) {
            ESP_LOGW(TAG, "C6 does not answer Wi-Fi requests (%s)", esp_err_to_name(err));
        }
    }
    portENTER_CRITICAL(&s_mux);
    s_st.connected_s = s_st.state == WIFI_ST_CONNECTED ? (now - s_ip_since) / 1000 : 0;
    if (s_st.state == WIFI_ST_RECONNECTING) {
        s_st.next_retry_s = (int32_t)(s_next_retry - now) > 0 ? (s_next_retry - now + 999) / 1000 : 0;
    }
    portEXIT_CRITICAL(&s_mux);
}

/* The C6 restarted (Bluetooth firmware tools, a C6 reset): its Wi-Fi state is gone - start the station again
 * once the link is back. Never resets the C6 itself while a firmware install runs. */
static void check_link(void)
{
    static uint32_t down_since;
    if (!s_wifi_up) {
        return;
    }
    if (c6_link_is_up()) {
        down_since = 0;
        return;
    }
    const uint32_t now = now_ms();
    if (!down_since) {
        down_since = now ? now : 1;
        if (get_state() == WIFI_ST_CONNECTED) {
            call_ip_cbs(false, "");
        }
        clear_ip();
        set_state(WIFI_ST_STARTING);
        set_msg("ESP32-C6 link lost - Wi-Fi restarts when it is back");
        msglog_add(MSG_SYS, "Wi-Fi: ESP32-C6 link lost");
        return;
    }
    if (bt_manager_c6_busy() || now - down_since < 5000) {
        return;
    }
    char why[96];
    if (c6_link_up(0, 15000, why, sizeof(why)) != ESP_OK) {
        down_since = now; /* try again in 5 s */
        return;
    }
    down_since = 0;
    s_wifi_up = false; /* the C6 forgot it */
    char keep[WIFI_SSID_MAX + 1];
    memcpy(keep, s_cur.ssid, sizeof(keep));
    if (wifi_up() != ESP_OK) {
        set_state(WIFI_ST_ERROR);
        set_msg("Wi-Fi did not restart after the C6 came back");
        return;
    }
    go_idle();
    const int idx = wifi_saved_find(s_saved, keep);
    if (idx >= 0) {
        start_saved(idx, false);
    } else {
        const int p = pick_saved();
        if (p >= 0) {
            start_saved(p, false);
        } else {
            set_msg("Wi-Fi restarted after the C6 came back");
        }
    }
}

static void worker(void *arg)
{
    (void)arg;
    for (;;) {
        msg_t m;
        if (xQueueReceive(s_q, &m, pdMS_TO_TICKS(100)) == pdTRUE) {
            switch (m.cmd) {
            case CMD_ENABLE:
                do_enable();
                break;
            case CMD_DISABLE:
                do_disable();
                break;
            case CMD_SCAN:
                do_scan();
                break;
            case CMD_CONNECT:
                do_connect();
                break;
            case CMD_DISCONNECT:
                do_disconnect();
                break;
            case CMD_FORGET:
                do_forget();
                break;
            }
        }
        check_link();
        poll();
        portENTER_CRITICAL(&s_mux);
        s_st.c6_shared = bt_manager_enabled();
        portEXIT_CRITICAL(&s_mux);
    }
}

static bool ensure_worker(void)
{
    if (s_worker) {
        return true;
    }
    if (!s_recs) {
        s_recs = heap_caps_calloc(WIFI_MAX_APS, sizeof(wifi_ap_record_t), MALLOC_CAP_SPIRAM);
        if (!s_recs) {
            return false;
        }
    }
    if (xTaskCreatePinnedToCoreWithCaps(worker, "wifi_mgr", 8 * 1024, NULL, 5, &s_worker, 0,
                                        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS) {
        s_worker = NULL;
        set_msg("Wi-Fi manager: out of memory");
        return false;
    }
    return true;
}

static bool post(cmd_t c)
{
    if (!s_q || !s_worker) {
        return false;
    }
    const msg_t m = {c};
    return xQueueSend(s_q, &m, 0) == pdTRUE;
}

/* ------------------------------------------------------------------ API */

esp_err_t wifi_manager_start(void)
{
    if (s_q) {
        return ESP_OK;
    }
    s_saved = heap_caps_calloc(1, sizeof(wifi_saved_t), MALLOC_CAP_SPIRAM);
    s_aps = heap_caps_calloc(WIFI_MAX_APS, sizeof(wifi_ap_t), MALLOC_CAP_SPIRAM);
    s_q = xQueueCreate(6, sizeof(msg_t));
    s_eg = xEventGroupCreateStatic(&s_eg_buf);
    if (!s_saved || !s_aps || !s_q || !s_eg) {
        return ESP_ERR_NO_MEM;
    }
    wifi_saved_init(s_saved);
    prefs_load();
    wipe_cur();
    snprintf(s_st.hostname, sizeof(s_st.hostname), "%s", HOSTNAME);
    s_st.enabled = s_enabled;
    s_st.state = WIFI_ST_OFF;
    s_st.crash_guard = s_crash_guard_tripped;
    if (s_crash_guard_tripped) {
        prefs_save();
        set_try_flag(false);
        snprintf(s_st.msg, sizeof(s_st.msg), "Wi-Fi was switched off: the last start ended in a reset");
        msglog_add(MSG_SYS, "Wi-Fi switched off: the last start ended in a reset");
    }
    ESP_LOGI(TAG, "Wi-Fi %s, %u saved network%s%s", s_enabled ? "on" : "off", (unsigned)s_saved->n,
             s_saved->n == 1 ? "" : "s", s_crash_guard_tripped ? " (crash guard)" : "");
    if (s_enabled) {
        set_try_flag(true); /* crash guard: cleared by wifi_manager_service() once the start is over */
        if (!ensure_worker()) {
            return ESP_ERR_NO_MEM;
        }
        post(CMD_ENABLE);
    }
    return ESP_OK;
}

bool wifi_manager_set_enabled(bool on)
{
    if (!s_q) {
        return false;
    }
    if (on == s_enabled && (on ? s_st.state != WIFI_ST_ERROR : s_st.state == WIFI_ST_OFF)) {
        return true;
    }
    s_enabled = on;
    prefs_save();
    portENTER_CRITICAL(&s_mux);
    s_st.enabled = on;
    s_st.crash_guard = false;
    s_st.gen++;
    portEXIT_CRITICAL(&s_mux);
    if (!on && !s_worker) {
        return true;
    }
    if (on) {
        set_try_flag(true);
        if (!ensure_worker()) {
            return false;
        }
    }
    return post(on ? CMD_ENABLE : CMD_DISABLE);
}

bool wifi_manager_scan(void)
{
    return post(CMD_SCAN);
}

bool wifi_manager_connect(const char *ssid, const char *pass, bool save)
{
    if (!wifi_ssid_ok(ssid) || (pass && strlen(pass) > WIFI_PASS_MAX)) {
        return false;
    }
    portENTER_CRITICAL(&s_mux);
    memset(&s_req, 0, sizeof(s_req));
    memcpy(s_req.ssid, ssid, strlen(ssid));
    if (pass) {
        memcpy(s_req.pass, pass, strlen(pass));
        s_req.has_pass = true;
    }
    s_req.save = save;
    portEXIT_CRITICAL(&s_mux);
    return post(CMD_CONNECT);
}

bool wifi_manager_disconnect(void)
{
    return post(CMD_DISCONNECT);
}

bool wifi_manager_forget(const char *ssid)
{
    if (!wifi_ssid_ok(ssid) || !s_q) {
        return false;
    }
    if (!s_worker) {
        /* Wi-Fi never started this boot: edit the list here */
        portENTER_CRITICAL(&s_mux);
        const bool found = wifi_saved_del(s_saved, ssid);
        s_st.list_gen++;
        portEXIT_CRITICAL(&s_mux);
        if (found) {
            s_saved_dirty = true;
        }
        return found;
    }
    portENTER_CRITICAL(&s_mux);
    snprintf(s_forget_ssid, sizeof(s_forget_ssid), "%s", ssid);
    portEXIT_CRITICAL(&s_mux);
    return post(CMD_FORGET);
}

void wifi_manager_get_status(wifi_status_t *out)
{
    portENTER_CRITICAL(&s_mux);
    *out = s_st;
    portEXIT_CRITICAL(&s_mux);
}

int wifi_manager_get_aps(wifi_ap_t *out, int max)
{
    if (!s_aps) {
        return 0;
    }
    portENTER_CRITICAL(&s_mux);
    const int n = s_naps < max ? s_naps : max;
    memcpy(out, s_aps, (size_t)n * sizeof(wifi_ap_t));
    portEXIT_CRITICAL(&s_mux);
    return n;
}

int wifi_manager_get_saved(char ssids[][WIFI_SSID_MAX + 1], int max)
{
    if (!s_saved) {
        return 0;
    }
    portENTER_CRITICAL(&s_mux);
    int n = (int)s_saved->n < max ? (int)s_saved->n : max;
    for (int i = 0; i < n; i++) {
        memcpy(ssids[i], s_saved->c[i].ssid, WIFI_SSID_MAX + 1);
    }
    portEXIT_CRITICAL(&s_mux);
    return n;
}

bool wifi_manager_connected(void)
{
    return s_st.state == WIFI_ST_CONNECTED;
}

void wifi_manager_on_ip(wifi_ip_cb_t cb)
{
    for (int i = 0; i < MAX_IP_CBS; i++) {
        if (!s_ip_cbs[i] || s_ip_cbs[i] == cb) {
            s_ip_cbs[i] = cb;
            return;
        }
    }
}

void wifi_manager_print_diag(void)
{
    printf("internal heap %u KB free (largest block %u B), PSRAM %u KB free\n",
           (unsigned)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024),
           (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
           (unsigned)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024));
    printf("C6 link %s, lwIP %s, station %s, worker %s\n", c6_link_is_up() ? "up" : c6_link_started() ? "down" : "not started",
           s_stack_up ? "up" : "not started", s_wifi_up ? "started" : "stopped", s_worker ? "running" : "not created");
    if (c6_link_started()) {
        esp_hosted_cyberdeck_pkt_stats_t p;
        esp_hosted_cyberdeck_pkt_stats(&p);
        printf("packets: rx %lu, tx %lu sent / %lu dropped (C6 queue full %lu times%s)\n", (unsigned long)p.rx_in,
               (unsigned long)p.tx_out, (unsigned long)p.tx_drop, (unsigned long)p.throttle_starts,
               p.throttling ? ", throttling now" : "");
        printf("esp_hosted: stale RPC responses %lu, NULL copies %lu\n",
               (unsigned long)esp_hosted_cyberdeck_stale_responses(),
               (unsigned long)esp_hosted_cyberdeck_null_copies());
    }
    printf("worker: attempts %u, auth failures %u, skip mask 0x%x, RPC failures %u\n", (unsigned)s_attempts,
           (unsigned)s_auth_fails, (unsigned)s_skip_mask, (unsigned)s_rpc_fails);
}
