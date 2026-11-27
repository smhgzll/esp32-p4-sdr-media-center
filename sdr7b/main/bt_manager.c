/*
 * Bluetooth manager - see bt_manager.h.
 *
 * Threads: one worker task ("bt_mgr", core 0) that exists only while Bluetooth is (or was, this boot) switched on -
 * with Bluetooth off nothing of it takes memory or CPU. It runs every request and every blocking host call, polls
 * the hosts' status (250 ms), drives bt_sm, sets the sink transport and runs the Classic reconnect timer. Its stack
 * is in PSRAM: the SDR firmware leaves only ~16 kB of internal heap while the RTL-SDR streams (measured), so the
 * worker never touches flash. NVS writes (preferences, bonds, the crash-guard flag) happen in
 * bt_manager_service(), called from the UI timer (internal stack), or directly in the requesting UI / console task.
 * The hosts' key/value callbacks run on their own PSRAM-stack threads and only touch the RAM cache (bt_kvcache).
 */
#include "bt_manager.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "nvs.h"

#include "esp_hosted_api.h"
#include "esp_hosted_cyberdeck.h"
#include "bt_classic.h"
#include "le_audio.h"

#include "audio_out.h"
#include "audio_route.h"
#include "bt_kvcache.h"
#include "msglog.h"

static const char *TAG = "bt_mgr";

/* Internal RAM checked before the esp_hosted transport starts (its allocation failures end in an abort).
 * Measured on the Waveshare 7B (task stacks in PSRAM, patch 13): the transport takes ~10 KB of internal heap;
 * free while the RTL-SDR streams: FM ~73 KB, TV ~61 KB (largest block 30 KB). The rest is margin for the audio
 * hosts (not measured yet - they need the experimental C6 firmware) and the radio. */
#define MIN_FREE_INTERNAL (32 * 1024)
#define MIN_LARGEST_BLOCK (8 * 1024)
#define LE_SCAN_S 6
#define CLASSIC_SCAN_MS 6500

typedef enum {
    CMD_ENABLE,
    CMD_DISABLE,
    CMD_MODE,
    CMD_SCAN,
    CMD_CONNECT,
    CMD_DISCONNECT,
    CMD_FORGET,
    CMD_RECONNECT,
    CMD_FW_CHECK,
    CMD_FW_INSTALL,
} cmd_t;

typedef struct {
    cmd_t cmd;
    int arg;
    bool force;
} msg_t;

static QueueHandle_t s_q;
static TaskHandle_t s_worker;
static volatile bool s_prefs_dirty, s_kv_dirty_hint, s_try_clear;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static bt_sm_t s_sm;
static bt_status_t s_st;      /* under s_mux */
static bt_device_t *s_dev;    /* BT_MAX_DEVICES, PSRAM, under s_mux */
static int s_ndev;
static volatile bool s_enabled, s_streaming, s_transport_init;
static volatile int s_volume = 80;
static volatile bool s_auto_reconnect = true;
static bt_mode_t s_mode = BT_MODE_STANDARD;
static le_audio_device_t *s_le_found;
static bt_classic_device_t *s_cl_found;

/* ------------------------------------------------------------------ preferences */

static bool s_crash_guard_tripped;

static void set_try_flag(bool on)
{
    nvs_handle_t h;
    if (nvs_open("bt", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, "try", on ? 1 : 0);
        nvs_commit(h);
        nvs_close(h);
    }
}

static void prefs_load(void)
{
    nvs_handle_t h;
    if (nvs_open("bt", NVS_READONLY, &h) != ESP_OK) {
        return;
    }
    uint8_t v;
    if (nvs_get_u8(h, "on", &v) == ESP_OK) {
        s_enabled = v != 0;
    }
    /* crash guard: the flag is set while the C6 link starts and cleared when it is up - still set at boot means
     * the last start ended in a reset, so Bluetooth stays off instead of looping */
    if (nvs_get_u8(h, "try", &v) == ESP_OK && v && s_enabled) {
        s_enabled = false;
        s_crash_guard_tripped = true;
    }
    if (nvs_get_u8(h, "mode", &v) == ESP_OK && v < BT_MODE_COUNT) {
        s_mode = (bt_mode_t)v;
    }
    if (nvs_get_u8(h, "recon", &v) == ESP_OK) {
        s_auto_reconnect = v != 0;
    }
    if (nvs_get_u8(h, "vol", &v) == ESP_OK && v <= 100) {
        s_volume = v;
    }
    nvs_close(h);
}

static void prefs_save(void)
{
    nvs_handle_t h;
    if (nvs_open("bt", NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    nvs_set_u8(h, "on", s_enabled ? 1 : 0);
    nvs_set_u8(h, "mode", (uint8_t)s_mode);
    nvs_set_u8(h, "recon", s_auto_reconnect ? 1 : 0);
    nvs_set_u8(h, "vol", (uint8_t)s_volume);
    nvs_commit(h);
    nvs_close(h);
}

/* ------------------------------------------------------------------ bond store (RAM cache, NVS from this task) */

static bt_kvcache_t s_kv;
static uint8_t s_kv_lebond[512], s_kv_leirk[40], s_kv_clbond[400];
static portMUX_TYPE s_kv_mux = portMUX_INITIALIZER_UNLOCKED;

static void kv_lock(void *c)
{
    (void)c;
    portENTER_CRITICAL(&s_kv_mux);
}

static void kv_unlock(void *c)
{
    (void)c;
    portEXIT_CRITICAL(&s_kv_mux);
}

static void kv_load_nvs(void)
{
    bt_kv_init(&s_kv, kv_lock, kv_unlock, NULL);
    bt_kv_add(&s_kv, "bt.bond", "lebond", s_kv_lebond, sizeof(s_kv_lebond));
    bt_kv_add(&s_kv, "bt.irk", "leirk", s_kv_leirk, sizeof(s_kv_leirk));
    bt_kv_add(&s_kv, "bt.classic_bond", "clbond", s_kv_clbond, sizeof(s_kv_clbond));
    nvs_handle_t h;
    if (nvs_open("bt_keys", NVS_READONLY, &h) != ESP_OK) {
        return;
    }
    static uint8_t tmp[512];
    static const char *keys[] = {"lebond", "leirk", "clbond"};
    for (int i = 0; i < 3; i++) {
        size_t len = sizeof(tmp);
        if (nvs_get_blob(h, keys[i], tmp, &len) == ESP_OK) {
            bt_kv_load(&s_kv, keys[i], tmp, len);
        }
    }
    memset(tmp, 0, sizeof(tmp));
    nvs_close(h);
}

static void kv_flush(void)
{
    static uint8_t tmp[512];
    char key[16];
    size_t len;
    bool present;
    int idx;
    while ((idx = bt_kv_take_dirty(&s_kv, key, sizeof(key), tmp, sizeof(tmp), &len, &present)) >= 0) {
        nvs_handle_t h;
        esp_err_t err = nvs_open("bt_keys", NVS_READWRITE, &h);
        if (err == ESP_OK) {
            err = present ? nvs_set_blob(h, key, tmp, len) : nvs_erase_key(h, key);
            if (err == ESP_ERR_NVS_NOT_FOUND) {
                err = ESP_OK;
            }
            if (err == ESP_OK) {
                err = nvs_commit(h);
            }
            nvs_close(h);
        }
        if (err != ESP_OK) {
            bt_kv_mark_dirty(&s_kv, idx);
            ESP_LOGW(TAG, "bond store write failed (%s)", esp_err_to_name(err)); /* no key, no value in logs */
            break;
        }
    }
    memset(tmp, 0, sizeof(tmp));
}

/* LE host callbacks (PSRAM-stack threads: RAM only) */
static bool le_kv_get(const char *key, char *out, size_t cap, void *ctx)
{
    (void)ctx;
    size_t len = 0;
    if (cap < 2 || !bt_kv_get(&s_kv, key, out, cap - 1, &len)) {
        return false;
    }
    out[len] = '\0';
    return len > 0;
}

static bool le_kv_set(const char *key, const char *value, void *ctx)
{
    (void)ctx;
    return bt_kv_set(&s_kv, key, value, strlen(value));
}

/* Classic host callbacks: 0 = success */
static int cl_kv_get(void *ctx, const char *key, uint8_t *buf, size_t size, size_t *out_len)
{
    (void)ctx;
    return bt_kv_get(&s_kv, key, buf, size, out_len) ? 0 : -1;
}

static int cl_kv_set(void *ctx, const char *key, const uint8_t *val, size_t len)
{
    (void)ctx;
    return bt_kv_set(&s_kv, key, val, len) ? 0 : -1;
}

static int cl_kv_erase(void *ctx, const char *key)
{
    (void)ctx;
    return bt_kv_erase(&s_kv, key) ? 0 : -1;
}

/* ------------------------------------------------------------------ status helpers */

const char *bt_mode_name(bt_mode_t m)
{
    static const char *n[] = {"STANDARD", "LE AUDIO", "CLASSIC AUDIO"};
    return (unsigned)m < BT_MODE_COUNT ? n[m] : "?";
}

static void set_msg(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void set_msg(const char *fmt, ...)
{
    char b[128];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(b, sizeof(b), fmt, ap);
    va_end(ap);
    ESP_LOGI(TAG, "%s", b);
    portENTER_CRITICAL(&s_mux);
    snprintf(s_st.msg, sizeof(s_st.msg), "%s", b);
    s_st.gen++;
    portEXIT_CRITICAL(&s_mux);
}

static void sm_event(bt_event_t ev)
{
    const bt_state_t before = s_sm.st;
    if (!bt_sm_event(&s_sm, ev, (uint32_t)(esp_timer_get_time() / 1000))) {
        ESP_LOGD(TAG, "event %s ignored in %s", bt_event_name(ev), bt_state_name(before));
        return;
    }
    if (s_sm.st != before) {
        ESP_LOGI(TAG, "%s -> %s (%s)", bt_state_name(before), bt_state_name(s_sm.st), bt_event_name(ev));
        portENTER_CRITICAL(&s_mux);
        s_st.gen++;
        portEXIT_CRITICAL(&s_mux);
    }
}

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static void fmt_bd(const uint8_t a[6], char *out, size_t cap)
{
    snprintf(out, cap, "%02X:%02X:%02X:%02X:%02X:%02X", a[5], a[4], a[3], a[2], a[1], a[0]);
}

static void bump_list(void)
{
    portENTER_CRITICAL(&s_mux);
    s_st.list_gen++;
    s_st.gen++;
    portEXIT_CRITICAL(&s_mux);
}

/* ------------------------------------------------------------------ bring-up */

static bool hosts_mode_ok(void)
{
    return (s_mode == BT_MODE_STANDARD) || (s_mode == BT_MODE_LE_AUDIO && s_st.le_supported) ||
           (s_mode == BT_MODE_CLASSIC && s_st.classic_supported);
}

static esp_err_t transport_up(void)
{
    if (!s_transport_init) {
        const size_t free_int = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
        const size_t big = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL);
        if (free_int < MIN_FREE_INTERNAL || big < MIN_LARGEST_BLOCK) {
            set_msg("Not enough internal RAM to start the C6 link now (%u KB free, block %u B) - Bluetooth stays on: "
                    "restart the board",
                    (unsigned)(free_int / 1024), (unsigned)big);
            portENTER_CRITICAL(&s_mux);
            s_st.restart_needed = true;
            portEXIT_CRITICAL(&s_mux);
            return ESP_ERR_NO_MEM;
        }
        ESP_LOGI(TAG, "starting esp_hosted (internal heap %u KB free, largest block %u B)", (unsigned)(free_int / 1024),
                 (unsigned)big);
        if (esp_hosted_init() != ESP_OK) {
            set_msg("esp_hosted init failed");
            return ESP_FAIL;
        }
        s_transport_init = true;
        portENTER_CRITICAL(&s_mux);
        s_st.transport_init = true;
        portEXIT_CRITICAL(&s_mux);
        ESP_LOGI(TAG, "esp_hosted started: internal heap %u KB free (was %u KB)",
                 (unsigned)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024), (unsigned)(free_int / 1024));
    }
    if (!esp_hosted_cyberdeck_transport_up()) {
        set_msg("Connecting to the ESP32-C6 over SDIO...");
        if (esp_hosted_cyberdeck_connect(15000) != ESP_OK) {
            set_msg("The ESP32-C6 does not answer over SDIO");
            return ESP_ERR_TIMEOUT;
        }
    }
    char ver[32] = "";
    const esp_err_t verr = bt_fw_read_version(ver, sizeof(ver));
    portENTER_CRITICAL(&s_mux);
    s_st.transport_up = true;
    if (verr == ESP_OK) {
        snprintf(s_st.c6_version, sizeof(s_st.c6_version), "%s", ver);
    }
    portEXIT_CRITICAL(&s_mux);
    if (verr == ESP_OK) {
        msglog_add(MSG_SYS, "Bluetooth: ESP32-C6 link up, C6 firmware %s", ver);
    } else {
        ESP_LOGW(TAG, "C6 firmware version not reported (%s)", esp_err_to_name(verr));
        msglog_add(MSG_SYS, "Bluetooth: ESP32-C6 link up, firmware version not reported");
    }
    /* capabilities: standard HCI commands only, while no audio host owns the channel */
    if (!s_st.le_host && !s_st.classic_host) {
        bt_fw_probe_t p;
        bt_fw_probe(&p);
        portENTER_CRITICAL(&s_mux);
        s_st.probe = p;
        s_st.le_supported = p.cis_central;
        s_st.classic_supported = p.soft_br;
        portEXIT_CRITICAL(&s_mux);
    }
    return ESP_OK;
}

static esp_err_t host_up(bt_mode_t m)
{
    if (m == BT_MODE_LE_AUDIO && !s_st.le_host) {
        if (s_st.probe.done && !s_st.probe.cis_central) {
            return ESP_ERR_NOT_SUPPORTED; /* do not start a host the controller cannot serve */
        }
        le_audio_config_t cfg = LE_AUDIO_CONFIG_DEFAULT();
        cfg.kv = (le_audio_kv_t){.get = le_kv_get, .set = le_kv_set, .ctx = NULL};
        cfg.allow_pairing = true; /* pairing only with a device the user picked (bt_manager_connect) */
        cfg.auto_connect = s_auto_reconnect && audio_out_get_fallback() != AUDIO_FB_MUTE;
        cfg.auto_start = true;
        cfg.device_name = "SDR7B";
        const esp_err_t err = le_audio_init(&cfg);
        if (err == ESP_OK || err == ESP_ERR_NOT_SUPPORTED) {
            portENTER_CRITICAL(&s_mux);
            s_st.le_host = true;
            s_st.le_supported = err == ESP_OK;
            portEXIT_CRITICAL(&s_mux);
            le_audio_set_volume(s_volume);
        }
        return err;
    }
    if (m == BT_MODE_CLASSIC && !s_st.classic_host) {
        if (s_st.probe.done && !s_st.probe.soft_br) {
            return ESP_ERR_NOT_SUPPORTED;
        }
        bt_classic_config_t cfg = BT_CLASSIC_CONFIG_DEFAULT();
        cfg.device_name = "SDR7B";
        cfg.kv = (bt_classic_kv_t){.get = cl_kv_get, .set = cl_kv_set, .erase = cl_kv_erase, .ctx = NULL};
        const esp_err_t err = bt_classic_init(&cfg);
        if (err == ESP_OK) {
            const bool ok = bt_classic_c6_supported();
            portENTER_CRITICAL(&s_mux);
            s_st.classic_host = true;
            s_st.classic_supported = ok;
            portEXIT_CRITICAL(&s_mux);
            bt_classic_set_volume((uint8_t)(s_volume * 255 / 100));
            return ok ? ESP_OK : ESP_ERR_NOT_SUPPORTED;
        }
        return err;
    }
    if (m == BT_MODE_LE_AUDIO) {
        return s_st.le_supported ? ESP_OK : ESP_ERR_NOT_SUPPORTED;
    }
    if (m == BT_MODE_CLASSIC) {
        return s_st.classic_supported ? ESP_OK : ESP_ERR_NOT_SUPPORTED;
    }
    return ESP_OK;
}

/* the other host must stay quiet: no background reconnect, nothing connected */
static void quiet_other_hosts(bt_mode_t keep)
{
    if (s_st.le_host && keep != BT_MODE_LE_AUDIO) {
        le_audio_set_auto_connect(false);
        le_audio_disconnect();
    }
    if (s_st.classic_host && keep != BT_MODE_CLASSIC) {
        bt_classic_disconnect();
    }
}

static void do_enable_inner(void);

/* Crash guard: the "try" flag is in NVS while the C6 link and the host start; a reset in between leaves it set and
 * the next boot keeps Bluetooth off (prefs_load) instead of looping. */
static void do_enable(void)
{
    if (s_sm.st != BT_ST_DISABLED && s_sm.st != BT_ST_ERROR) {
        return;
    }
    /* the "try" flag was set by the requester (bt_manager_set_enabled / bt_manager_start) */
    do_enable_inner();
    s_try_clear = true; /* bt_manager_service() clears it in NVS */
}

static void do_enable_inner(void)
{
    sm_event(BT_EV_ENABLE);
    if (bt_audio_sink_start() != ESP_OK) {
        set_msg("Bluetooth audio sink: out of memory");
        sm_event(BT_EV_INIT_FAIL);
        return;
    }
    esp_err_t err = transport_up();
    if (err != ESP_OK) {
        sm_event(BT_EV_INIT_FAIL);
        return;
    }
    err = host_up(s_mode);
    quiet_other_hosts(s_mode);
    if (s_mode == BT_MODE_LE_AUDIO && s_st.le_host) {
        le_audio_set_auto_connect(s_auto_reconnect && audio_out_get_fallback() != AUDIO_FB_MUTE);
    }
    if (err == ESP_ERR_NOT_SUPPORTED) {
        set_msg("C6 firmware %s has no %s support - see Bluetooth > C6 FIRMWARE",
                s_st.c6_version[0] ? s_st.c6_version : "(unknown)",
                s_mode == BT_MODE_LE_AUDIO ? "LE Audio (CIS)" : "Classic (Soft-BR)");
        sm_event(BT_EV_INIT_FAIL);
        return;
    }
    if (err != ESP_OK) {
        set_msg("%s host failed to start (%s)", bt_mode_name(s_mode), esp_err_to_name(err));
        sm_event(BT_EV_INIT_FAIL);
        return;
    }
    /* a remembered Classic device: the reconnect timer may pick it up */
    if (s_mode == BT_MODE_CLASSIC) {
        bt_classic_saved_t sv[1];
        s_sm.have_target = bt_classic_saved(sv, 1) > 0;
    } else {
        s_sm.have_target = false; /* LE: the LE host reconnects saved earbuds itself */
    }
    sm_event(BT_EV_INIT_OK);
    set_msg("Bluetooth on - %s, C6 firmware %s", bt_mode_name(s_mode),
            s_st.c6_version[0] ? s_st.c6_version : "(unknown)");
}

static void disconnect_all(void)
{
    if (s_st.le_host) {
        le_audio_disconnect();
    }
    if (s_st.classic_host) {
        bt_classic_disconnect();
    }
    bt_audio_sink_set_transport(BT_SINK_NONE);
    s_streaming = false;
}

static void do_disable(void)
{
    if (s_sm.st == BT_ST_FW_UPDATE) {
        set_msg("Not now: the C6 firmware update is running");
        return;
    }
    if (s_st.le_host) {
        le_audio_set_auto_connect(false);
    }
    disconnect_all();
    sm_event(BT_EV_DISABLE);
    portENTER_CRITICAL(&s_mux);
    s_st.dev_name[0] = s_st.dev_addr[0] = '\0';
    if (s_transport_init) {
        s_st.restart_needed = true; /* the transport keeps its memory until a restart */
    }
    portEXIT_CRITICAL(&s_mux);
    set_msg("Bluetooth off%s", s_transport_init ? " (memory is released at the next restart)" : "");
}

static void do_mode(bt_mode_t m, bool force)
{
    if (m == s_mode) {
        return;
    }
    switch (bt_sm_mode_change(s_sm.st, force)) {
    case BT_MODE_CHANGE_BUSY:
        if (bt_state_linked(s_sm.st) || s_sm.st == BT_ST_RECONNECTING) {
            set_msg("%s is connected - disconnect it first (or confirm the mode change)",
                    s_st.dev_name[0] ? s_st.dev_name : "A device");
        } else {
            set_msg("Busy (%s) - change the mode when it is done", bt_state_name(s_sm.st));
        }
        return;
    case BT_MODE_CHANGE_DISCONNECT:
        set_msg("Disconnecting %s for the mode change", s_st.dev_name[0] ? s_st.dev_name : "the device");
        disconnect_all();
        sm_event(BT_EV_DISCONNECT);
        sm_event(BT_EV_DISCONNECTED);
        break;
    case BT_MODE_CHANGE_OK:
        break;
    }
    const bt_mode_t old = s_mode;
    s_mode = m;
    s_prefs_dirty = true;
    portENTER_CRITICAL(&s_mux);
    s_st.mode = m;
    if (m == BT_MODE_STANDARD && (s_st.le_host || s_st.classic_host)) {
        s_st.restart_needed = true; /* an audio host stays registered on HCI until a restart */
    }
    s_ndev = 0;
    portEXIT_CRITICAL(&s_mux);
    bump_list();
    quiet_other_hosts(m);
    if (!s_enabled) {
        set_msg("Mode %s (used when Bluetooth is on)", bt_mode_name(m));
        return;
    }
    /* re-run the bring-up for the new host */
    if (s_sm.st != BT_ST_ERROR) {
        sm_event(BT_EV_DISABLE);
    }
    do_enable();
    ESP_LOGI(TAG, "mode %s -> %s", bt_mode_name(old), bt_mode_name(m));
}

/* ------------------------------------------------------------------ scan / connect */

static void add_device(const bt_device_t *d)
{
    portENTER_CRITICAL(&s_mux);
    for (int i = 0; i < s_ndev; i++) {
        if (s_dev[i].transport == d->transport && strcmp(s_dev[i].addr, d->addr) == 0) {
            if (d->rssi) {
                s_dev[i].rssi = d->rssi;
                s_dev[i].clock_offset = d->clock_offset; /* fresh from the inquiry: a faster page */
                s_dev[i].psr = d->psr;
                s_dev[i].cod = d->cod ? d->cod : s_dev[i].cod;
            }
            s_dev[i].bonded |= d->bonded;
            portEXIT_CRITICAL(&s_mux);
            return;
        }
    }
    if (s_ndev < BT_MAX_DEVICES) {
        s_dev[s_ndev++] = *d;
    }
    portEXIT_CRITICAL(&s_mux);
}

static void do_scan(void)
{
    if (s_mode == BT_MODE_STANDARD) {
        set_msg("Choose LE AUDIO or CLASSIC AUDIO mode to look for audio devices");
        return;
    }
    if (!hosts_mode_ok()) {
        set_msg("This C6 firmware cannot do %s - see C6 FIRMWARE", bt_mode_name(s_mode));
        return;
    }
    if (!bt_sm_event(&s_sm, BT_EV_SCAN, now_ms())) {
        set_msg("Busy (%s) - try again", bt_state_name(s_sm.st));
        return;
    }
    portENTER_CRITICAL(&s_mux);
    s_ndev = 0;
    s_st.gen++;
    portEXIT_CRITICAL(&s_mux);
    bump_list();
    if (s_mode == BT_MODE_LE_AUDIO) {
        set_msg("Scanning for LE Audio devices (%d s)...", LE_SCAN_S);
        const int n = le_audio_scan(s_le_found, BT_MAX_DEVICES, LE_SCAN_S);
        int audio = 0;
        for (int i = 0; i < n; i++) {
            const le_audio_device_t *f = &s_le_found[i];
            bt_device_t d = {0};
            snprintf(d.name, sizeof(d.name), "%s", f->name[0] ? f->name : "(no name)");
            snprintf(d.addr, sizeof(d.addr), "%s", f->addr);
            d.transport = BT_MODE_LE_AUDIO;
            d.addr_type = f->addr_type;
            d.rssi = (int8_t)f->rssi;
            d.bonded = f->bonded;
            d.caps = BT_CAP_BLE | (f->le_audio ? BT_CAP_LE_AUDIO : 0) | (f->hid ? BT_CAP_HID : 0) |
                     (f->audio_candidate ? BT_CAP_AUDIO_HINT : 0);
            d.usable = f->le_audio;
            audio += d.usable;
            add_device(&d);
        }
        set_msg("Scan done: %d BLE devices, %d with LE Audio", n, audio);
    } else {
        set_msg("Scanning for Classic audio devices (%d s)...", CLASSIC_SCAN_MS / 1000);
        /* remembered devices first: their saved names win over the "BT headphones (..)" placeholders of an
         * inquiry whose name request got no answer */
        bt_classic_saved_t sv[4];
        const int ns = bt_classic_saved(sv, 4);
        for (int i = 0; i < ns; i++) {
            bt_device_t d = {0};
            snprintf(d.name, sizeof(d.name), "%s", sv[i].name);
            fmt_bd(sv[i].addr, d.addr, sizeof(d.addr));
            memcpy(d.bd, sv[i].addr, 6);
            d.transport = BT_MODE_CLASSIC;
            d.caps = BT_CAP_CLASSIC_AUDIO;
            d.bonded = true;
            d.usable = true;
            d.psr = 1;
            add_device(&d);
        }
        const int n = bt_classic_scan(s_cl_found, BT_MAX_DEVICES, CLASSIC_SCAN_MS, true);
        int audio = 0;
        for (int i = 0; i < n; i++) {
            const bt_classic_device_t *f = &s_cl_found[i];
            bt_device_t d = {0};
            snprintf(d.name, sizeof(d.name), "%s", f->name);
            fmt_bd(f->addr, d.addr, sizeof(d.addr));
            memcpy(d.bd, f->addr, 6);
            d.transport = BT_MODE_CLASSIC;
            d.rssi = f->rssi;
            d.cod = f->class_of_device;
            d.clock_offset = f->clock_offset;
            d.psr = f->page_scan_rep;
            const uint32_t major = (f->class_of_device >> 8) & 0x1F;
            d.caps = (f->is_audio_sink ? BT_CAP_CLASSIC_AUDIO : 0) | (major == 0x05 ? BT_CAP_HID : 0);
            d.usable = f->is_audio_sink;
            audio += d.usable;
            add_device(&d);
        }
        set_msg(n < 0 ? "Classic scan failed" : "Scan done: %d Classic devices, %d audio", n < 0 ? 0 : n, audio);
    }
    bump_list();
    sm_event(BT_EV_SCAN_DONE);
}

static void set_connected_info(const bt_device_t *d)
{
    portENTER_CRITICAL(&s_mux);
    snprintf(s_st.dev_name, sizeof(s_st.dev_name), "%s", d ? d->name : "");
    snprintf(s_st.dev_addr, sizeof(s_st.dev_addr), "%s", d ? d->addr : "");
    for (int i = 0; i < s_ndev; i++) {
        s_dev[i].connected = d && s_dev[i].transport == d->transport && strcmp(s_dev[i].addr, d->addr) == 0;
    }
    s_st.gen++;
    portEXIT_CRITICAL(&s_mux);
}

static void do_connect(int idx, bool force)
{
    bt_device_t d;
    portENTER_CRITICAL(&s_mux);
    const bool ok = idx >= 0 && idx < s_ndev;
    if (ok) {
        d = s_dev[idx];
    }
    portEXIT_CRITICAL(&s_mux);
    if (!ok) {
        set_msg("No such device - scan first");
        return;
    }
    if (!d.usable) {
        set_msg("%s does not offer %s audio%s", d.name, d.transport == BT_MODE_LE_AUDIO ? "LE" : "Classic",
                (d.caps & BT_CAP_HID) ? " (HID device - not supported yet)" : "");
        return;
    }
    if (d.transport != s_mode) {
        do_mode(d.transport, force);
        if (s_mode != d.transport) {
            return;
        }
    }
    if (bt_state_linked(s_sm.st)) {
        if (!force) {
            set_msg("%s is connected - disconnect it first", s_st.dev_name);
            return;
        }
        disconnect_all();
        sm_event(BT_EV_DISCONNECT);
        sm_event(BT_EV_DISCONNECTED);
    }
    if (!bt_sm_event(&s_sm, BT_EV_CONNECT, now_ms())) {
        set_msg("Busy (%s) - try again", bt_state_name(s_sm.st));
        return;
    }
    set_msg("Connecting %s (%s)...", d.name, d.bonded ? "saved pairing" : "pairing");
    esp_err_t err;
    if (d.transport == BT_MODE_LE_AUDIO) {
        le_audio_device_t f = {0};
        snprintf(f.addr, sizeof(f.addr), "%s", d.addr);
        snprintf(f.name, sizeof(f.name), "%s", d.name);
        f.addr_type = d.addr_type;
        f.rssi = d.rssi;
        f.le_audio = true;
        f.bonded = d.bonded;
        le_audio_set_auto_connect(s_auto_reconnect && audio_out_get_fallback() != AUDIO_FB_MUTE);
        err = le_audio_connect_device(&f);
    } else {
        bt_classic_device_t f = {0};
        memcpy(f.addr, d.bd, 6);
        f.class_of_device = d.cod;
        f.clock_offset = d.clock_offset;
        f.page_scan_rep = d.psr;
        f.is_audio_sink = true;
        snprintf(f.name, sizeof(f.name), "%s", d.name);
        err = bt_classic_connect_device(&f);
        if (err == ESP_OK) {
            err = bt_classic_start();
        }
    }
    if (err == ESP_OK) {
        sm_event(BT_EV_CONNECTED);
        set_connected_info(&d);
        s_sm.have_target = true;
        set_msg("Connected: %s", d.name);
        msglog_add(MSG_SYS, "Bluetooth: %s connected (%s)", d.name, bt_mode_name(d.transport));
    } else {
        sm_event(BT_EV_CONNECT_FAIL);
        const char *why = err == ESP_ERR_TIMEOUT       ? "no answer (switched off, out of range, or not in pairing mode)"
                          : err == ESP_ERR_NOT_ALLOWED ? "the device refused - another phone/computer may hold it"
                          : err == ESP_ERR_INVALID_RESPONSE ? "saved key rejected - pair it again"
                          : err == ESP_ERR_NOT_SUPPORTED    ? "this C6 firmware cannot do it"
                                                            : "pairing or link failed";
        set_msg("%s: %s", d.name, why);
        if (d.transport == BT_MODE_CLASSIC) {
            static char trace[1600];
            bt_classic_lmp_trace_text(trace, sizeof(trace)); /* no addresses or keys in it */
            ESP_LOGW(TAG, "Classic LMP trace: %s", trace);
        }
    }
}

static void do_disconnect(void)
{
    if (s_sm.st == BT_ST_RECONNECTING) {
        sm_event(BT_EV_DISCONNECT);
        if (s_st.le_host) {
            le_audio_disconnect();
        }
        set_msg("Reconnect cancelled");
        return;
    }
    if (!bt_state_linked(s_sm.st)) {
        set_msg("Nothing connected");
        return;
    }
    sm_event(BT_EV_DISCONNECT);
    disconnect_all();
    sm_event(BT_EV_DISCONNECTED);
    set_msg("Disconnected %s", s_st.dev_name);
    msglog_add(MSG_SYS, "Bluetooth: %s disconnected", s_st.dev_name);
    set_connected_info(NULL);
}

static void do_forget(int idx)
{
    if (idx < 0) {
        disconnect_all();
        if (bt_state_linked(s_sm.st)) {
            sm_event(BT_EV_DISCONNECT);
            sm_event(BT_EV_DISCONNECTED);
        }
        if (s_st.classic_host) {
            bt_classic_forget_bonds();
        }
        bt_kv_clear_all(&s_kv);
        s_kv_dirty_hint = true;
        s_sm.have_target = false;
        portENTER_CRITICAL(&s_mux);
        for (int i = 0; i < s_ndev; i++) {
            s_dev[i].bonded = false;
        }
        if (s_st.le_host) {
            s_st.restart_needed = true; /* the LE host keeps its RAM copy of the keys until a restart */
        }
        portEXIT_CRITICAL(&s_mux);
        bump_list();
        set_msg("All pairings forgotten%s", s_st.le_host ? " (LE keys leave RAM at the next restart)" : "");
        return;
    }
    bt_device_t d;
    portENTER_CRITICAL(&s_mux);
    const bool ok = idx < s_ndev;
    if (ok) {
        d = s_dev[idx];
    }
    portEXIT_CRITICAL(&s_mux);
    if (!ok) {
        set_msg("No such device");
        return;
    }
    if (d.connected) {
        do_disconnect();
    }
    esp_err_t err = ESP_ERR_NOT_FOUND;
    if (d.transport == BT_MODE_LE_AUDIO && s_st.le_host) {
        err = le_audio_forget(d.addr);
    } else if (d.transport == BT_MODE_CLASSIC && s_st.classic_host) {
        err = bt_classic_forget(d.bd);
        bt_classic_saved_t sv[1];
        s_sm.have_target = bt_classic_saved(sv, 1) > 0;
    }
    if (err == ESP_OK) {
        portENTER_CRITICAL(&s_mux);
        if (idx < s_ndev) {
            s_dev[idx].bonded = false;
        }
        portEXIT_CRITICAL(&s_mux);
        bump_list();
    }
    set_msg(err == ESP_OK ? "Forgot %s" : "%s was not remembered", d.name);
}

/* ------------------------------------------------------------------ firmware */

static void fw_facts(c6_facts_t *f)
{
    memset(f, 0, sizeof(*f));
    f->transport_up = s_transport_init && esp_hosted_cyberdeck_transport_up();
    portENTER_CRITICAL(&s_mux);
    f->version_known = s_st.c6_version[0] != '\0';
    snprintf(f->running, sizeof(f->running), "%s", s_st.c6_version);
    f->hci_ok = s_st.probe.hci_ok;
    f->cis_central = s_st.le_supported;
    f->soft_br = s_st.classic_supported;
    portEXIT_CRITICAL(&s_mux);
    f->recovery_confirmed = bt_fw_recovery_confirmed();
    f->image = *bt_fw_image_info();
}

static void do_fw_check(void)
{
    if (s_transport_init && esp_hosted_cyberdeck_transport_up() && !s_st.c6_version[0]) {
        char ver[32];
        if (bt_fw_read_version(ver, sizeof(ver)) == ESP_OK) {
            portENTER_CRITICAL(&s_mux);
            snprintf(s_st.c6_version, sizeof(s_st.c6_version), "%s", ver);
            portEXIT_CRITICAL(&s_mux);
        }
    }
    c6_facts_t f;
    fw_facts(&f);
    c6_verdict_t v;
    c6_verdict(&f, &v);
    portENTER_CRITICAL(&s_mux);
    s_st.fw_verdict = v;
    s_st.fw_checked = true;
    s_st.gen++;
    portEXIT_CRITICAL(&s_mux);
    if (v.install_allowed) {
        set_msg("Compatibility check passed: C6 %s -> experimental %s can be installed", f.running, f.image.version);
    } else {
        set_msg("Install blocked: %s%s", v.nblockers ? v.blockers[0] : "?", v.nblockers > 1 ? " (+ more)" : "");
    }
}

static void fw_progress(int pct, void *ctx)
{
    (void)ctx;
    portENTER_CRITICAL(&s_mux);
    s_st.fw_progress = pct;
    s_st.gen++;
    portEXIT_CRITICAL(&s_mux);
    ESP_LOGI(TAG, "C6 firmware: %d %%", pct);
}

static void do_fw_install(void)
{
    do_fw_check();
    if (!s_st.fw_verdict.install_allowed) {
        return; /* do_fw_check said why */
    }
    if (s_sm.st != BT_ST_READY && s_sm.st != BT_ST_ERROR) {
        disconnect_all();
        if (bt_state_linked(s_sm.st)) {
            sm_event(BT_EV_DISCONNECT);
            sm_event(BT_EV_DISCONNECTED);
        }
        if (s_sm.st == BT_ST_RECONNECTING) {
            sm_event(BT_EV_DISCONNECT);
        }
    }
    if (!bt_sm_event(&s_sm, BT_EV_FW_BEGIN, now_ms())) {
        set_msg("Firmware install not possible in state %s", bt_state_name(s_sm.st));
        return;
    }
    if (s_st.le_host) {
        le_audio_set_auto_connect(false);
        le_audio_stop();
    }
    msglog_add(MSG_SYS, "Bluetooth: installing experimental C6 firmware %s", bt_fw_image_info()->version);
    set_msg("Installing C6 firmware %s - do not switch off", bt_fw_image_info()->version);
    const esp_err_t err = bt_fw_install(fw_progress, NULL);
    if (err == ESP_OK) {
        set_msg("C6 firmware written and verified by the C6 - restarting in 8 s");
        msglog_add(MSG_SYS, "Bluetooth: C6 firmware installed, restarting");
        vTaskDelay(pdMS_TO_TICKS(8000)); /* the C6 restarts ~5 s after verifying; SDIO does not survive it */
        esp_restart();
    }
    portENTER_CRITICAL(&s_mux);
    s_st.fw_progress = -1;
    portEXIT_CRITICAL(&s_mux);
    sm_event(BT_EV_FW_END);
    set_msg(err == ESP_ERR_INVALID_STATE ? "The C6 refused (an image is on trial) - nothing changed"
                                         : "Install failed (%s) - the C6 keeps its current firmware",
            esp_err_to_name(err));
}

/* ------------------------------------------------------------------ polling */

static void poll_hosts(void)
{
    bool streaming = false;
    if (s_sm.st == BT_ST_DISABLED || s_sm.st == BT_ST_ERROR || s_sm.st == BT_ST_FW_UPDATE) {
        bt_audio_sink_set_transport(BT_SINK_NONE);
        s_streaming = false;
        return;
    }
    s_sm.auto_reconnect = s_auto_reconnect && audio_out_get_fallback() != AUDIO_FB_MUTE;
    if (s_mode == BT_MODE_LE_AUDIO && s_st.le_host && s_st.le_supported) {
        le_audio_status_t st;
        le_audio_get_status(&st);
        const bool linked = st.link == LE_AUDIO_LINK_CONNECTED;
        streaming = linked && st.phase == LE_AUDIO_STREAM_STREAMING && le_audio_ready();
        if (linked && !bt_state_linked(s_sm.st) && !bt_state_busy(s_sm.st)) {
            sm_event(BT_EV_CONNECTED); /* the LE host reconnected saved earbuds by itself */
            bt_device_t d = {0};
            snprintf(d.name, sizeof(d.name), "%s", st.peer_name[0] ? st.peer_name : "LE Audio device");
            snprintf(d.addr, sizeof(d.addr), "%s", st.peer_addr);
            d.transport = BT_MODE_LE_AUDIO;
            set_connected_info(&d);
            msglog_add(MSG_SYS, "Bluetooth: %s connected (LE Audio)", d.name);
        } else if (!linked && bt_state_linked(s_sm.st)) {
            sm_event(BT_EV_LINK_LOST);
            msglog_add(MSG_SYS, "Bluetooth: %s lost", s_st.dev_name);
        }
        if (bt_state_linked(s_sm.st)) {
            sm_event(streaming ? BT_EV_STREAM_UP : BT_EV_STREAM_DOWN);
        }
        portENTER_CRITICAL(&s_mux);
        s_st.transport_name = "LE Audio";
        s_st.codec = "LC3";
        s_st.sample_rate = (uint32_t)st.sink_rate_hz;
        s_st.channels = st.stereo ? 2 : 1;
        s_st.bitrate_kbps = st.sink_octets > 0 ? (uint32_t)st.sink_octets * 8 / 10 * (uint32_t)st.members : 0;
        snprintf(s_st.codec_cfg, sizeof(s_st.codec_cfg), "10 ms frames, %d B/channel, %d CIS%s, PD %lu ms",
                 st.sink_octets, st.members, st.second_joined ? " (set)" : "",
                 (unsigned long)(st.presentation_delay_us / 1000));
        s_st.battery_pct = st.battery_pct;
        s_st.rssi = st.rssi;
        s_st.pkts_sent = st.tx_sdu;
        s_st.pkts_lost = st.tx_dropped;
        s_st.pkt_loss_pct = st.tx_sdu ? 100.0f * (float)st.tx_dropped / (float)st.tx_sdu : 0.0f;
        portEXIT_CRITICAL(&s_mux);
    } else if (s_mode == BT_MODE_CLASSIC && s_st.classic_host && s_st.classic_supported) {
        bt_classic_status_t cs;
        bt_classic_get_status(&cs);
        const bool linked = cs.state == BT_CLASSIC_READY || cs.state == BT_CLASSIC_STREAMING;
        streaming = cs.state == BT_CLASSIC_STREAMING && bt_classic_ready();
        if (!linked && bt_state_linked(s_sm.st)) {
            sm_event(BT_EV_LINK_LOST);
            msglog_add(MSG_SYS, "Bluetooth: %s lost (reason 0x%02X)", s_st.dev_name, cs.last_disconnect_reason);
            set_connected_info(NULL);
        } else if (linked && cs.state == BT_CLASSIC_READY && bt_state_linked(s_sm.st)) {
            bt_classic_start(); /* the radio always has audio to send */
        }
        if (bt_state_linked(s_sm.st)) {
            sm_event(streaming ? BT_EV_STREAM_UP : BT_EV_STREAM_DOWN);
        }
        /* the device's own name once pairing / the link has read it (the list may hold a placeholder) */
        const char *real = cs.bond_name[0] ? cs.bond_name : cs.peer_name;
        if (bt_state_linked(s_sm.st) && real[0] && strcmp(real, s_st.dev_name) != 0) {
            portENTER_CRITICAL(&s_mux);
            for (int i = 0; i < s_ndev; i++) {
                if (s_dev[i].connected) {
                    snprintf(s_dev[i].name, sizeof(s_dev[i].name), "%s", real);
                    s_dev[i].bonded = cs.bonded;
                }
            }
            snprintf(s_st.dev_name, sizeof(s_st.dev_name), "%s", real);
            s_st.list_gen++;
            s_st.gen++;
            portEXIT_CRITICAL(&s_mux);
        }
        bt_classic_diag_t dg;
        bt_classic_get_diag(&dg);
        /* every bitpool change with its reason, for "quality drops and does not come back" reports */
        static uint8_t last_bp;
        static uint32_t last_lost;
        if (streaming && dg.bitpool && dg.bitpool != last_bp) {
            if (last_bp) {
                ESP_LOGI(TAG, "SBC bitpool %u -> %u (link busy %u %%, packets lost since last change %lu, tx level %u)",
                         last_bp, dg.bitpool, dg.link_busy_pct, (unsigned long)(dg.media_lost - last_lost),
                         dg.tx_size_level);
                msglog_add(MSG_SYS, "Bluetooth quality: bitpool %u -> %u (link %u %%, lost %lu)", last_bp, dg.bitpool,
                           dg.link_busy_pct, (unsigned long)(dg.media_lost - last_lost));
            }
            last_bp = dg.bitpool;
            last_lost = dg.media_lost;
        } else if (!streaming) {
            last_bp = 0;
        }
        portENTER_CRITICAL(&s_mux);
        s_st.transport_name = "Classic A2DP (experimental)";
        s_st.codec = "SBC";
        s_st.sample_rate = cs.sample_rate;
        s_st.channels = 2;
        /* SBC frame of 128 samples: bitrate = 8 * frame bytes * rate / 128 */
        s_st.bitrate_kbps = cs.sbc_frame_bytes && cs.sample_rate ? (uint32_t)cs.sbc_frame_bytes * 8u * cs.sample_rate / 128u / 1000u : 0;
        snprintf(s_st.codec_cfg, sizeof(s_st.codec_cfg), "bitpool %u (adaptive), %u B/frame, link %u %%",
                 dg.bitpool ? dg.bitpool : cs.sbc_bitpool, cs.sbc_frame_bytes, dg.link_busy_pct);
        s_st.battery_pct = -1; /* not reported by this host */
        s_st.rssi = 0;
        s_st.pkts_sent = dg.media_sent;
        s_st.pkts_lost = dg.media_lost;
        s_st.pkt_loss_pct = dg.media_sent ? 100.0f * (float)dg.media_lost / (float)dg.media_sent : 0.0f;
        portEXIT_CRITICAL(&s_mux);
        /* reconnect a remembered Classic device (the Classic host has no background reconnect) */
        if (bt_sm_retry_due(&s_sm, now_ms())) {
            set_msg("Reconnecting the remembered Classic device...");
            const esp_err_t err = bt_classic_connect_bonded();
            if (err == ESP_OK) {
                bt_classic_start();
                bt_classic_status_t c2;
                bt_classic_get_status(&c2);
                bt_device_t d = {0};
                snprintf(d.name, sizeof(d.name), "%s", c2.bond_name[0] ? c2.bond_name : c2.peer_name);
                fmt_bd(c2.peer_addr, d.addr, sizeof(d.addr));
                d.transport = BT_MODE_CLASSIC;
                sm_event(BT_EV_CONNECTED);
                set_connected_info(&d);
                set_msg("Reconnected: %s", d.name);
            } else {
                sm_event(BT_EV_CONNECT_FAIL);
                set_msg("Reconnect failed (%s), next try in %lu s", esp_err_to_name(err),
                        (unsigned long)(bt_sm_backoff_ms(s_sm.attempts) / 1000));
                if (err == ESP_ERR_NOT_FOUND) {
                    s_sm.have_target = false;
                    sm_event(BT_EV_DISCONNECT);
                }
            }
        }
    }
    s_streaming = streaming;
    bt_audio_sink_set_transport(!streaming ? BT_SINK_NONE
                                : s_mode == BT_MODE_LE_AUDIO ? BT_SINK_LE_AUDIO
                                                             : BT_SINK_CLASSIC);
}

/* ------------------------------------------------------------------ worker */

static void worker(void *arg)
{
    (void)arg;
    for (;;) {
        msg_t m;
        if (xQueueReceive(s_q, &m, pdMS_TO_TICKS(250)) == pdTRUE) {
            switch (m.cmd) {
            case CMD_ENABLE:
                do_enable();
                break;
            case CMD_DISABLE:
                do_disable();
                break;
            case CMD_MODE:
                do_mode((bt_mode_t)m.arg, m.force);
                break;
            case CMD_SCAN:
                do_scan();
                break;
            case CMD_CONNECT:
                do_connect(m.arg, m.force);
                break;
            case CMD_DISCONNECT:
                do_disconnect();
                break;
            case CMD_FORGET:
                do_forget(m.arg);
                break;
            case CMD_RECONNECT:
                if (s_mode == BT_MODE_LE_AUDIO && s_st.le_host) {
                    le_audio_set_auto_connect(true);
                    set_msg(le_audio_connect_bonded(5) == ESP_OK ? "Reconnected" : "No saved LE Audio device answered");
                } else if (!bt_sm_event(&s_sm, BT_EV_RETRY, now_ms())) {
                    set_msg("Nothing to reconnect");
                }
                break;
            case CMD_FW_CHECK:
                do_fw_check();
                break;
            case CMD_FW_INSTALL:
                do_fw_install();
                break;
            }
        }
        poll_hosts();
        portENTER_CRITICAL(&s_mux);
        s_st.state = s_sm.st;
        portEXIT_CRITICAL(&s_mux);
    }
}

/* PSRAM stack (see the top of this file); created on the first switch-on */
static bool ensure_worker(void)
{
    if (s_worker) {
        return true;
    }
    if (xTaskCreatePinnedToCoreWithCaps(worker, "bt_mgr", 12 * 1024, NULL, 5, &s_worker, 0,
                                        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS) {
        s_worker = NULL;
        set_msg("Bluetooth manager: out of memory");
        return false;
    }
    return true;
}

void bt_manager_service(void)
{
    if (!s_q) {
        return;
    }
    if (s_prefs_dirty) {
        s_prefs_dirty = false;
        prefs_save();
    }
    static uint32_t last;
    const uint32_t now = now_ms();
    if (s_kv_dirty_hint || now - last > 2000) {
        s_kv_dirty_hint = false;
        last = now;
        kv_flush(); /* no-op unless a host stored or erased a key */
    }
    if (s_try_clear) {
        s_try_clear = false;
        set_try_flag(false);
    }
}

static bool post(cmd_t c, int arg, bool force);

esp_err_t bt_manager_start(void)
{
    if (s_q) {
        return ESP_OK;
    }
    prefs_load();
    kv_load_nvs();
    s_dev = heap_caps_calloc(BT_MAX_DEVICES, sizeof(bt_device_t), MALLOC_CAP_SPIRAM);
    s_le_found = heap_caps_calloc(BT_MAX_DEVICES, sizeof(le_audio_device_t), MALLOC_CAP_SPIRAM);
    s_cl_found = heap_caps_calloc(BT_MAX_DEVICES, sizeof(bt_classic_device_t), MALLOC_CAP_SPIRAM);
    s_q = xQueueCreate(8, sizeof(msg_t));
    if (!s_dev || !s_le_found || !s_cl_found || !s_q) {
        return ESP_ERR_NO_MEM;
    }
    bt_sm_init(&s_sm, s_auto_reconnect);
    s_st.enabled = s_enabled;
    s_st.mode = s_mode;
    s_st.auto_reconnect = s_auto_reconnect;
    s_st.volume = s_volume;
    s_st.fw_progress = -1;
    s_st.battery_pct = -1;
    bt_fw_load_prefs();
    if (s_crash_guard_tripped) {
        s_enabled = false;
        s_st.enabled = false;
        prefs_save();
        set_try_flag(false);
        snprintf(s_st.msg, sizeof(s_st.msg),
                 "Bluetooth was switched off: the last start of the C6 link ended in a reset");
        msglog_add(MSG_SYS, "Bluetooth switched off: the last C6 link start ended in a reset");
    }
    ESP_LOGI(TAG, "Bluetooth %s, mode %s%s", s_enabled ? "on" : "off", bt_mode_name(s_mode),
             s_crash_guard_tripped ? " (crash guard)" : "");
    if (s_enabled) {
        set_try_flag(true); /* crash guard: cleared by bt_manager_service() once the start is over */
        if (!ensure_worker()) {
            return ESP_ERR_NO_MEM;
        }
        post(CMD_ENABLE, 0, false);
    }
    return ESP_OK;
}

/* ------------------------------------------------------------------ requests */

static bool post(cmd_t c, int arg, bool force)
{
    if (!s_q || !s_worker) {
        return false;
    }
    const msg_t m = {c, arg, force};
    return xQueueSend(s_q, &m, 0) == pdTRUE;
}

bool bt_manager_set_enabled(bool on)
{
    if (on == s_enabled && (on ? s_sm.st != BT_ST_ERROR : s_sm.st == BT_ST_DISABLED)) {
        return true;
    }
    s_enabled = on;
    prefs_save();
    portENTER_CRITICAL(&s_mux);
    s_st.enabled = on;
    s_st.gen++;
    portEXIT_CRITICAL(&s_mux);
    if (!on && !s_worker) {
        return true; /* never started this boot: nothing to stop */
    }
    if (on) {
        set_try_flag(true); /* crash guard, see bt_manager_service() */
        if (!ensure_worker()) {
            return false;
        }
    }
    return post(on ? CMD_ENABLE : CMD_DISABLE, 0, false);
}

bool bt_manager_set_mode(bt_mode_t m, bool force)
{
    if ((unsigned)m >= BT_MODE_COUNT) {
        return false;
    }
    if (!s_worker) { /* Bluetooth not started this boot: just the preference */
        s_mode = m;
        prefs_save();
        portENTER_CRITICAL(&s_mux);
        s_st.mode = m;
        s_ndev = 0;
        portEXIT_CRITICAL(&s_mux);
        bump_list();
        set_msg("Mode %s (used when Bluetooth is on)", bt_mode_name(m));
        return true;
    }
    return post(CMD_MODE, m, force);
}

bool bt_manager_scan(void)
{
    return post(CMD_SCAN, 0, false);
}

bool bt_manager_connect(int index, bool force)
{
    return post(CMD_CONNECT, index, force);
}

bool bt_manager_connect_addr(const char *addr, bool force)
{
    unsigned v[6];
    if (!addr || sscanf(addr, "%2x:%2x:%2x:%2x:%2x:%2x", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) != 6) {
        set_msg("Address format: AA:BB:CC:DD:EE:FF");
        return false;
    }
    if (!s_worker) {
        set_msg("Switch Bluetooth on first");
        return false;
    }
    bt_device_t d = {0};
    for (int i = 0; i < 6; i++) {
        d.bd[5 - i] = (uint8_t)v[i]; /* shown most significant byte first, stored little-endian */
    }
    fmt_bd(d.bd, d.addr, sizeof(d.addr));
    snprintf(d.name, sizeof(d.name), "Device %02X:%02X:%02X (by address)", d.bd[2], d.bd[1], d.bd[0]);
    d.transport = BT_MODE_CLASSIC;
    d.caps = BT_CAP_CLASSIC_AUDIO;
    d.usable = true;
    d.psr = 1; /* R1: what most headphones use; the host remembers what worked */
    add_device(&d);
    int idx = -1;
    portENTER_CRITICAL(&s_mux);
    for (int i = 0; i < s_ndev; i++) {
        if (s_dev[i].transport == BT_MODE_CLASSIC && strcmp(s_dev[i].addr, d.addr) == 0) {
            idx = i;
        }
    }
    portEXIT_CRITICAL(&s_mux);
    bump_list();
    return idx >= 0 && post(CMD_CONNECT, idx, force);
}

bool bt_manager_disconnect(void)
{
    return post(CMD_DISCONNECT, 0, false);
}

bool bt_manager_forget(int index)
{
    return post(CMD_FORGET, index, false);
}

bool bt_manager_reconnect_now(void)
{
    return post(CMD_RECONNECT, 0, false);
}

void bt_manager_set_auto_reconnect(bool on)
{
    s_auto_reconnect = on;
    prefs_save();
    portENTER_CRITICAL(&s_mux);
    s_st.auto_reconnect = on;
    s_st.gen++;
    portEXIT_CRITICAL(&s_mux);
    if (s_mode == BT_MODE_LE_AUDIO && s_st.le_host) {
        le_audio_set_auto_connect(on && audio_out_get_fallback() != AUDIO_FB_MUTE);
    }
}

void bt_manager_set_volume(int pct)
{
    pct = pct < 0 ? 0 : pct > 100 ? 100 : pct;
    s_volume = pct;
    portENTER_CRITICAL(&s_mux);
    s_st.volume = pct;
    s_st.gen++;
    portEXIT_CRITICAL(&s_mux);
    if (s_st.le_host) {
        le_audio_set_volume(pct); /* digital, before LC3 */
    }
    if (s_st.classic_host) {
        bt_classic_set_volume((uint8_t)(pct * 255 / 100)); /* AVRCP absolute volume when the device takes it */
    }
    static int64_t last_save;
    const int64_t now = esp_timer_get_time();
    if (now - last_save > 2000000) { /* slider: do not write flash on every step */
        last_save = now;
        prefs_save();
    }
}

bool bt_manager_fw_check(void)
{
    if (!s_worker) {
        do_fw_check(); /* no C6 link this boot: the check reports that (runs in the caller) */
        return true;
    }
    return post(CMD_FW_CHECK, 0, false);
}

bool bt_manager_fw_install(const char *confirm)
{
    if (!confirm || strcmp(confirm, "INSTALL") != 0) {
        set_msg("Install needs the confirmation word INSTALL");
        return false;
    }
    return post(CMD_FW_INSTALL, 0, false);
}

/* ------------------------------------------------------------------ snapshots */

void bt_manager_get_status(bt_status_t *out)
{
    portENTER_CRITICAL(&s_mux);
    *out = s_st;
    out->state = s_sm.st;
    out->ndev = s_ndev;
    portEXIT_CRITICAL(&s_mux);
    bt_audio_sink_get_stats(&out->sink);
    /* pairing shows while the Classic connect call runs */
    if (out->state == BT_ST_CONNECTING && s_st.classic_host && s_mode == BT_MODE_CLASSIC) {
        bt_classic_status_t cs;
        bt_classic_get_status(&cs);
        if (cs.state == BT_CLASSIC_PAIRING) {
            out->state = BT_ST_PAIRING;
        }
    }
}

int bt_manager_get_devices(bt_device_t *out, int max)
{
    portENTER_CRITICAL(&s_mux);
    const int n = s_ndev < max ? s_ndev : max;
    if (n > 0) {
        memcpy(out, s_dev, (size_t)n * sizeof(bt_device_t));
    }
    portEXIT_CRITICAL(&s_mux);
    return n;
}

bool bt_manager_enabled(void)
{
    return s_enabled;
}

bool bt_manager_streaming(void)
{
    return s_streaming;
}

bool bt_manager_transport_initialised(void)
{
    return s_transport_init;
}

void bt_manager_print_diag(void)
{
    printf("bond store: LE %u B, LE IRK %u B, Classic %u B (values are secret and never printed)\n",
           (unsigned)bt_kv_size(&s_kv, "bt.bond"), (unsigned)bt_kv_size(&s_kv, "bt.irk"),
           (unsigned)bt_kv_size(&s_kv, "bt.classic_bond"));
    printf("internal heap %u KB free (largest block %u B), PSRAM %u KB free\n",
           (unsigned)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024),
           (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
           (unsigned)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024));
    if (s_transport_init) {
        printf("esp_hosted: stale RPC responses %lu, NULL copies %lu\n",
               (unsigned long)esp_hosted_cyberdeck_stale_responses(),
               (unsigned long)esp_hosted_cyberdeck_null_copies());
    }
    if (s_st.le_host && s_st.le_supported) {
        le_audio_status_t st;
        le_audio_get_status(&st);
        printf("LE: link %d phase %d members %d stereo %d SDU %lu dropped %lu (no credit %lu, send fail %lu, "
               "deadline %lu) late wakes %lu max enc %lu us, error '%s'\n",
               st.link, st.phase, st.members, st.stereo, (unsigned long)st.tx_sdu, (unsigned long)st.tx_dropped,
               (unsigned long)st.drop_no_credit, (unsigned long)st.drop_send_fail, (unsigned long)st.drop_deadline,
               (unsigned long)st.late_wakes, (unsigned long)st.max_enc_us, st.last_error);
        for (int i = 0; i < st.members; i++) {
            le_audio_cis_stats_t cs;
            if (le_audio_get_cis_stats(i, &cs) == ESP_OK) {
                printf("  CIS %d: events %lu acked %lu flushed %lu air loss %.3f %%\n", i, (unsigned long)cs.events,
                       (unsigned long)cs.tx_acked, (unsigned long)cs.tx_flushed, cs.air_loss_pct);
            }
        }
    }
    if (s_st.classic_host && s_st.classic_supported) {
        bt_classic_diag_t d;
        bt_classic_get_diag(&d);
        printf("Classic: bitpool %u, link busy %u %%, media sent %lu lost %lu waiting %u, tx level %u, strikes %u, "
               "flushes %u, PCM underruns %lu dropped %lu, absolute volume %s\n",
               d.bitpool, d.link_busy_pct, (unsigned long)d.media_sent, (unsigned long)d.media_lost,
               d.media_waiting, d.tx_size_level, d.size_strikes, d.tx_flushes, (unsigned long)d.pcm_underruns,
               (unsigned long)d.pcm_dropped_frames, d.peer_sets_volume ? "yes" : "no");
        static char t[4500];
        bt_classic_lmp_trace_text(t, sizeof(t));
        printf("LMP trace: %s\n", t);
        bt_classic_l2cap_trace_text(t, sizeof(t));
        printf("L2CAP trace: %s\n", t);
    }
}
