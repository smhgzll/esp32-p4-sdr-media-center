/*
 * Console commands for Wi-Fi ('wifi help'). Called from console.c with the rest of the line still in strtok's
 * state. Names and passwords with spaces go in double quotes. Passwords are never printed.
 */
#include "esp_attr.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "wifi_manager.h"
#include "net_audio.h"
#include "raop.h"
#include "dlna.h"

/* next token: "quoted with spaces" or plain; NULL at the end */
static char *next_tok(char **pp)
{
    char *p = *pp;
    while (*p == ' ' || *p == '\t') {
        p++;
    }
    if (!*p) {
        *pp = p;
        return NULL;
    }
    char *start;
    if (*p == '"') {
        start = ++p;
        while (*p && *p != '"') {
            p++;
        }
    } else {
        start = p;
        while (*p && *p != ' ' && *p != '\t') {
            p++;
        }
    }
    if (*p) {
        *p++ = '\0';
    }
    *pp = p;
    return start;
}

static void print_status(void)
{
    wifi_status_t st;
    wifi_manager_get_status(&st);
    printf("Wi-Fi %s, state %s%s\n", st.enabled ? "on" : "off", wifi_state_name(st.state),
           st.crash_guard ? "  [kept off: the last start ended in a reset]" : "");
    if (st.state == WIFI_ST_CONNECTED) {
        printf("  network %s (%s, channel %u, %d dBm), connected %u s\n", st.ssid, wifi_sec_name((wifi_sec_t)st.sec),
               st.channel, st.rssi, (unsigned)st.connected_s);
        printf("  address %s / %s, gateway %s, DNS %s, host name %s\n", st.ip, st.netmask, st.gw, st.dns,
               st.hostname);
    } else if (st.ssid[0]) {
        printf("  network %s%s\n", st.ssid,
               st.state == WIFI_ST_RECONNECTING ? "" : st.state == WIFI_ST_CONNECTING ? " (connecting)" : "");
    }
    if (st.state == WIFI_ST_RECONNECTING) {
        printf("  next attempt in %u s\n", (unsigned)st.next_retry_s);
    }
    if (st.last_reason) {
        printf("  last disconnect: %s (reason %u)\n", wifi_reason_text(st.last_reason), st.last_reason);
    }
    printf("  MAC %s, connects %u, link losses %u, scans %u%s\n", st.mac[0] ? st.mac : "?", (unsigned)st.connects,
           (unsigned)st.link_losses, (unsigned)st.scans, st.c6_shared ? ", C6 link shared with Bluetooth" : "");
    if (st.msg[0]) {
        printf("  %s\n", st.msg);
    }
}

static void print_list(void)
{
    static EXT_RAM_BSS_ATTR wifi_ap_t aps[WIFI_MAX_APS];
    const int n = wifi_manager_get_aps(aps, WIFI_MAX_APS);
    if (!n) {
        printf("no scan results - 'wifi scan'\n");
        return;
    }
    static const char *bars[5] = {"[    ]", "[#   ]", "[##  ]", "[### ]", "[####]"};
    for (int i = 0; i < n; i++) {
        printf("  %2d %s %4d dBm ch %2u  %-10s %s%s%s\n", i + 1, bars[wifi_rssi_bars(aps[i].rssi)], aps[i].rssi,
               aps[i].channel, wifi_sec_name((wifi_sec_t)aps[i].sec), aps[i].ssid,
               (aps[i].flags & WIFI_AP_CONNECTED) ? "  <- connected" : "",
               (aps[i].flags & WIFI_AP_SAVED) ? "  (saved)" : "");
    }
}

static void wait_not(wifi_state_t st, int max_ms)
{
    wifi_status_t s;
    for (int t = 0; t < max_ms; t += 200) {
        vTaskDelay(pdMS_TO_TICKS(200));
        wifi_manager_get_status(&s);
        if (s.state != st) {
            return;
        }
    }
}

void console_wifi_cmd(char *arg)
{
    if (!arg || !strcasecmp(arg, "status")) {
        print_status();
        return;
    }
    char *rest = strtok(NULL, ""); /* the rest of the line, untouched */
    if (!rest) {
        rest = "";
    }
    if (!strcasecmp(arg, "help")) {
        printf("wifi                      status\n"
               "wifi on | off             switch the station on / off (kept across restarts)\n"
               "wifi scan                 scan and list the networks\n"
               "wifi list                 last scan\n"
               "wifi saved                saved networks (most recent first)\n"
               "wifi connect SSID [PASS]  join (and save when it works); quotes for spaces: \"My net\"\n"
               "wifi disconnect           leave the network (no automatic reconnect)\n"
               "wifi forget SSID          delete a saved network\n"
               "wifi diag                 memory, C6 link and packet counters\n");
    } else if (!strcasecmp(arg, "on") || !strcasecmp(arg, "off")) {
        const bool on = !strcasecmp(arg, "on");
        printf("%s\n", wifi_manager_set_enabled(on) ? "ok" : "refused");
    } else if (!strcasecmp(arg, "scan")) {
        if (!wifi_manager_scan()) {
            printf("refused (Wi-Fi off?)\n");
            return;
        }
        vTaskDelay(pdMS_TO_TICKS(300));
        wait_not(WIFI_ST_SCANNING, 15000);
        print_list();
    } else if (!strcasecmp(arg, "list")) {
        print_list();
    } else if (!strcasecmp(arg, "saved")) {
        static char ss[WIFI_MAX_SAVED][WIFI_SSID_MAX + 1];
        const int n = wifi_manager_get_saved(ss, WIFI_MAX_SAVED);
        if (!n) {
            printf("no saved networks\n");
        }
        for (int i = 0; i < n; i++) {
            printf("  %d %s\n", i + 1, ss[i]);
        }
    } else if (!strcasecmp(arg, "connect")) {
        char *ssid = next_tok(&rest);
        char *pass = next_tok(&rest);
        if (!ssid || !wifi_ssid_ok(ssid)) {
            printf("usage: wifi connect SSID [PASSWORD]\n");
            return;
        }
        printf("%s\n", wifi_manager_connect(ssid, pass, true) ? "connecting - 'wifi' shows the result" : "refused");
        if (pass) {
            memset(pass, 0, strlen(pass));
        }
    } else if (!strcasecmp(arg, "disconnect")) {
        printf("%s\n", wifi_manager_disconnect() ? "ok" : "refused");
    } else if (!strcasecmp(arg, "forget")) {
        char *ssid = next_tok(&rest);
        if (!ssid) {
            printf("usage: wifi forget SSID\n");
            return;
        }
        printf("%s\n", wifi_manager_forget(ssid) ? "ok" : "not saved");
    } else if (!strcasecmp(arg, "diag")) {
        wifi_manager_print_diag();
    } else {
        printf("unknown - 'wifi help'\n");
    }
}

/* 'airplay' - the AirPlay receiver; 'stream' - the network stream that plays now */
void console_airplay_cmd(char *arg)
{
    if (arg && !strcasecmp(arg, "on")) {
        raop_set_enabled(true);
    } else if (arg && !strcasecmp(arg, "off")) {
        raop_set_enabled(false);
    } else if (arg && !strcasecmp(arg, "selftest")) {
        printf("%s\n", raop_selftest() ? "self-test passed" : "self-test FAILED");
        return;
    } else if (arg && strcasecmp(arg, "status")) {
        printf("airplay [status | on | off | selftest]\n");
        return;
    }
    raop_status_t st;
    raop_get_status(&st);
    printf("AirPlay %s (%s), name \"%s\"%s\n", st.enabled ? "on" : "off", st.running ? "listening on 5000" : "not listening",
           st.name, st.enabled && !st.running ? " - needs Wi-Fi" : "");
    if (st.session) {
        printf("  sender: %s, %s%s\n", st.client[0] ? st.client : "?", st.codec[0] ? st.codec : "-",
               st.streaming ? ", streaming" : "");
    }
    printf("  packets %u, lost %u, resend asked %u / came back %u, late %u, decode errors %u (sender ports %d / %d)\n",
           (unsigned)st.packets, (unsigned)st.lost, (unsigned)st.resent, (unsigned)st.resent_rx, (unsigned)st.late,
           (unsigned)st.decode_errors, st.peer_ctrl, st.peer_timing);
}

void console_stream_cmd(char *arg)
{
    if (arg && !strcasecmp(arg, "stop")) {
        net_audio_stop_user();
        printf("ok\n");
        return;
    }
    net_audio_status_t st;
    net_audio_get_status(&st);
    if (st.src == NET_SRC_NONE) {
        printf("no network stream (radio plays)\n");
        return;
    }
    printf("%s from %s, %u Hz, %s%s\n", net_src_name(st.src), st.client, (unsigned)st.rate,
           st.playing ? "playing" : "buffering", st.paused ? " (paused)" : "");
    printf("  buffer %u / %u ms, drift %+.0f ppm, underruns %u, overruns %u, volume %.1f dB\n",
           (unsigned)st.buffered_ms, (unsigned)st.target_ms, st.drift_ppm, (unsigned)st.underruns,
           (unsigned)st.overruns, st.volume_db);
    if (st.title[0] || st.artist[0]) {
        printf("  %s - %s (%s)\n", st.artist, st.title, st.album);
    }
    if (st.duration_s) {
        printf("  %u:%02u / %u:%02u\n", (unsigned)(st.position_s / 60), (unsigned)(st.position_s % 60),
               (unsigned)(st.duration_s / 60), (unsigned)(st.duration_s % 60));
    }
}

/* 'dlna' - the DLNA renderer; 'dlna play URL' plays a URL (internet radio) */
void console_dlna_cmd(char *arg)
{
    char *rest = strtok(NULL, "");
    if (arg && !strcasecmp(arg, "on")) {
        dlna_set_enabled(true);
    } else if (arg && !strcasecmp(arg, "off")) {
        dlna_set_enabled(false);
    } else if (arg && !strcasecmp(arg, "play")) {
        char *url = rest ? next_tok(&rest) : NULL;
        printf("%s\n", url && dlna_play_url(url, NULL) ? "ok" : "usage: dlna play http://...");
        return;
    } else if (arg && !strcasecmp(arg, "stop")) {
        dlna_stop();
        printf("ok\n");
        return;
    } else if (arg && strcasecmp(arg, "status")) {
        printf("dlna [status | on | off | play URL | stop]\n");
        return;
    }
    dlna_status_t st;
    dlna_get_status(&st);
    printf("DLNA renderer %s (%s), state %s, %u event subscriber%s\n", st.enabled ? "on" : "off",
           st.running ? "announced" : "not announced", st.state, (unsigned)st.subscribers,
           st.subscribers == 1 ? "" : "s");
    if (st.uri[0]) {
        printf("  %s%s%s, %u KB from %s\n", st.format[0] ? st.format : "?", st.error[0] ? " - " : "", st.error,
               (unsigned)(st.bytes / 1024), st.controller[0] ? st.controller : "?");
        printf("  %.200s\n", st.uri);
    }
}
