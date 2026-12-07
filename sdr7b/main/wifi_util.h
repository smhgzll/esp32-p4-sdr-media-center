/*
 * Wi-Fi helpers without ESP-IDF dependencies (host-tested, tests/host/test_wifi.c): scan list merge and order,
 * signal bars, password checks, disconnect reasons, the saved-network list and the reconnect back-off.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define WIFI_SSID_MAX 32
#define WIFI_PASS_MAX 64
#define WIFI_MAX_APS 24
#define WIFI_MAX_SAVED 6
#define WIFI_BACKOFF_MIN_MS 2000u
#define WIFI_BACKOFF_MAX_MS 60000u

typedef enum {
    WIFI_SEC_OPEN,
    WIFI_SEC_WEP,
    WIFI_SEC_WPA,       /* WPA or WPA/WPA2 PSK */
    WIFI_SEC_WPA2,
    WIFI_SEC_WPA3,      /* WPA3 SAE, also WPA2/WPA3 transition */
    WIFI_SEC_OWE,       /* "enhanced open", no password */
    WIFI_SEC_ENTERPRISE,/* 802.1X - not supported */
    WIFI_SEC_OTHER,
    WIFI_SEC_COUNT
} wifi_sec_t;

#define WIFI_AP_SAVED 0x01
#define WIFI_AP_CONNECTED 0x02

typedef struct {
    char ssid[WIFI_SSID_MAX + 1];
    int8_t rssi;
    uint8_t channel;
    uint8_t sec;   /* wifi_sec_t */
    uint8_t flags; /* WIFI_AP_* */
} wifi_ap_t;

typedef struct {
    char ssid[WIFI_SSID_MAX + 1];
    char pass[WIFI_PASS_MAX + 1];
} wifi_cred_t;

/* Saved networks, most recently used first (stored as one NVS blob: keep the layout, bump the magic if not). */
#define WIFI_SAVED_MAGIC 0x57465331u /* "WFS1" */
typedef struct {
    uint32_t magic;
    uint32_t n;
    wifi_cred_t c[WIFI_MAX_SAVED];
} wifi_saved_t;

/** Drop hidden (empty) SSIDs, keep the strongest entry per SSID, strongest first. Returns the count in out. */
int wifi_aps_merge(const wifi_ap_t *in, int n, wifi_ap_t *out, int max);
/** Set the SAVED / CONNECTED flags and order: connected, then saved, then by signal. */
void wifi_aps_mark(wifi_ap_t *aps, int n, const wifi_saved_t *saved, const char *connected_ssid);
/** 0..4 bars. */
int wifi_rssi_bars(int rssi);
const char *wifi_sec_name(wifi_sec_t s);
/** A password needed to join (WEP, WPA*). */
bool wifi_sec_needs_pass(wifi_sec_t s);
/** Whether the password fits the security; *why (may be NULL) gets a short explanation when it does not. */
bool wifi_pass_ok(wifi_sec_t s, const char *pass, const char **why);
/** SSID: 1..32 bytes. */
bool wifi_ssid_ok(const char *ssid);
/** Text for an esp_wifi disconnect reason (WIFI_REASON_*). */
const char *wifi_reason_text(int reason);
/** The reason means the password (or the security) is wrong - retrying the same password will not help. */
bool wifi_reason_is_auth(int reason);
/** The reason means the network is not in range. */
bool wifi_reason_is_not_found(int reason);

void wifi_saved_init(wifi_saved_t *s);
/** Fix a loaded blob: wrong magic or count -> empty, strings terminated. Returns false if it was reset. */
bool wifi_saved_sanitize(wifi_saved_t *s);
int wifi_saved_find(const wifi_saved_t *s, const char *ssid);
/** Add or update; the network moves to the front (the oldest drops out when full). */
bool wifi_saved_put(wifi_saved_t *s, const char *ssid, const char *pass);
/** Move to the front (after a successful connection). */
void wifi_saved_touch(wifi_saved_t *s, const char *ssid);
bool wifi_saved_del(wifi_saved_t *s, const char *ssid);
/** Saved network to join: the most recently used one that the scan saw (aps may be NULL / n 0: the first saved).
 * skip: bit i set = saved entry i is not wanted now (failed). Returns the saved index or -1. */
int wifi_pick_saved(const wifi_saved_t *s, const wifi_ap_t *aps, int n, uint32_t skip);
/** Reconnect delay for attempt 0, 1, ...: 2 s doubling to 60 s. */
uint32_t wifi_backoff_ms(uint32_t attempt);

#ifdef __cplusplus
}
#endif
