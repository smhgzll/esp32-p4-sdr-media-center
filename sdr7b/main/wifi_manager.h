/*
 * Wi-Fi station through the ESP32-C6 (esp_wifi_remote over esp_hosted; the radio is on the C6, lwIP on the P4).
 *
 * Off by default. Switching it on starts the shared C6 link (c6_link.c), lwIP and the station, then joins the most
 * recently used saved network in range. A lost connection is retried with a back-off (2 s .. 60 s); a wrong
 * password stops the retries. Saved networks (up to WIFI_MAX_SAVED, most recent first) are kept in NVS by the P4 -
 * the C6 stores nothing (WIFI_STORAGE_RAM).
 *
 * Threads: requests are queued to one worker task ("wifi_mgr", core 0, PSRAM stack, created at the first switch-on)
 * that makes every blocking RPC. NVS writes happen in wifi_manager_service() (UI timer, internal stack). The API is
 * safe from any task; nothing here blocks.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "wifi_util.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    WIFI_ST_OFF,
    WIFI_ST_STARTING,     /* C6 link, lwIP, station start */
    WIFI_ST_IDLE,         /* on, not connected, not trying */
    WIFI_ST_SCANNING,
    WIFI_ST_CONNECTING,   /* associating / waiting for an address */
    WIFI_ST_CONNECTED,    /* has an IP address */
    WIFI_ST_RECONNECTING, /* waiting for the next attempt */
    WIFI_ST_ERROR,        /* start failed (see msg) */
    WIFI_ST_COUNT
} wifi_state_t;

typedef struct {
    bool enabled;
    wifi_state_t state;
    char ssid[WIFI_SSID_MAX + 1]; /* connected / connecting network */
    char ip[16], gw[16], netmask[16], dns[16];
    char mac[18];
    char hostname[24];
    int8_t rssi;
    uint8_t channel;
    uint8_t sec;          /* wifi_sec_t of the current network */
    uint16_t last_reason; /* last disconnect reason (WIFI_REASON_*) */
    uint32_t connected_s; /* seconds since the address came */
    uint32_t connects, link_losses, scans;
    uint32_t next_retry_s;
    bool crash_guard;     /* the last start ended in a reset: kept off */
    bool c6_shared;       /* Bluetooth uses the same C6 link */
    char msg[128];
    uint32_t gen;      /* bumps on every change */
    uint32_t list_gen; /* bumps when the scan list or the saved list changes */
} wifi_status_t;

const char *wifi_state_name(wifi_state_t s);

/** Load the preferences; switch on if it was on (from app_main, after bt_manager_start). */
esp_err_t wifi_manager_start(void);
/** NVS writes for the manager - call often from a task with an internal-RAM stack (the UI timer does). */
void wifi_manager_service(void);

bool wifi_manager_set_enabled(bool on);
bool wifi_manager_scan(void);
/** Join ssid. pass NULL = the saved password; save = keep it in the saved list when the connection works. */
bool wifi_manager_connect(const char *ssid, const char *pass, bool save);
bool wifi_manager_disconnect(void);
/** Delete a saved network (and disconnect if it is the current one). */
bool wifi_manager_forget(const char *ssid);

void wifi_manager_get_status(wifi_status_t *out);
/** Last scan, merged and ordered (connected, saved, by signal). */
int wifi_manager_get_aps(wifi_ap_t *out, int max);
/** Saved SSIDs, most recent first (no passwords). */
int wifi_manager_get_saved(char ssids[][WIFI_SSID_MAX + 1], int max);
/** Connected and with an IP address. */
bool wifi_manager_connected(void);
/** Register a function called (on the worker task) when the address comes / goes - for servers. */
typedef void (*wifi_ip_cb_t)(bool up, const char *ip);
void wifi_manager_on_ip(wifi_ip_cb_t cb);
/** Console diagnostics. */
void wifi_manager_print_diag(void);

#ifdef __cplusplus
}
#endif
