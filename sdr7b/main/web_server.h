/*
 * Web remote control (http://<address>/ and http://sdr7b.local/): one page plus a small JSON API.
 *
 * The server starts when Wi-Fi gets its first address and keeps running (it listens on every address).
 * GET requests only read snapshots. Changes (/api/cmd) are queued and run by web_server_drain() on the LVGL task -
 * exactly like a touch on the screen - because the setters write NVS, which a PSRAM-stack task (the HTTP server's)
 * must not do. Nothing here can change Wi-Fi, Bluetooth pairing or the C6 firmware.
 */
#pragma once

#include <stdbool.h>

#include "esp_http_server.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Register with the Wi-Fi manager (from app_main, after wifi_manager_start). */
void web_server_init(void);
/** Run queued requests - LVGL task (ui.c slow timer). */
void web_server_drain(void);
bool web_server_running(void);
/** The HTTP server (NULL before the first Wi-Fi address) - the DLNA renderer adds its URIs to it. */
httpd_handle_t web_server_httpd(void);
/** Requests served since boot (diagnostics). */
unsigned web_server_requests(void);

#ifdef __cplusplus
}
#endif
