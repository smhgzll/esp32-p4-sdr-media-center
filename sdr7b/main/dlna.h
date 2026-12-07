/*
 * DLNA / UPnP MediaRenderer: Android apps (BubbleUPnP, VLC, Hi-Fi Cast, Windows "Cast to device"...) find "SDR7B"
 * on the network and send it a URL to play. Formats: MP3, AAC (ADTS, HE-AAC), FLAC, WAV, L16 - local music and
 * internet radio (with ICY titles). Not MP4/M4A or Ogg. Played through net_audio.c.
 *
 * SSDP on UDP 1900, the device and service descriptions, SOAP control and GENA events on the web server (port 80,
 * /dlna/...). Starts with the first Wi-Fi address. Can be switched off (NVS "dlna"/"on", default on).
 * dlna_play_url() plays a URL from the device itself (web page, favourites).
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    bool enabled, running;
    char state[24];       /* UPnP TransportState */
    char uri[256];
    char format[12];
    char error[96];
    char controller[48];  /* last control point (address) */
    uint32_t bytes;       /* downloaded in this track */
    uint32_t subscribers;
} dlna_status_t;

void dlna_init(void);
void dlna_set_enabled(bool on);
void dlna_get_status(dlna_status_t *out);
/** Play a URL (internet radio, a file on the network). title may be NULL. */
bool dlna_play_url(const char *url, const char *title);
void dlna_stop(void);

#ifdef __cplusplus
}
#endif
