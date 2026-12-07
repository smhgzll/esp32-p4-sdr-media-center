/*
 * MEDIA tab back end: the list of sources with an honest state each, the web radio list, and one transport
 * (play / pause / next / previous / stop / seek) for whichever source holds the audio output.
 *
 * Every source plays through net_audio.c (one producer at a time; fades; resampling to 48 kHz; equaliser,
 * volume, outputs, Bluetooth): Audio CD (cd_player.c), music files from the microSD card / a USB stick / a data CD
 * (media_file.c), AirPlay (raop.c), DLNA and web radio (dlna.c). While one of them plays, the RTL-SDR stream is
 * paused with its settings kept (radio_pause_for_stream); the radio resumes when the source gives the output back.
 *
 * Not available in this firmware (shown as such, not as working): Bluetooth In (the ESP32-C6 firmware is an
 * A2DP source only), SMB shares, podcasts, a library index, video and photo viewers.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "net_audio.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    MS_CD = 0,
    MS_USB,
    MS_SD,
    MS_AIRPLAY,
    MS_BT_IN,
    MS_WEBRADIO,
    MS_DLNA,
    MS_SMB,
    MS_PODCAST,
    MS_LIBRARY,
    MS_VIDEO,
    MS_PHOTOS,
    MS_COUNT
} media_src_t;

typedef enum {
    MSS_NOT_AVAILABLE = 0, /* not in this firmware */
    MSS_OFF,               /* switched off in the settings */
    MSS_NOT_CONNECTED,     /* no drive / stick / card / network */
    MSS_CONNECTED,         /* device there, nothing to play yet (no disc...) */
    MSS_READY,
    MSS_BUFFERING,
    MSS_PLAYING,
    MSS_PAUSED,
    MSS_ERROR,
    MSS_COUNT
} media_src_state_t;

typedef struct {
    media_src_state_t state;
    char detail[64]; /* "12 tracks, 48:31", "SanDisk 29 GB", "iPhone"... */
} media_src_info_t;

const char *media_src_name(media_src_t s);
const char *media_src_state_name(media_src_state_t s);
void media_get_sources(media_src_info_t out[MS_COUNT]);

/** The source that holds the output now (NET_SRC_NONE = the radio). */
net_src_t media_active(void);
/** Transport for the active source (CD, files, DLNA / web radio; AirPlay is driven from the sender). */
void media_play_pause(void);
void media_next(void);
void media_prev(void);
void media_stop(void);
void media_seek_rel(int seconds);
/** Give the output back to the radio if the CD / music player only holds it while stopped. */
void media_release_if_idle(void);

/* web radio: /sdcard/sdr7b/webradio.m3u (#EXTINF names, http(s) URLs), else a few built-in stations */
#define MEDIA_WR_MAX 64
typedef struct {
    char name[48];
    char url[200];
} media_station_t;
/** Reload the list (reads the card: call it from the UI / console, not from a PSRAM-stack task). */
int media_webradio_load(void);
int media_webradio_count(void);
bool media_webradio_get(int i, media_station_t *out);
bool media_webradio_play(int i);
/** true when the list came from the card (false = the built-in examples). */
bool media_webradio_from_card(void);
/** A web radio station plays (from the list or the radio map). */
bool media_webradio_playing(void);
/** Play a stream URL found elsewhere (the radio map) under name; while it plays, next / previous call step(+1 / -1)
 *  (NULL: they do nothing). Needs Wi-Fi. */
bool media_stream_play(const char *url, const char *name, void (*step)(int dir));

/** Console commands "media ...", "cd ...", "audio ..." (arg = the first word; the rest via strtok(NULL, "")). */
void console_media_cmd(char *arg);
void console_cd_cmd(char *arg);
void console_audio_cmd(char *arg);

#ifdef __cplusplus
}
#endif
