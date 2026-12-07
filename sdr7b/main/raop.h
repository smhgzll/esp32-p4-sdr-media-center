/*
 * AirPlay audio receiver (AirPlay 1 / RAOP): iPhone, iPad and Mac see "SDR7B" as a speaker and stream any app to it
 * (YouTube Music, Spotify, Apple Music...). RTSP on TCP 5000, audio over RTP/UDP, ALAC (or L16), AES-128-CBC with
 * the session key the sender encrypted with the AirPort Express RSA key (raop_key.h). Played through net_audio.c.
 *
 * Starts with the first Wi-Fi address (announced over mDNS as _raop._tcp). One sender at a time - a new one takes
 * over, as on Apple's receivers. Can be switched off (NVS "airplay"/"on", default on).
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    bool enabled, running;   /* switched on / listening */
    bool session;            /* a sender is connected */
    bool streaming;          /* RECORD received, audio flows */
    char client[48];         /* sender's name (User-Agent / DACP) */
    char codec[16];
    uint32_t packets, lost, resent, late, decode_errors;
    uint32_t resent_rx;      /* resent packets that came back */
    int peer_ctrl, peer_timing; /* sender's UDP ports */
    char name[32];           /* the name we announce */
} raop_status_t;

void raop_init(void);
void raop_set_enabled(bool on);
void raop_get_status(raop_status_t *out);
/** Check the RSA key path with fixed vectors (console 'airplay selftest'). */
bool raop_selftest(void);

#ifdef __cplusplus
}
#endif
