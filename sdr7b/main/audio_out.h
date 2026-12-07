#pragma once

#include <stddef.h>
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "audio_route.h"
#include "audio_eq.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Open the ES8311 speaker path at 48 kHz stereo and start the writer task. */
esp_err_t audio_out_start(void);

/** Queue mono float samples (-1..1). Never blocks; drops on overflow. */
void audio_out_push(const float *mono, size_t n);
/** Queue interleaved stereo frames (L, R floats). The PCM5102A plays them in
 *  stereo; the on-board speaker (mono) gets (L + R) / 2. */
void audio_out_push_stereo(const float *lr, size_t frames);

/** Who is heard: the radio (default) or a network stream (AirPlay / DLNA, net_audio.c). While a network stream
 *  owns the output, the radio's pushes are dropped before the equaliser (one producer at a time). */
typedef enum {
    AUDIO_SRC_RADIO = 0,
    AUDIO_SRC_NET = 1,
} audio_src_t;
void audio_out_set_source(audio_src_t src);
audio_src_t audio_out_get_source(void);
/** Push for a given source (dropped unless it owns the output). */
void audio_out_push_stereo_from(audio_src_t src, const float *lr, size_t frames);
/** Audio waiting before the outputs that play (local ring, or the Bluetooth queue when only Bluetooth plays),
 *  in ms - for producers that pace themselves (network streams). */
uint32_t audio_out_backlog_ms(void);

/** 0..100 */
void audio_out_set_volume(int percent);
int audio_out_get_volume(void);

void audio_out_set_mute(bool mute);
bool audio_out_get_mute(void);

/** Optional listener for everything pushed (before volume), e.g. the SSTV
 *  decoder on radio audio. Called from the pushing task; must not block. */
typedef void (*audio_out_tap_t)(const float *mono, size_t n);
void audio_out_set_tap(audio_out_tap_t tap);
/*
 * Output routing. The on-board ES8311 + speaker is always there; an external
 * PCM5102A I2S DAC can be added on the IO header (BCK IO28, LRCK IO29,
 * DIN IO30). The PCM5102A cannot be queried, so its presence is sensed on
 * IO31 (wired to the module's A3V3 pin, internal pull-down) - or forced.
 */
typedef enum {
    AUDIO_ROUTE_ONBOARD = 0,
    AUDIO_ROUTE_EXT,
    AUDIO_ROUTE_BOTH,
} audio_route_t;

#define AUDIO_EXT_BCK_IO   28
#define AUDIO_EXT_WS_IO    29
#define AUDIO_EXT_DOUT_IO  30
#define AUDIO_EXT_SENSE_IO 31

/** The user's choice (persisted). */
void audio_out_set_route(audio_route_t r);
audio_route_t audio_out_get_route(void);
/** What actually plays: the choice, or ONBOARD while no PCM5102A is present. */
audio_route_t audio_out_get_active_route(void);
/** PCM5102A sensed on IO31. */
bool audio_out_ext_detected(void);
/** Treat the PCM5102A as present without the sense wire (persisted). */
void audio_out_set_ext_force(bool on);
bool audio_out_get_ext_force(void);
const char *audio_route_name(audio_route_t r);

/*
 * Output set (any combination of AUDIO_OUT_SPEAKER / _DAC / _BT, persisted) and what happens while a selected
 * Bluetooth device is away (audio_route.h). The audio_route_t calls above set / report the speaker and PCM5102A
 * part of the set and leave the Bluetooth bit alone.
 *
 * Every source (FM, DAB+, AM, NFM, SSB, ...) goes through audio_out_push*, so every source can play on Bluetooth:
 * the samples are converted once (volume, int16 stereo) and copied into the independent Bluetooth queue
 * (bt_audio_sink) without waiting - a slow Bluetooth link never holds up the speaker, the DAC or the radio.
 */
void audio_out_set_outputs(uint8_t mask);
uint8_t audio_out_get_outputs(void);
/** What plays right now (after availability and the fallback rule). */
uint8_t audio_out_get_active_outputs(void);
/** The fallback rule is in force (a selected Bluetooth device is away). */
bool audio_out_fallback_active(void);
void audio_out_set_fallback(audio_fallback_t f);
audio_fallback_t audio_out_get_fallback(void);

/*
 * Audio DSP (audio_eq.h): 10-band EQ, preamp and limiter on every source, before the volume, for every output.
 * set: takes effect at the next audio block; save = also store in NVS (call from a task with an internal stack,
 * e.g. when a slider is released - not on every step).
 */
void audio_out_eq_get(aeq_settings_t *out);
void audio_out_eq_set(const aeq_settings_t *s, bool save);
/** Audio blocks in which the limiter reduced the level (since boot). */
uint32_t audio_out_eq_limiter_events(void);

/** Visualiser (VU meters, spectrum analyser): copies the newest `frames` (at most 4096) stereo frames sent to the
 *  outputs - after the equaliser, before the volume, 48 kHz - into lr (2 * frames floats). Returns a counter of the
 *  frames written so far (unchanged = no new audio). The first call starts the tap (32 KB of PSRAM). */
uint32_t audio_out_viz_read(float *lr, uint32_t frames);

/** Underrun / overflow counters for diagnostics. */
void audio_out_get_stats(unsigned *underruns, unsigned *overflows);

#ifdef __cplusplus
}
#endif
