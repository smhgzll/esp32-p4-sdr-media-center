#pragma once

#include <stddef.h>
#include <stdbool.h>
#include "esp_err.h"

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

/** 0..100 */
void audio_out_set_volume(int percent);
int audio_out_get_volume(void);

void audio_out_set_mute(bool mute);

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

/** Underrun / overflow counters for diagnostics. */
void audio_out_get_stats(unsigned *underruns, unsigned *overflows);

#ifdef __cplusplus
}
#endif
