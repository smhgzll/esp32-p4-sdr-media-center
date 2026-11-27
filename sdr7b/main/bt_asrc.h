/*
 * Lightweight adaptive resampler for the Bluetooth output (stereo int16).
 *
 * The radio produces audio on the RTL-SDR's crystal (FM/AM/SSB) or on the DAB transmitter's clock (DAB+); the
 * Bluetooth stream consumes it on the ESP32-C6 / P4 clock. Tens of ppm apart, that is a second of drift in a few
 * hours: the queue would run dry or overflow. The sink measures its queue and steers this resampler's ratio a
 * little (a PI loop, at most +-BT_ASRC_MAX_PPM) so the queue stays at its target; the same resampler also
 * converts a producer at another sample rate (nominal ratio in_rate / out_rate, up-sampling or close to 1).
 *
 * Interpolation: windowed-sinc FIR (BT_ASRC_TAPS taps, Kaiser window, -6 dB at 0.42 fs) from a table of
 * BT_ASRC_PHASES phases with linear interpolation between phases - flat to ~16 kHz at 48 kHz, BT_ASRC_DELAY
 * frames of delay, ~2 x 2 x BT_ASRC_TAPS multiply-adds per output frame. Plain C, no allocation, no RTOS.
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BT_ASRC_MAX_PPM 3000.0f
#define BT_ASRC_TAPS 24
#define BT_ASRC_PHASES 64
#define BT_ASRC_DELAY (BT_ASRC_TAPS / 2 + 1) /* frames from input to output */

typedef struct {
    double pos;      /* fractional position, 0 <= pos < 1 (pos >= 1 pending until the next input) */
    double nominal;  /* in_rate / out_rate */
    double ratio;    /* nominal * (1 + correction): input frames consumed per output frame */
    float hist[2 * BT_ASRC_TAPS][2]; /* doubled circular history: window = hist[w .. w + TAPS - 1] */
    int w;
    /* drift control */
    float target;    /* queue frames to hold */
    float fill_lp;   /* filtered queue fill */
    float integ;     /* integral term (relative rate) */
    float corr;      /* current correction (relative) */
    int primed;
} bt_asrc_t;

void bt_asrc_init(bt_asrc_t *a, uint32_t in_rate, uint32_t out_rate, float target_fill_frames);
/** Change the producer's nominal rate (keeps the drift estimate). */
void bt_asrc_set_rates(bt_asrc_t *a, uint32_t in_rate, uint32_t out_rate);
/** Forget the history and the fill filter (after an underrun or a new stream); keeps the drift estimate. */
void bt_asrc_reset(bt_asrc_t *a);

/** Feed the queue fill measured just before reading the next input block; dt_s = time since the previous call. */
void bt_asrc_update(bt_asrc_t *a, float fill_frames, float dt_s);

/** Input frames needed to produce exactly out_frames output frames from the current state. */
uint32_t bt_asrc_needed(const bt_asrc_t *a, uint32_t out_frames);

/**
 * Produces up to out_frames output frames from in_frames input frames; returns the output frames produced and
 * sets *in_used. With in_frames == bt_asrc_needed(out_frames) it produces exactly out_frames and uses all input.
 */
uint32_t bt_asrc_process(bt_asrc_t *a, const int16_t *in, uint32_t in_frames, int16_t *out, uint32_t out_frames,
                         uint32_t *in_used);

/** Current correction in ppm (positive = consuming input faster than nominal). */
float bt_asrc_ppm(const bt_asrc_t *a);

#ifdef __cplusplus
}
#endif
