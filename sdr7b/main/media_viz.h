/*
 * Audio visualisation maths for the now-playing screens (host tested: tests/host/test_media_viz.c):
 *  - a spectrum analyser: 2048-point FFT (radix-2, Hann window) of what goes to the outputs (audio_out_viz_read,
 *    48 kHz), summed into logarithmically spaced bands, in dB relative to a full-scale sine; bars fall at a fixed
 *    rate and peaks hold - the levels are measured, nothing is animated for show;
 *  - VU meters: RMS with a 300 ms integration time and a peak meter with hold, per channel, in dBFS.
 * No allocation, no RTOS.
 */
#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MV_FFT_N 2048
#define MV_BANDS_MAX 64
#define MV_FLOOR_DB (-72.0f)

typedef struct {
    float rate;
    int bands;
    uint16_t lo[MV_BANDS_MAX], hi[MV_BANDS_MAX]; /* FFT bins [lo, hi) of each band */
    float f_lo[MV_BANDS_MAX];                    /* band start, Hz (labels) */
    float level[MV_BANDS_MAX];                   /* shown level, dB (falls at fall_db_s) */
    float peak[MV_BANDS_MAX];                    /* peak marker, dB */
    float peak_t[MV_BANDS_MAX];                  /* seconds the peak is held still */
    float fall_db_s, peak_fall_db_s, hold_s;
    /* work */
    float win[MV_FFT_N];
    float re[MV_FFT_N], im[MV_FFT_N];
    float cs[MV_FFT_N / 2], sn[MV_FFT_N / 2];
    uint16_t rev[MV_FFT_N];
} mv_spectrum_t;

/** bands log-spaced from f_min to f_max (Hz) at the given sample rate. */
void mv_spectrum_init(mv_spectrum_t *s, int bands, float f_min, float f_max, float rate);
/** lr: the newest MV_FFT_N stereo frames (floats, full scale 1.0); dt_s since the previous call. */
void mv_spectrum_run(mv_spectrum_t *s, const float *lr, float dt_s);
/** Band level of a full-scale sine is 0 dB; this is the unsmoothed level of the last run (tests). */
float mv_band_db_raw(const mv_spectrum_t *s, int band);

typedef struct {
    float pow[2];     /* integrated mean square */
    float rms_db[2];  /* VU (RMS, 300 ms) */
    float peak_db[2]; /* peak meter (instant attack, falls 20 dB/s) */
    float hold_db[2]; /* peak hold (1.5 s) */
    float hold_t[2];
    float tau_s;
} mv_vu_t;

void mv_vu_init(mv_vu_t *v);
/** frames: the stereo frames since the previous call (any number); dt_s = their duration. */
void mv_vu_run(mv_vu_t *v, const float *lr, uint32_t frames, float dt_s);

/** In-place complex FFT of n points (power of two, n <= MV_FFT_N) with the tables of s. */
void mv_fft(const mv_spectrum_t *s, float *re, float *im);

#ifdef __cplusplus
}
#endif
