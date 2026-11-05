/*
 * DAB Mode I OFDM demodulator (ETSI EN 300 401 clause 14).
 *
 * Input: CU8 IQ at 2,048,000 S/s, any block size. Output: soft bits
 * (int8, + = bit 0) of the symbols requested via dab_ofdm_set_symbol_mask(),
 * frequency de-interleaved and QPSK-demapped, i.e. the 3072 bits p(l,0..3071)
 * of symbol l (l = 2..76) in transmission order.
 *
 * Synchronisation:
 *  - acquisition: minimum-energy search over one frame (null symbol), CP
 *    correlation for the fractional frequency offset, phase reference symbol
 *    (PRS) differential correlation for the integer carrier offset
 *    (+/-64 kHz; best 3 candidates verified by the coherent PRS impulse
 *    response), whose peak also gives the fine timing;
 *  - tracking (once per 96 ms frame): CP correlation of all demodulated
 *    symbols -> fine frequency loop, PRS impulse response peak -> 2nd-order
 *    timing loop whose integrator is the sample-clock error (compensated
 *    inside the frame by a per-carrier phase slope; tested at +36 and -64 ppm),
 *    lock-loss detection (4 frames without a PRS peak) -> re-acquisition
 *    (which also re-estimates the integer offset).
 * The receiver DC offset is tracked and removed before the FFT.
 * Only the null symbol, the PRS and the requested symbols (+ the symbol
 * before each, as the differential reference) are FFT'd.
 *
 * All state is allocated in dab_ofdm_create() (~0.6 MB, PSRAM). The process
 * function must be called from a single task; status may be read from any task.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "dsp_util.h"

#ifdef __cplusplus
extern "C" {
#endif

#define DAB_SAMPLE_RATE 2048000
#define DAB_FFT_SIZE 2048
#define DAB_CARRIERS 1536
#define DAB_SYM_BITS 3072        /* 2 * carriers */
#define DAB_SYMS 76              /* symbols per frame excl. null (1 = PRS) */
#define DAB_FRAME_SAMPLES 196608 /* 96 ms */
#define DAB_NULL_SAMPLES 2656
#define DAB_SYM_SAMPLES 2552
#define DAB_GUARD_SAMPLES 504

/* Called for every requested symbol l (2..76): soft has DAB_SYM_BITS values.
 * Also called with l = 1 and soft = NULL at the start of every frame
 * (after the PRS). frame increments by 1 per frame; it jumps by more after
 * a loss of sync, so consumers can detect discontinuities. */
typedef void (*dab_sym_cb_t)(void *ctx, int l, const int8_t *soft, uint32_t frame);

typedef enum {
    DAB_SYNC_SEARCH = 0, /* looking for the null symbol */
    DAB_SYNC_LOCKED,     /* frame/frequency lock, demodulating */
} dab_sync_t;

typedef struct {
    dab_sync_t sync;
    float freq_offset_hz;   /* total carrier offset being corrected */
    float clock_ppm;        /* sample-clock error estimate */
    float timing_err;       /* last PRS timing error, samples */
    float mer_db;           /* differential QPSK MER of the FIC symbols (smoothed) */
    float snr_db;           /* in-band SNR from PRS vs null-symbol power (smoothed) */
    float prs_quality;      /* PRS impulse peak / mean (>~20 = good) */
    uint32_t frames;        /* frames demodulated */
    uint32_t syncs;         /* successful acquisitions */
    uint32_t sync_losses;
    uint32_t first_lock_sample; /* input sample index at first lock (0 = never) */
    uint32_t ffts;          /* FFTs computed */
    uint32_t samples;       /* input samples consumed */
} dab_ofdm_status_t;

typedef struct dab_ofdm dab_ofdm_t;

dab_ofdm_t *dab_ofdm_create(dab_sym_cb_t cb, void *ctx);
void dab_ofdm_destroy(dab_ofdm_t *o);
/** Back to acquisition (keeps the frequency estimate as a hint). */
void dab_ofdm_reset(dab_ofdm_t *o);
/** need[l] != 0 for l = 2..76: deliver soft bits of symbol l. Takes effect at
 *  the next frame. Call from the processing task. */
void dab_ofdm_set_symbol_mask(dab_ofdm_t *o, const uint8_t need[DAB_SYMS + 1]);
/** iq: CU8 interleaved; bytes = 2 * samples. */
void dab_ofdm_process(dab_ofdm_t *o, const uint8_t *iq, size_t bytes);
void dab_ofdm_get_status(dab_ofdm_t *o, dab_ofdm_status_t *st);

/* Portable radix-2 complex FFT (exposed for tests / reuse). */
typedef struct dab_fft dab_fft_t;
dab_fft_t *dab_fft_create(int n);
void dab_fft_destroy(dab_fft_t *f);
/** In-place forward FFT, X[k] = sum x[n] exp(-j*2*pi*k*n/N). */
void dab_fft_forward(dab_fft_t *f, cf32_t *x);

#ifdef __cplusplus
}
#endif
