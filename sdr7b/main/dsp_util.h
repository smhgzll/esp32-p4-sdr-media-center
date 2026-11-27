/*
 * Shared DSP building blocks for the receive chain and the decoders.
 * Plain C, single precision, no FreeRTOS dependency (host-testable).
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <math.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DSP_TWO_PI 6.28318530718f

typedef struct {
    float re, im;
} cf32_t;

typedef enum { WIN_HAMMING, WIN_BLACKMAN } win_t;

/**
 * Zeroed allocation for DSP state. Objects <= 2 KiB go to internal RAM, larger
 * ones to (cached) PSRAM: internal RAM on this board is reserved for USB DMA.
 * Free with free().
 */
void *dsp_alloc(size_t bytes);
/**
 * Like dsp_alloc() for small, very hot state (touched for every sample):
 * the CPU's tightly coupled memory if it fits, else main internal SRAM,
 * else PSRAM. Never the low-power SRAM, which the ESP32-P4 heap also calls
 * "internal" but which is an order of magnitude slower.
 */
void *dsp_alloc_fast(size_t bytes);

/** Windowed-sinc low-pass, unity DC gain; cutoff_hz is the -6 dB point. */
float *dsp_design_lpf(int ntaps, float cutoff_hz, float fs, win_t win);

/** |error| < 0.005 rad */
static inline float fast_atan2f(float y, float x)
{
    const float ax = fabsf(x), ay = fabsf(y);
    const float mx = ax > ay ? ax : ay;
    const float mn = ax > ay ? ay : ax;
    if (mx == 0.0f) {
        return 0.0f;
    }
    const float a = mn / mx;
    const float s = a * a;
    float r = ((-0.0464964749f * s + 0.15931422f) * s - 0.327622764f) * s * a + a;
    if (ay > ax) {
        r = 1.57079637f - r;
    }
    if (x < 0.0f) {
        r = 3.14159274f - r;
    }
    return (y < 0.0f) ? -r : r;
}

/* Complex decimating FIR with symmetric low-pass taps. Each run() call may
 * take at most max_in input samples; outputs = roughly n / decim. */
typedef struct {
    float *h;
    int ntaps;
    int decim;
    int max_in;
    cf32_t *buf;
    int fill;
} cfir_t;

bool cfir_init(cfir_t *f, int ntaps, float cutoff, float fs, int decim, win_t win, int max_in);
int cfir_run(cfir_t *f, const cf32_t *in, int n, cf32_t *out);
void cfir_reset(cfir_t *f);
void cfir_free(cfir_t *f);

/* Real decimating FIR, same contract. */
typedef struct {
    float *h;
    int ntaps;
    int decim;
    int max_in;
    float *buf;
    int fill;
} rfir_t;

bool rfir_init(rfir_t *f, int ntaps, float cutoff, float fs, int decim, win_t win, int max_in);
int rfir_run(rfir_t *f, const float *in, int n, float *out);
void rfir_reset(rfir_t *f);
void rfir_free(rfir_t *f);

/* Complex NCO (phasor recursion). Multiply input by exp(-j*2*pi*f/fs*n),
 * i.e. shifts a signal at +f Hz down to DC. */
typedef struct {
    cf32_t ph, rot;
} nco_t;

void nco_init(nco_t *n, float shift_hz, float fs);
/** CU8 -> float complex, mixed. lut may be NULL (uses (x-127.5)/127.5). */
void nco_mix_cu8(nco_t *n, const uint8_t *iq, int count, cf32_t *out);
void nco_mix(nco_t *n, const cf32_t *in, int count, cf32_t *out);

#ifdef __cplusplus
}
#endif
