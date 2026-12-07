/*
 * Host tests of the visualisation maths (main/media_viz.c): FFT against a direct DFT, band levels of sines
 * (frequency lands in the right band, 0 dB for full scale, -20 dB for 0.1), silence at the floor, bar fall and
 * peak hold, VU RMS / peak of a sine.
 *
 * cc -O2 -Wall -I ../../main test_media_viz.c ../../main/media_viz.c -lm
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "media_viz.h"

static int g_fail, g_pass;

#define CHECK(cond, ...)                                                                                     \
    do {                                                                                                     \
        if (cond) {                                                                                          \
            g_pass++;                                                                                        \
        } else {                                                                                             \
            g_fail++;                                                                                        \
            printf("  FAIL %s:%d: ", __FILE__, __LINE__);                                                    \
            printf(__VA_ARGS__);                                                                             \
            printf("\n");                                                                                    \
        }                                                                                                    \
    } while (0)

static mv_spectrum_t S;
static float lr[2 * MV_FFT_N];

static void sine(float f, float a)
{
    for (int i = 0; i < MV_FFT_N; i++) {
        lr[2 * i] = lr[2 * i + 1] = a * sinf(2.0f * (float)M_PI * f * (float)i / 48000.0f);
    }
}

static int band_of(float f)
{
    const float bin = 48000.0f / MV_FFT_N;
    const int k = (int)lrintf(f / bin);
    for (int b = 0; b < S.bands; b++) {
        if (k >= S.lo[b] && k < S.hi[b]) {
            return b;
        }
    }
    return -1;
}

static void test_fft(void)
{
    static float re[MV_FFT_N], im[MV_FFT_N];
    srand(1);
    for (int i = 0; i < MV_FFT_N; i++) {
        re[i] = (float)rand() / (float)RAND_MAX - 0.5f;
        im[i] = 0.0f;
    }
    static float x[MV_FFT_N];
    memcpy(x, re, sizeof(x));
    mv_fft(&S, re, im);
    double err = 0.0;
    for (int k = 0; k < 40; k++) {
        double sr = 0.0, si = 0.0;
        for (int i = 0; i < MV_FFT_N; i++) {
            sr += x[i] * cos(2.0 * M_PI * k * i / MV_FFT_N);
            si -= x[i] * sin(2.0 * M_PI * k * i / MV_FFT_N);
        }
        err = fmax(err, fabs(sr - re[k]) + fabs(si - im[k]));
    }
    CHECK(err < 1e-2, "fft vs dft error %g", err);
}

static void test_bands(void)
{
    mv_spectrum_init(&S, 48, 30.0f, 16000.0f, 48000.0f);
    int mono = 1;
    for (int b = 1; b < S.bands; b++) {
        mono &= S.lo[b] >= S.hi[b - 1] && S.hi[b] > S.lo[b];
    }
    CHECK(mono, "bands ordered, not overlapping");
    CHECK(S.lo[0] >= 1, "no DC band");
    test_fft();
    const float freqs[] = {100.0f, 1000.0f, 5000.0f, 12000.0f};
    for (int i = 0; i < 4; i++) {
        sine(freqs[i], 1.0f);
        mv_spectrum_run(&S, lr, 0.033f);
        const int b = band_of(freqs[i]);
        int best = 0;
        for (int j = 1; j < S.bands; j++) {
            if (mv_band_db_raw(&S, j) > mv_band_db_raw(&S, best)) {
                best = j;
            }
        }
        /* the sine may sit on a band edge: the loudest band is its own or a neighbour */
        CHECK(abs(best - b) <= 1, "%.0f Hz in band %d, loudest %d", freqs[i], b, best);
        float tot = 0.0f;
        for (int j = 0; j < S.bands; j++) {
            tot += powf(10.0f, mv_band_db_raw(&S, j) / 10.0f);
        }
        CHECK(fabsf(10.0f * log10f(tot)) < 0.5f, "%.0f Hz full scale sums to %.2f dB", freqs[i], 10.0f * log10f(tot));
    }
    sine(1000.0f, 0.1f);
    mv_spectrum_run(&S, lr, 0.033f);
    const int b1k = band_of(1000.0f);
    float tot = 0.0f;
    for (int j = b1k - 1; j <= b1k + 1; j++) {
        tot += powf(10.0f, mv_band_db_raw(&S, j) / 10.0f);
    }
    CHECK(fabsf(10.0f * log10f(tot) + 20.0f) < 0.5f, "0.1 amplitude %.2f dB", 10.0f * log10f(tot));
    /* silence: the bars fall at fall_db_s, the peaks hold then fall */
    memset(lr, 0, sizeof(lr));
    const float before = S.level[b1k], pk = S.peak[b1k];
    mv_spectrum_run(&S, lr, 0.1f);
    CHECK(fabsf(S.level[b1k] - (before - S.fall_db_s * 0.1f)) < 0.01f, "fall %.2f -> %.2f", before, S.level[b1k]);
    CHECK(S.peak[b1k] == pk, "peak held");
    for (int i = 0; i < 60; i++) { /* 0.8 s hold, then 18 dB/s */
        mv_spectrum_run(&S, lr, 0.1f);
    }
    CHECK(S.level[b1k] == MV_FLOOR_DB && S.peak[b1k] == MV_FLOOR_DB, "floor after silence %.1f %.1f",
          S.level[b1k], S.peak[b1k]);
}

static void test_vu(void)
{
    mv_vu_t v;
    mv_vu_init(&v);
    static float blk[2 * 1600];
    for (int t = 0; t < 60; t++) { /* 2 s of a full-scale 1 kHz sine, left only */
        for (int i = 0; i < 1600; i++) {
            const int n = t * 1600 + i;
            blk[2 * i] = sinf(2.0f * (float)M_PI * 1000.0f * n / 48000.0f);
            blk[2 * i + 1] = 0.0f;
        }
        mv_vu_run(&v, blk, 1600, 1600.0f / 48000.0f);
    }
    CHECK(fabsf(v.rms_db[0] + 3.01f) < 0.1f, "rms %.2f dBFS", v.rms_db[0]);
    CHECK(fabsf(v.peak_db[0]) < 0.05f && fabsf(v.hold_db[0]) < 0.05f, "peak %.2f hold %.2f", v.peak_db[0],
          v.hold_db[0]);
    CHECK(v.rms_db[1] == MV_FLOOR_DB, "right silent %.1f", v.rms_db[1]);
    /* 300 ms after the end the RMS fell by ~ 1/e in power (4.3 dB) */
    memset(blk, 0, sizeof(blk));
    for (int t = 0; t < 9; t++) {
        mv_vu_run(&v, blk, 1600, 1600.0f / 48000.0f);
    }
    CHECK(fabsf(v.rms_db[0] - (-3.01f - 4.34f)) < 0.3f, "integration %.2f", v.rms_db[0]);
    CHECK(fabsf(v.hold_db[0]) < 0.05f, "hold after 0.3 s %.2f", v.hold_db[0]);
    for (int t = 0; t < 30; t++) {
        mv_vu_run(&v, NULL, 0, 0.05f);
    }
    CHECK(v.hold_db[0] < -20.0f, "hold released %.1f", v.hold_db[0]);
}

int main(void)
{
    test_bands();
    test_vu();
    printf("media_viz: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
