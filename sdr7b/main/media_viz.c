/* Spectrum analyser and VU meters - see media_viz.h. */
#include "media_viz.h"

#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static float s_raw[MV_BANDS_MAX]; /* last unsmoothed levels (tests) */

static float to_db(float p)
{
    return p > 1e-12f ? 10.0f * log10f(p) : -120.0f;
}

void mv_spectrum_init(mv_spectrum_t *s, int bands, float f_min, float f_max, float rate)
{
    memset(s, 0, sizeof(*s));
    if (bands > MV_BANDS_MAX) {
        bands = MV_BANDS_MAX;
    }
    if (bands < 1) {
        bands = 1;
    }
    s->rate = rate;
    s->bands = bands;
    s->fall_db_s = 36.0f;
    s->peak_fall_db_s = 18.0f;
    s->hold_s = 0.8f;
    const int n = MV_FFT_N;
    for (int i = 0; i < n; i++) {
        s->win[i] = 0.5f - 0.5f * cosf(2.0f * (float)M_PI * (float)i / (float)n);
    }
    for (int i = 0; i < n / 2; i++) {
        s->cs[i] = cosf(2.0f * (float)M_PI * (float)i / (float)n);
        s->sn[i] = -sinf(2.0f * (float)M_PI * (float)i / (float)n);
    }
    int bits = 0;
    while ((1 << bits) < n) {
        bits++;
    }
    for (int i = 0; i < n; i++) {
        int r = 0;
        for (int b = 0; b < bits; b++) {
            r |= ((i >> b) & 1) << (bits - 1 - b);
        }
        s->rev[i] = (uint16_t)r;
    }
    /* band edges: log spaced, at least one bin each, never below bin 1 (DC) */
    const float bin_hz = rate / (float)n;
    const float ratio = powf(f_max / f_min, 1.0f / (float)bands);
    int prev_hi = 1;
    for (int b = 0; b < bands; b++) {
        const float f0 = f_min * powf(ratio, (float)b), f1 = f0 * ratio;
        int lo = (int)lrintf(f0 / bin_hz), hi = (int)lrintf(f1 / bin_hz);
        if (lo < prev_hi) {
            lo = prev_hi;
        }
        if (hi <= lo) {
            hi = lo + 1;
        }
        if (hi > n / 2) {
            hi = n / 2;
        }
        if (lo >= hi) {
            lo = hi - 1;
        }
        s->lo[b] = (uint16_t)lo;
        s->hi[b] = (uint16_t)hi;
        s->f_lo[b] = (float)lo * bin_hz;
        prev_hi = hi;
        s->level[b] = s->peak[b] = MV_FLOOR_DB;
    }
}

void mv_fft(const mv_spectrum_t *s, float *re, float *im)
{
    const int n = MV_FFT_N;
    for (int i = 0; i < n; i++) {
        const int j = s->rev[i];
        if (j > i) {
            float t = re[i];
            re[i] = re[j];
            re[j] = t;
            t = im[i];
            im[i] = im[j];
            im[j] = t;
        }
    }
    for (int len = 2; len <= n; len <<= 1) {
        const int half = len >> 1, step = n / len;
        for (int i = 0; i < n; i += len) {
            for (int k = 0; k < half; k++) {
                const float wr = s->cs[k * step], wi = s->sn[k * step];
                const int a = i + k, b = a + half;
                const float xr = re[b] * wr - im[b] * wi;
                const float xi = re[b] * wi + im[b] * wr;
                re[b] = re[a] - xr;
                im[b] = im[a] - xi;
                re[a] += xr;
                im[a] += xi;
            }
        }
    }
}

void mv_spectrum_run(mv_spectrum_t *s, const float *lr, float dt_s)
{
    const int n = MV_FFT_N;
    for (int i = 0; i < n; i++) {
        s->re[i] = 0.5f * (lr[2 * i] + lr[2 * i + 1]) * s->win[i];
        s->im[i] = 0.0f;
    }
    mv_fft(s, s->re, s->im);
    /* a full-scale sine: peak bin N/4 with the Hann window, 1.5 x its power over the main lobe */
    const float ref = 1.5f * ((float)n / 4.0f) * ((float)n / 4.0f);
    for (int b = 0; b < s->bands; b++) {
        float p = 0.0f;
        for (int k = s->lo[b]; k < s->hi[b]; k++) {
            p += s->re[k] * s->re[k] + s->im[k] * s->im[k];
        }
        float db = to_db(p / ref);
        if (db < MV_FLOOR_DB) {
            db = MV_FLOOR_DB;
        }
        s_raw[b] = db;
        const float fallen = s->level[b] - s->fall_db_s * dt_s;
        s->level[b] = db > fallen ? db : (fallen > MV_FLOOR_DB ? fallen : MV_FLOOR_DB);
        if (s->level[b] >= s->peak[b]) {
            s->peak[b] = s->level[b];
            s->peak_t[b] = s->hold_s;
        } else if (s->peak_t[b] > 0.0f) {
            s->peak_t[b] -= dt_s;
        } else {
            s->peak[b] -= s->peak_fall_db_s * dt_s;
            if (s->peak[b] < s->level[b]) {
                s->peak[b] = s->level[b];
            }
        }
    }
}

float mv_band_db_raw(const mv_spectrum_t *s, int band)
{
    (void)s;
    return band >= 0 && band < MV_BANDS_MAX ? s_raw[band] : MV_FLOOR_DB;
}

void mv_vu_init(mv_vu_t *v)
{
    memset(v, 0, sizeof(*v));
    v->tau_s = 0.3f;
    for (int c = 0; c < 2; c++) {
        v->rms_db[c] = v->peak_db[c] = v->hold_db[c] = MV_FLOOR_DB;
    }
}

void mv_vu_run(mv_vu_t *v, const float *lr, uint32_t frames, float dt_s)
{
    if (frames == 0) {
        /* no audio: the meters fall */
        for (int c = 0; c < 2; c++) {
            v->pow[c] *= expf(-dt_s / v->tau_s);
            v->rms_db[c] = fmaxf(to_db(v->pow[c] * 2.0f), MV_FLOOR_DB);
            v->peak_db[c] = fmaxf(v->peak_db[c] - 20.0f * dt_s, MV_FLOOR_DB);
            v->hold_t[c] -= dt_s;
            if (v->hold_t[c] <= 0.0f) {
                v->hold_db[c] = v->peak_db[c];
            }
        }
        return;
    }
    for (int c = 0; c < 2; c++) {
        float sum = 0.0f, pk = 0.0f;
        for (uint32_t i = 0; i < frames; i++) {
            const float x = lr[2 * i + c];
            sum += x * x;
            const float a = fabsf(x);
            pk = a > pk ? a : pk;
        }
        const float a = 1.0f - expf(-dt_s / v->tau_s);
        v->pow[c] += (sum / (float)frames - v->pow[c]) * a;
        /* 0 dB VU-style reference: RMS of a full-scale sine reads -3 dBFS; shown as dBFS RMS */
        v->rms_db[c] = fmaxf(to_db(v->pow[c]), MV_FLOOR_DB);
        const float pdb = fmaxf(20.0f * log10f(pk > 1e-9f ? pk : 1e-9f), MV_FLOOR_DB);
        const float fallen = v->peak_db[c] - 20.0f * dt_s;
        v->peak_db[c] = pdb > fallen ? pdb : fmaxf(fallen, MV_FLOOR_DB);
        if (v->peak_db[c] >= v->hold_db[c]) {
            v->hold_db[c] = v->peak_db[c];
            v->hold_t[c] = 1.5f;
        } else {
            v->hold_t[c] -= dt_s;
            if (v->hold_t[c] <= 0.0f) {
                v->hold_db[c] = v->peak_db[c];
            }
        }
    }
}
