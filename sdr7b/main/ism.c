/*
 * 433 MHz ISM band monitor - see ism.h for the overview.
 *
 * Idle cost per 32-sample frame (33.3 us): fused CU8->float + 32-point FFT
 * (four 8-point DFTs + two radix-2 stages), |X|^2, 3-frame trigger test per
 * bin, noise floor update every 4th frame: ~2.2k RV32 instructions/frame
 * (~70/sample). During a burst add one 32-tap complex DFT at the tracked
 * carrier (~0.4k/frame). A trigger costs ~0.3M instructions once (carrier
 * search + 17 ms replay).
 */
#include "ism.h"

#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "dsp_util.h"
#include "msglog.h"

#define NFFT        32
#define FS_F        ((float)ISM_SAMPLE_RATE)
#define BIN_HZ      (FS_F / NFFT)            /* 30 kHz */
#define FRAME_US    (1.0e6f * NFFT / FS_F)   /* 33.33 us */
#define RING        512                      /* raw frames (17 ms) replayed at burst start */
#define WARM_FRAMES 256
#define NZ_A        (1.0f / 1024)            /* noise floor tracking (frames below 4x floor) */
#define NZ_UP       (3.0f / 65536)           /* clipped slow rise (adapts to new carriers in ~5 s) */
#define TRIG3       21.0f                    /* 3-frame energy > 7x floor (8.5 dB) */
#define RETRIG3     42.0f                    /* 2nd channel while a package is open (11.5 dB) */
#define TON         4.5f                     /* slicer floors (x noise, 3-frame average) */
#define TOFF        2.5f
#define GLITCH_US   80.0f
#define RESET_FR    750                      /* 25 ms gap ends a package */
#define MAXPULSE_FR 3000                     /* 100 ms on = carrier, not OOK */
#define FALSE_FR    90                       /* 3 ms after trigger without a pulse */
#define MAX_PULSES  1024
#define MAX_ROWS    32
#define MAX_BITS    128
#define MAX_CLU     12
#define N_PEND      8
#define HOLD_MS     1000
#define MAXHOLD_MS  3000
#define STALE_MS    10000
#define RATE_PER_S  5.0f                     /* lines/s */
#define RATE_BURST  2.0f
#define TEXT_MAX    150

typedef struct {
    float mean, lo, hi;
    int cnt;
} clu_t;

typedef struct {   /* per FFT bin */
    float nz;      /* noise floor (mean |X|^2) */
    float thr;     /* TRIG3 * nz */
    float p[3];    /* |X|^2 of the last 3 frames (ring, index hidx) */
} bin_t;

typedef struct {
    bool used;
    uint32_t reps;
    uint32_t first_ms, last_ms;
    char key[48];
    char text[TEXT_MAX];
} pend_t;

enum { M_NONE, M_PWM, M_PPM, M_MC, M_PCM };

struct ism {
    float lut[256];
    cf32_t tw[NFFT / 2];
    uint8_t part[2 * NFFT];
    int part_n;
    uint8_t ring[RING][2 * NFFT];
    int ridx;
    float rt[RING];
    cf32_t ry[RING];
    cf32_t fx[NFFT];
    bin_t bin[NFFT];
    int hidx;
    uint32_t nframes;
    uint32_t warm;
    uint32_t centre_hz;

    /* burst tracking */
    bool active;
    uint32_t lockmask;
    int kb;
    float fc, theta;
    cf32_t w[NFFT];
    cf32_t yprev;
    bool yprev_ok;
    float tprev;
    cf32_t cacc;
    int ccnt, cstage;
    float t1, t2, eprev;
    int mist, rtc;
    float nt, lvl, thr_on, thr_off;
    bool on;
    int pf;
    float rise, fall, last_rise;
    int np;
    uint16_t pulse[MAX_PULSES], gap[MAX_PULSES];

    /* analysis scratch */
    uint16_t tmp[MAX_PULSES];
    uint8_t rows[MAX_ROWS][MAX_BITS / 8];
    uint16_t rowlen[MAX_ROWS], rowp[MAX_ROWS];
    int nrows;
    uint8_t hb[2 * MAX_BITS + 4];
    int nhb;

    /* output */
    pend_t pend[N_PEND];
    float tokens;
    uint32_t tok_ms;
    bool tok_init;

    volatile uint32_t bursts, decoded;
};

/* ------------------------------------------------------------------ DSP */

/* 32-point FFT straight from CU8. The first three radix-2 stages are done
 * as four 8-point DFTs whose inputs (samples r, r+4, ..., r+28 for
 * r = 0, 2, 1, 3) are read directly through the LUT; then two generic
 * radix-2 stages. */
static void fft32_cu8(cf32_t *x, const uint8_t *raw, const float *lut, const cf32_t *tw)
{
    static const uint8_t r2[4] = {0, 2, 1, 3};
    const float c = 0.70710678f;
    for (int g = 0; g < 4; g++) {
        const uint8_t *q = raw + 2 * r2[g];
        const float ar[8] = {lut[q[0]], lut[q[8]], lut[q[16]], lut[q[24]], lut[q[32]], lut[q[40]], lut[q[48]], lut[q[56]]};
        const float ai[8] = {lut[q[1]], lut[q[9]], lut[q[17]], lut[q[25]], lut[q[33]], lut[q[41]], lut[q[49]], lut[q[57]]};
        const float b0r = ar[0] + ar[4], b0i = ai[0] + ai[4], b1r = ar[0] - ar[4], b1i = ai[0] - ai[4];
        const float b2r = ar[2] + ar[6], b2i = ai[2] + ai[6], b3r = ar[2] - ar[6], b3i = ai[2] - ai[6];
        const float b4r = ar[1] + ar[5], b4i = ai[1] + ai[5], b5r = ar[1] - ar[5], b5i = ai[1] - ai[5];
        const float b6r = ar[3] + ar[7], b6i = ai[3] + ai[7], b7r = ar[3] - ar[7], b7i = ai[3] - ai[7];
        const float e0r = b0r + b2r, e0i = b0i + b2i, e2r = b0r - b2r, e2i = b0i - b2i;
        const float e1r = b1r + b3i, e1i = b1i - b3r, e3r = b1r - b3i, e3i = b1i + b3r;
        const float o0r = b4r + b6r, o0i = b4i + b6i, o2r = b4r - b6r, o2i = b4i - b6i;
        const float o1r = b5r + b7i, o1i = b5i - b7r, o3r = b5r - b7i, o3i = b5i + b7r;
        const float w1r = c * (o1r + o1i), w1i = c * (o1i - o1r); /* W8^1 * O1 */
        const float w2r = o2i, w2i = -o2r;                         /* W8^2 * O2 */
        const float w3r = c * (o3i - o3r), w3i = -c * (o3i + o3r); /* W8^3 * O3 */
        cf32_t *o = x + 8 * g;
        o[0].re = e0r + o0r; o[0].im = e0i + o0i; o[4].re = e0r - o0r; o[4].im = e0i - o0i;
        o[1].re = e1r + w1r; o[1].im = e1i + w1i; o[5].re = e1r - w1r; o[5].im = e1i - w1i;
        o[2].re = e2r + w2r; o[2].im = e2i + w2i; o[6].re = e2r - w2r; o[6].im = e2i - w2i;
        o[3].re = e3r + w3r; o[3].im = e3i + w3i; o[7].re = e3r - w3r; o[7].im = e3i - w3i;
    }
    for (int len = 16; len <= NFFT; len <<= 1) {
        const int half = len >> 1, step = NFFT / len;
        for (int i = 0; i < NFFT; i += len) {
            for (int j = 0; j < half; j++) {
                const cf32_t w = tw[j * step];
                cf32_t *p = &x[i + j], *q = &x[i + j + half];
                const float tr = q->re * w.re - q->im * w.im;
                const float ti = q->re * w.im + q->im * w.re;
                q->re = p->re - tr; q->im = p->im - ti;
                p->re += tr;        p->im += ti;
            }
        }
    }
}

static float wrap_pi(float a)
{
    while (a > (float)M_PI) a -= DSP_TWO_PI;
    while (a < -(float)M_PI) a += DSP_TWO_PI;
    return a;
}

static void set_track(ism_t *s, float fc)
{
    s->fc = fc;
    const float cyc = fc / BIN_HZ; /* carrier cycles per frame */
    s->theta = DSP_TWO_PI * (cyc - roundf(cyc));
    for (int n = 0; n < NFFT; n++) {
        const float a = -DSP_TWO_PI * fc * (float)n / FS_F;
        s->w[n].re = cosf(a);
        s->w[n].im = sinf(a);
    }
    const int kb = (int)lrintf(cyc) & (NFFT - 1);
    s->kb = kb;
    s->lockmask = (1u << kb) | (1u << ((kb + 1) & (NFFT - 1))) | (1u << ((kb - 1) & (NFFT - 1)));
    s->yprev_ok = false;
}

static float track_power(const ism_t *s, const uint8_t *raw, cf32_t *y)
{
    const float *lut = s->lut;
    const cf32_t *w = s->w;
    float yr = 0.0f, yi = 0.0f;
    for (int n = 0; n < NFFT; n++) {
        const float xr = lut[raw[2 * n]], xi = lut[raw[2 * n + 1]];
        yr += xr * w[n].re - xi * w[n].im;
        yi += xr * w[n].im + xi * w[n].re;
    }
    y->re = yr;
    y->im = yi;
    return yr * yr + yi * yi;
}

static uint16_t us16(float frames)
{
    const float us = frames * FRAME_US + 0.5f;
    return us <= 0.0f ? 0 : us >= 65535.0f ? 65535 : (uint16_t)us;
}

/* Envelope slicer with hysteresis and sub-frame edge interpolation. */
static void slice(ism_t *s, float e)
{
    const float nt = s->nt;
    float lv = s->lvl - nt;
    if (lv < 0.0f) lv = 0.0f;
    float on_t = nt + 0.30f * lv, off_t = nt + 0.20f * lv;
    if (on_t < TON * nt) on_t = TON * nt;
    if (off_t < TOFF * nt) off_t = TOFF * nt;
    s->thr_on = on_t;
    s->thr_off = off_t;
    const float t = (float)s->pf;
    if (!s->on) {
        if (e > on_t) {
            float fr = (e > s->eprev) ? (on_t - s->eprev) / (e - s->eprev) : 1.0f;
            fr = fr < 0.0f ? 0.0f : fr > 1.0f ? 1.0f : fr;
            float r = t - 1.0f + fr;
            if (s->np > 0 && (r - s->fall) * FRAME_US < GLITCH_US) {
                s->np--; /* dropout inside a pulse: merge */
                r = s->last_rise;
            } else if (s->np > 0) {
                s->gap[s->np - 1] = us16(r - s->fall);
            }
            s->rise = r;
            s->on = true;
        }
    } else {
        s->lvl += (e - s->lvl) * (1.0f / 16); /* mean on-level */
        if (e < off_t) {
            float fr = (s->eprev > e) ? (s->eprev - off_t) / (s->eprev - e) : 0.0f;
            fr = fr < 0.0f ? 0.0f : fr > 1.0f ? 1.0f : fr;
            const float f = t - 1.0f + fr;
            s->on = false;
            if ((f - s->rise) * FRAME_US >= GLITCH_US && s->np < MAX_PULSES) {
                s->pulse[s->np] = us16(f - s->rise);
                s->gap[s->np] = 0xFFFF;
                s->np++;
                s->fall = f;
                s->last_rise = s->rise;
            } /* else: glitch dropped, the previous gap continues */
        }
    }
    s->eprev = e;
}

static void refine(ism_t *s)
{
    float r = wrap_pi(atan2f(s->cacc.im, s->cacc.re) - s->theta);
    if (r > 2.1f) r = 2.1f; /* +-10 kHz per step: a residual near +-15 kHz is ambiguous */
    if (r < -2.1f) r = -2.1f;
#ifdef ISM_DEBUG
    printf("refine stage %d fc=%.0f -> %.0f (pf=%d np=%d)\n", s->cstage, s->fc, s->fc + r * (BIN_HZ / DSP_TWO_PI), s->pf, s->np);
#endif
    set_track(s, s->fc + r * (BIN_HZ / DSP_TWO_PI));
    s->cacc.re = s->cacc.im = 0.0f;
    s->ccnt = 0;
    s->cstage++;
}

static void track_step(ism_t *s, float t, cf32_t y)
{
    /* carrier refinement from the phase advance between strong frames */
    if (s->on && s->yprev_ok && t > s->thr_on && s->tprev > s->thr_on) {
        s->cacc.re += y.re * s->yprev.re + y.im * s->yprev.im;
        s->cacc.im += y.im * s->yprev.re - y.re * s->yprev.im;
        s->ccnt++;
    }
    s->yprev = y;
    s->yprev_ok = true;
    s->tprev = t;
    if (s->cstage < 4 && s->ccnt >= (8 << (2 * s->cstage))) {
        refine(s);
    }
    const float e = (t + s->t1 + s->t2) * (1.0f / 3);
    s->t2 = s->t1;
    s->t1 = t;
    slice(s, e);
    s->pf++;
}

static void end_burst(ism_t *s)
{
    s->active = false;
    s->on = false;
    s->mist = 0;
    s->rtc = 0;
    s->lockmask = 0;
    s->np = 0;
}

#define SEARCH 32 /* newest ring frames used for the carrier search */

static float search_energy(ism_t *s, float f)
{
    set_track(s, f);
    float e = 0.0f;
    for (int i = RING - SEARCH; i < RING; i++) {
        s->rt[i] = track_power(s, s->ring[(s->ridx + i) % RING], &s->ry[i]);
        e += s->rt[i];
    }
    return e;
}

/* Carrier search at burst start over the newest ring frames:
 *  1. coarse: best of 5 candidates across the trigger bin (7.5 kHz steps);
 *  2. fine: phase advance between consecutive strong frames (ambiguous
 *     modulo one bin = 30 kHz);
 *  3. alias pick: of the fine solutions within 0.75 bin of the trigger bin
 *     the one with more energy (a one-bin alias sits in the sinc null). */
static void start(ism_t *s, int k)
{
    const float kf = (float)(k < NFFT / 2 ? k : k - NFFT) * BIN_HZ;
    float *tv = s->rt;
    cf32_t *yv = s->ry;
    const int r0 = RING - SEARCH;
    float best_e = -1.0f, best_f = kf;
    for (int c = -2; c <= 2; c++) {
        const float f = kf + (float)c * (0.25f * BIN_HZ);
        const float e = search_energy(s, f);
        if (e > best_e) {
            best_e = e;
            best_f = f;
        }
    }
    search_energy(s, best_f);
    float tmax = 0.0f;
    for (int i = r0; i < RING; i++) {
        if (tv[i] > tmax) tmax = tv[i];
    }
    float thr = 0.25f * tmax;
    if (thr < 2.0f * s->bin[s->kb].nz) thr = 2.0f * s->bin[s->kb].nz;
    cf32_t c = {0.0f, 0.0f};
    for (int i = r0 + 1; i < RING; i++) {
        if (tv[i] > thr && tv[i - 1] > thr) {
            c.re += yv[i].re * yv[i - 1].re + yv[i].im * yv[i - 1].im;
            c.im += yv[i].im * yv[i - 1].re - yv[i].re * yv[i - 1].im;
        }
    }
    float fc = kf; /* no usable pairs: the energy pick is too noisy, take the bin centre */
    if (c.re != 0.0f || c.im != 0.0f) {
        const float f1 = best_f + wrap_pi(atan2f(c.im, c.re) - s->theta) * (BIN_HZ / DSP_TWO_PI);
        float be = -1.0f;
        for (int a = -1; a <= 1; a++) {
            const float f = f1 + (float)a * BIN_HZ;
            if (fabsf(f - kf) > 0.75f * BIN_HZ) continue;
            const float e = search_energy(s, f);
            if (e > be) {
                be = e;
                fc = f;
            }
        }
    }
    set_track(s, fc);

    s->active = true;
    s->on = false;
    s->mist = 0;
    s->rtc = 0;
    s->np = 0;
    s->pf = 0;
    s->cacc.re = s->cacc.im = 0.0f;
    s->ccnt = 0;
    s->cstage = 0;
    s->nt = s->bin[s->kb].nz;
    s->tprev = 0.0f;

    /* replay the last RING frames with the tracking DFT: catches the leading
     * edge and earlier pulses that were too weak to trigger on their own */
    float ta = s->nt, tb = s->nt, emax = s->nt;
    for (int i = 0; i < RING; i++) {
        tv[i] = track_power(s, s->ring[(s->ridx + i) % RING], &yv[i]);
        const float e = (tv[i] + ta + tb) * (1.0f / 3);
        tb = ta;
        ta = tv[i];
        if (e > emax) emax = e;
    }
    s->lvl = 0.7f * emax; /* peak of a 3-frame average -> roughly the mean on-level */
    s->t1 = s->t2 = s->eprev = s->nt;
    for (int i = 0; i < RING; i++) {
        track_step(s, tv[i], yv[i]);
    }
}

/* -------------------------------------------------------------- analysis */

static int cmp_u16(const void *a, const void *b)
{
    return (int)*(const uint16_t *)a - (int)*(const uint16_t *)b;
}

/* rtl_433-style histogram: a value joins the nearest bin whose running mean
 * is within 25 % (+40 us), else opens a new bin; bins are then sorted and
 * neighbours that close fused. Stray values end up in tiny bins. */
#define CLU_NEAR(a, m) (fabsf((a) - (m)) <= 0.25f * ((a) > (m) ? (a) : (m)) + 40.0f)
static int cluster(const uint16_t *v, int n, clu_t *c)
{
    int nc = 0;
    for (int i = 0; i < n; i++) {
        const float x = v[i];
        int j = -1;
        for (int q = 0; q < nc; q++) {
            if ((j < 0 || fabsf(x - c[q].mean) < fabsf(x - c[j].mean)) && (nc == MAX_CLU || CLU_NEAR(x, c[q].mean))) {
                j = q;
            }
        }
        if (j < 0) {
            j = nc++;
            c[j].mean = x;
            c[j].lo = c[j].hi = x;
            c[j].cnt = 0;
        }
        clu_t *b = &c[j];
        b->cnt++;
        b->mean += (x - b->mean) / (float)b->cnt;
        if (x < b->lo) b->lo = x;
        if (x > b->hi) b->hi = x;
    }
    for (int i = 1; i < nc; i++) { /* sort by mean */
        const clu_t t = c[i];
        int j = i - 1;
        while (j >= 0 && c[j].mean > t.mean) {
            c[j + 1] = c[j];
            j--;
        }
        c[j + 1] = t;
    }
    for (int i = 0; i + 1 < nc;) {
        /* close means, or a small satellite (< 1/8 the count) within 1.45x;
         * below a big bin within 1.8x (clipped/partial pulses come out short) */
        const float r = c[i + 1].mean / c[i].mean;
        const bool sat = (c[i + 1].cnt * 8 < c[i].cnt && r < 1.45f) || (c[i].cnt * 8 < c[i + 1].cnt && r < 1.8f);
        if (CLU_NEAR(c[i + 1].mean, c[i].mean) || sat) {
            const int cn = c[i].cnt + c[i + 1].cnt;
            c[i].mean = (c[i].mean * (float)c[i].cnt + c[i + 1].mean * (float)c[i + 1].cnt) / (float)cn;
            c[i].cnt = cn;
            if (c[i + 1].hi > c[i].hi) c[i].hi = c[i + 1].hi;
            if (c[i + 1].lo < c[i].lo) c[i].lo = c[i + 1].lo;
            memmove(&c[i + 1], &c[i + 2], sizeof(clu_t) * (size_t)(nc - i - 2));
            nc--;
        } else {
            i++;
        }
    }
    return nc;
}

static bool near_ratio(float a, float b, float lo, float hi)
{
    return b > 0.0f && a / b >= lo && a / b <= hi;
}

static void row_push(ism_t *s, int bit)
{
    if (s->nrows >= MAX_ROWS) return;
    const int r = s->nrows, l = s->rowlen[r];
    if (l >= MAX_BITS) return;
    if (bit) s->rows[r][l >> 3] |= (uint8_t)(0x80 >> (l & 7));
    s->rowlen[r] = (uint16_t)(l + 1);
}

static void hb_push(ism_t *s, int v, int count)
{
    while (count-- > 0 && s->nhb < (int)sizeof(s->hb)) s->hb[s->nhb++] = (uint8_t)v;
}

static void row_end(ism_t *s, int mode, int pulses)
{
    if (s->nrows >= MAX_ROWS) return;
    const int r = s->nrows;
    if (mode == M_MC) { /* IEEE 802.3: 01 -> 1, 10 -> 0; rising edge of the first pulse is mid-bit */
        if (s->nhb & 1) hb_push(s, 0, 1);
        for (int i = 0; i + 1 < s->nhb; i += 2) {
            if (s->hb[i] == s->hb[i + 1]) break;
            row_push(s, s->hb[i + 1]);
        }
        s->nhb = 0;
        hb_push(s, 0, 1);
    }
    int l = s->rowlen[r];
    /* PWM: a short pulse before the separator after 4n data bits is a sync/stop pulse */
    if (mode == M_PWM && l > 1 && ((l - 1) & 3) == 0 && !(s->rows[r][(l - 1) >> 3] & (0x80 >> ((l - 1) & 7)))) {
        s->rowlen[r] = (uint16_t)(l - 1);
        l--;
    }
    if (l > 0) {
        s->rowp[r] = (uint16_t)pulses;
        s->nrows++;
        if (s->nrows < MAX_ROWS) {
            memset(s->rows[s->nrows], 0, sizeof(s->rows[0]));
            s->rowlen[s->nrows] = 0;
        }
    }
}

static void hexstr(const uint8_t *b, int bits, char *out, size_t outsz)
{
    static const char hx[] = "0123456789ABCDEF";
    const int nd = (bits + 3) / 4;
    size_t o = 0;
    for (int i = 0; i < nd && o + 1 < outsz; i++) {
        out[o++] = hx[(b[i >> 1] >> ((i & 1) ? 0 : 4)) & 0xF];
    }
    out[o] = 0;
}

static void fmt_ms(uint32_t us, char *out, size_t sz)
{
    if (us == 0) {
        snprintf(out, sz, "-");
    } else {
        snprintf(out, sz, "%u.%ums", (unsigned)(us / 1000), (unsigned)((us % 1000) / 100));
    }
}

static void pend_add(ism_t *s, const char *key, const char *text, uint32_t reps, uint32_t now)
{
    int freeslot = -1, oldest = 0;
    for (int i = 0; i < N_PEND; i++) {
        pend_t *p = &s->pend[i];
        if (p->used && strcmp(p->key, key) == 0) {
            p->reps += reps;
            p->last_ms = now;
            return;
        }
        if (!p->used && freeslot < 0) freeslot = i;
        if (p->used && (int32_t)(p->first_ms - s->pend[oldest].first_ms) < 0) oldest = i;
    }
    if (freeslot < 0) freeslot = oldest; /* table full: drop the oldest */
    pend_t *p = &s->pend[freeslot];
    p->used = true;
    p->reps = reps;
    p->first_ms = p->last_ms = now;
    snprintf(p->key, sizeof(p->key), "%s", key);
    snprintf(p->text, sizeof(p->text), "%s", text);
}

static bool try_ev1527(ism_t *s, const char *fq, const uint8_t *b, int len, int reps, float S, float L, float G,
                       uint32_t now)
{
    if (len != 24 || reps < 2 || !near_ratio(L, S, 2.0f, 4.5f) || !near_ratio(G, S, 20.0f, 45.0f)) {
        return false;
    }
    const uint32_t code = ((uint32_t)b[0] << 16) | ((uint32_t)b[1] << 8) | b[2];
    char tri[13];
    bool tri_ok = true;
    for (int i = 0; i < 12; i++) {
        const unsigned p = (code >> (22 - 2 * i)) & 3;
        if (p == 2) tri_ok = false;
        tri[i] = p == 0 ? '0' : p == 3 ? '1' : 'F';
    }
    tri[12] = 0;
    char key[24], text[TEXT_MAX];
    snprintf(key, sizeof(key), "EV:%06X", (unsigned)code);
    snprintf(text, sizeof(text), "%s EV1527 id=%05X btn=%X code=%06X T=%uus%s%s", fq, (unsigned)(code >> 4),
             (unsigned)(code & 0xF), (unsigned)code, (unsigned)(S + 0.5f), tri_ok ? " tri=" : "", tri_ok ? tri : "");
    pend_add(s, key, text, (uint32_t)reps, now);
    return true;
}

static bool try_nexus(ism_t *s, const char *fq, const uint8_t *b, int len, int reps, float S, float L, uint32_t now)
{
    if (len != 36 || reps < 2 || S < 600.0f || S > 1500.0f || !near_ratio(L, S, 1.6f, 2.6f)) {
        return false;
    }
    if ((b[3] >> 4) != 0xF || (b[1] & 0x40)) return false;
    const int ch = ((b[1] >> 4) & 3) + 1;
    const int hum = ((b[3] & 0x0F) << 4) | (b[4] >> 4);
    int t10 = ((b[1] & 0x0F) << 8) | b[2];
    if (t10 & 0x800) t10 -= 0x1000;
    if (ch > 3 || hum > 100 || t10 < -400 || t10 > 700) return false;
    const int at = t10 < 0 ? -t10 : t10;
    char key[24], text[TEXT_MAX], hs[12] = "";
    if (hum > 0) snprintf(hs, sizeof(hs), " H=%d%%", hum);
    snprintf(key, sizeof(key), "NX:%02X%02X%02X%02X%X", b[0], b[1], b[2], b[3], b[4] >> 4);
    snprintf(text, sizeof(text), "%s Nexus-T%s id=%02X ch=%d bat=%s T=%s%d.%dC%s", fq, hum > 0 ? "H" : "", b[0], ch,
             (b[1] & 0x80) ? "OK" : "LOW", t10 < 0 ? "-" : "", at / 10, at % 10, hs);
    pend_add(s, key, text, (uint32_t)reps, now);
    return true;
}

/* Remove slicer artefacts relative to the package's own time scale:
 * dropouts (short gaps) are merged into the pulse, spikes (short pulses)
 * into the gap. */
static void deglitch(ism_t *s)
{
    int n = s->np;
    if (n < 4) return;
    /* ~ the shortest regular element: 10th percentile of pulses and of gaps */
    memcpy(s->tmp, s->pulse, sizeof(uint16_t) * (size_t)n);
    qsort(s->tmp, (size_t)n, sizeof(uint16_t), cmp_u16);
    float ref = s->tmp[n / 10];
    memcpy(s->tmp, s->gap, sizeof(uint16_t) * (size_t)(n - 1));
    qsort(s->tmp, (size_t)(n - 1), sizeof(uint16_t), cmp_u16);
    if ((float)s->tmp[(n - 1) / 10] < ref) ref = s->tmp[(n - 1) / 10];
    float lim = 0.45f * ref;
    if (lim > 250.0f) lim = 250.0f;
    int o = 0;
    for (int i = 0; i < n; i++) { /* gaps */
        if (o > 0 && (float)s->gap[o - 1] < lim) {
            uint32_t p = (uint32_t)s->pulse[o - 1] + s->gap[o - 1] + s->pulse[i];
            s->pulse[o - 1] = (uint16_t)(p > 65535 ? 65535 : p);
            s->gap[o - 1] = s->gap[i];
        } else {
            s->pulse[o] = s->pulse[i];
            s->gap[o] = s->gap[i];
            o++;
        }
    }
    n = o;
    o = 0;
    for (int i = 0; i < n; i++) { /* pulses (keep the first) */
        if (o > 0 && (float)s->pulse[i] < lim) {
            uint32_t g = (uint32_t)s->gap[o - 1] + s->pulse[i] + s->gap[i];
            s->gap[o - 1] = (uint16_t)(g > 65535 ? 65535 : g);
        } else {
            s->pulse[o] = s->pulse[i];
            s->gap[o] = s->gap[i];
            o++;
        }
    }
    s->np = o;
}

static void analyze(ism_t *s, uint32_t now)
{
    deglitch(s);
    const int n = s->np;
    if (n < 2) return;
    clu_t pc[MAX_CLU], gc[MAX_CLU];
    const int npc = cluster(s->pulse, n, pc);
    const int ngc = cluster(s->gap, n - 1, gc); /* the last gap is the package end */

    /* row separator: the long gaps above the first big jump that hold < 20 % of the gaps */
    const int total = n - 1;
    int sepi = ngc, above = total;
    float sep = 1e9f, gsum = 0.0f;
    const int smin = total / 40 > 2 ? total / 40 : 2;
    float lo_sig = 0.0f; /* largest significant cluster so far (stray values do not count) */
    for (int i = 0; i + 1 < ngc; i++) {
        above -= gc[i].cnt;
        if (gc[i].cnt >= smin || lo_sig == 0.0f) lo_sig = gc[i].mean;
        if (above * 5 <= total && gc[i + 1].mean >= 1.6f * lo_sig) {
            sepi = i + 1;
            sep = 0.5f * (gc[i].hi + gc[i + 1].lo);
            break;
        }
    }
    int nsep = 0;
    for (int i = sepi; i < ngc; i++) {
        gsum += gc[i].mean * (float)gc[i].cnt;
        nsep += gc[i].cnt;
    }
    const uint32_t G = nsep ? (uint32_t)(gsum / (float)nsep + 0.5f) : 0;

    /* significant clusters */
    float P[MAX_CLU], D[MAX_CLU];
    int nsp = 0, nsg = 0;
    const int pmin = n / 40 > 2 ? n / 40 : 2;
    const int ndata = total - nsep;
    const int gmin = ndata / 40 > 2 ? ndata / 40 : 2;
    for (int i = 0; i < npc; i++) {
        if (pc[i].cnt >= pmin) P[nsp++] = pc[i].mean;
    }
    for (int i = 0; i < sepi; i++) {
        if (gc[i].cnt >= gmin) D[nsg++] = gc[i].mean;
    }

#ifdef ISM_DEBUG
    printf("pkg n=%d sep=%.0f\n P:", n, sep);
    for (int i = 0; i < npc; i++) printf(" %.0f[%.0f-%.0f]x%d", pc[i].mean, pc[i].lo, pc[i].hi, pc[i].cnt);
    printf("\n G:");
    for (int i = 0; i < ngc; i++) printf(" %.0f[%.0f-%.0f]x%d", gc[i].mean, gc[i].lo, gc[i].hi, gc[i].cnt);
    printf("\n");
#endif
    int mode = M_NONE;
    float T = 0.0f, pthr = 0.0f, gthr = 0.0f;
    if (nsp == 2 && near_ratio(P[1], P[0], 1.5f, 8.0f)) {
        mode = M_PWM;
        pthr = 0.5f * (P[0] + P[1]);
        if (nsg == 2 && near_ratio(P[1], P[0], 1.6f, 2.4f) && near_ratio(D[1], D[0], 1.6f, 2.4f) &&
            near_ratio(D[0], P[0], 0.6f, 1.6f)) {
            /* MC and 1:2 PWM look alike in the histograms: PWM has a constant period */
            const float per = P[0] + D[1];
            int cons = 0, cnt = 0;
            for (int i = 0; i < n - 1; i++) {
                if (s->gap[i] >= sep) continue;
                cnt++;
                if (fabsf((float)s->pulse[i] + (float)s->gap[i] - per) < 0.2f * per) cons++;
            }
            if (cons * 10 < cnt * 8) {
                mode = M_MC;
                T = 0.25f * (P[0] + D[0] + 0.5f * (P[1] + D[1]));
            }
        }
    } else if (nsp == 1 && nsg == 2 && D[1] >= 1.4f * D[0]) {
        mode = M_PPM;
        gthr = 0.5f * (D[0] + D[1]);
    } else if (nsp >= 1 && nsg >= 1) {
        T = P[0] < D[0] ? P[0] : D[0];
        bool ok = T > 0.0f;
        for (int i = 0; i < nsp && ok; i++) {
            const float q = P[i] / T;
            ok = q < 16.5f && fabsf(q - roundf(q)) < 0.2f * roundf(q) + 0.05f;
        }
        for (int i = 0; i < nsg && ok; i++) {
            const float q = D[i] / T;
            ok = q < 16.5f && fabsf(q - roundf(q)) < 0.2f * roundf(q) + 0.05f;
        }
        if (ok) mode = M_PCM;
    }

    char fq[24];
    {
        float f = s->fc;
        if (s->ccnt >= 4) {
            f += wrap_pi(atan2f(s->cacc.im, s->cacc.re) - s->theta) * (BIN_HZ / DSP_TWO_PI);
        }
        const int32_t hz = (int32_t)s->centre_hz + (int32_t)lrintf(f);
        const uint32_t khz = ((uint32_t)hz + 500u) / 1000u;
        snprintf(fq, sizeof(fq), "%u.%03u MHz", (unsigned)(khz / 1000), (unsigned)(khz % 1000));
    }
    char gs[16];
    fmt_ms(G, gs, sizeof(gs));

    if (mode == M_NONE) {
        if (n < 16) return;
        char key[48], text[TEXT_MAX];
        const unsigned p0 = (unsigned)(pc[0].mean + 0.5f), p1 = (unsigned)(pc[npc - 1].mean + 0.5f);
        const unsigned g0 = (unsigned)(gc[0].mean + 0.5f);
        snprintf(key, sizeof(key), "??%d:%u:%u:%u", n, p0 / 100, p1 / 100, g0 / 100);
        snprintf(text, sizeof(text), "%s OOK ?? %dp P=%u-%uus(%dc) Gmin=%uus(%dc) G=%s", fq, n, p0, p1, npc, g0, ngc, gs);
        pend_add(s, key, text, 1, now);
        s->decoded++;
        return;
    }

    /* slice rows */
    s->nrows = 0;
    memset(s->rows[0], 0, sizeof(s->rows[0]));
    s->rowlen[0] = 0;
    s->nhb = 0;
    hb_push(s, 0, 1);
    int rp = 0;
    for (int i = 0; i < n; i++) {
        const float p = s->pulse[i], g = s->gap[i];
        const bool is_sep = (i == n - 1) || g >= sep;
        switch (mode) {
        case M_PWM:
            row_push(s, p > pthr);
            break;
        case M_PPM:
            if (!is_sep) row_push(s, g > gthr);
            break;
        case M_MC:
            hb_push(s, 1, p > 1.5f * T ? 2 : 1);
            if (!is_sep) hb_push(s, 0, g > 1.5f * T ? 2 : 1);
            break;
        default: { /* PCM */
            const int kp = (int)lrintf(p / T);
            for (int j = 0; j < (kp < 1 ? 1 : kp); j++) row_push(s, 1);
            if (!is_sep) {
                const int kg = (int)lrintf(g / T);
                for (int j = 0; j < (kg < 1 ? 1 : kg); j++) row_push(s, 0);
            }
            break;
        }
        }
        rp++;
        if (is_sep) {
            row_end(s, mode, rp);
            rp = 0;
        }
    }

#ifdef ISM_DEBUG
    for (int i = 0; i < s->nrows; i++) {
        char hx[MAX_BITS / 4 + 1];
        hexstr(s->rows[i], s->rowlen[i], hx, sizeof(hx));
        printf("  row %d: %d bits %s\n", i, s->rowlen[i], hx);
    }
    for (int i = 0; i < n; i++) printf("%u/%u ", s->pulse[i], s->gap[i]);
    printf("\n");
#endif
    /* most frequent row */
    int best = -1, bestc = 0;
    for (int i = 0; i < s->nrows; i++) {
        if (s->rowlen[i] < 4) continue;
        int c = 0;
        for (int j = 0; j < s->nrows; j++) {
            if (s->rowlen[j] == s->rowlen[i] && !memcmp(s->rows[i], s->rows[j], (size_t)(s->rowlen[i] + 7) / 8)) c++;
        }
        if (c > bestc || (c == bestc && best >= 0 && s->rowlen[i] > s->rowlen[best])) {
            best = i;
            bestc = c;
        }
    }
    /* garbage filter: several rows but none repeated */
    if (best < 0 || s->rowlen[best] < 8 || (bestc < 2 && s->nrows > 1)) return;
    const uint8_t *b = s->rows[best];
    const int len = s->rowlen[best];

    s->decoded++;
    if (mode == M_PWM && try_ev1527(s, fq, b, len, bestc, P[0], P[1], (float)G, now)) return;
    if (mode == M_PPM && try_nexus(s, fq, b, len, bestc, D[0], D[1], now)) return;

    char hex[MAX_BITS / 4 + 1], key[48], text[TEXT_MAX];
    hexstr(b, len, hex, sizeof(hex));
    static const char *mname[] = {"?", "PWM", "PPM", "MC", "PCM"};
    snprintf(key, sizeof(key), "%s%d:%.32s", mname[mode], len, hex);
    const unsigned rpn = s->rowp[best];
    switch (mode) {
    case M_PWM:
        snprintf(text, sizeof(text), "%s OOK PWM %up S=%uus L=%uus G=%s bits[%d]=%s", fq, rpn, (unsigned)(P[0] + 0.5f),
                 (unsigned)(P[1] + 0.5f), gs, len, hex);
        break;
    case M_PPM:
        snprintf(text, sizeof(text), "%s OOK PPM %up P=%uus S=%uus L=%uus G=%s bits[%d]=%s", fq, rpn,
                 (unsigned)(P[0] + 0.5f), (unsigned)(D[0] + 0.5f), (unsigned)(D[1] + 0.5f), gs, len, hex);
        break;
    default:
        snprintf(text, sizeof(text), "%s OOK %s %up T=%uus G=%s bits[%d]=%s", fq, mname[mode], rpn,
                 (unsigned)(T + 0.5f), gs, len, hex);
        break;
    }
    pend_add(s, key, text, (uint32_t)bestc, now);
}

static void finalize(ism_t *s, uint32_t now)
{
    if (s->np > 1) {
        s->bursts++;
        s->gap[s->np - 1] = 0xFFFF;
        analyze(s, now);
    }
    end_burst(s);
}

static void abort_carrier(ism_t *s)
{
    const int h = (s->hidx + 2) % 3; /* latest frame */
    for (int d = -1; d <= 1; d++) {
        const int k = (s->kb + d) & (NFFT - 1);
        bin_t *b = &s->bin[k];
        if (b->p[h] > b->nz) {
            b->nz = b->p[h];
            b->thr = TRIG3 * b->nz;
        }
    }
    end_burst(s);
}

static void active_frame(ism_t *s, const uint8_t *raw, uint32_t now)
{
    cf32_t y;
    const float t = track_power(s, raw, &y);
    track_step(s, t, y);
    const float pf = (float)s->pf;
    if (s->on) {
        if (pf - s->rise > (float)MAXPULSE_FR) abort_carrier(s);
    } else if (s->np == 0) {
        if (s->pf > RING + FALSE_FR) end_burst(s);
    } else if (pf - s->fall > (float)RESET_FR || s->np >= MAX_PULSES) {
        finalize(s, now);
    }
}

static void process_frame(ism_t *s, const uint8_t *raw, uint32_t now)
{
    memcpy(s->ring[s->ridx], raw, 2 * NFFT);
    s->ridx = (s->ridx + 1) % RING;
    const int h = s->hidx, h1 = (h + 2) % 3, h2 = (h + 1) % 3;
    s->hidx = h2;
    cf32_t *x = s->fx;
    fft32_cu8(x, raw, s->lut, s->tw);
    bin_t *bins = s->bin;

    if (s->warm < WARM_FRAMES) {
        const float a = s->warm < 32 ? 1.0f / (float)(s->warm + 1) : 1.0f / 32;
        for (int k = 0; k < NFFT; k++) {
            bin_t *bk = &bins[k];
            bk->p[h] = x[k].re * x[k].re + x[k].im * x[k].im;
            bk->nz += (bk->p[h] - bk->nz) * a;
            bk->thr = TRIG3 * bk->nz;
        }
        s->warm++;
        return;
    }

    /* Per bin: power, 3-frame energy vs trigger threshold; the noise floor
     * (frozen on our own channel) is updated every 4th frame. */
    int bestk = -1, lockk = -1;
    float best = 0.0f, lbest = 0.0f;
    const uint32_t lock = s->lockmask;
    const bool upd = (++s->nframes & 3) == 0;
    for (int k = 0; k < NFFT; k++) {
        bin_t *bk = &bins[k];
        const float pk = x[k].re * x[k].re + x[k].im * x[k].im;
        bk->p[h] = pk;
        const float s3 = pk + bk->p[h1] + bk->p[h2];
        const bool mine = (lock >> k) & 1;
        if (upd && !mine) {
            const float nz = bk->nz;
            bk->nz = pk < 4.0f * nz ? nz + (pk - nz) * (4.0f * NZ_A) : nz + nz * (4.0f * NZ_UP);
            bk->thr = TRIG3 * bk->nz;
        }
        if (s3 > bk->thr) { /* rare */
            if (mine) { /* our channel: watch for mistuning */
                if (pk > lbest) {
                    lbest = pk;
                    lockk = k;
                }
            } else {
                const float r = s3 / bk->nz;
                if (r > best) {
                    best = r;
                    bestk = k;
                }
            }
        }
    }

    if (!s->active) {
        if (bestk >= 0) {
#ifdef ISM_DEBUG
            printf("trigger k=%d ratio=%.1f\n", bestk, best);
#endif
            start(s, bestk);
        }
        return;
    }
    active_frame(s, raw, now);
    /* Our channel quiet in raw terms too (a rising edge inside a frame
     * splatters into every bin before the smoothed slicer turns on). */
    if (!s->active || s->on || s->t1 >= s->thr_off || s->t2 >= s->thr_off ||
        (s->np > 0 ? (float)s->pf - s->fall <= 4.0f : s->pf <= RING + 4)) {
        s->mist = 0;
        s->rtc = 0;
        return;
    }
    /* energy in our own bins that the tracking DFT does not see, for 3 frames
     * in a row (a single partial frame at an edge can do that): mistuned */
    s->mist = (lockk >= 0 && lbest > 4.0f * s->t1) ? s->mist + 1 : 0;
    if (s->mist >= 3) {
#ifdef ISM_DEBUG
        printf("mistuned k=%d fc=%.0f np=%d lbest=%.3g t1=%.3g t2=%.3g thr_off=%.3g nt=%.3g pf=%d fall=%.1f\n", lockk, s->fc, s->np, lbest, s->t1, s->t2, s->thr_off, s->nt, s->pf, s->fall);
#endif
        end_burst(s); /* what was measured off-tune is not worth decoding */
        start(s, lockk);
        return;
    }
    /* another channel lit up while ours is quiet (2 frames in a row, again
     * because of edge frames): close ours, follow it */
    s->rtc = (bestk >= 0 && best > (s->np < 4 ? TRIG3 : RETRIG3) && s->bin[bestk].p[h] > 2.0f * s->t1) ? s->rtc + 1 : 0;
    if (s->rtc >= 2) {
#ifdef ISM_DEBUG
        printf("retrigger k=%d ratio=%.1f (locked kb=%d fc=%.0f np=%d pf=%d off=%.1f)\n", bestk, best, s->kb, s->fc,
               s->np, s->pf, (float)s->pf - s->fall);
#endif
        finalize(s, now);
        start(s, bestk);
    }
}

/* ---------------------------------------------------------------- public */

void ism_reset(ism_t *s)
{
    if (!s) return;
    s->part_n = 0;
    memset(s->ring, 0x80, sizeof(s->ring));
    memset(s->bin, 0, sizeof(s->bin));
    s->nframes = 0;
    s->hidx = 0;
    s->ridx = 0;
    s->warm = 0;
    end_burst(s);
    memset(s->pend, 0, sizeof(s->pend));
    s->tok_init = false;
    s->bursts = 0;
    s->decoded = 0;
}

ism_t *ism_create(void)
{
    ism_t *s = dsp_alloc(sizeof(ism_t));
    if (!s) return NULL;
    for (int i = 0; i < 256; i++) {
        s->lut[i] = ((float)i - 127.5f) / 127.5f;
    }
    for (int j = 0; j < NFFT / 2; j++) {
        s->tw[j].re = cosf(DSP_TWO_PI * (float)j / NFFT);
        s->tw[j].im = -sinf(DSP_TWO_PI * (float)j / NFFT);
    }
    ism_reset(s);
    return s;
}

void ism_destroy(ism_t *s)
{
    free(s);
}

void ism_flush(ism_t *s, uint32_t now)
{
    if (!s) return;
    if (!s->tok_init) {
        s->tok_init = true;
        s->tokens = RATE_BURST;
        s->tok_ms = now;
    } else {
        s->tokens += (float)(uint32_t)(now - s->tok_ms) * (RATE_PER_S / 1000.0f);
        if (s->tokens > RATE_BURST) s->tokens = RATE_BURST;
        s->tok_ms = now;
    }
    for (;;) {
        int pick = -1;
        for (int i = 0; i < N_PEND; i++) {
            pend_t *p = &s->pend[i];
            if (!p->used) continue;
            if (now - p->last_ms > STALE_MS) { /* starved by the rate limit */
                p->used = false;
                continue;
            }
            const bool ready = now - p->last_ms >= HOLD_MS || now - p->first_ms >= MAXHOLD_MS;
            if (ready && (pick < 0 || (int32_t)(p->first_ms - s->pend[pick].first_ms) < 0)) pick = i;
        }
        if (pick < 0 || s->tokens < 1.0f) break;
        pend_t *p = &s->pend[pick];
        if (p->reps > 1) {
            msglog_add(MSG_ISM, "%s x%u", p->text, (unsigned)p->reps);
        } else {
            msglog_add(MSG_ISM, "%s", p->text);
        }
        p->used = false;
        s->tokens -= 1.0f;
    }
}

void ism_process(ism_t *s, const uint8_t *iq, size_t bytes, uint32_t centre_hz, uint32_t now_ms)
{
    if (!s || !iq) return;
    if (centre_hz != s->centre_hz) {
        if (s->active) end_burst(s);
        s->centre_hz = centre_hz;
    }
    size_t i = 0;
    if (s->part_n > 0) {
        size_t need = (size_t)(2 * NFFT - s->part_n);
        if (need > bytes) need = bytes;
        memcpy(s->part + s->part_n, iq, need);
        s->part_n += (int)need;
        i = need;
        if (s->part_n == 2 * NFFT) {
            process_frame(s, s->part, now_ms);
            s->part_n = 0;
        }
    }
    for (; bytes - i >= 2 * NFFT; i += 2 * NFFT) {
        process_frame(s, iq + i, now_ms);
    }
    if (i < bytes) {
        memcpy(s->part + s->part_n, iq + i, bytes - i);
        s->part_n += (int)(bytes - i);
    }
    ism_flush(s, now_ms);
}

void ism_get_stats(ism_t *s, uint32_t *bursts, uint32_t *decoded)
{
    if (bursts) *bursts = s ? s->bursts : 0;
    if (decoded) *decoded = s ? s->decoded : 0;
}
