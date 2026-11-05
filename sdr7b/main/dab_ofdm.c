/*
 * DAB Mode I OFDM demodulator. See dab_ofdm.h.
 */
#include "dab_ofdm.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"

#ifdef DAB_DEBUG
#include <stdio.h>
#define DBG(...) printf(__VA_ARGS__)
#else
#define DBG(...) ((void)0)
#endif

#define N DAB_FFT_SIZE
#define K DAB_CARRIERS
#define TWO_PI 6.28318530718f

#define RING_BITS 18
#define RING_N (1u << RING_BITS) /* samples (> 1 frame + acquisition look-ahead) */
#define RING_MASK (RING_N - 1u)
#define CHUNK 8192               /* samples appended per state-machine run */
#define BLK 64                   /* acquisition power block */
#define ACQ_BLOCKS (DAB_FRAME_SAMPLES / BLK + 48)
#define NULL_BLOCKS 41           /* 2624 of the 2656 null samples */
#define ACQ_CP_SYMS 10
#define BACKOFF 24               /* FFT window starts this far inside the guard */
#define FINT_MAX 64              /* integer offset search range, carriers */
#define Q_MIN 12.0f              /* PRS impulse peak/mean for "locked" */
#define NULL_WIN_OFS 304

/* ------------------------------------------------------------------ FFT */

struct dab_fft {
    int n;
    cf32_t *tw;    /* exp(-j*2*pi*k/n), k < 3n/4 */
    uint16_t *rev; /* bit-reversal permutation */
};

dab_fft_t *dab_fft_create(int n)
{
    dab_fft_t *f = dsp_alloc(sizeof(*f));
    if (!f) {
        return NULL;
    }
    f->n = n;
    f->tw = dsp_alloc(sizeof(cf32_t) * (size_t)(3 * n / 4));
    f->rev = dsp_alloc(sizeof(uint16_t) * (size_t)n);
    if (!f->tw || !f->rev) {
        dab_fft_destroy(f);
        return NULL;
    }
    int lg = 0;
    while ((1 << lg) < n) {
        lg++;
    }
    for (int k = 0; k < 3 * n / 4; k++) {
        const float a = -TWO_PI * (float)k / (float)n;
        f->tw[k].re = cosf(a);
        f->tw[k].im = sinf(a);
    }
    for (int i = 0; i < n; i++) {
        unsigned r = 0;
        for (int b = 0; b < lg; b++) {
            r |= (((unsigned)i >> b) & 1u) << (lg - 1 - b);
        }
        f->rev[i] = (uint16_t)r;
    }
    return f;
}

void dab_fft_destroy(dab_fft_t *f)
{
    if (f) {
        free(f->tw);
        free(f->rev);
        free(f);
    }
}

void dab_fft_forward(dab_fft_t *f, cf32_t *x)
{
    const int n = f->n;
    for (int i = 0; i < n; i++) {
        const int r = f->rev[i];
        if (r > i) {
            const cf32_t t = x[i];
            x[i] = x[r];
            x[r] = t;
        }
    }
    /* stages 1+2 fused (twiddles 1 and -j) */
    for (int i = 0; i < n; i += 4) {
        const float a0r = x[i].re + x[i + 1].re, a0i = x[i].im + x[i + 1].im;
        const float a1r = x[i].re - x[i + 1].re, a1i = x[i].im - x[i + 1].im;
        const float a2r = x[i + 2].re + x[i + 3].re, a2i = x[i + 2].im + x[i + 3].im;
        const float a3r = x[i + 2].re - x[i + 3].re, a3i = x[i + 2].im - x[i + 3].im;
        x[i].re = a0r + a2r;
        x[i].im = a0i + a2i;
        x[i + 2].re = a0r - a2r;
        x[i + 2].im = a0i - a2i;
        /* -j * a3 = a3i - j*a3r */
        x[i + 1].re = a1r + a3i;
        x[i + 1].im = a1i - a3r;
        x[i + 3].re = a1r - a3i;
        x[i + 3].im = a1i + a3r;
    }
    /* radix-4 passes: two radix-2 DIT stages (sizes 2Q and 4Q) merged, with
     * 3 complex multiplications per 4 points */
    int q = 4;
    for (; 4 * q <= n; q *= 4) {
        const int s1 = n / (2 * q), s2 = n / (4 * q);
        for (int i = 0; i < q; i++) {
            const cf32_t w1 = f->tw[i * s1], w2 = f->tw[i * s2], w3 = f->tw[3 * i * s2];
            for (int base = i; base < n; base += 4 * q) {
                cf32_t *p0 = x + base, *p1 = p0 + q, *p2 = p1 + q, *p3 = p2 + q;
                const float br = p1->re * w1.re - p1->im * w1.im, bi = p1->re * w1.im + p1->im * w1.re;
                const float cr = p2->re * w2.re - p2->im * w2.im, ci = p2->re * w2.im + p2->im * w2.re;
                const float dr = p3->re * w3.re - p3->im * w3.im, di = p3->re * w3.im + p3->im * w3.re;
                const float t0r = p0->re + br, t0i = p0->im + bi;
                const float t1r = p0->re - br, t1i = p0->im - bi;
                const float t2r = cr + dr, t2i = ci + di;
                const float t3r = cr - dr, t3i = ci - di;
                p0->re = t0r + t2r;
                p0->im = t0i + t2i;
                p2->re = t0r - t2r;
                p2->im = t0i - t2i;
                p1->re = t1r + t3i; /* t1 - j*t3 */
                p1->im = t1i - t3r;
                p3->re = t1r - t3i; /* t1 + j*t3 */
                p3->im = t1i + t3r;
            }
        }
    }
    if (2 * q == n) { /* final radix-2 stage */
        const int step = n / (2 * q);
        cf32_t *a = x, *b = x + q;
        for (int j = 0; j < q; j++) {
            const cf32_t w = f->tw[j * step];
            const float tr = b[j].re * w.re - b[j].im * w.im;
            const float ti = b[j].re * w.im + b[j].im * w.re;
            b[j].re = a[j].re - tr;
            b[j].im = a[j].im - ti;
            a[j].re += tr;
            a[j].im += ti;
        }
    }
}

/* ------------------------------------------------------------ state */

enum { ST_ACQ_COLLECT, ST_ACQ_SYNC, ST_TRACK };

struct dab_ofdm {
    dab_sym_cb_t cb;
    void *ctx;

    uint8_t *ring;   /* 2 * RING_N bytes of CU8 */
    uint32_t wr;     /* absolute samples written */
    float lut[256];

    dab_fft_t *fft;
    cf32_t *buf;     /* N: time window / spectrum */
    cf32_t *hbuf;    /* N: impulse response */
    cf32_t *cur, *prev; /* K carriers, natural order (k = -768..-1, 1..768) */
    int prev_l;
    int8_t *soft;    /* DAB_SYM_BITS */
    cf32_t *rotw;    /* N: exp(-j 2 pi f m / fs) */
    cf32_t *corr;    /* K: per-carrier differential correction */
    uint8_t *prs_q;  /* K: PRS phase in quarter turns */
    uint16_t *bin;   /* K: natural index -> FFT bin */
    uint16_t *deint; /* K: QPSK index n -> natural index */
    int32_t *blk;    /* ACQ_BLOCKS block powers */

    uint8_t mask_req[DAB_SYMS + 1];
    uint8_t mask[DAB_SYMS + 1];
    uint8_t need_fft[DAB_SYMS + 2];

    float f_hz;      /* NCO frequency (signal offset being removed) */
    cf32_t dc;       /* receiver DC offset estimate */
    float drift;     /* samples per frame (sample-clock error) */

    int state;
    uint32_t acq_start;
    int acq_nblk;
    uint32_t acq_f0;

    uint32_t F;      /* absolute sample index of the current frame's null */
    float F_frac;
    int next_sym;    /* 0 = null, 1..76, 77 = frame end */
    uint32_t frame_no;
    int track_frames;
    int bad_frames;
    cf32_t cp_acc;
    float p_null, p_sig;
    float timing_e;
    float quality;
    float mer_sig, mer_err;

    float mer_db, snr_db, ps_avg, pn_avg;

    dab_ofdm_status_t loc; /* DSP-task copy */
    portMUX_TYPE mux;
    dab_ofdm_status_t st;  /* published copy, guarded by mux */
};

/* PRS phase table (EN 300 401 tables 23/24, Mode I) */
static const int16_t prs_kmin[48] = {
    -768, -736, -704, -672, -640, -608, -576, -544, -512, -480, -448, -416, -384, -352, -320, -288,
    -256, -224, -192, -160, -128, -96, -64, -32, 1, 33, 65, 97, 129, 161, 193, 225,
    257, 289, 321, 353, 385, 417, 449, 481, 513, 545, 577, 609, 641, 673, 705, 737};
static const uint8_t prs_i[48] = {0, 1, 2, 3, 0, 1, 2, 3, 0, 1, 2, 3, 0, 1, 2, 3, 0, 1, 2, 3, 0, 1, 2, 3,
                                  0, 3, 2, 1, 0, 3, 2, 1, 0, 3, 2, 1, 0, 3, 2, 1, 0, 3, 2, 1, 0, 3, 2, 1};
static const uint8_t prs_n[48] = {1, 2, 0, 1, 3, 2, 2, 3, 2, 1, 2, 3, 1, 2, 3, 3, 2, 2, 2, 1, 1, 3, 1, 2,
                                  3, 1, 1, 1, 2, 2, 1, 0, 2, 2, 3, 3, 0, 2, 1, 3, 3, 3, 3, 0, 3, 0, 1, 1};
static const uint8_t prs_h[4][16] = {
    {0, 2, 0, 0, 0, 0, 1, 1, 2, 0, 0, 0, 2, 2, 1, 1},
    {0, 3, 2, 3, 0, 1, 3, 0, 2, 1, 2, 3, 2, 3, 3, 0},
    {0, 0, 0, 2, 0, 2, 1, 3, 2, 2, 0, 2, 2, 0, 1, 3},
    {0, 1, 2, 1, 0, 3, 3, 2, 2, 3, 2, 1, 2, 1, 3, 2}};

static inline int nat_k(int i) { return i < K / 2 ? i - K / 2 : i - K / 2 + 1; }

static void build_tables(dab_ofdm_t *o)
{
    for (int b = 0; b < 256; b++) {
        o->lut[b] = ((float)b - 127.5f) * (1.0f / 128.0f);
    }
    for (int i = 0; i < K; i++) {
        const int k = nat_k(i);
        o->bin[i] = (uint16_t)(k & (N - 1));
        int seg = 0;
        while (seg < 47 && k >= prs_kmin[seg + 1]) {
            seg++;
        }
        const int j = k - prs_kmin[seg];
        o->prs_q[i] = (uint8_t)((prs_h[prs_i[seg]][j & 15] + prs_n[seg]) & 3);
    }
    /* frequency interleaving: PI(i) = (13 PI(i-1) + 511) mod 2048 */
    int pi = 0, n = 0;
    for (int i = 1; i < N && n < K; i++) {
        pi = (13 * pi + 511) % N;
        if (pi >= 256 && pi <= 1792 && pi != 1024) {
            const int k = pi - 1024;
            o->deint[n++] = (uint16_t)(k < 0 ? k + K / 2 : k + K / 2 - 1);
        }
    }
}

static void set_freq(dab_ofdm_t *o, float f)
{
    o->f_hz = f;
    /* rotw[m] = exp(-j w m), built as coarse[m/64] * fine[m%64] */
    const float w = TWO_PI * f / (float)DAB_SAMPLE_RATE;
    cf32_t fine[64];
    for (int b = 0; b < 64; b++) {
        fine[b].re = cosf(w * (float)b);
        fine[b].im = -sinf(w * (float)b);
    }
    for (int a = 0; a < N / 64; a++) {
        const float ca = cosf(w * (float)(64 * a)), sa = -sinf(w * (float)(64 * a));
        for (int b = 0; b < 64; b++) {
            cf32_t *r = &o->rotw[64 * a + b];
            r->re = ca * fine[b].re - sa * fine[b].im;
            r->im = ca * fine[b].im + sa * fine[b].re;
        }
    }
    /* differential correction: common phase advance of f over one symbol and
     * the per-carrier phase slope of the sample-clock drift over one symbol */
    const float cpa = -TWO_PI * f * (float)DAB_SYM_SAMPLES / (float)DAB_SAMPLE_RATE;
    const float clk = o->drift / (float)DAB_FRAME_SAMPLES;
    const float th = TWO_PI * clk * (float)DAB_SYM_SAMPLES / (float)N;
    for (int i = 0; i < K; i++) {
        const float a = cpa + th * (float)nat_k(i);
        o->corr[i].re = cosf(a);
        o->corr[i].im = sinf(a);
    }
}

static inline bool avail(const dab_ofdm_t *o, uint32_t end)
{
    return (int32_t)(o->wr - end) >= 0;
}

static inline bool lost(const dab_ofdm_t *o, uint32_t start)
{
    return (int32_t)(o->wr - start) > (int32_t)(RING_N - CHUNK);
}

/* N samples from n0, mixed with rotw, into buf; then FFT */
static void fft_window(dab_ofdm_t *o, uint32_t n0)
{
    const uint8_t *r = o->ring;
    const float *lut = o->lut;
    const cf32_t *w = o->rotw;
    cf32_t *x = o->buf;
    /* the receiver's DC offset (carrier 0 is unused) is removed before
     * mixing, or its leakage would hit the carriers near the centre; it is
     * tracked by a slow average of the window means (a single window mean
     * would also contain the carriers that the frequency offset moves to 0 Hz) */
    const float dci = o->dc.re, dcq = o->dc.im;
    float si = 0.0f, sq = 0.0f;
    for (int m = 0; m < N; m++) {
        const uint32_t idx = ((n0 + (uint32_t)m) & RING_MASK) * 2u;
        const float ri = lut[r[idx]], rq = lut[r[idx + 1]];
        si += ri;
        sq += rq;
        const float re = ri - dci, im = rq - dcq;
        x[m].re = re * w[m].re - im * w[m].im;
        x[m].im = re * w[m].im + im * w[m].re;
    }
    o->dc.re += 0.05f * (si * (1.0f / (float)N) - dci);
    o->dc.im += 0.05f * (sq * (1.0f / (float)N) - dcq);
    dab_fft_forward(o->fft, x);
    o->loc.ffts++;
}

/* sum x[n] conj(x[n+N]) over the usable part of the guard starting at cp */
static cf32_t cp_corr(const dab_ofdm_t *o, uint32_t cp)
{
    const uint8_t *r = o->ring;
    const float *lut = o->lut;
    float sr = 0.0f, si = 0.0f;
    for (uint32_t m = 40; m < DAB_GUARD_SAMPLES - 16; m++) {
        const uint32_t a = ((cp + m) & RING_MASK) * 2u, b = ((cp + m + N) & RING_MASK) * 2u;
        const float ar = lut[r[a]], ai = lut[r[a + 1]];
        const float br = lut[r[b]], bi = lut[r[b + 1]];
        sr += ar * br + ai * bi;
        si += ai * br - ar * bi;
    }
    cf32_t c = {sr, si};
    return c;
}

/* normalised differential PRS correlation for an integer carrier offset s */
static float fint_metric(const dab_ofdm_t *o, const cf32_t *X, int s)
{
    float sr = 0.0f, si = 0.0f, e = 0.0f;
    for (int i = 1; i < K; i++) {
        const cf32_t a = X[(o->bin[i] + s) & (N - 1)];
        e += a.re * a.re + a.im * a.im;
        if (i == K / 2) {
            continue; /* carriers -1 and +1 are not adjacent */
        }
        const cf32_t b = X[(o->bin[i - 1] + s) & (N - 1)];
        /* d = a * conj(b) */
        float dr = a.re * b.re + a.im * b.im;
        float di = a.im * b.re - a.re * b.im;
        /* times conj(j^dq) */
        switch ((o->prs_q[i] - o->prs_q[i - 1]) & 3) {
        case 1: { const float t = dr; dr = di; di = -t; } break;
        case 2: dr = -dr; di = -di; break;
        case 3: { const float t = dr; dr = -di; di = t; } break;
        default: break;
        }
        sr += dr;
        si += di;
    }
    return e > 0.0f ? sqrtf(sr * sr + si * si) / e : 0.0f;
}

/* channel impulse response from the PRS spectrum in buf (at integer offset 0):
 * returns peak position (fractional, signed samples) and quality */
static float prs_timing(dab_ofdm_t *o, int shift, float *quality)
{
    cf32_t *h = o->hbuf;
    memset(h, 0, sizeof(cf32_t) * N);
    for (int i = 0; i < K; i++) {
        const cf32_t a = o->buf[(o->bin[i] + shift) & (N - 1)];
        cf32_t v;
        switch (o->prs_q[i]) { /* a * conj(j^q) */
        case 1: v.re = a.im; v.im = -a.re; break;
        case 2: v.re = -a.re; v.im = -a.im; break;
        case 3: v.re = -a.im; v.im = a.re; break;
        default: v = a; break;
        }
        /* inverse FFT via conj -> forward -> conj (magnitude only needed) */
        h[o->bin[i]].re = v.re;
        h[o->bin[i]].im = -v.im;
    }
    dab_fft_forward(o->fft, h);
    o->loc.ffts++;
    float pk = 0.0f, sum = 0.0f;
    int pi = 0;
    for (int m = 0; m < N; m++) {
        const float p = h[m].re * h[m].re + h[m].im * h[m].im;
        sum += p;
        if (p > pk) {
            pk = p;
            pi = m;
        }
    }
    const float mean = (sum - pk) / (float)(N - 1);
    *quality = mean > 0.0f ? pk / mean : 0.0f;
    /* parabolic interpolation on magnitudes */
    const cf32_t hl = h[(pi - 1) & (N - 1)], hr = h[(pi + 1) & (N - 1)];
    const float yl = sqrtf(hl.re * hl.re + hl.im * hl.im);
    const float yr = sqrtf(hr.re * hr.re + hr.im * hr.im);
    const float y0 = sqrtf(pk);
    const float den = yl - 2.0f * y0 + yr;
    float d = den < 0.0f ? 0.5f * (yl - yr) / den : 0.0f;
    if (d > 0.5f) {
        d = 0.5f;
    } else if (d < -0.5f) {
        d = -0.5f;
    }
    int p = pi > N / 2 ? pi - N : pi;
    return (float)p + d;
}

static void publish(dab_ofdm_t *o)
{
    o->loc.sync = o->state == ST_TRACK ? DAB_SYNC_LOCKED : DAB_SYNC_SEARCH;
    o->loc.freq_offset_hz = o->f_hz;
    o->loc.clock_ppm = o->drift / (float)DAB_FRAME_SAMPLES * 1e6f;
    o->loc.timing_err = o->timing_e;
    o->loc.mer_db = o->mer_db;
    o->loc.snr_db = o->snr_db;
    o->loc.prs_quality = o->quality;
    portENTER_CRITICAL(&o->mux);
    o->st = o->loc;
    portEXIT_CRITICAL(&o->mux);
}

static void start_acq(dab_ofdm_t *o)
{
    o->state = ST_ACQ_COLLECT;
    o->acq_start = o->wr;
    o->acq_nblk = 0;
}

/* ------------------------------------------------------- acquisition */

static void acq_collect(dab_ofdm_t *o)
{
    while (o->acq_nblk < ACQ_BLOCKS) {
        const uint32_t s0 = o->acq_start + (uint32_t)o->acq_nblk * BLK;
        if (!avail(o, s0 + BLK)) {
            return;
        }
        int32_t p = 0;
        for (uint32_t m = 0; m < BLK; m++) {
            const uint32_t idx = ((s0 + m) & RING_MASK) * 2u;
            const int32_t a = 2 * o->ring[idx] - 255, b = 2 * o->ring[idx + 1] - 255;
            p += a * a + b * b;
        }
        o->blk[o->acq_nblk++] = p;
    }
    /* minimum-energy window of NULL_BLOCKS blocks among the first frame */
    int64_t total = 0, win = 0;
    for (int b = 0; b < ACQ_BLOCKS; b++) {
        total += o->blk[b];
    }
    for (int b = 0; b < NULL_BLOCKS; b++) {
        win += o->blk[b];
    }
    int64_t best = win;
    int bestb = 0;
    for (int b = 1; b + NULL_BLOCKS <= ACQ_BLOCKS && b < DAB_FRAME_SAMPLES / BLK; b++) {
        win += o->blk[b + NULL_BLOCKS - 1] - o->blk[b - 1];
        if (win < best) {
            best = win;
            bestb = b;
        }
    }
    const float ratio = (float)best / (float)NULL_BLOCKS / ((float)total / (float)ACQ_BLOCKS + 1.0f);
    DBG("acq: null ratio %.3f at blk %d (start %u)\n", (double)ratio, bestb, (unsigned)o->acq_start);
    if (ratio > 0.75f) {
        start_acq(o); /* no null symbol visible */
        return;
    }
    o->acq_f0 = o->acq_start + (uint32_t)bestb * BLK;
    o->state = ST_ACQ_SYNC;
}

static void acq_sync(dab_ofdm_t *o)
{
    const uint32_t F0 = o->acq_f0;
    const uint32_t need = F0 + DAB_NULL_SAMPLES + ACQ_CP_SYMS * DAB_SYM_SAMPLES + 64;
    if (!avail(o, need)) {
        return;
    }
    if (lost(o, F0 - 1100)) {
        start_acq(o);
        return;
    }
    /* fractional offset from the cyclic prefixes */
    float cr = 0.0f, ci = 0.0f;
    for (int l = 1; l <= ACQ_CP_SYMS; l++) {
        const cf32_t c = cp_corr(o, F0 + DAB_NULL_SAMPLES + (uint32_t)(l - 1) * DAB_SYM_SAMPLES);
        cr += c.re;
        ci += c.im;
    }
    const float ffrac = -atan2f(ci, cr) * 1000.0f / TWO_PI;
    set_freq(o, ffrac);
    const uint32_t w0 = F0 + DAB_NULL_SAMPLES + DAB_GUARD_SAMPLES - BACKOFF;
    fft_window(o, w0);
    /* integer offset: the differential PRS metric is insensitive to timing
     * but has side lobes (the PRS phase table is periodic), so the best three
     * candidates are verified by their coherent impulse-response peak */
    float cm[3] = {0.0f, 0.0f, 0.0f};
    int cs[3] = {0, 0, 0};
    for (int s = -FINT_MAX; s <= FINT_MAX; s++) {
        const float m = fint_metric(o, o->buf, s);
        for (int c = 0; c < 3; c++) {
            if (m > cm[c]) {
                for (int d = 2; d > c; d--) {
                    cm[d] = cm[d - 1];
                    cs[d] = cs[d - 1];
                }
                cm[c] = m;
                cs[c] = s;
                break;
            }
        }
    }
    float q = 0.0f;
    int bs = 0;
    for (int c = 0; c < 3; c++) {
        float qc;
        (void)prs_timing(o, cs[c], &qc);
        DBG("acq: ffrac %.1f Hz, cand %d metric %.3f q %.1f\n", (double)ffrac, cs[c], (double)cm[c], (double)qc);
        if (qc > q) {
            q = qc;
            bs = cs[c];
        }
    }
    if (q < Q_MIN) {
        start_acq(o);
        return;
    }
    set_freq(o, ffrac + 1000.0f * (float)bs);
    fft_window(o, w0);
    const float p = prs_timing(o, 0, &q);
    o->quality = q;
    DBG("acq: timing p=%.2f q=%.1f\n", (double)p, (double)q);
    if (q < Q_MIN) {
        start_acq(o);
        return;
    }
    const int e = (int)lrintf(p) - BACKOFF;
    o->F = F0 + (uint32_t)e;
    o->F_frac = 0.0f;
    o->state = ST_TRACK;
    o->next_sym = 0;
    o->frame_no += 16;
    o->track_frames = 0;
    o->bad_frames = 0;
    o->loc.syncs++;
    if (!o->loc.first_lock_sample) {
        o->loc.first_lock_sample = o->wr;
    }
}

/* ---------------------------------------------------------- tracking */

static void frame_begin(dab_ofdm_t *o)
{
    memcpy(o->mask, o->mask_req, sizeof(o->mask));
    memset(o->need_fft, 0, sizeof(o->need_fft));
    o->need_fft[1] = 1;
    for (int l = 2; l <= DAB_SYMS; l++) {
        if (o->mask[l]) {
            o->need_fft[l] = 1;
            o->need_fft[l - 1] = 1;
        }
    }
    o->cp_acc.re = o->cp_acc.im = 0.0f;
    o->prev_l = -1;
    o->mer_sig = o->mer_err = 0.0f;
}

static void demod(dab_ofdm_t *o, int l)
{
    const cf32_t *c = o->cur, *p = o->prev, *k = o->corr;
    cf32_t *y = o->hbuf; /* reuse as scratch (K entries) */
    float asum = 0.0f;
    for (int i = 0; i < K; i++) {
        const float dr = c[i].re * p[i].re + c[i].im * p[i].im;
        const float di = c[i].im * p[i].re - c[i].re * p[i].im;
        y[i].re = dr * k[i].re - di * k[i].im;
        y[i].im = dr * k[i].im + di * k[i].re;
        asum += fabsf(y[i].re) + fabsf(y[i].im);
    }
    const float A = asum / (2.0f * (float)K) + 1e-20f;
    const float g = 40.0f / A;
    int8_t *s = o->soft;
    for (int n = 0; n < K; n++) {
        const cf32_t v = y[o->deint[n]];
        float a = v.re * g, b = v.im * g;
        a = a > 127.0f ? 127.0f : (a < -127.0f ? -127.0f : a);
        b = b > 127.0f ? 127.0f : (b < -127.0f ? -127.0f : b);
        s[n] = (int8_t)a;
        s[n + K] = (int8_t)b;
    }
    if (l <= 4) {
        float err = 0.0f;
        for (int i = 0; i < K; i++) {
            const float er = fabsf(y[i].re) - A, ei = fabsf(y[i].im) - A;
            err += er * er + ei * ei;
        }
        o->mer_sig += 2.0f * A * A * (float)K;
        o->mer_err += err;
    }
    o->cb(o->ctx, l, s, o->frame_no);
}

static void prs_process(dab_ofdm_t *o)
{
    float q;
    const float p = prs_timing(o, 0, &q);
    o->quality = q;
    o->timing_e = p - (float)BACKOFF;
    float ps = 0.0f;
    for (int i = 0; i < K; i++) {
        ps += o->cur[i].re * o->cur[i].re + o->cur[i].im * o->cur[i].im;
    }
    o->p_sig = ps / (float)K;
}

static void frame_end(dab_ofdm_t *o)
{
    o->loc.frames++;
    o->track_frames++;
    bool ok = o->quality >= Q_MIN;
    o->bad_frames = ok ? 0 : o->bad_frames + 1;
    if (o->bad_frames >= 4) {
        o->loc.sync_losses++;
        start_acq(o);
        publish(o);
        return;
    }
    /* statistics */
    if (o->mer_err > 0.0f) {
        const float mer = 10.0f * log10f(o->mer_sig / o->mer_err);
        o->mer_db = o->track_frames <= 1 ? mer : 0.8f * o->mer_db + 0.2f * mer;
    }
    if (o->p_null > 0.0f) {
        o->ps_avg = o->track_frames <= 1 ? o->p_sig : 0.9f * o->ps_avg + 0.1f * o->p_sig;
        o->pn_avg = o->track_frames <= 1 ? o->p_null : 0.9f * o->pn_avg + 0.1f * o->p_null;
        const float sn = (o->ps_avg - o->pn_avg) / o->pn_avg;
        o->snr_db = 10.0f * log10f(sn > 1e-3f ? sn : 1e-3f);
    }
    /* fine frequency loop from the CP correlation (an integer error would
     * destroy the PRS peak -> lock loss -> re-acquisition) */
    float f = o->f_hz;
    if (o->cp_acc.re != 0.0f || o->cp_acc.im != 0.0f) {
        const float meas = -atan2f(o->cp_acc.im, o->cp_acc.re) * 1000.0f / TWO_PI;
        float r = meas - o->f_hz;
        r -= 1000.0f * floorf(r / 1000.0f + 0.5f);
        f += (o->track_frames < 8 ? 0.5f : 0.2f) * r;
    }
    /* timing loop (2nd order: drift = sample-clock error in samples/frame) */
    float adj = 0.0f;
    if (ok) {
        const float e = o->timing_e;
        if (fabsf(e) > 200.0f) {
            adj = e;
        } else {
            if (o->track_frames > 2) {
                o->drift += 0.05f * e;
                if (o->drift > 20.0f) {
                    o->drift = 20.0f;
                } else if (o->drift < -20.0f) {
                    o->drift = -20.0f;
                }
            }
            adj = 0.4f * e;
        }
    }
    o->F_frac += adj + o->drift;
    const float fl = floorf(o->F_frac + 0.5f);
    o->F_frac -= fl;
    o->F += (uint32_t)(DAB_FRAME_SAMPLES + (int32_t)fl);
    set_freq(o, f);
    o->next_sym = 0;
    o->frame_no++;
    publish(o);
}

static void track(dab_ofdm_t *o)
{
    while (o->state == ST_TRACK) {
        if (o->next_sym == 0) {
            const uint32_t n0 = o->F + NULL_WIN_OFS;
            if (!avail(o, n0 + N)) {
                return;
            }
            if (lost(o, o->F)) {
                o->loc.sync_losses++;
                start_acq(o);
                return;
            }
            frame_begin(o);
            fft_window(o, n0);
            float pn = 0.0f;
            for (int i = 0; i < K; i++) {
                const cf32_t a = o->buf[o->bin[i]];
                pn += a.re * a.re + a.im * a.im;
            }
            o->p_null = pn / (float)K;
            o->next_sym = 1;
            continue;
        }
        if (o->next_sym > DAB_SYMS) {
            frame_end(o);
            continue;
        }
        const int l = o->next_sym;
        if (!o->need_fft[l]) {
            o->next_sym++;
            continue;
        }
        const uint32_t cp = o->F + DAB_NULL_SAMPLES + (uint32_t)(l - 1) * DAB_SYM_SAMPLES;
        if (!avail(o, cp + DAB_SYM_SAMPLES)) {
            return;
        }
        const cf32_t c = cp_corr(o, cp);
        o->cp_acc.re += c.re;
        o->cp_acc.im += c.im;
        fft_window(o, cp + DAB_GUARD_SAMPLES - BACKOFF);
        for (int i = 0; i < K; i++) {
            o->cur[i] = o->buf[o->bin[i]];
        }
        if (l == 1) {
            prs_process(o);
            o->cb(o->ctx, 1, NULL, o->frame_no);
        } else if (o->mask[l] && o->prev_l == l - 1) {
            demod(o, l);
        }
        cf32_t *t = o->prev;
        o->prev = o->cur;
        o->cur = t;
        o->prev_l = l;
        o->next_sym++;
    }
}

/* ------------------------------------------------------------- API */

dab_ofdm_t *dab_ofdm_create(dab_sym_cb_t cb, void *ctx)
{
    dab_ofdm_t *o = dsp_alloc(sizeof(*o));
    if (!o) {
        return NULL;
    }
    o->cb = cb;
    o->ctx = ctx;
    o->ring = dsp_alloc(2u * RING_N);
    o->fft = dab_fft_create(N);
    o->buf = dsp_alloc(sizeof(cf32_t) * N);
    o->hbuf = dsp_alloc(sizeof(cf32_t) * N);
    o->cur = dsp_alloc(sizeof(cf32_t) * K);
    o->prev = dsp_alloc(sizeof(cf32_t) * K);
    o->soft = dsp_alloc(DAB_SYM_BITS);
    o->rotw = dsp_alloc(sizeof(cf32_t) * N);
    o->corr = dsp_alloc(sizeof(cf32_t) * K);
    o->prs_q = dsp_alloc(K);
    o->bin = dsp_alloc(sizeof(uint16_t) * K);
    o->deint = dsp_alloc(sizeof(uint16_t) * K);
    o->blk = dsp_alloc(sizeof(int32_t) * ACQ_BLOCKS);
    if (!o->ring || !o->fft || !o->buf || !o->hbuf || !o->cur || !o->prev || !o->soft || !o->rotw ||
        !o->corr || !o->prs_q || !o->bin || !o->deint || !o->blk) {
        dab_ofdm_destroy(o);
        return NULL;
    }
    portMUX_INITIALIZE(&o->mux);
    build_tables(o);
    set_freq(o, 0.0f);
    start_acq(o);
    return o;
}

void dab_ofdm_destroy(dab_ofdm_t *o)
{
    if (!o) {
        return;
    }
    free(o->ring);
    dab_fft_destroy(o->fft);
    free(o->buf);
    free(o->hbuf);
    free(o->cur);
    free(o->prev);
    free(o->soft);
    free(o->rotw);
    free(o->corr);
    free(o->prs_q);
    free(o->bin);
    free(o->deint);
    free(o->blk);
    free(o);
}

void dab_ofdm_reset(dab_ofdm_t *o)
{
    start_acq(o);
    publish(o);
}

void dab_ofdm_set_symbol_mask(dab_ofdm_t *o, const uint8_t need[DAB_SYMS + 1])
{
    memcpy(o->mask_req, need, DAB_SYMS + 1);
    o->mask_req[0] = o->mask_req[1] = 0;
}

void dab_ofdm_process(dab_ofdm_t *o, const uint8_t *iq, size_t bytes)
{
    size_t ns = bytes / 2;
    while (ns > 0) {
        const uint32_t n = ns > CHUNK ? CHUNK : (uint32_t)ns;
        const uint32_t pos = o->wr & RING_MASK;
        const uint32_t first = n < RING_N - pos ? n : RING_N - pos;
        memcpy(o->ring + 2u * pos, iq, 2u * first);
        if (first < n) {
            memcpy(o->ring, iq + 2u * first, 2u * (n - first));
        }
        o->wr += n;
        iq += 2u * n;
        ns -= n;
        o->loc.samples += n;
        for (int guard = 0; guard < 4; guard++) {
            const int s = o->state;
            if (s == ST_ACQ_COLLECT) {
                acq_collect(o);
            } else if (s == ST_ACQ_SYNC) {
                acq_sync(o);
            } else {
                track(o);
            }
            if (o->state == s) {
                break;
            }
        }
    }
    publish(o);
}

void dab_ofdm_get_status(dab_ofdm_t *o, dab_ofdm_status_t *st)
{
    portENTER_CRITICAL(&o->mux);
    *st = o->st;
    portEXIT_CRITICAL(&o->mux);
}
