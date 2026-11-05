/*
 * SSTV receiver. See sstv.h.
 *
 * Signal path (16 kHz): x -> mix to baseband at 1900 Hz -> complex low-pass
 * (1.3 kHz) -> instantaneous frequency from the phase difference of
 * consecutive samples. The frequency is stored as one byte per sample
 * (1000..2500 Hz) in a track that covers a whole image; pixels are averaged
 * from it over their exact time window, so the image can be re-rendered
 * with better timing once more sync pulses are known.
 *
 * VIS: 1 ms frequency bins; leader 1900 Hz, start bit 1200 Hz (30 ms),
 * 8 bits LSB first (1100 Hz = 1, 1300 Hz = 0, last = even parity), stop bit
 * 1200 Hz. The best-fitting alignment within 10 ms wins.
 *
 * Timing: sync n is expected at A + B*n (track samples). Sync pulses (runs
 * below 1350 Hz with the mode's sync length) near the prediction update a
 * least-squares fit of A and B; B/B0 is the sound-card clock ratio (slant),
 * applied to all times inside a line too.
 */
#include "sstv.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "dsp_util.h"

#define FS SSTV_FS
#define MS(x) ((x) * (FS / 1000.0))
#define CHUNK 512
#define LPF_TAPS 33
#define TRACK_SECONDS 295
#define BIN 16                 /* samples per 1 ms bin */
#define NBINS 1024
#define PRE 4096               /* pre-trigger track history */
#define F_LO 1000.0f
#define F_SPAN 1500.0f
#define SYNC_HZ 1350.0f
#define MAX_PERIODS 320
#define LOST_PERIODS 30

/* ------------------------------------------------------------------ modes */

#define MARTIN(nm, vis, p, per)                                                                    \
    {nm, vis, 320, 256, 256, per, 4.862, 0.0, 0.0, 3,                                               \
     {{SSTV_CH_G, 5.434, p}, {SSTV_CH_B, 5.434 + 320 * (p) + 0.572, p},                             \
      {SSTV_CH_R, 5.434 + 2 * (320 * (p) + 0.572), p}}}
#define SCOTTIE(nm, vis, p, per)                                                                   \
    {nm, vis, 320, 256, 256, per, 9.0, 1.5 + 2 * 320 * (p) + 1.5, 9.0, 3,                           \
     {{SSTV_CH_G, 1.5, p}, {SSTV_CH_B, 3.0 + 320 * (p), p}, {SSTV_CH_R, 3.0 + 2 * 320 * (p) + 10.5, p}}}
#define PD(nm, vis, w, h, p, per)                                                                  \
    {nm, vis, w, h, (h) / 2, per, 20.0, 0.0, 0.0, 4,                                                \
     {{SSTV_CH_Y0, 22.08, p}, {SSTV_CH_CR, 22.08 + (w) * (p), p}, {SSTV_CH_CB, 22.08 + 2 * (w) * (p), p}, \
      {SSTV_CH_Y1, 22.08 + 3 * (w) * (p), p}}}

static const sstv_mode_info_t k_modes[SSTV_MODE_COUNT] = {
    [SSTV_M1] = MARTIN("Martin M1", 44, 0.4576, 446.446),
    [SSTV_M2] = MARTIN("Martin M2", 40, 0.2288, 226.7986),
    [SSTV_S1] = SCOTTIE("Scottie S1", 60, 0.4320, 428.22),
    [SSTV_S2] = SCOTTIE("Scottie S2", 56, 0.2752, 277.692),
    [SSTV_SDX] = SCOTTIE("Scottie DX", 76, 1.0800, 1050.3),
    [SSTV_R36] = {"Robot 36", 8, 320, 240, 240, 150.0, 9.0, 0.0, 0.0, 2,
                  {{SSTV_CH_Y0, 12.0, 0.275}, {SSTV_CH_CRCB, 106.0, 0.1375}}},
    [SSTV_R72] = {"Robot 72", 12, 320, 240, 240, 300.0, 9.0, 0.0, 0.0, 3,
                  {{SSTV_CH_Y0, 12.0, 0.43125}, {SSTV_CH_CR, 156.0, 0.215625}, {SSTV_CH_CB, 231.0, 0.215625}}},
    [SSTV_PD50] = PD("PD 50", 93, 320, 256, 0.286, 388.16),
    [SSTV_PD90] = PD("PD 90", 99, 320, 256, 0.532, 703.04),
    [SSTV_PD120] = PD("PD 120", 95, 640, 496, 0.190, 508.48),
    [SSTV_PD160] = PD("PD 160", 98, 512, 400, 0.382, 804.416),
    [SSTV_PD180] = PD("PD 180", 96, 640, 496, 0.286, 754.24),
    [SSTV_PD240] = PD("PD 240", 97, 640, 496, 0.382, 1000.0),
    [SSTV_PD290] = PD("PD 290", 94, 800, 616, 0.286, 937.28),
};

#define MAX_W 800
#define MAX_H 616

const sstv_mode_info_t *sstv_mode_info(sstv_mode_t m)
{
    return (unsigned)m < SSTV_MODE_COUNT ? &k_modes[m] : NULL;
}

const char *sstv_mode_name(sstv_mode_t m)
{
    return (unsigned)m < SSTV_MODE_COUNT ? k_modes[m].name : "?";
}

uint8_t sstv_mode_vis(sstv_mode_t m)
{
    return (unsigned)m < SSTV_MODE_COUNT ? k_modes[m].vis : 0;
}

/* ------------------------------------------------------------------ state */

struct sstv {
    /* front end */
    cfir_t lpf;
    cf32_t mix[CHUNK], filt[CHUNK];
    float ph_re, ph_im, rot_re, rot_im;
    int renorm;
    cf32_t prev;
    float level;               /* mean square */
    float favg_buf[BIN];
    float favg_sum;
    int favg_pos;
    float bin_acc;
    int bin_cnt;
    uint64_t ns;               /* samples processed */

    /* VIS */
    float bins[NBINS];
    uint64_t nbins;
    bool cand;
    int cand_mode;
    uint64_t cand_end;         /* bin index (exclusive) of the stop bit end */
    float cand_err;
    int cand_age;

    uint8_t pre[PRE];          /* last PRE track bytes (ring) */

    /* image */
    uint8_t *track;
    size_t track_cap, tn;
    uint8_t lum_lut[256];
    float hz_lut[256];

    sstv_state_t state;
    sstv_mode_t mode;
    const sstv_mode_info_t *mi;
    bool manual, have_phase;
    double A, B, B0;           /* sync n at A + B*n (track samples) */
    float sync_t[MAX_PERIODS];
    int nsync;
    int last_sync_n;
    int rendered;              /* periods rendered */
    int8_t parity[MAX_PERIODS];
    uint8_t *rows;             /* [period][scan][width] */
    uint16_t *img;
    int lines_done;

    /* sync run detector */
    bool in_low;
    long low_start;

    sstv_status_t st;
};

/* ------------------------------------------------------------------ image */

static inline uint16_t rgb565(int r, int g, int b)
{
    r = r < 0 ? 0 : r > 255 ? 255 : r;
    g = g < 0 ? 0 : g > 255 ? 255 : g;
    b = b < 0 ? 0 : b > 255 ? 255 : b;
    return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}

static inline uint16_t ycc565(int y, int cr, int cb)
{
    const float c = (float)(cr - 128), d = (float)(cb - 128);
    return rgb565((int)lroundf(y + 1.402f * c), (int)lroundf(y - 0.344f * d - 0.714f * c),
                  (int)lroundf(y + 1.772f * d));
}

static uint8_t *row(sstv_t *s, int n, int k)
{
    return s->rows + ((size_t)n * s->mi->nscans + (size_t)k) * (size_t)s->mi->width;
}

static double ratio(const sstv_t *s)
{
    return s->B / s->B0;
}

/* track sample index where period n starts */
static double period_start(const sstv_t *s, int n)
{
    return s->A + s->B * n - MS(s->mi->sync_off_ms) * ratio(s);
}

static double period_end(const sstv_t *s, int n)
{
    const sstv_mode_info_t *mi = s->mi;
    double e = 0;
    for (int k = 0; k < mi->nscans; k++) {
        const double t = mi->scan[k].start_ms + mi->width * mi->scan[k].px_ms;
        e = t > e ? t : e;
    }
    return period_start(s, n) + MS(e) * ratio(s);
}

static float mean_hz(const sstv_t *s, double t0, double t1)
{
    long a = lround(t0), b = lround(t1);
    a = a < 0 ? 0 : a;
    b = b > (long)s->tn ? (long)s->tn : b;
    if (b <= a) {
        return 0;
    }
    float sum = 0;
    for (long i = a; i < b; i++) {
        sum += s->hz_lut[s->track[i]];
    }
    return sum / (float)(b - a);
}

static void render_period(sstv_t *s, int n)
{
    const sstv_mode_info_t *mi = s->mi;
    const double r = ratio(s), p0 = period_start(s, n);
    for (int k = 0; k < mi->nscans; k++) {
        uint8_t *out = row(s, n, k);
        const double px = MS(mi->scan[k].px_ms) * r;
        double t = p0 + MS(mi->scan[k].start_ms) * r;
        for (int i = 0; i < mi->width; i++, t += px) {
            long a = lround(t), b = lround(t + px);
            if (b <= a) {
                b = a + 1;
            }
            if (a < 0 || b > (long)s->tn) {
                out[i] = 0;
                continue;
            }
            unsigned sum = 0;
            for (long j = a; j < b; j++) {
                sum += s->lum_lut[s->track[j]];
            }
            out[i] = (uint8_t)(sum / (unsigned)(b - a));
        }
    }
    if (s->mode == SSTV_R36) { /* separator: 1500 Hz before R-Y, 2300 Hz before B-Y */
        s->parity[n] = mean_hz(s, p0 + MS(100.5) * r, p0 + MS(104.0) * r) > 1900.0f ? 1 : 0;
    }
}

/* chroma of a Robot 36 line: own row, partner from the neighbour with the other parity */
static const uint8_t *r36_chroma(sstv_t *s, int n, int want)
{
    if (s->parity[n] == want) {
        return row(s, n, 1);
    }
    const int cand[2] = {n ^ 1, (n & 1) ? n + 1 : n - 1};
    for (int i = 0; i < 2; i++) {
        const int m = cand[i];
        if (m >= 0 && m < s->rendered && s->parity[m] == want) {
            return row(s, m, 1);
        }
    }
    return NULL;
}

static void compose_period(sstv_t *s, int n)
{
    const sstv_mode_info_t *mi = s->mi;
    const int w = mi->width;
    if (mi->nscans == 3 && mi->scan[0].ch == SSTV_CH_G) { /* Martin / Scottie: G B R */
        const uint8_t *g = row(s, n, 0), *b = row(s, n, 1), *r = row(s, n, 2);
        uint16_t *o = s->img + (size_t)n * w;
        for (int i = 0; i < w; i++) {
            o[i] = rgb565(r[i], g[i], b[i]);
        }
    } else if (s->mode == SSTV_R72) {
        const uint8_t *y = row(s, n, 0), *cr = row(s, n, 1), *cb = row(s, n, 2);
        uint16_t *o = s->img + (size_t)n * w;
        for (int i = 0; i < w; i++) {
            o[i] = ycc565(y[i], cr[i], cb[i]);
        }
    } else if (s->mode == SSTV_R36) {
        const uint8_t *y = row(s, n, 0);
        const uint8_t *cr = r36_chroma(s, n, 0), *cb = r36_chroma(s, n, 1);
        uint16_t *o = s->img + (size_t)n * w;
        for (int i = 0; i < w; i++) {
            o[i] = ycc565(y[i], cr ? cr[i] : 128, cb ? cb[i] : 128);
        }
    } else { /* PD: Y0 CR CB Y1 -> two lines */
        const uint8_t *y0 = row(s, n, 0), *cr = row(s, n, 1), *cb = row(s, n, 2), *y1 = row(s, n, 3);
        uint16_t *o0 = s->img + (size_t)(2 * n) * w, *o1 = o0 + w;
        for (int i = 0; i < w; i++) {
            o0[i] = ycc565(y0[i], cr[i], cb[i]);
            o1[i] = ycc565(y1[i], cr[i], cb[i]);
        }
    }
    const int lines = (s->mi->periods == s->mi->height) ? n + 1 : 2 * n + 2;
    if (lines > s->lines_done) {
        s->lines_done = lines;
    }
    s->st.update_seq++;
}

static void render_and_compose(sstv_t *s, int n)
{
    render_period(s, n);
    if (n + 1 > s->rendered) {
        s->rendered = n + 1;
    }
    compose_period(s, n);
    if (s->mode == SSTV_R36 && n > 0) {
        compose_period(s, n - 1); /* its chroma partner may have just arrived */
    }
}

/* ------------------------------------------------------------------ timing fit */

static void refit(sstv_t *s)
{
    for (int pass = 0; pass < 3; pass++) {
        double sn = 0, st = 0, snn = 0, snt = 0;
        int cnt = 0, nmin = MAX_PERIODS, nmax = -1;
        for (int n = 0; n < s->mi->periods; n++) {
            if (s->sync_t[n] < 0) {
                continue;
            }
            const double t = s->sync_t[n];
            sn += n;
            st += t;
            snn += (double)n * n;
            snt += n * t;
            cnt++;
            nmin = n < nmin ? n : nmin;
            nmax = n > nmax ? n : nmax;
        }
        s->nsync = cnt;
        if (cnt == 0) {
            return;
        }
        double A, B = s->B0;
        if (cnt >= 3 && nmax - nmin >= 4) {
            const double den = cnt * snn - sn * sn;
            B = (cnt * snt - sn * st) / den;
            if (fabs(B / s->B0 - 1.0) > 0.015) {
                B = s->B0;
            }
        }
        A = (st - B * sn) / cnt;
        s->A = A;
        s->B = B;
        /* drop the worst outlier (> 3 ms) and fit again */
        int worst = -1;
        double wres = MS(3.0);
        for (int n = 0; n < s->mi->periods && cnt > 4; n++) {
            if (s->sync_t[n] >= 0) {
                const double res = fabs(s->sync_t[n] - (A + B * n));
                if (res > wres) {
                    wres = res;
                    worst = n;
                }
            }
        }
        if (worst < 0) {
            return;
        }
        s->sync_t[worst] = -1;
    }
}

static void on_sync(sstv_t *s, double t)
{
    if (!s->have_phase) { /* manual start: first sync defines period 0 */
        s->A = t;
        s->have_phase = true;
    }
    const int n = (int)lround((t - s->A) / s->B);
    if (n < 0 || n >= s->mi->periods) {
        return;
    }
    const double res = t - (s->A + s->B * n);
    const double tol = s->nsync < 4 ? fmin(0.08 * s->B0, MS(30.0)) : MS(5.0);
    if (fabs(res) > tol) {
        return;
    }
    if (s->sync_t[n] >= 0 && fabs(s->sync_t[n] - (s->A + s->B * n)) <= fabs(res)) {
        return;
    }
    s->sync_t[n] = (float)t;
    s->last_sync_n = n > s->last_sync_n ? n : s->last_sync_n;
    refit(s);
}

/* ------------------------------------------------------------------ image start / end */

static void finish(sstv_t *s)
{
    if (s->state != SSTV_RECEIVING) {
        return;
    }
    refit(s);
    for (int n = 0; n < s->rendered; n++) {
        render_period(s, n);
    }
    for (int n = 0; n < s->rendered; n++) {
        compose_period(s, n);
    }
    s->state = SSTV_IDLE;
    if (s->rendered > 0) {
        s->st.images_done++;
    }
}

static void start_image(sstv_t *s, sstv_mode_t mode, bool manual, size_t backfill)
{
    finish(s);
    s->mode = mode;
    s->mi = &k_modes[mode];
    s->manual = manual;
    s->have_phase = !manual;
    s->B0 = s->B = MS(s->mi->period_ms);
    s->A = MS(s->mi->first_sync_ms + s->mi->sync_off_ms);
    for (int n = 0; n < MAX_PERIODS; n++) {
        s->sync_t[n] = -1;
        s->parity[n] = 0;
    }
    s->nsync = 0;
    s->last_sync_n = 0;
    s->rendered = 0;
    s->lines_done = 0;
    s->in_low = false;
    /* track starts `backfill` samples in the past */
    if (backfill > PRE) {
        backfill = PRE;
    }
    if (backfill > s->ns) {
        backfill = (size_t)s->ns;
    }
    for (size_t i = 0; i < backfill; i++) {
        s->track[i] = s->pre[(s->ns - backfill + i) % PRE];
    }
    s->tn = backfill;
    const size_t px = (size_t)s->mi->width * s->mi->height;
    for (size_t i = 0; i < px; i++) {
        s->img[i] = 0x1082; /* dark grey */
    }
    s->state = SSTV_RECEIVING;
    s->st.image_seq++;
    s->st.update_seq++;
}

/* ------------------------------------------------------------------ VIS */

static float bin_mean(const sstv_t *s, uint64_t b0, uint64_t b1)
{
    float sum = 0;
    for (uint64_t b = b0; b < b1; b++) {
        sum += s->bins[b % NBINS];
    }
    return sum / (float)(b1 - b0);
}

static void vis_check(sstv_t *s)
{
    const uint64_t E = s->nbins;
    if (s->cand) {
        s->cand_age++;
    }
    if (E >= 520) {
        const uint64_t S = E - 300;
        const float start = bin_mean(s, S + 5, S + 25), stop = bin_mean(s, S + 275, S + 295);
        bool ok = fabsf(start - 1200.0f) < 70.0f && fabsf(stop - 1200.0f) < 70.0f;
        int lead = 0;
        for (uint64_t b = S - 200; ok && b < S; b++) {
            lead += fabsf(s->bins[b % NBINS] - 1900.0f) < 150.0f;
        }
        ok = ok && lead >= 160;
        float err = fabsf(start - 1200.0f) + fabsf(stop - 1200.0f);
        unsigned v = 0, ones = 0;
        for (int k = 0; ok && k < 8; k++) {
            const float m = bin_mean(s, S + 35 + 30 * (uint64_t)k, S + 55 + 30 * (uint64_t)k);
            if (m < 1030.0f || m > 1370.0f || fabsf(m - 1200.0f) < 35.0f) {
                ok = false;
                break;
            }
            const unsigned bit = m < 1200.0f;
            v |= bit << k;
            ones += bit;
            err += fminf(fabsf(m - 1100.0f), fabsf(m - 1300.0f));
        }
        int mode = -1;
        if (ok && (ones & 1) == 0) {
            for (int m = 0; m < SSTV_MODE_COUNT; m++) {
                if (k_modes[m].vis == (v & 0x7F)) {
                    mode = m;
                }
            }
        }
        if (mode >= 0 && (!s->cand || err < s->cand_err)) {
            s->cand = true;
            s->cand_mode = mode;
            s->cand_end = E;
            s->cand_err = err;
            s->cand_age = 0;
        }
    }
    if (s->cand && s->cand_age >= 10) {
        s->cand = false;
        const size_t back = (size_t)(s->ns - s->cand_end * BIN);
        start_image(s, (sstv_mode_t)s->cand_mode, false, back);
    }
}

/* ------------------------------------------------------------------ per sample */

static void sample(sstv_t *s, float f)
{
    const uint8_t q = (uint8_t)(f <= F_LO ? 0 : f >= F_LO + F_SPAN ? 255 : (f - F_LO) * (255.0f / F_SPAN));
    s->pre[s->ns % PRE] = q;
    s->ns++;

    /* 1 ms moving average for sync detection */
    s->favg_sum += f - s->favg_buf[s->favg_pos];
    s->favg_buf[s->favg_pos] = f;
    s->favg_pos = (s->favg_pos + 1) % BIN;
    const float favg = s->favg_sum / BIN;

    if (s->state == SSTV_RECEIVING) {
        if (s->tn < s->track_cap) {
            s->track[s->tn++] = q;
        }
        const bool low = favg < SYNC_HZ && favg > 900.0f;
        const long here = (long)s->tn - BIN / 2;
        if (low && !s->in_low) {
            s->in_low = true;
            s->low_start = here;
        } else if (!low && s->in_low) {
            s->in_low = false;
            const double len = (double)(here - s->low_start);
            const double want = MS(s->mi->sync_ms);
            if (len >= 0.6 * want && len <= 1.8 * want) {
                on_sync(s, (double)s->low_start);
            }
        }
        /* render periods whose samples are complete */
        while (s->have_phase && s->rendered < s->mi->periods &&
               (double)s->tn > period_end(s, s->rendered) + 24.0) {
            render_and_compose(s, s->rendered);
        }
        if (s->rendered >= s->mi->periods || s->tn >= s->track_cap) {
            finish(s);
        } else if (s->have_phase && s->rendered - s->last_sync_n > LOST_PERIODS) {
            finish(s); /* signal gone */
        }
    }

    s->bin_acc += f;
    if (++s->bin_cnt == BIN) {
        s->bins[s->nbins % NBINS] = s->bin_acc / BIN;
        s->nbins++;
        s->st.tone_hz = s->bin_acc / BIN;
        s->bin_acc = 0;
        s->bin_cnt = 0;
        vis_check(s);
    }
}

void sstv_process(sstv_t *s, const float *x, size_t n)
{
    cf32_t *mix = s->mix, *filt = s->filt;
    while (n > 0) {
        const int m = n > CHUNK ? CHUNK : (int)n;
        float pw = 0;
        for (int i = 0; i < m; i++) {
            const float v = x[i];
            pw += v * v;
            mix[i].re = v * s->ph_re;
            mix[i].im = -v * s->ph_im;
            const float re = s->ph_re * s->rot_re - s->ph_im * s->rot_im;
            s->ph_im = s->ph_re * s->rot_im + s->ph_im * s->rot_re;
            s->ph_re = re;
        }
        if (++s->renorm >= 64) {
            const float g = 1.0f / sqrtf(s->ph_re * s->ph_re + s->ph_im * s->ph_im);
            s->ph_re *= g;
            s->ph_im *= g;
            s->renorm = 0;
        }
        s->level = 0.9f * s->level + 0.1f * (pw / (float)m);
        const int k = cfir_run(&s->lpf, mix, m, filt);
        for (int i = 0; i < k; i++) {
            const cf32_t z = filt[i];
            const float dre = z.re * s->prev.re + z.im * s->prev.im;
            const float dim = z.im * s->prev.re - z.re * s->prev.im;
            s->prev = z;
            float f = 1900.0f + fast_atan2f(dim, dre) * (FS / DSP_TWO_PI);
            if (z.re * z.re + z.im * z.im < 1e-9f) {
                f = 0; /* silence */
            }
            sample(s, f);
        }
        x += m;
        n -= (size_t)m;
    }
    s->st.level_dbfs = 10.0f * log10f(s->level + 1e-12f);
}

/* ------------------------------------------------------------------ API */

sstv_t *sstv_create(void)
{
    sstv_t *s = dsp_alloc(sizeof(*s));
    if (!s) {
        return NULL;
    }
    memset(s, 0, sizeof(*s));
    size_t rows = 0;
    for (int m = 0; m < SSTV_MODE_COUNT; m++) {
        const size_t r = (size_t)k_modes[m].periods * k_modes[m].nscans * k_modes[m].width;
        rows = r > rows ? r : rows;
    }
    s->track_cap = (size_t)TRACK_SECONDS * FS;
    s->track = dsp_alloc(s->track_cap);
    s->rows = dsp_alloc(rows);
    s->img = dsp_alloc((size_t)MAX_W * MAX_H * 2);
    if (!s->track || !s->rows || !s->img ||
        !cfir_init(&s->lpf, LPF_TAPS, 1300.0f, FS, 1, WIN_HAMMING, CHUNK)) {
        sstv_destroy(s);
        return NULL;
    }
    s->ph_re = 1.0f;
    s->rot_re = cosf(DSP_TWO_PI * 1900.0f / FS);
    s->rot_im = sinf(DSP_TWO_PI * 1900.0f / FS);
    for (int q = 0; q < 256; q++) {
        const float f = F_LO + q * (F_SPAN / 255.0f);
        s->hz_lut[q] = f;
        const float l = (f - 1500.0f) * (255.0f / 800.0f);
        s->lum_lut[q] = (uint8_t)(l < 0 ? 0 : l > 255 ? 255 : lroundf(l));
    }
    s->mode = SSTV_M1;
    s->mi = &k_modes[SSTV_M1];
    s->B0 = s->B = MS(s->mi->period_ms);
    return s;
}

void sstv_destroy(sstv_t *s)
{
    if (s) {
        free(s->track);
        free(s->rows);
        free(s->img);
        cfir_free(&s->lpf);
        free(s);
    }
}

void sstv_start_manual(sstv_t *s, sstv_mode_t mode)
{
    if ((unsigned)mode < SSTV_MODE_COUNT) {
        start_image(s, mode, true, 0);
    }
}

void sstv_stop(sstv_t *s)
{
    finish(s);
}

void sstv_get_status(const sstv_t *s, sstv_status_t *st)
{
    *st = s->st;
    st->state = s->state;
    st->mode = s->mode;
    st->manual = s->manual;
    st->have_image = s->st.image_seq > 0;
    st->width = s->mi->width;
    st->height = s->mi->height;
    st->lines_done = s->lines_done;
    st->lines_total = s->mi->height;
    st->slant_ppm = (float)((s->B / s->B0 - 1.0) * 1e6);
    st->syncs = s->nsync;
    if (s->st.level_dbfs < -70.0f) {
        st->tone_hz = 0;
    }
}

const uint16_t *sstv_image(const sstv_t *s, int *width, int *height)
{
    *width = s->mi->width;
    *height = s->mi->height;
    return s->img;
}
