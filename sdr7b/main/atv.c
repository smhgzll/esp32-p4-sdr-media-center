/*
 * Analog TV decoder core (see atv.h). Monochrome AM/VSB, any atv_standard_t.
 *
 * Design notes
 *  - The per-sample path is integer only. The ESP32-P4 core is in order:
 *    chains of dependent float operations (convert, multiply-add, sqrt)
 *    stall for several cycles each, integer operations do not. Magnitude:
 *    squares from 256-entry tables (the DC offset is folded in), square
 *    root from a 1024-entry table. Amplitudes are "AU": |z| x 64 in
 *    half-LSB units, so full scale (128 counts) = 16384 AU; the ring buffer
 *    holds uint16 AU.
 *  - Line and field work (levels, PLL, timing) is float but runs only
 *    ~15.6k times/s; pixel resampling is 16.16 fixed point.
 *  - Sync domain: the slicer always works on a signal where sync is the
 *    maximum ("sync high"): the envelope for negative modulation, or
 *    (peak - envelope) for positive modulation. The picture path uses the
 *    same domain, so luminance = (blank - v) / (blank - white).
 *  - Levels: before line lock the slicing level is a fixed fraction of the
 *    tracked peak (blanking is ~75 % of the sync tip in negative AM). Once
 *    locked, sync tip and back porch are measured on every line and the
 *    slicer sits at sync_level_pct between them (adaptive, follows fading).
 *    White is derived from the sync amplitude with the composite video/sync
 *    ratio (700/300 mV), so contrast does not depend on picture content.
 *  - Coherent mode: an NCO at the picture carrier, phase-locked once per
 *    line to the sync tips (pure carrier there). Real part = synchronous AM
 *    detection. The slicer still uses the envelope. Costs float work per
 *    sample (much more CPU than envelope mode).
 *  - Carrier frequency: the phase step z[n] conj(z[n-1]) summed over sync
 *    tips (unmodulated carrier) - cheap, works in both modes; used for AFC.
 */
#include "atv.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "dsp_util.h"

#define LEVEL_ALPHA   0.03f
#define LV_MIN_LINES  8
#define MA_MAX        32
#define AU_FS         16384.0f   /* AU per full scale */
#define CHUNK         256        /* samples per two-pass chunk (aligned to absolute positions) */

uint32_t (*atv_cycle_counter)(void);
uint64_t atv_prof_p1, atv_prof_p2, atv_prof_ticks, atv_prof_pulses;

/* sqrt(n) * 64 for n < 1024 */
static uint16_t s_isq[1024];
/* cos, Q14, 1024 steps per turn (sin = cos 256 steps back) */
static int16_t s_cos[1024];
static bool s_isq_ready;

struct atv {
    atv_config_t cfg;
    const atv_standard_t *std;
    atv_sync_t sync;
    atv_field_cb_t cb;
    void *ctx;

    uint16_t *ring;     /* picture domain, AU */
    uint16_t *ering;    /* sync domain (== ring unless coherent) */
    uint32_t ring_len, mask;
    uint32_t pos;

    float fs_us, spl_nom;
    bool negative;
    float blank_frac;   /* blanking / sync tip before lock (sync-high domain) */
    float ratio;        /* (blank - white) / (sync tip - blank) */

    /* DC offset (half LSB), folded into the square tables */
    int32_t di, dq;
    float dc_fi, dc_fq;
    uint32_t dc_n;
    int32_t dc_si, dc_sq;
    int32_t sqi[256], sqq[256];

    int32_t kpos, emax; /* positive modulation: peak raw envelope (AU) */

    /* slicer on the sum of 3 samples */
    int32_t h1, h2, s1, s2;
    bool in_sync;
    atv_time_t lead;
    float thr, hy;      /* AU */
    int32_t thr3_hi, thr3_lo;

    /* peak tracker: running sum of ma_len samples, max per line window */
    int32_t etail[MA_MAX];  /* last samples of the previous chunk */
    int32_t ebuf[MA_MAX + CHUNK];   /* history + current chunk (sync domain) */
    int ma_len;
    int32_t ma, wmax;
    int win_cnt, win_len;
    float tip_pre;
    /* acquisition: if line sync does not lock, step the slicing level
     * (the peak estimate of a weak, noisy signal is biased) */
    float acq_scale;
    int acq_idx, acq_lines;
    uint32_t acq_h0;

    /* noise reduction at render time: horizontal binomial kernel, level 3
     * adds a frame-recursive (temporal) filter */
    int nr;
    uint8_t *lbuf;      /* luminance of the active samples of one line */
    int lbuf_len;
    bool render;        /* this field is drawn (latched from render_req at the field start) */
    bool render_req;

    /* interference cancellers */
    struct {
        bool on;
        uint32_t ph, dph;   /* phase / step, 2^32 per turn */
        int32_t er, ei;     /* down-mixed tone estimate, Q8 half-LSB */
        float ang;
        int dec;            /* estimate every dec-th sample (see atv_set_notch_slot) */
    } nt[ATV_NOTCH_MAX];
    bool notch;             /* any slot on */
    int16_t cbuf[2 * CHUNK + 2];   /* cleaned IQ of the chunk, [0..1] = last of the previous */

    /* coherent detector */
    float nc, ns, rc, rs, w;
    float coh_re, coh_im;

    /* carrier frequency measurement */
    uint8_t pi8, pq8;
    float cf_re, cf_im;
    uint32_t cf_cnt;
    float carrier_hz;
    bool carrier_valid;

    /* measured levels (AU) */
    int lv_lines;
    bool lv_valid;
    float tip_s, blank_s;          /* sync domain */
    float tip_p, blank_p, nvar;    /* picture domain */
    float lv_tip0, lv_tip1, lv_bp0, lv_bp1; /* nominal offsets from 0H, samples */
    float hl_skip, hl_win;                  /* half-line integrator window */

    /* output */
    uint8_t *fbuf;      /* external field buffer (zero-copy mode) or NULL */
    const uint8_t *fprev; /* temporal NR reference for fbuf (same parity, previous field) */
    uint8_t *work;
    int W, H;
    int row_off;
    float px_start, px_step;
    uint32_t field_seq, frames, fields, resets;
    uint32_t samples;
    /* pulses shorter / longer than any sync pulse never reach atv_sync */
    float pulse_min, pulse_max;
    uint32_t pulses_handled;
    uint64_t cyc_lines, cyc_fields;
};

const char *atv_demod_name(atv_demod_t d)
{
    return d == ATV_DEMOD_COHERENT ? "coherent" : "envelope";
}

void atv_config_default(atv_config_t *c)
{
    memset(c, 0, sizeof(*c));
    c->sample_rate = 2400000;
    c->std = ATV_STD_PAL_BG;
    c->carrier_offset_hz = -300000;
    c->demod = ATV_DEMOD_ENVELOPE;
    c->polarity = ATV_POL_AUTO;
    c->noise_reduction = 0;
    c->sync_level_pct = 50;
    c->sync_auto = true;
    c->pll = ATV_PLL_NORMAL;
    c->h_offset_us = 0.0f;
    c->v_offset_lines = 0;
    c->out_width = 192;
    c->dc_block = true;
}

/* ------------------------------------------------------------------ helpers */

/* The per-sample state and the ring buffer are touched 2.4 million times a
 * second: tightly coupled / main internal RAM when there is room. */
static void *alloc_fast(size_t bytes)
{
    return dsp_alloc_fast(bytes);
}

static inline uint32_t isqrt_au(uint32_t m2)
{
    if (m2 < 1024u) {
        return s_isq[m2];
    }
    if (m2 < 4096u) {
        return (uint32_t)s_isq[m2 >> 2] << 1;
    }
    if (m2 < 16384u) {
        return (uint32_t)s_isq[m2 >> 4] << 2;
    }
    if (m2 < 65536u) {
        return (uint32_t)s_isq[m2 >> 6] << 3;
    }
    return (uint32_t)s_isq[m2 >> 8] << 4; /* m2 < 2^18 */
}

static void build_sq(atv_t *a)
{
    for (int x = 0; x < 256; x++) {
        const int32_t ci = 2 * x - 255 - a->di, cq = 2 * x - 255 - a->dq;
        a->sqi[x] = ci * ci;
        a->sqq[x] = cq * cq;
    }
}

static ATV_HOT void update_threshold(atv_t *a)
{
    const float L = a->cfg.sync_level_pct / 100.0f;
    float tip, blank;
    if (a->cfg.sync_auto && a->lv_valid) {
        tip = a->tip_s;
        blank = a->blank_s;
    } else {
        tip = a->tip_pre * a->acq_scale;
        blank = tip * a->blank_frac;
    }
    float h = tip - blank;
    if (h < 1.0f) {
        h = 1.0f;
    }
    a->thr = tip - L * h;
    /* wider hysteresis before lock: noise must not chatter the slicer */
    a->hy = (a->lv_valid ? 0.12f : 0.25f) * h;
    a->thr3_hi = (int32_t)(3.0f * (a->thr + a->hy));
    a->thr3_lo = (int32_t)(3.0f * (a->thr - a->hy));
}

static ATV_HOT float ring_mean(const uint16_t *r, uint32_t mask, uint32_t i0, int cnt, float *var)
{
    int32_t s = 0;
    int64_t s2 = 0;
    for (int k = 0; k < cnt; k++) {
        const int32_t v = r[(i0 + (uint32_t)k) & mask];
        s += v;
        s2 += v * v;
    }
    const float m = (float)s / (float)cnt;
    if (var) {
        const float v = (float)s2 / (float)cnt - m * m;
        *var = v > 0.0f ? v : 0.0f;
    }
    return m;
}

static ATV_HOT uint32_t at(atv_time_t t, float off)
{
    return t.n + (uint32_t)atv_roundi(t.f + off);
}

/* ------------------------------------------------------------------ callbacks */

static void on_line_work(atv_t *a, const atv_line_t *ln);

static ATV_HOT void on_line(void *ctx, const atv_line_t *ln)
{
    atv_t *a = ctx;
    if (atv_cycle_counter) {
        const uint32_t c0 = atv_cycle_counter();
        on_line_work(a, ln);
        a->cyc_lines += atv_cycle_counter() - c0;
    } else {
        on_line_work(a, ln);
    }
}

static ATV_HOT void on_line_work(atv_t *a, const atv_line_t *ln)
{
    const float sc = ln->spl / a->spl_nom;

    /* coherent detector: phase of the carrier during this line's sync tip */
    if (a->cfg.demod == ATV_DEMOD_COHERENT) {
        if (ln->matched && a->coh_re * a->coh_re + a->coh_im * a->coh_im > 1e-12f) {
            const float th = fast_atan2f(a->coh_im, a->coh_re);
            const float p = 0.25f * th;
            const float c = cosf(p), s = sinf(p);
            const float nc = a->nc * c - a->ns * s;
            a->ns = a->ns * c + a->nc * s;
            a->nc = nc;
            a->w += 0.02f * th / ln->spl;
            a->rc = cosf(a->w);
            a->rs = sinf(a->w);
        }
        const float g = 1.5f - 0.5f * (a->nc * a->nc + a->ns * a->ns);
        a->nc *= g;
        a->ns *= g;
        a->coh_re = a->coh_im = 0.0f;
    }

    /* levels: sync tip and back porch of lines with a normal sync */
    if (ln->hsync && a->sync.locked) {
        const int ntip = (int)fmaxf(1.0f, (a->lv_tip1 - a->lv_tip0) * sc);
        const int nbp = (int)fmaxf(1.0f, (a->lv_bp1 - a->lv_bp0) * sc);
        const uint32_t it = at(ln->t0, a->lv_tip0 * sc), ib = at(ln->t0, a->lv_bp0 * sc);
        float var;
        const float tp = ring_mean(a->ring, a->mask, it, ntip, NULL);
        const float bp = ring_mean(a->ring, a->mask, ib, nbp, &var);
        float ts = tp, bs = bp;
        if (a->ering != a->ring) {
            ts = ring_mean(a->ering, a->mask, it, ntip, NULL);
            bs = ring_mean(a->ering, a->mask, ib, nbp, NULL);
        }
        if (a->lv_lines == 0) {
            a->tip_p = tp;
            a->blank_p = bp;
            a->tip_s = ts;
            a->blank_s = bs;
            a->nvar = var;
        } else {
            a->tip_p += LEVEL_ALPHA * (tp - a->tip_p);
            a->blank_p += LEVEL_ALPHA * (bp - a->blank_p);
            a->tip_s += LEVEL_ALPHA * (ts - a->tip_s);
            a->blank_s += LEVEL_ALPHA * (bs - a->blank_s);
            a->nvar += LEVEL_ALPHA * (var - a->nvar);
        }
        if (++a->lv_lines >= LV_MIN_LINES && a->tip_s > a->blank_s) {
            a->lv_valid = true;
        }
        if (a->cfg.sync_auto && a->lv_valid) {
            update_threshold(a);
        }
    } else if (!a->sync.locked && a->lv_valid) {
        a->lv_valid = false;
        a->lv_lines = 0;
        update_threshold(a);
    }

    /* vertical sync by integration: fraction of each half line at sync level
     * (robust when noise breaks the broad pulses into pieces) */
    const bool near_v = !atv_sync_v_locked(&a->sync) || ln->hl < 16 || ln->hl > a->sync.field_hl - 12;
    if (a->sync.locked && near_v && a->std->t.broad_us > 0.0f) {
        const uint16_t *er = a->ering;
        const int32_t thr = (int32_t)a->thr;
        const float half = 0.5f * ln->spl;
        const int n0 = (int)(a->hl_win * sc);
        for (int h = 0; h < 2; h++) {
            const uint32_t i0 = at(ln->t0, (float)h * half + a->hl_skip * sc);
            int cnt = 0;
#pragma GCC unroll 4
            for (int k = 0; k < n0; k++) {
                cnt += er[(i0 + (uint32_t)k) & a->mask] > thr;
            }
            atv_sync_halfline(&a->sync, atv_tadd(ln->t0, (float)h * half), cnt * 2 > n0);
        }
    }

    /* picture */
    const int row = a->std->t.interlaced ? ln->hl - a->row_off : (ln->hl >> 1) - a->row_off;
    if (!a->render || row < 0 || row >= a->H) {
        return;
    }
    float tip, blank;
    if (a->lv_valid) {
        tip = a->tip_p;
        blank = a->blank_p;
    } else {
        tip = a->tip_pre;
        blank = a->tip_pre * a->blank_frac;
    }
    float amp = (tip - blank) * a->ratio;
    if (amp < 16.0f) {
        amp = 16.0f;
    }
    /* luminance of every source sample of the active line, once:
     * y = (blank - v) * g, g in 4.12 fixed point; |blank - v| < 2^15 */
    const int32_t g12 = (int32_t)(255.0f * 4096.0f / amp);
    const int32_t bl = (int32_t)blank;
    uint8_t *dst;
    const uint8_t *pv;  /* temporal NR: the same row of the previous field of this parity */
    if (a->fbuf) {
        const size_t ro = (size_t)(a->std->t.interlaced ? row >> 1 : row) * a->W;
        dst = a->fbuf + ro;
        pv = a->fprev ? a->fprev + ro : dst;
    } else {
        dst = a->work + (size_t)row * a->W;
        pv = dst;
    }
    const uint32_t mask = a->mask, base = ln->t0.n;
    const float xf = ln->t0.f + a->px_start * sc;
    const float stepf = a->px_step * sc;
    const int i0 = (int)xf;
    int cnt = (int)(xf + stepf * (float)a->W) - i0 + 2;
    if (cnt > a->lbuf_len) {
        cnt = a->lbuf_len;
    }
    const uint16_t *r = a->ring;
    uint8_t *L = a->lbuf;
    if (a->nr == 0) {
        const uint32_t j0 = base + (uint32_t)i0;
#pragma GCC unroll 4
        for (int i = 0; i < cnt; i++) {
            int32_t y = ((bl - (int32_t)r[(j0 + (uint32_t)i) & mask]) * g12) >> 12;
            y = y < 0 ? 0 : y;
            L[i] = (uint8_t)(y > 255 ? 255 : y);
        }
    }
    for (int i = 0; a->nr != 0 && i < cnt; i++) {
        const uint32_t j = base + (uint32_t)(i0 + i);
        int32_t v;
        if (a->nr == 1) {
            v = (int32_t)((r[(j - 1) & mask] + 2u * r[j & mask] + r[(j + 1) & mask]) >> 2);
        } else {
            v = (int32_t)((r[(j - 2) & mask] + 4u * r[(j - 1) & mask] + 6u * r[j & mask] + 4u * r[(j + 1) & mask] +
                           r[(j + 2) & mask]) >> 4);
        }
        int32_t y = ((bl - v) * g12) >> 12;
        if ((uint32_t)y > 255u) {
            y = y < 0 ? 0 : 255;
        }
        L[i] = (uint8_t)y;
    }
    if (a->cfg.sharpness > 0 && cnt > 2) {
        /* peaking: y + k/8 * (2y - left - right), k = 2, 4, 6 */
        const int32_t kk = 2 * (a->cfg.sharpness > 3 ? 3 : a->cfg.sharpness);
        int32_t prev = L[0], cur = L[0];
        for (int i = 0; i < cnt - 1; i++) {
            const int32_t next = L[i + 1];
            int32_t y = cur + ((kk * (2 * cur - prev - next)) >> 3);
            y = y < 0 ? 0 : y > 255 ? 255 : y;
            prev = cur;
            cur = next;
            L[i] = (uint8_t)y;
        }
    }
    L[cnt] = L[cnt - 1];
    /* resample to W pixels, 16.16 fixed point */
    uint32_t x = (uint32_t)((xf - (float)i0) * 65536.0f);
    const uint32_t dx = (uint32_t)(stepf * 65536.0f);
    if (a->nr >= 3) {
        for (int k = 0; k < a->W; k++, x += dx) {
            const uint32_t xi = x >> 16, f = (x >> 8) & 0xFFu;
            const int32_t y = L[xi] + ((((int32_t)L[xi + 1] - (int32_t)L[xi]) * (int32_t)f) >> 8);
            dst[k] = (uint8_t)((y + pv[k] + 1) >> 1); /* temporal: average with the previous frame */
        }
    } else {
#pragma GCC unroll 4
        for (int k = 0; k < a->W; k++) {
            const uint32_t xi = x >> 16, f = (x >> 8) & 0xFFu;
            const int32_t l0 = L[xi], l1 = L[xi + 1];
            dst[k] = (uint8_t)(l0 + (((l1 - l0) * (int32_t)f) >> 8));
            x += dx;
        }
    }
}

static void on_field_work(atv_t *a, int parity, bool real_vsync);

static void on_field(void *ctx, int parity, bool real_vsync)
{
    atv_t *a = ctx;
    if (atv_cycle_counter) {
        const uint32_t c0 = atv_cycle_counter();
        on_field_work(a, parity, real_vsync);
        a->cyc_fields += atv_cycle_counter() - c0;
    } else {
        on_field_work(a, parity, real_vsync);
    }
}

static void on_field_work(atv_t *a, int parity, bool real_vsync)
{
    /* carrier frequency from the sync-tip phase steps of this field */
    if (a->cf_cnt > 200 && a->cf_re * a->cf_re + a->cf_im * a->cf_im > 0.0f) {
        a->carrier_hz = atan2f(a->cf_im, a->cf_re) * (float)a->cfg.sample_rate / DSP_TWO_PI;
        a->carrier_valid = a->sync.locked;
        if (a->cfg.demod == ATV_DEMOD_COHERENT && a->carrier_valid) {
            const float wm = DSP_TWO_PI * a->carrier_hz / (float)a->cfg.sample_rate;
            if (fabsf(wm - a->w) > DSP_TWO_PI * 1500.0f / (float)a->cfg.sample_rate) {
                a->w = wm; /* re-acquire: let the per-line loop pull in the phase */
                a->rc = cosf(a->w);
                a->rs = sinf(a->w);
            }
        }
    } else {
        a->carrier_valid = false;
    }
    a->cf_re = a->cf_im = 0.0f;
    a->cf_cnt = 0;

    a->fields++;
    if (!a->std->t.interlaced || parity == 1) {
        a->frames++;
    }
    if (a->cb) {
        const atv_field_t f = {
            .frame = a->fbuf ? a->fbuf : a->work, .w = a->W, .h = a->H, .field_buf = a->fbuf != NULL, .parity = parity,
            .interlaced = a->std->t.interlaced, .real_vsync = real_vsync, .rendered = a->render,
            .seq = ++a->field_seq,
        };
        a->cb(a->ctx, &f);
    }
    /* the next field is drawn completely or not at all: a render change in the
     * middle of a field would leave rows of an older picture in its buffer */
    a->render = a->render_req;
}

/* ------------------------------------------------------------------ setup */

static void apply_config(atv_t *a)
{
    const atv_standard_t *sd = a->std;
    const atv_timing_t *t = &sd->t;
    a->fs_us = (float)a->cfg.sample_rate / 1e6f;
    a->spl_nom = t->line_us * a->fs_us;

    a->negative = a->cfg.polarity == ATV_POL_AUTO ? sd->rf.negative : a->cfg.polarity == ATV_POL_NEGATIVE;
    /* levels in the sync-high domain; sync tip = 1 */
    a->blank_frac = a->negative ? sd->rf.blank_level : 1.0f - sd->rf.blank_level;
    a->ratio = sd->rf.vs_ratio > 0.5f ? sd->rf.vs_ratio : 2.333f;

    a->nr = a->cfg.noise_reduction < 0 ? 0 : a->cfg.noise_reduction > 3 ? 3 : a->cfg.noise_reduction;

    a->ma_len = (int)lroundf(0.6f * t->hsync_us * a->fs_us);
    a->ma_len = a->ma_len < 1 ? 1 : a->ma_len > MA_MAX ? MA_MAX : a->ma_len;
    a->win_len = (int)lroundf(a->spl_nom);

    const float hs = t->hsync_us * a->fs_us;
    a->lv_tip0 = 0.25f * hs;
    a->lv_tip1 = 0.75f * hs;
    a->lv_bp0 = hs + 1.0f * a->fs_us;
    a->lv_bp1 = (t->active_start_us - 0.5f) * a->fs_us;
    if (a->lv_bp1 < a->lv_bp0 + 1.0f) {
        a->lv_bp1 = a->lv_bp0 + 1.0f;
    }

    /* skip the equalising-pulse width, stop before the broad pulse's gap */
    a->hl_skip = (t->eq_us > 0.0f ? t->eq_us + 0.6f : t->hsync_us + 0.6f) * a->fs_us;
    a->hl_win = (0.5f * t->line_us - t->hsync_us - (a->hl_skip / a->fs_us)) * a->fs_us;
    if (a->hl_win < 4.0f) {
        a->hl_win = 4.0f;
    }

    float hoff = a->cfg.h_offset_us;
    if (hoff < -t->active_start_us + 0.5f) {
        hoff = -t->active_start_us + 0.5f;
    }
    a->px_start = (t->active_start_us + hoff) * a->fs_us;
    a->px_step = t->active_us * a->fs_us / (float)a->W;
    const int vo = a->cfg.v_offset_lines;
    a->row_off = t->interlaced ? 2 * (t->first_active_f1 - t->vsync_line_f1) + vo
                               : (t->first_active_f1 - t->vsync_line_f1) + vo;

    a->w = DSP_TWO_PI * (float)a->cfg.carrier_offset_hz / (float)a->cfg.sample_rate;
    a->rc = cosf(a->w);
    a->rs = sinf(a->w);
    a->nc = 1.0f;
    a->ns = 0.0f;

    atv_sync_init(&a->sync, (float)a->cfg.sample_rate, t, a->cfg.pll, on_line, on_field, a);
    a->pulse_min = a->sync.eq_min;
    a->pulse_max = t->broad_us > 0.0f ? a->sync.broad_max : a->sync.hs_max;
}

static void reset_state(atv_t *a)
{
    a->h1 = a->h2 = a->s1 = a->s2 = 0;
    a->in_sync = false;
    a->wmax = 0;
    a->ma = 0;
    memset(a->etail, 0, sizeof(a->etail));
    a->win_cnt = a->win_len;
    a->tip_pre = 0.0f;
    a->acq_scale = 1.0f;
    a->acq_idx = 0;
    a->acq_lines = 0;
    a->acq_h0 = 0;
    a->kpos = 0;
    a->emax = 0;
    a->dc_n = 0;
    a->dc_si = a->dc_sq = 0;
    a->coh_re = a->coh_im = 0.0f;
    a->cf_re = a->cf_im = 0.0f;
    a->cf_cnt = 0;
    a->carrier_valid = false;
    a->lv_lines = 0;
    a->lv_valid = false;
    a->thr = 1e9f; /* no pulses until the first peak estimate */
    a->hy = 0.0f;
    a->thr3_hi = a->thr3_lo = 0x7FFFFFFF;
    atv_sync_reset(&a->sync, a->pos);
}

static bool alloc_buffers(atv_t *a)
{
    const atv_timing_t *t = &a->std->t;
    int W = a->cfg.out_width;
    W = W < ATV_OUT_W_MIN ? ATV_OUT_W_MIN : W > ATV_OUT_W_MAX ? ATV_OUT_W_MAX : W;
    const int H = t->interlaced ? 2 * t->active_lines : t->active_lines;
    const float spl = t->line_us * (float)a->cfg.sample_rate / 1e6f;
    uint32_t len = 1024;
    while ((float)len < 4.0f * spl + CHUNK) {
        len <<= 1;
    }
    const bool two = a->cfg.demod == ATV_DEMOD_COHERENT;
    if (a->ring && a->ring_len == len && (a->ering != a->ring) == two && W == a->W && H == a->H) {
        return true;
    }
    free(a->ring);
    if (a->ering != a->ring) {
        free(a->ering);
    }
    free(a->work);
    free(a->lbuf);
    a->ring = alloc_fast(len * sizeof(uint16_t));
    a->lbuf = alloc_fast(len + 4);
    a->lbuf_len = (int)len;
    a->ering = two ? alloc_fast(len * sizeof(uint16_t)) : a->ring;
    a->work = dsp_alloc((size_t)W * H);
    if (!a->ring || !a->ering || !a->work || !a->lbuf) {
        free(a->lbuf);
        a->lbuf = NULL;
        free(a->ring);
        if (a->ering != a->ring) {
            free(a->ering);
        }
        free(a->work);
        a->ring = a->ering = NULL;
        a->work = NULL;
        return false;
    }
    a->ring_len = len;
    a->mask = len - 1;
    a->W = W;
    a->H = H;
    return true;
}

atv_t *atv_create(const atv_config_t *cfg, atv_field_cb_t cb, void *ctx)
{
    if (!s_isq_ready) {
        for (int n = 0; n < 1024; n++) {
            s_isq[n] = (uint16_t)lroundf(sqrtf((float)n) * 64.0f);
        }
        for (int n = 0; n < 1024; n++) {
            s_cos[n] = (int16_t)lroundf(cosf(6.2831853f * (float)n / 1024.0f) * 16383.0f);
        }
        s_isq_ready = true;
    }
    atv_t *a = alloc_fast(sizeof(*a));
    if (!a) {
        return NULL;
    }
    a->cb = cb;
    a->ctx = ctx;
    a->render = a->render_req = true;
    build_sq(a);
    if (!atv_configure(a, cfg)) {
        atv_destroy(a);
        return NULL;
    }
#ifdef ESP_PLATFORM
    printf("atv: state %p (%u B), ring %p, lbuf %p\n", (void *)a, (unsigned)sizeof(*a), (void *)a->ring, (void *)a->lbuf);
#endif
    return a;
}

void atv_destroy(atv_t *a)
{
    if (!a) {
        return;
    }
    if (a->ering != a->ring) {
        free(a->ering);
    }
    free(a->ring);
    free(a->work);
    free(a->lbuf);
    free(a);
}

bool atv_configure(atv_t *a, const atv_config_t *cfg)
{
    a->cfg = *cfg;
    if (a->cfg.sample_rate < 200000) {
        a->cfg.sample_rate = 200000;
    }
    if (a->cfg.sync_level_pct < 20 || a->cfg.sync_level_pct > 80) {
        a->cfg.sync_level_pct = 50;
    }
    a->std = atv_standard(a->cfg.std);
    if (!alloc_buffers(a)) {
        return false;
    }
    if (!a->cfg.dc_block) {
        a->di = a->dq = 0;
        a->dc_fi = a->dc_fq = 0.0f;
        build_sq(a);
    }
    apply_config(a);
    reset_state(a);
    return true;
}

const atv_config_t *atv_get_config(const atv_t *a)
{
    return &a->cfg;
}

void atv_reset(atv_t *a)
{
    a->resets++;
    reset_state(a);
}

void atv_set_field_buffer(atv_t *a, uint8_t *buf)
{
    a->fbuf = buf;
}

void atv_set_render(atv_t *a, bool on)
{
    a->render_req = on;
}

void atv_set_prev_field(atv_t *a, const uint8_t *buf)
{
    a->fprev = buf;
}

void atv_set_notch_slot(atv_t *a, int slot, bool on, float freq_hz)
{
    if (slot < 0 || slot >= ATV_NOTCH_MAX) {
        return;
    }
    a->nt[slot].dph = (uint32_t)(int32_t)lroundf(freq_hz / (float)a->cfg.sample_rate * 4294967296.0f);
    a->nt[slot].er = a->nt[slot].ei = 0;
    a->nt[slot].ang = 0.0f;
    a->nt[slot].on = on;
    /* The estimate runs on every dec-th sample (cheap), which folds
     * everything at multiples of fs/dec onto the tone. Pick dec so that the
     * picture carrier - by far the strongest component - folds at least
     * ~60 kHz away from the tone, where the chunk average rejects it (at a
     * fixed 1/8 a tone 583 kHz above the carrier saw it at 17 kHz). */
    {
        const float fs = (float)a->cfg.sample_rate;
        const float dc = freq_hz - (float)a->cfg.carrier_offset_hz;
        int best = 8;
        float best_d = -1.0f;
        for (int d = 8; d >= 3; d--) {
            const float fd = fs / (float)d;
            float al = fmodf(dc, fd);
            al = al < 0.0f ? al + fd : al;
            al = al > 0.5f * fd ? fd - al : al;
            if (al >= 60000.0f) {
                best = d;
                break;
            }
            if (al > best_d) {
                best_d = al;
                best = d;
            }
        }
        a->nt[slot].dec = best;
    }
    bool any = false;
    for (int i = 0; i < ATV_NOTCH_MAX; i++) {
        any = any || a->nt[i].on;
    }
    a->notch = any;
}

void atv_set_notch(atv_t *a, bool on, float freq_hz)
{
    atv_set_notch_slot(a, 0, on, freq_hz);
}

const uint8_t *atv_frame(const atv_t *a, int *w, int *h)
{
    if (w) {
        *w = a->W;
    }
    if (h) {
        *h = a->H;
    }
    return a->work;
}

/* ------------------------------------------------------------------ hot loop */

/* Fractional time of the threshold crossing, from the last three slicer sums
 * (s0 newest). The slicer sum is centred one sample back. */
static atv_time_t crossing(uint32_t pos, float thr3, int32_t s0, int32_t s1, int32_t s2, bool rising)
{
    float base = 2.0f, fr = 0.0f;
    const float f0 = (float)s0, f1 = (float)s1, f2 = (float)s2;
    if (rising) {
        if (f1 <= thr3) {
            base = 1.0f;
            fr = (thr3 - f1) / (f0 - f1);
        } else if (f2 <= thr3 && f1 > f2) {
            fr = (thr3 - f2) / (f1 - f2);
        }
    } else {
        if (f1 >= thr3) {
            base = 1.0f;
            fr = (f1 - thr3) / (f1 - f0);
        } else if (f2 >= thr3 && f2 > f1) {
            fr = (f2 - thr3) / (f2 - f1);
        }
    }
    const atv_time_t t = {pos - (uint32_t)base - 1u, fr};
    return t;
}

/* Per-sample work of the tone canceller, one or two tones (two = 0/1 is a
 * compile-time constant after inlining, so the one-tone loop stays lean).
 * Both estimates use the uncleaned sample: the other tone rotates many turns
 * per chunk in each tone's frame and averages out. */
static ATV_HOT __attribute__((always_inline)) inline void
pass1_notch_body(atv_t *a, const uint8_t *iq, int m, int32_t *e_out, uint32_t pos, int32_t *pdsi, int32_t *pdsq,
                 uint32_t *pph0, uint32_t dph0, int32_t er0, int32_t ei0, int32_t *acc0, uint32_t *pph1, uint32_t dph1,
                 int32_t er1, int32_t ei1, int32_t *acc1, const int two)
{
    uint16_t *const ring = a->ring;
    const uint32_t mask = a->mask;
    const int32_t oi = 255 + a->di, oq = 255 + a->dq;
    const int32_t ur0 = er0 >> 8, ui0 = ei0 >> 8, ur1 = er1 >> 8, ui1 = ei1 >> 8;
    uint32_t ph0 = *pph0, ph1 = two ? *pph1 : 0;
    int32_t ar0 = 0, ai0 = 0, ar1 = 0, ai1 = 0, dsi = 0, dsq = 0;
    const int d0 = acc0[2], d1 = two ? acc1[2] : 1;
    int k0c = 1, k1c = 1, n0 = 0, n1 = 0;
    for (int j = 0; j < m; j++, pos++) {
        const int32_t ib = iq[2 * j], qb = iq[2 * j + 1];
        dsi += ib;
        dsq += qb;
        const int32_t xi = 2 * ib - oi, xq = 2 * qb - oq;
        int32_t ci = xi, cq = xq;
        const uint32_t k0 = ph0 >> 22;
        const int32_t c0 = s_cos[k0], s0 = s_cos[(k0 - 256u) & 1023u];
        ph0 += dph0;
        ci -= (ur0 * c0 - ui0 * s0) >> 14;
        cq -= (ui0 * c0 + ur0 * s0) >> 14;
        int32_t c1 = 0, s1 = 0;
        if (two) {
            const uint32_t k1 = ph1 >> 22;
            c1 = s_cos[k1];
            s1 = s_cos[(k1 - 256u) & 1023u];
            ph1 += dph1;
            ci -= (ur1 * c1 - ui1 * s1) >> 14;
            cq -= (ui1 * c1 + ur1 * s1) >> 14;
        }
        /* estimates on every d-th sample (per tone, see atv_set_notch_slot) */
        if (--k0c == 0) {
            k0c = d0;
            n0++;
            ar0 += (xi * c0 + xq * s0) >> 14;
            ai0 += (xq * c0 - xi * s0) >> 14;
        }
        if (two && --k1c == 0) {
            k1c = d1;
            n1++;
            ar1 += (xi * c1 + xq * s1) >> 14;
            ai1 += (xq * c1 - xi * s1) >> 14;
        }
        a->cbuf[2 + 2 * j] = (int16_t)ci;
        a->cbuf[3 + 2 * j] = (int16_t)cq;
        uint32_t m2 = (uint32_t)(ci * ci + cq * cq);
        m2 = m2 > 262143u ? 262143u : m2;
        const uint32_t v = isqrt_au(m2);
        ring[pos & mask] = (uint16_t)v;
        e_out[j] = (int32_t)v;
    }
    *pph0 = ph0;
    acc0[0] = ar0;
    acc0[1] = ai0;
    acc0[3] = n0;
    if (two) {
        *pph1 = ph1;
        acc1[0] = ar1;
        acc1[1] = ai1;
        acc1[3] = n1;
    }
    *pdsi += dsi;
    *pdsq += dsq;
}

static ATV_HOT void pass1_notch(atv_t *a, const uint8_t *iq, int m, int32_t *e_out, uint32_t pos, int32_t *pdsi,
                                int32_t *pdsq, uint32_t *pph0, uint32_t dph0, int32_t er0, int32_t ei0, int32_t *acc0,
                                uint32_t *pph1, uint32_t dph1, int32_t er1, int32_t ei1, int32_t *acc1)
{
    if (pph1) {
        pass1_notch_body(a, iq, m, e_out, pos, pdsi, pdsq, pph0, dph0, er0, ei0, acc0, pph1, dph1, er1, ei1, acc1, 1);
    } else {
        pass1_notch_body(a, iq, m, e_out, pos, pdsi, pdsq, pph0, dph0, er0, ei0, acc0, NULL, 0, 0, 0, NULL, 0);
    }
}

/* Pass 1 of a chunk: magnitude (sync domain) into e[] and the ring buffers. */
static ATV_HOT void pass1(atv_t *a, const uint8_t *iq, int m, int32_t *e_out)
{
    uint16_t *const ring = a->ring;
    const uint32_t mask = a->mask;
    const int32_t *sqi = a->sqi, *sqq = a->sqq;
    uint32_t pos = a->pos;
    int32_t dsi = 0, dsq = 0;
    if (a->notch && a->negative && a->cfg.demod != ATV_DEMOD_COHERENT) {
        /* envelope with the tone canceller(s): x -= LPF(x e^-jt) e^jt per tone */
        int sl[ATV_NOTCH_MAX] = {0}, ns = 0;
        for (int t = 0; t < ATV_NOTCH_MAX; t++) {
            if (a->nt[t].on) {
                sl[ns++] = t;
            }
        }
        /* per tone: sum re, sum im, decimation (in), samples summed (out) */
        int32_t acc[ATV_NOTCH_MAX][4] = {{0}};
        for (int u = 0; u < ns; u++) {
            acc[u][2] = a->nt[sl[u]].dec;
        }
        if (ns == 1) {
            pass1_notch(a, iq, m, e_out, pos, &dsi, &dsq, &a->nt[sl[0]].ph, a->nt[sl[0]].dph, a->nt[sl[0]].er,
                        a->nt[sl[0]].ei, acc[0], NULL, 0, 0, 0, NULL);
        } else {
            pass1_notch(a, iq, m, e_out, pos, &dsi, &dsq, &a->nt[sl[0]].ph, a->nt[sl[0]].dph, a->nt[sl[0]].er,
                        a->nt[sl[0]].ei, acc[0], &a->nt[sl[1]].ph, a->nt[sl[1]].dph, a->nt[sl[1]].er,
                        a->nt[sl[1]].ei, acc[1]);
        }
        pos += (uint32_t)m;
        /* once per chunk and tone: mean of the decimated down-mixed samples.
         * Its rotation from chunk to chunk is the frequency error (pull-in up
         * to +-fs/(2*chunk) = 4.7 kHz); its LPF is the tone to subtract. */
        for (int u = 0; u < ns; u++) {
            __typeof__(&a->nt[0]) t = &a->nt[sl[u]];
            const int32_t accr = acc[u][0], acci = acc[u][1];
            const int nd = acc[u][3] > 0 ? (int)acc[u][3] : 1;
            const float mr = (float)accr / (float)nd, mi = (float)acci / (float)nd;
            if (mr * mr + mi * mi > 4.0f) {
                const float ang = atan2f(mi, mr);
                float d = ang - t->ang;
                d = d > 3.14159265f ? d - 6.2831853f : d < -3.14159265f ? d + 6.2831853f : d;
                t->ang = ang;
                t->dph += (uint32_t)(int32_t)(d * (0.5f * 4294967296.0f / 6.2831853f) / (float)m);
            }
            t->er += ((accr << 8) / nd - t->er) >> 2;
            t->ei += ((acci << 8) / nd - t->ei) >> 2;
        }
    } else if (a->negative && a->cfg.demod != ATV_DEMOD_COHERENT) {
        /* the common case: envelope, negative modulation */
        for (int j = 0; j < m; j++, pos++) {
            const uint32_t ib = iq[2 * j], qb = iq[2 * j + 1];
            dsi += (int32_t)ib;
            dsq += (int32_t)qb;
            const uint32_t v = isqrt_au((uint32_t)(sqi[ib] + sqq[qb]));
            ring[pos & mask] = (uint16_t)v;
            e_out[j] = (int32_t)v;
        }
    } else {
        const bool neg = a->negative, coh = a->cfg.demod == ATV_DEMOD_COHERENT;
        int32_t kpos = a->kpos, emax = a->emax;
        float nc = a->nc, ns = a->ns;
        const float rc = a->rc, rs = a->rs;
        for (int j = 0; j < m; j++, pos++) {
            const uint32_t ib = iq[2 * j], qb = iq[2 * j + 1];
            dsi += (int32_t)ib;
            dsq += (int32_t)qb;
            int32_t e = (int32_t)isqrt_au((uint32_t)(sqi[ib] + sqq[qb]));
            if (!neg) {
                if (e > emax) {
                    emax = e;
                }
                e = kpos > e ? kpos - e : 0;
            }
            int32_t pic = e;
            if (coh) {
                const float ci = (float)((int32_t)(2 * ib) - 255 - a->di), cq = (float)((int32_t)(2 * qb) - 255 - a->dq);
                const float zr = ci * nc + cq * ns;
                const float zi = cq * nc - ci * ns;
                const float t = nc * rc - ns * rs;
                ns = ns * rc + nc * rs;
                nc = t;
                pic = (int32_t)(zr * 64.0f);
                if (!neg) {
                    pic = kpos - pic;
                }
                pic = pic < 0 ? 0 : pic > 65535 ? 65535 : pic;
                a->ering[pos & mask] = (uint16_t)e;
                /* phase of the carrier during the sync tips (pass 2 decides
                 * what is a sync tip; use the previous chunk's slicer state) */
                if (e > (int32_t)a->thr) {
                    a->coh_re += zr;
                    a->coh_im += zi;
                }
            }
            ring[pos & mask] = (uint16_t)pic;
            e_out[j] = e;
        }
        a->emax = emax;
        a->nc = nc;
        a->ns = ns;
    }
    a->dc_si += dsi;
    a->dc_sq += dsq;
}

/* Crossing between slicer sums two samples apart (unlocked scan). */
static atv_time_t crossing2(uint32_t pos, float thr3, int32_t s0, int32_t s1, bool rising)
{
    const float f0 = (float)s0, f1 = (float)s1;
    float fr = 1.0f;
    if (rising ? (f1 <= thr3 && f0 > f1) : (f1 >= thr3 && f1 > f0)) {
        fr = rising ? (thr3 - f1) / (f0 - f1) : (f1 - thr3) / (f1 - f0);
    }
    return atv_tadd((atv_time_t){pos - 3u, 0.0f}, 2.0f * fr);
}

/* Pass 2 before line lock: every second sample (absolute even positions).
 * A sync pulse spans ~11 samples, so nothing is missed; edges are still
 * interpolated. Halves the cost of the phase where nothing can be gated. */
static ATV_HOT void scan_unlocked(atv_t *a, uint32_t m, const int32_t *ebuf)
{
    const int ma_len = a->ma_len;
    const float pmin = a->pulse_min, pmax = a->pulse_max;
    uint32_t pos = a->pos;
    uint32_t j = pos & 1u;
    pos += j;
    int32_t wmax = a->wmax, ma = a->ma, s1 = a->s1;
    int win_cnt = a->win_cnt;
    int32_t thr_hi = a->thr3_hi, thr_lo = a->thr3_lo;
    bool in_sync = a->in_sync;
    uint32_t deadline = a->sync.deadline;
    for (; j < m; j += 2, pos += 2) {
        const int32_t *eb = ebuf + MA_MAX + j;
        const int32_t sm = eb[0] + eb[-1] + eb[-2];
        ma += eb[0] + eb[-1] - eb[-ma_len] - eb[-ma_len - 1];
        if (ma > wmax) {
            wmax = ma;
        }
        if (!in_sync) {
            if (sm > thr_hi) {
                in_sync = true;
                a->lead = crossing2(pos, 3.0f * a->thr, sm, s1, true);
            }
        } else if (sm < thr_lo) {
            in_sync = false;
            const atv_time_t trail = crossing2(pos, 3.0f * a->thr, sm, s1, false);
            const float width = atv_tdiff(trail, a->lead);
            if (width >= pmin && width <= pmax) {
                a->pos = pos;
                atv_sync_pulse(&a->sync, a->lead, width, pos);
                thr_hi = a->thr3_hi;
                thr_lo = a->thr3_lo;
                deadline = a->sync.deadline;
                a->pulses_handled++;
            } else {
                a->sync.pulses_noise++;
            }
        }
        s1 = sm;
        win_cnt -= 2;
        if (win_cnt <= 0) {
            win_cnt += a->win_len;
            const float tp = (float)wmax / (float)ma_len;
            a->tip_pre = a->tip_pre <= 0.0f ? tp : a->tip_pre + 0.1f * (tp - a->tip_pre);
            if (!a->negative && a->emax > 0) {
                a->kpos = a->kpos <= 0 ? a->emax : a->kpos + (a->emax - a->kpos) / 16;
                a->emax = 0;
            }
            wmax = 0;
            if (!a->sync.locked && ++a->acq_lines >= 48) {
                static const float k_scale[6] = {1.0f, 0.93f, 0.86f, 0.79f, 0.72f, 1.07f};
                if (a->sync.pulses_h - a->acq_h0 < 24u) {
                    a->acq_idx = (a->acq_idx + 1) % 6;
                    a->acq_scale = k_scale[a->acq_idx];
                }
                a->acq_lines = 0;
                a->acq_h0 = a->sync.pulses_h;
            }
            if (!(a->cfg.sync_auto && a->lv_valid)) {
                update_threshold(a);
                thr_hi = a->thr3_hi;
                thr_lo = a->thr3_lo;
            }
        }
        if ((int32_t)(pos - deadline) >= 0) {
            a->pos = pos;
            atv_sync_tick(&a->sync, pos);
            thr_hi = a->thr3_hi;
            thr_lo = a->thr3_lo;
            deadline = a->sync.deadline;
        }
    }
    /* hand over to the full-rate loop */
    const int32_t *eb = ebuf + MA_MAX + m;
    a->h1 = eb[-1];
    a->h2 = eb[-2];
    a->s1 = eb[-1] + eb[-2] + eb[-3];
    a->s2 = eb[-2] + eb[-3] + eb[-4];
    a->ma = 0;
    for (int t = 1; t <= ma_len; t++) {
        a->ma += eb[-t];
    }
    a->wmax = wmax;
    a->win_cnt = win_cnt;
    a->in_sync = in_sync;
}

ATV_HOT void atv_process(atv_t *a, const uint8_t *iq, size_t bytes)
{
    const size_t n = bytes / 2;
    if (!n) {
        return;
    }
    int32_t *const ebuf = a->ebuf;
    const int ma_len = a->ma_len;
    const bool neg = a->negative;
    const float pmin = a->pulse_min, pmax = a->pulse_max;
    size_t k = 0;
    while (k < n) {
        /* chunks end on multiples of CHUNK samples (absolute), so the result
         * does not depend on how the stream is cut into blocks */
        uint32_t m = CHUNK - (a->pos & (CHUNK - 1));
        if (m > n - k) {
            m = (uint32_t)(n - k);
        }
        const uint8_t *in = iq + 2 * k;
        memcpy(ebuf, a->etail, sizeof(a->etail));
        const uint32_t pc0 = atv_cycle_counter ? atv_cycle_counter() : 0;
        pass1(a, in, (int)m, ebuf + MA_MAX);
        const uint32_t pc1 = atv_cycle_counter ? atv_cycle_counter() : 0;
        atv_prof_p1 += pc1 - pc0;

        if (!a->sync.locked) {
            const uint32_t pos0 = a->pos;
            scan_unlocked(a, m, ebuf);
            if (atv_cycle_counter) {
                atv_prof_p2 += atv_cycle_counter() - pc1;
            }
            a->pos = pos0 + m;
            memcpy(a->etail, ebuf + m, sizeof(a->etail));
            goto chunk_done;
        }
        /* pass 2: slicer, peak tracker, deadlines */
        uint32_t pos = a->pos;
        int32_t h1 = a->h1, h2 = a->h2, s1 = a->s1, s2 = a->s2;
        int32_t wmax = a->wmax, ma = a->ma;
        int win_cnt = a->win_cnt;
        int32_t thr_hi = a->thr3_hi, thr_lo = a->thr3_lo;
        bool in_sync = a->in_sync;
        uint32_t deadline = a->sync.deadline;
        /* Once line, field and levels are locked, only the samples around the
         * predicted sync pulse matter (and everything near the vertical sync):
         * skip the rest - most of the per-sample work. */
        bool gating = false;
        uint32_t gs = 0, ge = 0;
        const uint32_t gpre = (uint32_t)a->sync.win_locked + 4u, gpost = (uint32_t)a->sync.win_locked + 2u;
#define GATE_UPDATE()                                                                                    \
    do {                                                                                                 \
        const int hl_ = a->sync.hl;                                                                      \
        gating = a->sync.locked && a->lv_valid && a->cfg.sync_auto && atv_sync_v_locked(&a->sync) &&     \
                 hl_ >= 18 && hl_ < a->sync.field_hl - 14;                                               \
        gs = a->sync.pred.n - gpre;                                                                      \
        ge = a->sync.pred.n + gpost;                                                                     \
    } while (0)
        GATE_UPDATE();
        for (uint32_t j = 0; j < m; j++, pos++) {
            if (gating && !in_sync) {
                const uint32_t target = (int32_t)(pos - gs) < 0 ? gs : (int32_t)(pos - ge) > 0 ? deadline : pos;
                if (target != pos) {
                    uint32_t skip = target - pos;
                    if (skip > m - j) {
                        skip = m - j;
                    }
                    j += skip;
                    pos += skip;
                    win_cnt -= (int)skip;
                    if (win_cnt <= 0) {
                        win_cnt = a->win_len;
                    }
                    if (j >= m) {
                        break;
                    }
                    /* resume: rebuild the short histories from the sample buffer */
                    const int32_t *eb = ebuf + MA_MAX + j;
                    h1 = eb[-1];
                    h2 = eb[-2];
                    s1 = eb[-1] + eb[-2] + eb[-3];
                    s2 = eb[-2] + eb[-3] + eb[-4];
                    ma = 0;
                    for (int t = 1; t <= ma_len; t++) {
                        ma += eb[-t];
                    }
                }
            }
            const int32_t e = ebuf[MA_MAX + j];
            const int32_t sm = e + h1 + h2;
            h2 = h1;
            h1 = e;
            ma += e - ebuf[MA_MAX + (int)j - ma_len];
            if (ma > wmax) {
                wmax = ma;
            }
            if (!in_sync) {
                if (sm > thr_hi) {
                    in_sync = true;
                    a->lead = crossing(pos, 3.0f * a->thr, sm, s1, s2, true);
                }
            } else {
                /* carrier phase step z[n] conj(z[n-1]) (sync tip = unmodulated carrier);
                 * with the notch on, from the cleaned samples (the tone would bias it) */
                int32_t ci, cq, pi, pq;
                if (a->notch) {
                    const int16_t *cb = a->cbuf + 2 + 2 * j;
                    ci = cb[0];
                    cq = cb[1];
                    pi = cb[-2];
                    pq = cb[-1];
                } else {
                    const uint8_t *p0 = in + 2 * j;
                    const int32_t pib = j ? p0[-2] : a->pi8, pqb = j ? p0[-1] : a->pq8;
                    ci = 2 * p0[0] - 255 - a->di;
                    cq = 2 * p0[1] - 255 - a->dq;
                    pi = 2 * pib - 255 - a->di;
                    pq = 2 * pqb - 255 - a->dq;
                }
                a->cf_re += (float)((ci * pi + cq * pq) >> 4);
                a->cf_im += (float)((cq * pi - ci * pq) >> 4);
                a->cf_cnt++;
                if (sm < thr_lo) {
                    in_sync = false;
                    const atv_time_t trail = crossing(pos, 3.0f * a->thr, sm, s1, s2, false);
                    const float width = atv_tdiff(trail, a->lead);
                    if (width >= pmin && width <= pmax) {
                        a->pos = pos;
                        atv_prof_pulses++;
                        atv_sync_pulse(&a->sync, a->lead, width, pos);
                        thr_hi = a->thr3_hi;
                        thr_lo = a->thr3_lo;
                        deadline = a->sync.deadline;
                        GATE_UPDATE();
                        a->pulses_handled++;
                    } else {
                        a->sync.pulses_noise++;
                    }
                }
            }
            s2 = s1;
            s1 = sm;
            if (--win_cnt <= 0) {
                win_cnt = a->win_len;
                const float tp = (float)wmax / (float)ma_len;
                a->tip_pre = a->tip_pre <= 0.0f ? tp : a->tip_pre + 0.1f * (tp - a->tip_pre);
                if (!neg && a->emax > 0) {
                    /* emax is refreshed per chunk by pass 1 */
                    a->kpos = a->kpos <= 0 ? a->emax : a->kpos + (a->emax - a->kpos) / 16;
                    a->emax = 0;
                }
                wmax = 0;
                if (!a->sync.locked && ++a->acq_lines >= 48) {
                    /* fewer than one line sync per two lines: try another level */
                    static const float k_scale[6] = {1.0f, 0.93f, 0.86f, 0.79f, 0.72f, 1.07f};
                    if (a->sync.pulses_h - a->acq_h0 < 24u) {
                        a->acq_idx = (a->acq_idx + 1) % 6;
                        a->acq_scale = k_scale[a->acq_idx];
                    }
                    a->acq_lines = 0;
                    a->acq_h0 = a->sync.pulses_h;
                }
                if (!(a->cfg.sync_auto && a->lv_valid)) {
                    update_threshold(a);
                    thr_hi = a->thr3_hi;
                    thr_lo = a->thr3_lo;
                }
            }
            if ((int32_t)(pos - deadline) >= 0) {
                a->pos = pos;
                atv_prof_ticks++;
                atv_sync_tick(&a->sync, pos);
                thr_hi = a->thr3_hi;
                thr_lo = a->thr3_lo;
                deadline = a->sync.deadline;
                GATE_UPDATE();
            }
        }
#undef GATE_UPDATE
        if (atv_cycle_counter) {
            atv_prof_p2 += atv_cycle_counter() - pc1;
        }
        a->pos = pos;
        a->h1 = h1;
        a->h2 = h2;
        a->s1 = s1;
        a->s2 = s2;
        a->wmax = wmax;
        a->ma = ma;
        memcpy(a->etail, ebuf + m, sizeof(a->etail));
        a->win_cnt = win_cnt;
        a->in_sync = in_sync;
    chunk_done:
        a->pi8 = in[2 * (m - 1)];
        a->pq8 = in[2 * (m - 1) + 1];
        a->cbuf[0] = a->cbuf[2 * m];
        a->cbuf[1] = a->cbuf[2 * m + 1];
        a->samples += m;
        k += m;

        /* DC estimate every 8192 samples, at absolute positions */
        a->dc_n += m;
        if (a->dc_n >= 8192u) {
            if (a->cfg.dc_block) {
                const float inv = 2.0f / (float)a->dc_n;
                a->dc_fi += 0.2f * ((float)a->dc_si * inv - 255.0f - a->dc_fi);
                a->dc_fq += 0.2f * ((float)a->dc_sq * inv - 255.0f - a->dc_fq);
                const int32_t ni = (int32_t)lroundf(a->dc_fi), nq = (int32_t)lroundf(a->dc_fq);
                if (ni != a->di || nq != a->dq) {
                    a->di = ni;
                    a->dq = nq;
                    build_sq(a);
                }
            }
            a->dc_n = 0;
            a->dc_si = a->dc_sq = 0;
        }
    }
}

/* ------------------------------------------------------------------ stats */

void atv_get_stats(const atv_t *a, atv_stats_t *o)
{
    memset(o, 0, sizeof(*o));
    const atv_sync_t *s = &a->sync;
    o->h_lock = s->locked;
    o->v_lock = atv_sync_v_locked(s);
    o->field_lock = o->v_lock && s->field_alt_ok;
    o->h_match = atv_sync_match_ratio(s);
    o->line_us = s->spl / a->fs_us;
    o->line_ppm = (s->spl / a->spl_nom - 1.0f) * 1e6f;
    o->field_lines = s->field_hl_meas * 0.5f;
    o->sync_width_us = s->hs_width_avg / a->fs_us;
    o->parity = s->parity;
    o->carrier_hz = a->carrier_hz;
    o->carrier_valid = a->carrier_valid;
    const float tip = (a->lv_valid ? a->tip_s : a->tip_pre) / AU_FS;
    const float peak = a->negative ? tip : (float)a->kpos / AU_FS;
    o->tip_dbfs = 20.0f * log10f(peak > 1e-6f ? peak : 1e-6f);
    if (a->lv_valid) {
        o->tip = a->tip_p / AU_FS;
        o->blank = a->blank_p / AU_FS;
        o->white = o->blank - (o->tip - o->blank) * a->ratio;
        const float amp = (a->tip_p - a->blank_p) * a->ratio;
        o->snr_db = a->nvar > 0.0f ? 20.0f * log10f(amp / sqrtf(a->nvar)) : 60.0f;
    } else {
        o->tip = a->tip_pre / AU_FS;
        o->blank = o->tip * a->blank_frac;
        o->white = o->blank - (o->tip - o->blank) * a->ratio;
        o->snr_db = 0.0f;
    }
    o->sync_threshold = a->thr / AU_FS;
    o->samples = a->samples;
    o->lines = s->lines;
    o->lines_matched = s->lines_matched;
    o->fields = a->fields;
    o->frames = a->frames;
    o->vsyncs = s->vsyncs;
    o->vsync_flywheel = s->vsync_flywheel;
    o->h_resyncs = s->h_resyncs;
    o->resets = a->resets;
    o->pulses_h = s->pulses_h;
    o->pulses_eq = s->pulses_eq;
    o->pulses_broad = s->pulses_broad;
    o->pulses_noise = s->pulses_noise;
    o->native_px = a->std->t.active_us * a->fs_us;
    for (int i = 0; i < ATV_NOTCH_MAX && i < 2; i++) {
        const float hz = (float)(int32_t)a->nt[i].dph / 4294967296.0f * (float)a->cfg.sample_rate;
        float db = 0.0f;
        if (a->nt[i].on) {
            const float amp =
                sqrtf((float)a->nt[i].er * (float)a->nt[i].er + (float)a->nt[i].ei * (float)a->nt[i].ei) / 256.0f * 64.0f;
            const float tip = a->lv_valid ? a->tip_s : a->tip_pre;
            db = 20.0f * log10f((amp > 1.0f ? amp : 1.0f) / (tip > 1.0f ? tip : 1.0f));
        }
        if (i == 0) {
            o->notch_on = a->nt[i].on;
            o->notch_hz = hz;
            o->notch_db = db;
        } else {
            o->notch2_on = a->nt[i].on;
            o->notch2_hz = hz;
            o->notch2_db = db;
        }
    }
    o->cyc_lines = a->cyc_lines;
    o->cyc_fields = a->cyc_fields;
    o->pulses_handled = a->pulses_handled;
    o->out_w = a->W;
    o->out_h = a->H;
    o->spl = s->spl;
}

int atv_confidence(const atv_stats_t *s)
{
    float c = 0.0f;
    if (s->h_lock && fabsf(s->line_ppm) < 5000.0f) {
        c += 45.0f * s->h_match;
    }
    if (s->v_lock) {
        c += 30.0f;
    }
    if (s->field_lock) {
        c += 10.0f;
    }
    if (s->h_lock) {
        float q = (s->snr_db - 3.0f) / 12.0f;
        q = q < 0.0f ? 0.0f : q > 1.0f ? 1.0f : q;
        c += 15.0f * q;
    }
    return (int)lroundf(c);
}
