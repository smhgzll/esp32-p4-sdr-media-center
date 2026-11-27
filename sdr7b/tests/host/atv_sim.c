/*
 * Analog TV signal simulation for host tests (see atv_sim.h).
 */
#include "atv_sim.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define PI 3.14159265358979323846

/* ------------------------------------------------------------------ patterns */

static float smooth01(float x)
{
    if (x <= 0.0f) {
        return 0.0f;
    }
    if (x >= 1.0f) {
        return 1.0f;
    }
    return x * x * (3.0f - 2.0f * x);
}

/* soft step at position e (x units), width w */
static float sstep(float x, float e, float w)
{
    return smooth01((x - e) / w + 0.5f);
}

float sim_pattern(sim_pattern_t p, int frame, int row, int rows, float x, float active_us)
{
    const float w = 0.15f / active_us; /* 150 ns edges */
    switch (p) {
    case PAT_BARS: {
        /* bar k (0..7) has level 1 - k/7 */
        float v = 1.0f;
        for (int k = 1; k < 8; k++) {
            v -= sstep(x, k / 8.0f, w) / 7.0f;
        }
        return v;
    }
    case PAT_CHECKER: {
        const int cy = row * 6 / rows;
        float v = 0.0f;
        /* column parity with soft edges */
        float cx = 0.0f;
        for (int k = 1; k < 8; k++) {
            cx += sstep(x, k / 8.0f, w);
        }
        const int ci = (int)floorf(cx + 0.5f);
        const float frac = cx - floorf(cx);
        const int base = (ci + cy) & 1;
        v = (float)base;
        /* blend across the transition */
        if (frac > 0.0f && frac < 1.0f) {
            const int lo = ((int)floorf(cx) + cy) & 1;
            v = lo ? 1.0f - frac : frac;
        }
        return 0.1f + 0.8f * v;
    }
    case PAT_HGRAD:
        return x < 0.0f ? 0.0f : x > 1.0f ? 1.0f : x;
    case PAT_VGRAD:
        return (float)row / (float)(rows - 1);
    case PAT_MOVING: {
        const float pos = fmodf(frame * 0.025f, 1.0f);
        const float a = sstep(x, pos, w) - sstep(x, pos + 0.08f, w);
        return 0.3f + 0.6f * a;
    }
    case PAT_LINEID:
        return (float)((row * 37) % 61) / 60.0f;
    case PAT_MULTIBURST: {
        /* five bands, 0.5..2.5 MHz, each 1/5 of the line, mid-grey +- 0.35 */
        const int b = (int)(x * 5.0f);
        if (b < 0 || b > 4) {
            return 0.5f;
        }
        const float f_mhz = 0.5f * (float)(b + 1);
        const float t_us = x * active_us;
        const float xb = x * 5.0f - (float)b;
        const float env = smooth01(xb * 10.0f) * smooth01((1.0f - xb) * 10.0f);
        return 0.5f + 0.35f * env * sinf((float)(2.0 * PI) * f_mhz * t_us);
    }
    default:
        return 0.5f;
    }
}

/* ------------------------------------------------------------------ generator */

struct sim_gen {
    sim_gen_cfg_t c;
    double t_us, dt_us;
    float *hr, *hi;
    int ntaps;
    float *hist;
    int hpos;
    double snd_ph, tone_ph;
    float sync_amp, video_amp;
};

void sim_gen_default(sim_gen_cfg_t *c, const atv_standard_t *std, double fh)
{
    memset(c, 0, sizeof(*c));
    c->std = std;
    c->fh = fh;
    c->pattern = PAT_BARS;
    c->vsb = true;
    c->sound = true;
    c->sound_db = -13.0;
    c->tone_hz = 1000.0;
}

static void design_lpf(float *h, int n, double cutoff, double fs)
{
    const int m = (n - 1) / 2;
    double sum = 0.0;
    for (int k = 0; k < n; k++) {
        const double x = k - m;
        const double s = x == 0 ? 2.0 * cutoff / fs : sin(2.0 * PI * cutoff / fs * x) / (PI * x);
        const double w = 0.42 - 0.5 * cos(2.0 * PI * k / (n - 1)) + 0.08 * cos(4.0 * PI * k / (n - 1));
        h[k] = (float)(s * w);
        sum += h[k];
    }
    for (int k = 0; k < n; k++) {
        h[k] = (float)(h[k] / sum);
    }
}

sim_gen_t *sim_gen_create(const sim_gen_cfg_t *c)
{
    sim_gen_t *g = calloc(1, sizeof(*g));
    g->c = *c;
    g->t_us = c->start_us;
    g->dt_us = 1e6 / c->fh * (1.0 + c->clock_ppm * 1e-6);
    const float r = c->std->rf.vs_ratio;
    g->sync_amp = 1.0f / (1.0f + r);
    g->video_amp = r / (1.0f + r);
    if (c->vsb) {
        /* -6 dB edges at -(vsb+0.25) and video+0.25 MHz, 0.5 MHz transitions */
        const double lo = -(c->std->rf.vsb_lower_mhz + 0.25) * 1e6, hi = (c->std->rf.video_mhz + 0.25) * 1e6;
        const double fc = 0.5 * (lo + hi), half = 0.5 * (hi - lo);
        int n = (int)(5.5 * c->fh / 0.5e6) | 1;
        g->ntaps = n;
        g->hr = malloc(sizeof(float) * n);
        g->hi = malloc(sizeof(float) * n);
        float *lp = malloc(sizeof(float) * n);
        design_lpf(lp, n, half, c->fh);
        for (int k = 0; k < n; k++) {
            const double ph = 2.0 * PI * fc / c->fh * (k - (n - 1) / 2);
            g->hr[k] = (float)(lp[k] * cos(ph));
            g->hi[k] = (float)(lp[k] * sin(ph));
        }
        free(lp);
        g->hist = calloc((size_t)2 * n, sizeof(float));
    }
    return g;
}

void sim_gen_destroy(sim_gen_t *g)
{
    if (!g) {
        return;
    }
    free(g->hr);
    free(g->hi);
    free(g->hist);
    free(g);
}

/* 1 inside [0, w] with 250 ns raised edges centred on 0 and w */
static float pulse(double x, double w)
{
    const double r = 0.25;
    return smooth01((float)((x + r / 2) / r)) * smooth01((float)((w - x + r / 2) / r));
}

static float composite(const sim_gen_t *g, double t_us)
{
    const atv_timing_t *t = &g->c.std->t;
    const double frame_us = t->lines * t->line_us;
    const double fno = floor(t_us / frame_us);
    const double tf = t_us - fno * frame_us;
    const int l0 = (int)(tf / t->line_us);
    const double tau = tf - l0 * t->line_us;
    const int line = l0 + 1;
    const double half = 0.5 * t->line_us;
    const int h = tau >= half;
    const double th = tau - h * half;
    const int hp = 2 * l0 + h;
    const int n2 = 2 * t->lines;
    const int np = t->lines == 525 ? 6 : 5;

    int kind = 0; /* 1 equalising, 2 broad */
    if (t->interlaced) {
        const int hb[2] = {2 * (t->vsync_line_f1 - 1), 2 * (t->vsync_line_f1 - 1) + t->lines};
        for (int f = 0; f < 2; f++) {
            int d = ((hp - hb[f]) % n2 + n2) % n2;
            if (d >= n2 - np) {
                d -= n2;
            }
            if (d >= -np && d < 0) {
                kind = 1;
            } else if (d >= 0 && d < np) {
                kind = 2;
            } else if (d >= np && d < 2 * np) {
                kind = 1;
            }
        }
    }
    float s;
    if (kind == 1) {
        s = pulse(th, t->eq_us);
    } else if (kind == 2) {
        s = pulse(th, t->broad_us);
    } else if (h == 0) {
        s = pulse(tau, t->hsync_us);
    } else {
        s = 0.0f;
    }
    if (!t->interlaced && line == t->lines && t->broad_us > 0.0f) {
        s = pulse(tau, t->broad_us); /* NBTV-like frame sync */
    }

    float v = 0.0f;
    if (kind == 0) {
        int row = -1;
        const int rows = t->interlaced ? 2 * t->active_lines : t->active_lines;
        if (line >= t->first_active_f1 && line < t->first_active_f1 + t->active_lines) {
            row = t->interlaced ? 2 * (line - t->first_active_f1) : line - t->first_active_f1;
        } else if (t->interlaced && line >= t->first_active_f2 && line < t->first_active_f2 + t->active_lines) {
            row = 2 * (line - t->first_active_f2) + 1;
        }
        if (row >= 0) {
            const float x = (float)((tau - t->active_start_us) / t->active_us);
            const float win = smooth01((float)((tau - t->active_start_us) / 0.3 + 0.5)) *
                              smooth01((float)((t->active_start_us + t->active_us - tau) / 0.3 + 0.5));
            if (win > 0.0f) {
                v = win * sim_pattern(g->c.pattern, (int)fno, row, rows, x, t->active_us);
            }
        }
    }
    return -g->sync_amp * s + (1.0f - s) * g->video_amp * v;
}

void sim_gen_run(sim_gen_t *g, sim_cf_t *out, size_t n)
{
    const atv_rf_t *rf = &g->c.std->rf;
    const double snd_amp = pow(10.0, g->c.sound_db / 20.0);
    const double fs_off = rf->sound_offset_mhz * 1e6;
    for (size_t k = 0; k < n; k++) {
        const float c = composite(g, g->t_us);
        g->t_us += g->dt_us;
        /* c in [-sync_amp, video_amp], span 1.0 */
        float a;
        if (rf->negative) {
            a = 1.0f - (c + g->sync_amp) * (1.0f - rf->white_level);
        } else {
            a = 0.03f + (c + g->sync_amp) * 0.97f;
        }
        sim_cf_t y;
        if (g->hr) {
            const int n2 = g->ntaps;
            g->hist[g->hpos] = a;
            g->hist[g->hpos + n2] = a;
            g->hpos = (g->hpos + 1) % n2;
            const float *hp = g->hist + g->hpos; /* oldest .. newest */
            float re = 0.0f, im = 0.0f;
            for (int j = 0; j < n2; j++) {
                re += g->hr[n2 - 1 - j] * hp[j];
                im += g->hi[n2 - 1 - j] * hp[j];
            }
            y.re = re;
            y.im = im;
        } else {
            y.re = a;
            y.im = 0.0f;
        }
        if (g->c.sound && rf->sound != ATV_SOUND_NONE && fs_off > 0.0) {
            g->tone_ph += 2.0 * PI * g->c.tone_hz / g->c.fh;
            double amp = snd_amp, f = fs_off;
            if (rf->sound == ATV_SOUND_FM) {
                f += rf->sound_dev_khz * 1e3 * 0.7 * sin(g->tone_ph);
            } else {
                amp *= 1.0 + 0.5 * sin(g->tone_ph);
            }
            g->snd_ph += 2.0 * PI * f / g->c.fh;
            if (g->snd_ph > 2.0 * PI) {
                g->snd_ph -= 2.0 * PI;
            }
            y.re += (float)(amp * cos(g->snd_ph));
            y.im += (float)(amp * sin(g->snd_ph));
        }
        out[k] = y;
    }
}

/* ------------------------------------------------------------------ RTL model */

struct sim_rtl {
    sim_rtl_cfg_t c;
    int L, M;
    float *h;
    int ntaps;
    float **ph_taps;  /* polyphase taps, reversed (oldest input first) */
    int *ph_len;
    float *hre, *him; /* input history, doubled ring (contiguous windows) */
    int hlen;
    uint64_t nin;     /* inputs pushed */
    uint64_t mout;    /* next output index */
    double ph, dph;
    sim_cf_t *echo;
    int echo_len, echo_pos, echo_d;
    float echo_a;
    uint64_t rng;
    double gain;
    uint64_t nout_total;
};

static uint64_t gcd_u64(uint64_t a, uint64_t b)
{
    while (b) {
        const uint64_t t = a % b;
        a = b;
        b = t;
    }
    return a;
}

void sim_rtl_default(sim_rtl_cfg_t *c, double fin, double fout)
{
    memset(c, 0, sizeof(*c));
    c->fin = fin;
    c->fout = fout;
    c->offset_hz = -300000.0;
    c->cutoff_frac = 0.92;
    c->snr_db = 200.0;
    c->level = 0.6;
    c->echo_db = -200.0;
    c->cw_db = -200.0;
    c->cw2_db = -200.0;
    c->seed = 1;
}

sim_rtl_t *sim_rtl_create(const sim_rtl_cfg_t *c)
{
    sim_rtl_t *r = calloc(1, sizeof(*r));
    r->c = *c;
    const uint64_t a = (uint64_t)llround(c->fin), b = (uint64_t)llround(c->fout);
    const uint64_t g = gcd_u64(a, b);
    r->L = (int)(b / g);
    r->M = (int)(a / g);
    const double fup = c->fin * r->L;
    const double trans = 0.08 * c->fout;
    int n = (int)(5.5 * fup / trans) | 1;
    r->ntaps = n;
    r->h = malloc(sizeof(float) * n);
    design_lpf(r->h, n, 0.5 * c->fout * c->cutoff_frac, fup);
    for (int k = 0; k < n; k++) {
        r->h[k] *= (float)r->L;
    }
    r->hlen = n / r->L + 2;
    r->hre = calloc((size_t)2 * r->hlen, sizeof(float));
    r->him = calloc((size_t)2 * r->hlen, sizeof(float));
    r->ph_taps = calloc((size_t)r->L, sizeof(float *));
    r->ph_len = calloc((size_t)r->L, sizeof(int));
    for (int p = 0; p < r->L; p++) {
        const int K = (n - p + r->L - 1) / r->L;
        r->ph_len[p] = K;
        r->ph_taps[p] = malloc(sizeof(float) * (K > 0 ? K : 1));
        for (int i = 0; i < K; i++) {
            r->ph_taps[p][i] = r->h[p + r->L * (K - 1 - i)];
        }
    }
    r->dph = 2.0 * PI * c->offset_hz / c->fin;
    if (c->echo_db > -100.0) {
        r->echo_d = (int)lround(c->echo_us * 1e-6 * c->fin);
        r->echo_len = r->echo_d + 1;
        r->echo = calloc((size_t)r->echo_len, sizeof(sim_cf_t));
        r->echo_a = (float)pow(10.0, c->echo_db / 20.0);
    }
    r->rng = 0x9E3779B97F4A7C15ull ^ c->seed;
    r->gain = 1.0;
    return r;
}

void sim_rtl_destroy(sim_rtl_t *r)
{
    if (!r) {
        return;
    }
    for (int p = 0; p < r->L; p++) {
        free(r->ph_taps[p]);
    }
    free(r->ph_taps);
    free(r->ph_len);
    free(r->h);
    free(r->hre);
    free(r->him);
    free(r->echo);
    free(r);
}

void sim_rtl_set_gain(sim_rtl_t *r, double g)
{
    r->gain = g;
}

static double randn(uint64_t *s)
{
    double u1, u2;
    do {
        *s ^= *s << 13;
        *s ^= *s >> 7;
        *s ^= *s << 17;
        u1 = (double)(*s >> 11) * (1.0 / 9007199254740992.0);
    } while (u1 <= 1e-300);
    *s ^= *s << 13;
    *s ^= *s >> 7;
    *s ^= *s << 17;
    u2 = (double)(*s >> 11) * (1.0 / 9007199254740992.0);
    return sqrt(-2.0 * log(u1)) * cos(2.0 * PI * u2);
}

static uint8_t q8(double v)
{
    const long x = lround(127.5 + 128.0 * v);
    return (uint8_t)(x < 0 ? 0 : x > 255 ? 255 : x);
}

size_t sim_rtl_run(sim_rtl_t *r, const sim_cf_t *in, size_t n, uint8_t *out, size_t out_max)
{
    size_t no = 0;
    const double sigma = r->c.level * sqrt(pow(10.0, -r->c.snr_db / 10.0) / 2.0);
    const double ig = pow(10.0, r->c.iq_gain_db / 40.0), iph = r->c.iq_phase_deg * PI / 180.0;
    for (size_t k = 0; k < n; k++) {
        /* LO offset */
        const double c = cos(r->ph), s = sin(r->ph);
        r->ph += r->dph;
        if (r->ph > PI) {
            r->ph -= 2.0 * PI;
        } else if (r->ph < -PI) {
            r->ph += 2.0 * PI;
        }
        sim_cf_t x = {(float)(r->gain * (in[k].re * c - in[k].im * s)),
                      (float)(r->gain * (in[k].re * s + in[k].im * c))};
        if (r->echo) {
            const sim_cf_t d = r->echo[r->echo_pos];
            r->echo[r->echo_pos] = x;
            r->echo_pos = (r->echo_pos + 1) % r->echo_len;
            x.re += r->echo_a * d.re;
            x.im += r->echo_a * d.im;
        }
        {
            const int w = (int)(r->nin % (uint64_t)r->hlen);
            r->hre[w] = r->hre[w + r->hlen] = x.re;
            r->him[w] = r->him[w + r->hlen] = x.im;
        }
        r->nin++;
        /* outputs whose newest input is now available */
        while ((r->mout * (uint64_t)r->M) / (uint64_t)r->L <= r->nin - 1) {
            if (no >= out_max) {
                return no;
            }
            const uint64_t T = r->mout * (uint64_t)r->M;
            const int p = (int)(T % (uint64_t)r->L);
            const uint64_t b = (T - (uint64_t)p) / (uint64_t)r->L; /* newest input index */
            const int K = r->ph_len[p];
            float re = 0.0f, im = 0.0f;
            if (b + 1 >= (uint64_t)K) {
                const int s0 = (int)((b + 1 - (uint64_t)K) % (uint64_t)r->hlen);
                const float *hp = r->ph_taps[p], *xr = r->hre + s0, *xi = r->him + s0;
                for (int i = 0; i < K; i++) {
                    re += hp[i] * xr[i];
                    im += hp[i] * xi[i];
                }
            }
            r->mout++;
            const double t = (double)r->nout_total / r->c.fout;
            r->nout_total++;
            double gn = r->c.level;
            if (r->c.fade_db != 0.0) {
                gn *= pow(10.0, r->c.fade_db / 20.0 * 0.5 * sin(2.0 * PI * r->c.fade_hz * t));
            }
            double yi = re * gn, yq = im * gn;
            if (r->c.cw_db > -100.0) {
                const double a = r->c.level * pow(10.0, r->c.cw_db / 20.0), ph = 2.0 * PI * r->c.cw_hz * t;
                yi += a * cos(ph);
                yq += a * sin(ph);
            }
            if (r->c.cw2_db > -100.0) {
                const double a = r->c.level * pow(10.0, r->c.cw2_db / 20.0), ph = 2.0 * PI * r->c.cw2_hz * t + 1.0;
                yi += a * cos(ph);
                yq += a * sin(ph);
            }
            /* IQ imbalance: gain split +-, quadrature error on Q */
            const double i2 = yi * ig, q2 = (yq * cos(iph) - yi * sin(iph)) / ig;
            yi = i2 + r->c.dc_i + sigma * randn(&r->rng);
            yq = q2 + r->c.dc_q + sigma * randn(&r->rng);
            out[2 * no] = q8(yi);
            out[2 * no + 1] = q8(yq);
            no++;
        }
    }
    return no;
}

uint8_t *sim_capture(const sim_gen_cfg_t *gc, const sim_rtl_cfg_t *rc, double seconds, size_t *n_out)
{
    sim_gen_t *g = sim_gen_create(gc);
    sim_rtl_t *r = sim_rtl_create(rc);
    const size_t nin = (size_t)(seconds * gc->fh);
    const size_t max_out = (size_t)(seconds * rc->fout) + 16;
    uint8_t *out = malloc(2 * max_out);
    const size_t chunk = 65536;
    sim_cf_t *buf = malloc(sizeof(sim_cf_t) * chunk);
    size_t done = 0, no = 0;
    while (done < nin) {
        const size_t m = nin - done < chunk ? nin - done : chunk;
        sim_gen_run(g, buf, m);
        no += sim_rtl_run(r, buf, m, out + 2 * no, max_out - no);
        done += m;
    }
    free(buf);
    sim_gen_destroy(g);
    sim_rtl_destroy(r);
    *n_out = no;
    return out;
}
