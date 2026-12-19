/*
 * Receive DSP chain - see dsp.h for the block diagram.
 *
 * Filters are windowed-sinc designs generated at runtime (dsp_util).
 */
#include "dsp.h"
#include "dsp_util.h"

#include <math.h>
#include <string.h>
#include <stdlib.h>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "dsps_fft2r.h"
#include "dsps_wind.h"

static const char *TAG = "dsp";

#define CHUNK_MAX   2048        /* complex samples processed per inner pass */
#define TWO_PI      DSP_TWO_PI
#define ialloc      dsp_alloc

/* ------------------------------------------------------------------------ */
/* Chain                                                                    */
/* ------------------------------------------------------------------------ */

struct dsp_chain {
    demod_mode_t mode;
    float lut[256];

    /* NCO */
    int32_t offset_hz;
    cf32_t ph;
    cf32_t rot;

    /* filters */
    cfir_t wfm_s1;      /* 960k -> 240k, wide */
    rfir_t wfm_audio;   /* 240k -> 48k real, L+R */
    rfir_t wfm_diff;    /* 240k -> 48k real, L-R */
    cfir_t nb_s1;       /* 960k -> 240k, narrow modes */
    cfir_t nb_s2;       /* 240k -> 48k */
    cfir_t ch_nfm;      /* 48k channel filters */
    cfir_t ch_am;
    cfir_t ch_ssb;

    /* demod state */
    cf32_t last;        /* FM discriminator history */
    float deemph_alpha;
    float deemph_y;
    float dc_x, dc_y;   /* DC blocker */
    float lp_y;         /* NFM audio post-filter */
    float agc_env;
    cf32_t ssb_ph, ssb_rot;
    cf32_t ssb_back;    /* shift-back phasor after the sideband filter */

    float ch_power;     /* linear */

    /* FM stereo: 19 kHz pilot PLL at 240k */
    cf32_t pll_ph;      /* e^{j theta}, pilot ~ cos(theta) when locked */
    float pll_dw;       /* frequency correction, rad/sample */
    float pll_int;
    float pil_i, pil_q; /* low-passed pilot mixer products */
    float lock_lp;      /* 0..1 lock quality */
    bool stereo;        /* decoding L-R */
    bool mono;          /* the user wants L+R only */
    bool diff_stale;    /* the L-R filter was left out */
    float blend;        /* 0 = mono .. 1 = full stereo (ramped) */
    float deemph_d;     /* de-emphasis state of L-R */
    float *diff;        /* scratch, L-R at 240k */

    /* decoder taps */
    dsp_tap_fn mpx_tap;
    void *mpx_ctx;
    dsp_tap_fn raw_tap;
    void *raw_ctx;
    dsp_mid_fn mid_tap;
    void *mid_ctx;

    /* scratch */
    float *raw;
    cf32_t *mix;
    cf32_t *mid;
    cf32_t *low;
    cf32_t *chan;
    float *real;
};

const char *demod_mode_name(demod_mode_t m)
{
    static const char *names[DEMOD_COUNT] = {"WFM", "NFM", "AM", "USB", "LSB"};
    return (m < DEMOD_COUNT) ? names[m] : "?";
}

uint32_t demod_mode_bandwidth(demod_mode_t m)
{
    switch (m) {
    case DEMOD_WFM: return 180000;
    case DEMOD_NFM: return 16000;
    case DEMOD_AM:  return 10000;
    case DEMOD_USB:
    case DEMOD_LSB: return 2800;
    default:        return 10000;
    }
}

static void update_rot(dsp_chain_t *d)
{
    const float w = -TWO_PI * (float)d->offset_hz / (float)DSP_IQ_RATE;
    d->rot.re = cosf(w);
    d->rot.im = sinf(w);
}

dsp_chain_t *dsp_chain_create(void)
{
    dsp_chain_t *d = ialloc(sizeof(*d));
    if (!d) {
        return NULL;
    }
    for (int i = 0; i < 256; i++) {
        d->lut[i] = ((float)i - 127.5f) / 127.5f;
    }
    d->ph.re = 1.0f;
    d->ssb_ph.re = 1.0f;
    update_rot(d);

    bool ok = true;
    ok &= cfir_init(&d->wfm_s1, 48, 125000.0f, DSP_IQ_RATE, 4, WIN_HAMMING, CHUNK_MAX);
    /* 96 taps: steep enough to keep the 19 kHz pilot and the 23-53 kHz L-R
     * band out of the audio */
    ok &= rfir_init(&d->wfm_audio, 96, 15000.0f, DSP_MID_RATE, 5, WIN_HAMMING, CHUNK_MAX);
    ok &= rfir_init(&d->wfm_diff, 96, 15000.0f, DSP_MID_RATE, 5, WIN_HAMMING, CHUNK_MAX);
    ok &= cfir_init(&d->nb_s1, 32, 100000.0f, DSP_IQ_RATE, 4, WIN_BLACKMAN, CHUNK_MAX);
    ok &= cfir_init(&d->nb_s2, 48, 24000.0f, DSP_MID_RATE, 5, WIN_BLACKMAN, CHUNK_MAX);
    ok &= cfir_init(&d->ch_nfm, 64, 8000.0f, DSP_AUDIO_RATE, 1, WIN_BLACKMAN, CHUNK_MAX);
    ok &= cfir_init(&d->ch_am, 64, 5000.0f, DSP_AUDIO_RATE, 1, WIN_BLACKMAN, CHUNK_MAX);
    ok &= cfir_init(&d->ch_ssb, 192, 1400.0f, DSP_AUDIO_RATE, 1, WIN_HAMMING, CHUNK_MAX);

    d->mix = ialloc(sizeof(cf32_t) * CHUNK_MAX);
    d->mid = ialloc(sizeof(cf32_t) * CHUNK_MAX);
    d->low = ialloc(sizeof(cf32_t) * CHUNK_MAX);
    d->chan = ialloc(sizeof(cf32_t) * CHUNK_MAX);
    d->real = ialloc(sizeof(float) * CHUNK_MAX);
    d->raw = ialloc(sizeof(float) * CHUNK_MAX);
    d->diff = ialloc(sizeof(float) * CHUNK_MAX);
    ok &= d->diff && d->mix && d->mid && d->low && d->chan && d->real && d->raw;
    if (!ok) {
        ESP_LOGE(TAG, "out of memory building DSP chain");
        dsp_chain_destroy(d);
        return NULL;
    }
    dsp_chain_set_deemph(d, 50);
    dsp_chain_set_mode(d, DEMOD_WFM);
    return d;
}

void dsp_chain_destroy(dsp_chain_t *d)
{
    if (!d) {
        return;
    }
    cfir_free(&d->wfm_s1);
    rfir_free(&d->wfm_audio);
    rfir_free(&d->wfm_diff);
    free(d->diff);
    cfir_free(&d->nb_s1);
    cfir_free(&d->nb_s2);
    cfir_free(&d->ch_nfm);
    cfir_free(&d->ch_am);
    cfir_free(&d->ch_ssb);
    free(d->mix);
    free(d->mid);
    free(d->low);
    free(d->chan);
    free(d->real);
    free(d->raw);
    free(d);
}

void dsp_chain_set_deemph(dsp_chain_t *d, int tau_us)
{
    if (tau_us <= 0) {
        d->deemph_alpha = 1.0f;
        return;
    }
    d->deemph_alpha = 1.0f - expf(-1.0f / ((float)DSP_MID_RATE * (float)tau_us * 1e-6f));
}

void dsp_chain_set_mode(dsp_chain_t *d, demod_mode_t mode)
{
    d->mode = mode;
    cfir_reset(&d->wfm_s1);
    rfir_reset(&d->wfm_audio);
    rfir_reset(&d->wfm_diff);
    cfir_reset(&d->nb_s1);
    cfir_reset(&d->nb_s2);
    cfir_reset(&d->ch_nfm);
    cfir_reset(&d->ch_am);
    cfir_reset(&d->ch_ssb);
    d->last.re = 1.0f;
    d->last.im = 0.0f;
    d->deemph_y = 0;
    d->deemph_d = 0;
    d->pll_ph.re = 1.0f;
    d->pll_ph.im = 0.0f;
    d->pll_dw = d->pll_int = 0;
    d->pil_i = d->pil_q = 0;
    d->lock_lp = 0;
    d->stereo = false;
    d->blend = 0;
    d->dc_x = d->dc_y = 0;
    d->lp_y = 0;
    d->agc_env = 0.01f;
    /* SSB: shift the wanted sideband centre (1.5 kHz) to DC. */
    const float w = TWO_PI * 1500.0f / (float)DSP_AUDIO_RATE * (mode == DEMOD_USB ? -1.0f : 1.0f);
    d->ssb_rot.re = cosf(w);
    d->ssb_rot.im = sinf(w);
    d->ssb_ph.re = 1.0f;
    d->ssb_ph.im = 0.0f;
    d->ssb_back.re = 1.0f;
    d->ssb_back.im = 0.0f;
}

void dsp_chain_set_taps(dsp_chain_t *d, dsp_tap_fn mpx, void *mpx_ctx, dsp_tap_fn raw, void *raw_ctx)
{
    d->mpx_tap = mpx;
    d->mpx_ctx = mpx_ctx;
    d->raw_tap = raw;
    d->raw_ctx = raw_ctx;
}

void dsp_chain_set_offset(dsp_chain_t *d, int32_t offset_hz)
{
    if (offset_hz != d->offset_hz) {
        d->offset_hz = offset_hz;
        update_rot(d);
    }
}

float dsp_chain_channel_dbfs(const dsp_chain_t *d)
{
    return 10.0f * log10f(d->ch_power + 1e-12f);
}

static inline void renorm_ph(cf32_t *p)
{
    const float m = sqrtf(p->re * p->re + p->im * p->im);
    if (m > 0.0f) {
        p->re /= m;
        p->im /= m;
    }
}

/* AGC for AM / SSB: fast attack, slow decay envelope follower. */
static inline float agc(dsp_chain_t *d, float x)
{
    const float a = fabsf(x);
    if (a > d->agc_env) {
        d->agc_env += 0.02f * (a - d->agc_env);
    } else {
        d->agc_env += 0.0002f * (a - d->agc_env);
    }
    float env = d->agc_env;
    if (env < 1e-4f) {
        env = 1e-4f;
    }
    float g = 0.3f / env;
    if (g > 3000.0f) {
        g = 3000.0f;
    }
    return x * g;
}

static inline float dc_block(dsp_chain_t *d, float x)
{
    const float y = x - d->dc_x + 0.995f * d->dc_y;
    d->dc_x = x;
    d->dc_y = y;
    return y;
}

static float block_power(const cf32_t *x, int n)
{
    float p = 0;
    for (int i = 0; i < n; i++) {
        p += x[i].re * x[i].re + x[i].im * x[i].im;
    }
    return n ? p / n : 0.0f;
}

void dsp_chain_set_mid_tap(dsp_chain_t *d, dsp_mid_fn fn, void *ctx)
{
    d->mid_tap = fn;
    d->mid_ctx = ctx;
}

size_t dsp_chain_process(dsp_chain_t *d, const uint8_t *iq, size_t bytes,
                         float *audio, size_t max_audio)
{
    size_t produced = 0;
    size_t total = bytes / 2;
    float pow_acc = 0.0f;
    int pow_n = 0;

    while (total > 0) {
        const int n = (int)(total > CHUNK_MAX ? CHUNK_MAX : total);
        total -= n;

        /* CU8 -> float and NCO mix */
        cf32_t ph = d->ph;
        const cf32_t rot = d->rot;
        const float *lut = d->lut;
        cf32_t *mix = d->mix;
        for (int i = 0; i < n; i++) {
            const float xr = lut[iq[0]];
            const float xi = lut[iq[1]];
            iq += 2;
            mix[i].re = xr * ph.re - xi * ph.im;
            mix[i].im = xr * ph.im + xi * ph.re;
            const float pr = ph.re * rot.re - ph.im * rot.im;
            ph.im = ph.re * rot.im + ph.im * rot.re;
            ph.re = pr;
        }
        renorm_ph(&ph);
        d->ph = ph;

        if (d->mode == DEMOD_WFM) {
            const int nm = cfir_run(&d->wfm_s1, mix, n, d->mid);
            if (d->mid_tap) {
                d->mid_tap(d->mid_ctx, d->mid, nm);
            }
            pow_acc += block_power(d->mid, nm) * nm;
            pow_n += nm;
            /* discriminator (1.0 = 75 kHz deviation), pilot PLL, L-R mixer and
             * de-emphasis of L+R and L-R at 240k */
            const float k = 1.0f / (TWO_PI * 75000.0f / (float)DSP_MID_RATE);
            static const float w0 = TWO_PI * 19000.0f / (float)DSP_MID_RATE;
            const cf32_t rot0 = {cosf(w0), sinf(w0)};
            const float a_lp = 0.013f;            /* ~500 Hz pilot arm filter */
            const float kp = 1.1e-3f, ki = 6.2e-7f; /* ~30 Hz loop */
            cf32_t last = d->last, p = d->pll_ph;
            float y = d->deemph_y, yd = d->deemph_d;
            float pi_ = d->pil_i, pq = d->pil_q, integ = d->pll_int, dw = d->pll_dw;
            const float a = d->deemph_alpha;
            /* phase error ~ Q / I (I changes slowly: normalise once per block) */
            const float inv_i = 1.0f / fmaxf(fabsf(pi_), 0.005f);
            for (int i = 0; i < nm; i++) {
                const cf32_t x = d->mid[i];
                const float re = x.re * last.re + x.im * last.im;
                const float im = x.im * last.re - x.re * last.im;
                last = x;
                const float dem = fast_atan2f(im, re) * k;
                d->raw[i] = dem;
                y += a * (dem - y);
                d->real[i] = y;

                /* pilot ~ A cos(theta): I = A/2 cos(e), Q = A/2 sin(e) */
                pi_ += a_lp * (dem * p.re - pi_);
                pq += a_lp * (-dem * p.im - pq);
                float e = pq * inv_i;
                e = e > 1.0f ? 1.0f : e < -1.0f ? -1.0f : e;
                integ += ki * e;
                dw = kp * e + integ;
                /* L-R: subcarrier sin(2wt) = -sin(2 theta) */
                const float diff = dem * (-4.0f * p.re * p.im);
                yd += a * (diff - yd);
                d->diff[i] = yd;
                /* advance theta by w0 + dw (small-angle correction) */
                const cf32_t r = {rot0.re * (1.0f - 0.5f * dw * dw) - rot0.im * dw,
                                  rot0.im * (1.0f - 0.5f * dw * dw) + rot0.re * dw};
                const float pr = p.re * r.re - p.im * r.im;
                p.im = p.re * r.im + p.im * r.re;
                p.re = pr;
            }
            renorm_ph(&p);
            if (integ > 0.003f) integ = 0.003f;   /* +-115 Hz pull range */
            if (integ < -0.003f) integ = -0.003f;
            d->last = last;
            d->deemph_y = y;
            d->deemph_d = yd;
            d->pll_ph = p;
            d->pil_i = pi_;
            d->pil_q = pq;
            d->pll_int = integ;
            d->pll_dw = dw;
            /* lock: pilot present (>= ~3 % deviation) and in phase */
            const bool good = pi_ > 0.012f && fabsf(pq) < 0.4f * pi_;
            d->lock_lp += (nm / 240000.0f / 0.3f) * ((good ? 1.0f : 0.0f) - d->lock_lp);
            if (d->lock_lp > 1.0f) d->lock_lp = 1.0f;
            if (d->lock_lp < 0.0f) d->lock_lp = 0.0f;
            d->stereo = d->stereo ? d->lock_lp > 0.4f : d->lock_lp > 0.8f;
            if (d->mpx_tap && nm > 0) {
                d->mpx_tap(d->mpx_ctx, d->raw, nm);
            }
            float tmp[CHUNK_MAX / 5 + 8], tmpd[CHUNK_MAX / 5 + 8];
            const float target = d->stereo && !d->mono ? 1.0f : 0.0f;
            float b = d->blend;
            const bool diff_on = target > 0.0f || b > 0.001f;
            if (diff_on && d->diff_stale) {
                /* take over the fill (= decimation phase) of the other filter; what it holds is inaudible at blend 0 */
                d->wfm_diff.fill = d->wfm_audio.fill;
                memcpy(d->wfm_diff.buf, d->wfm_audio.buf, sizeof(float) * d->wfm_audio.fill);
            }
            d->diff_stale = !diff_on;
            const int na = rfir_run(&d->wfm_audio, d->real, nm, tmp);
            if (diff_on) {
                rfir_run(&d->wfm_diff, d->diff, nm, tmpd);
            } else {
                memset(tmpd, 0, sizeof(float) * na);
            }
            for (int i = 0; i < na && produced < max_audio; i++) {
                b += 0.0005f * (target - b); /* ~40 ms cross-fade */
                const float s_ = tmp[i] * 0.9f, df = tmpd[i] * 0.9f * b;
                audio[2 * produced] = s_ + df;
                audio[2 * produced + 1] = s_ - df;
                produced++;
            }
            d->blend = b;
            continue;
        }

        /* narrow modes: 960k -> 240k -> 48k */
        const int nm = cfir_run(&d->nb_s1, mix, n, d->mid);
        if (d->mid_tap) {
            d->mid_tap(d->mid_ctx, d->mid, nm);
        }
        const int nl = cfir_run(&d->nb_s2, d->mid, nm, d->low);
        if (nl == 0) {
            continue;
        }

        if (d->mode == DEMOD_NFM) {
            const int nc = cfir_run(&d->ch_nfm, d->low, nl, d->chan);
            pow_acc += block_power(d->chan, nc) * nc;
            pow_n += nc;
            const float k = 1.0f / (TWO_PI * 5000.0f / (float)DSP_AUDIO_RATE);
            cf32_t last = d->last;
            int i = 0;
            for (; i < nc && produced < max_audio; i++) {
                const cf32_t x = d->chan[i];
                const float re = x.re * last.re + x.im * last.im;
                const float im = x.im * last.re - x.re * last.im;
                last = x;
                const float raw = fast_atan2f(im, re) * k; /* +-1 at 5 kHz deviation */
                d->raw[i] = raw;
                /* ~3.4 kHz one-pole voice low-pass, then DC block */
                d->lp_y += 0.36f * (raw * 0.5f - d->lp_y);
                { const float v_ = dc_block(d, d->lp_y); audio[2 * produced] = v_; audio[2 * produced + 1] = v_; produced++; }
            }
            d->last = last;
            if (d->raw_tap && i > 0) {
                d->raw_tap(d->raw_ctx, d->raw, i);
            }
        } else if (d->mode == DEMOD_AM) {
            const int nc = cfir_run(&d->ch_am, d->low, nl, d->chan);
            pow_acc += block_power(d->chan, nc) * nc;
            pow_n += nc;
            int i = 0;
            for (; i < nc && produced < max_audio; i++) {
                const cf32_t x = d->chan[i];
                const float env = sqrtf(x.re * x.re + x.im * x.im);
                d->raw[i] = env;
                { const float v_ = agc(d, dc_block(d, env)); audio[2 * produced] = v_; audio[2 * produced + 1] = v_; produced++; }
            }
            if (d->raw_tap && i > 0) {
                d->raw_tap(d->raw_ctx, d->raw, i);
            }
        } else { /* USB / LSB */
            cf32_t sp = d->ssb_ph;
            const cf32_t sr = d->ssb_rot;
            for (int i = 0; i < nl; i++) {
                const cf32_t x = d->low[i];
                d->low[i].re = x.re * sp.re - x.im * sp.im;
                d->low[i].im = x.re * sp.im + x.im * sp.re;
                const float pr = sp.re * sr.re - sp.im * sr.im;
                sp.im = sp.re * sr.im + sp.im * sr.re;
                sp.re = pr;
            }
            /* The output of the channel filter is delayed by its group delay,
             * but the shift back only needs a continuous phasor, so we reuse
             * the conjugate of the running phasor. */
            const int nc = cfir_run(&d->ch_ssb, d->low, nl, d->chan);
            pow_acc += block_power(d->chan, nc) * nc;
            pow_n += nc;
            /* shift back with a separate phasor that advances in lock-step
             * with the filter output (one output per input, decim = 1). */
            cf32_t back = d->ssb_back;
            const cf32_t br = {sr.re, -sr.im};
            int i = 0;
            for (; i < nc && produced < max_audio; i++) {
                const cf32_t y = d->chan[i];
                const float out = y.re * back.re - y.im * back.im;
                const float pr = back.re * br.re - back.im * br.im;
                back.im = back.re * br.im + back.im * br.re;
                back.re = pr;
                d->raw[i] = out;
                { const float v_ = agc(d, out); audio[2 * produced] = v_; audio[2 * produced + 1] = v_; produced++; }
            }
            if (d->raw_tap && i > 0) {
                d->raw_tap(d->raw_ctx, d->raw, i);
            }
            renorm_ph(&back);
            d->ssb_back = back;
            renorm_ph(&sp);
            d->ssb_ph = sp;
        }
    }

    if (pow_n > 0) {
        d->ch_power = pow_acc / pow_n;
    }
    return produced;
}

bool dsp_chain_stereo(const dsp_chain_t *d)
{
    return d->mode == DEMOD_WFM && d->stereo && !d->mono;
}

void dsp_chain_set_mono(dsp_chain_t *d, bool mono)
{
    d->mono = mono;
}

float dsp_chain_pilot_level(const dsp_chain_t *d)
{
    return d->mode == DEMOD_WFM ? 2.0f * d->pil_i : 0.0f;
}

/* ------------------------------------------------------------------------ */
/* Spectrum                                                                 */
/* ------------------------------------------------------------------------ */

struct spectrum {
    float *win;
    float *work;        /* 2*N interleaved complex */
    float *avg;         /* N linear power, fft-shifted */
    float *db;          /* N dB output */
    uint32_t since;     /* complex samples since last FFT */
    bool primed;
    portMUX_TYPE lock;
};

#define ZOOM_FFT    (2 * DSP_FFT_SIZE)

static bool s_fft_ready;

/* 10 log10(x) for x > 0, error below 0.03 dB: log10f() of every bin cost more than a percent of the core */
static inline float fast_db(float x)
{
    union { float f; uint32_t u; } v = {.f = x};
    const float e = (float)((int)(v.u >> 23) - 127);
    v.u = (v.u & 0x007FFFFFu) | 0x3F800000u;
    return 3.01029996f * (e + (v.f * (2.0f - v.f * (1.0f / 3.0f)) - 1.6666667f));
}

static bool fft_prepare(void)
{
    if (!s_fft_ready) {
        /* the twiddle table is in bit-reversed order, so one table made for the largest size serves all smaller ones */
        if (dsps_fft2r_init_fc32(NULL, ZOOM_FFT) != ESP_OK) {
            ESP_LOGE(TAG, "fft init failed");
            return false;
        }
        s_fft_ready = true;
    }
    return true;
}

spectrum_t *spectrum_create(void)
{
    if (!fft_prepare()) {
        return NULL;
    }
    spectrum_t *s = ialloc(sizeof(*s));
    if (!s) {
        return NULL;
    }
    s->win = ialloc(sizeof(float) * DSP_FFT_SIZE);
    s->work = heap_caps_aligned_alloc(16, sizeof(float) * 2 * DSP_FFT_SIZE,
                                      MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s->avg = ialloc(sizeof(float) * DSP_FFT_SIZE);
    s->db = ialloc(sizeof(float) * DSP_FFT_SIZE);
    if (!s->win || !s->work || !s->avg || !s->db) {
        return NULL;
    }
    dsps_wind_blackman_harris_f32(s->win, DSP_FFT_SIZE);
    for (int i = 0; i < DSP_FFT_SIZE; i++) {
        s->db[i] = -120.0f;
    }
    portMUX_INITIALIZE(&s->lock);
    return s;
}

void spectrum_reset(spectrum_t *s)
{
    s->primed = false;
}

bool spectrum_feed(spectrum_t *s, const uint8_t *iq, size_t bytes, uint32_t interval)
{
    const uint32_t n = bytes / 2;
    s->since += n;
    if (s->since < interval || n < DSP_FFT_SIZE) {
        return false;
    }
    s->since = 0;

    float *w = s->work;
    for (int i = 0; i < DSP_FFT_SIZE; i++) {
        w[2 * i] = (((float)iq[2 * i] - 127.5f) / 127.5f) * s->win[i];
        w[2 * i + 1] = (((float)iq[2 * i + 1] - 127.5f) / 127.5f) * s->win[i];
    }
    dsps_fft2r_fc32(w, DSP_FFT_SIZE);
    dsps_bit_rev_fc32(w, DSP_FFT_SIZE);

    /* Blackman-Harris coherent gain ~0.36; normalise so a full-scale tone ~ 0 dBFS */
    const float norm = 1.0f / ((float)DSP_FFT_SIZE * 0.36f);
    const float a = s->primed ? 0.35f : 1.0f;
    const int half = DSP_FFT_SIZE / 2;
    for (int k = 0; k < DSP_FFT_SIZE; k++) {
        const int src = (k + half) % DSP_FFT_SIZE; /* fft-shift */
        const float re = w[2 * src] * norm;
        const float im = w[2 * src + 1] * norm;
        const float p = re * re + im * im;
        s->avg[k] += a * (p - s->avg[k]);
    }
    s->primed = true;

    /* work[] is free now: build the dB frame there, then publish it. */
    for (int k = 0; k < DSP_FFT_SIZE; k++) {
        w[k] = fast_db(s->avg[k] + 1e-12f);
    }
    portENTER_CRITICAL(&s->lock);
    memcpy(s->db, w, sizeof(float) * DSP_FFT_SIZE);
    portEXIT_CRITICAL(&s->lock);
    return true;
}

void spectrum_get_db(spectrum_t *s, float *out_db)
{
    portENTER_CRITICAL(&s->lock);
    memcpy(out_db, s->db, sizeof(float) * DSP_FFT_SIZE);
    portEXIT_CRITICAL(&s->lock);
}

/* ------------------------------------------------------------------------ */
/* Zoomed spectrum                                                          */
/* ------------------------------------------------------------------------ */

/*
 * Half-band decimator by 2 (19 taps, 9 of them zero). Only the middle half of
 * its output band is shown in the end, so it has to be flat up to 1/8 of its
 * input rate and to stop from 3/8 on: 0.001 dB ripple, 74 dB rejection.
 */
#define HB_TAPS     19
#define HB_HIST     (HB_TAPS - 1)
#define ZCHUNK      256         /* complex samples per pass through the chain */
#define ZSTAGES     4           /* 960k -> 60k for zoom 32 */

typedef struct {
    cf32_t buf[HB_HIST + 1 + ZCHUNK];
    int fill;
} hband_t;

struct spectrum_zoom {
    uint32_t rate;          /* of the input */
    int stages;             /* the FFT runs on twice the view: rate / 2^stages */
    cf32_t ph, rot;         /* shift of the view centre to 0 Hz */
    hband_t hb[ZSTAGES];
    cf32_t hist[ZOOM_FFT];  /* ring of decimated samples */
    uint32_t pos;           /* next write */
    uint32_t fill;
    uint32_t since;         /* input samples since the last frame */
    uint32_t interval;
    bool primed;
    bool skipped;           /* input was left out: filters and ring are stale */
    float *win;
    float *work;
    float avg[DSP_FFT_SIZE];
    float db[DSP_FFT_SIZE];
    portMUX_TYPE lock;
};

static int hband_run(hband_t *h, const cf32_t *in, int n, cf32_t *out)
{
    static const float c1 = 0.30664009f, c3 = -0.07522841f, c5 = 0.02349296f, c7 = -0.00550847f, c9 = 0.00060383f;
    memcpy(h->buf + h->fill, in, sizeof(cf32_t) * n);
    h->fill += n;
    int s = 0, nout = 0;
    for (; s + HB_TAPS <= h->fill; s += 2) {
        const cf32_t *x = h->buf + s + 9;
        out[nout].re = 0.5f * x[0].re + c1 * (x[-1].re + x[1].re) + c3 * (x[-3].re + x[3].re) +
                       c5 * (x[-5].re + x[5].re) + c7 * (x[-7].re + x[7].re) + c9 * (x[-9].re + x[9].re);
        out[nout].im = 0.5f * x[0].im + c1 * (x[-1].im + x[1].im) + c3 * (x[-3].im + x[3].im) +
                       c5 * (x[-5].im + x[5].im) + c7 * (x[-7].im + x[7].im) + c9 * (x[-9].im + x[9].im);
        nout++;
    }
    h->fill -= s;
    memmove(h->buf, h->buf + s, sizeof(cf32_t) * h->fill);
    return nout;
}

static void zoom_restart(spectrum_zoom_t *z)
{
    for (int i = 0; i < ZSTAGES; i++) {
        z->hb[i].fill = 0;
    }
    z->pos = 0;
    z->fill = 0;
    z->skipped = false;
}

spectrum_zoom_t *spectrum_zoom_create(void)
{
    if (!fft_prepare()) {
        return NULL;
    }
    spectrum_zoom_t *z = ialloc(sizeof(*z));
    if (!z) {
        return NULL;
    }
    z->win = ialloc(sizeof(float) * ZOOM_FFT);
    z->work = heap_caps_aligned_alloc(16, sizeof(float) * 2 * ZOOM_FFT, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!z->win || !z->work) {
        free(z->win);
        free(z->work);
        free(z);
        return NULL;
    }
    dsps_wind_blackman_harris_f32(z->win, ZOOM_FFT);
    portMUX_INITIALIZE(&z->lock);
    spectrum_zoom_set(z, 2, DSP_IQ_RATE, 0);
    return z;
}

void spectrum_zoom_shift(spectrum_zoom_t *z, int32_t offset_hz)
{
    const float w = -TWO_PI * (float)offset_hz / (float)z->rate;
    z->rot.re = cosf(w);
    z->rot.im = sinf(w);
}

void spectrum_zoom_set(spectrum_zoom_t *z, int zoom, uint32_t rate, int32_t offset_hz)
{
    z->rate = rate;
    z->stages = 0;
    while (z->stages < ZSTAGES && (rate >> (z->stages + 1)) >= 2u * DSP_IQ_RATE / (uint32_t)zoom) {
        z->stages++;
    }
    z->ph.re = 1.0f;
    z->ph.im = 0.0f;
    spectrum_zoom_shift(z, offset_hz);
    z->primed = false;
    z->since = 0;
    zoom_restart(z);
}

void spectrum_zoom_gap(spectrum_zoom_t *z)
{
    zoom_restart(z);
}

/* Up to ZCHUNK shifted samples in a[] (overwritten) through the decimators into the ring. */
static void zoom_decimate(spectrum_zoom_t *z, cf32_t *a, int k)
{
    cf32_t b[ZCHUNK / 2 + 1];
    cf32_t *x = a, *y = b;
    for (int s = 0; s < z->stages; s++) {
        k = hband_run(&z->hb[s], x, k, y);
        cf32_t *t = x;
        x = y;
        y = t;
    }
    for (int i = 0; i < k; i++) {
        z->hist[z->pos] = x[i];
        z->pos = (z->pos + 1) % ZOOM_FFT;
    }
    z->fill = z->fill + k > ZOOM_FFT ? ZOOM_FFT : z->fill + k;
}

static inline cf32_t zoom_mix(float re, float im, cf32_t *ph, const cf32_t rot)
{
    const cf32_t y = {re * ph->re - im * ph->im, re * ph->im + im * ph->re};
    const float t = ph->re * rot.re - ph->im * rot.im;
    ph->im = ph->re * rot.im + ph->im * rot.re;
    ph->re = t;
    return y;
}

void spectrum_zoom_push_iq(spectrum_zoom_t *z, const uint8_t *iq, uint32_t n)
{
    cf32_t a[ZCHUNK];
    while (n) {
        const int m = n > ZCHUNK ? ZCHUNK : (int)n;
        cf32_t ph = z->ph;
        for (int i = 0; i < m; i++) {
            a[i] = zoom_mix(((float)iq[2 * i] - 127.5f) * (1.0f / 127.5f),
                            ((float)iq[2 * i + 1] - 127.5f) * (1.0f / 127.5f), &ph, z->rot);
        }
        renorm_ph(&ph);
        z->ph = ph;
        zoom_decimate(z, a, m);
        iq += 2 * m;
        n -= m;
    }
}

void spectrum_zoom_push(spectrum_zoom_t *z, const cf32_t *x, uint32_t n)
{
    cf32_t a[ZCHUNK];
    while (n) {
        const int m = n > ZCHUNK ? ZCHUNK : (int)n;
        cf32_t ph = z->ph;
        for (int i = 0; i < m; i++) {
            a[i] = zoom_mix(x[i].re, x[i].im, &ph, z->rot);
        }
        renorm_ph(&ph);
        z->ph = ph;
        zoom_decimate(z, a, m);
        x += m;
        n -= m;
    }
}

bool spectrum_zoom_begin(spectrum_zoom_t *z, uint32_t n, uint32_t interval)
{
    /* input one transform needs, with the settling of the filters */
    const uint32_t need = (uint32_t)(ZOOM_FFT + 2 * HB_TAPS) << z->stages;
    const uint32_t before = z->since;
    z->since += n;
    z->interval = interval;
    if (before + n + need <= interval) {
        z->skipped = true;
        return false;
    }
    if (z->skipped) {
        zoom_restart(z);
    }
    return true;
}

bool spectrum_zoom_finish(spectrum_zoom_t *z)
{
    if (z->since < z->interval || z->fill < ZOOM_FFT || z->skipped) {
        return false;
    }
    z->since = 0;

    float *w = z->work;
    for (int i = 0; i < ZOOM_FFT; i++) {
        const cf32_t *x = &z->hist[(z->pos + i) % ZOOM_FFT]; /* oldest first */
        w[2 * i] = x->re * z->win[i];
        w[2 * i + 1] = x->im * z->win[i];
    }
    dsps_fft2r_fc32(w, ZOOM_FFT);
    dsps_bit_rev_fc32(w, ZOOM_FFT);

    const float norm = 1.0f / ((float)ZOOM_FFT * 0.36f); /* as in spectrum_feed() */
    const float a = z->primed ? 0.35f : 1.0f;
    for (int k = 0; k < DSP_FFT_SIZE; k++) {
        const int src = (k - DSP_FFT_SIZE / 2 + ZOOM_FFT) % ZOOM_FFT; /* the middle half, fft-shifted */
        const float re = w[2 * src] * norm;
        const float im = w[2 * src + 1] * norm;
        z->avg[k] += a * (re * re + im * im - z->avg[k]);
    }
    z->primed = true;
    for (int k = 0; k < DSP_FFT_SIZE; k++) {
        w[k] = fast_db(z->avg[k] + 1e-14f);
    }
    portENTER_CRITICAL(&z->lock);
    memcpy(z->db, w, sizeof(float) * DSP_FFT_SIZE);
    portEXIT_CRITICAL(&z->lock);
    return true;
}

void spectrum_zoom_get_db(spectrum_zoom_t *z, float *out_db)
{
    portENTER_CRITICAL(&z->lock);
    memcpy(out_db, z->db, sizeof(float) * DSP_FFT_SIZE);
    portEXIT_CRITICAL(&z->lock);
}
