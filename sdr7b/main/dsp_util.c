#include "dsp_util.h"

#include <string.h>
#include <stdlib.h>

#include "esp_heap_caps.h"

#define INTERNAL_MAX_OBJ 2048

/* Main internal SRAM only: MALLOC_CAP_INTERNAL alone may also return the
 * slow low-power SRAM on the ESP32-P4 (seen: ~200 cycles per load). */
#define FAST_INTERNAL (MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA | MALLOC_CAP_8BIT)

void *dsp_alloc(size_t bytes)
{
    void *p = NULL;
    if (bytes <= INTERNAL_MAX_OBJ) {
        p = heap_caps_calloc(1, bytes, FAST_INTERNAL);
    }
    if (!p) {
        p = heap_caps_calloc(1, bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    }
    return p;
}

void *dsp_alloc_fast(size_t bytes)
{
    void *p = heap_caps_calloc(1, bytes, MALLOC_CAP_SPM | MALLOC_CAP_8BIT);
    if (!p && bytes <= 8192) {
        p = heap_caps_calloc(1, bytes, FAST_INTERNAL);
    }
    if (!p) {
        p = heap_caps_calloc(1, bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    }
    return p;
}

float *dsp_design_lpf(int ntaps, float cutoff_hz, float fs, win_t win)
{
    float *h = dsp_alloc(sizeof(float) * ntaps);
    if (!h) {
        return NULL;
    }
    const float fc = cutoff_hz / fs;
    const float m = (float)(ntaps - 1);
    float sum = 0.0f;
    for (int n = 0; n < ntaps; n++) {
        const float x = (float)n - m / 2.0f;
        const float sinc = (fabsf(x) < 1e-6f) ? 2.0f * fc
                                                : sinf(DSP_TWO_PI * fc * x) / ((float)M_PI * x);
        float w;
        if (win == WIN_HAMMING) {
            w = 0.54f - 0.46f * cosf(DSP_TWO_PI * n / m);
        } else {
            w = 0.42f - 0.5f * cosf(DSP_TWO_PI * n / m) + 0.08f * cosf(2.0f * DSP_TWO_PI * n / m);
        }
        h[n] = sinc * w;
        sum += h[n];
    }
    for (int n = 0; n < ntaps; n++) {
        h[n] /= sum;
    }
    return h;
}

/* ---- complex FIR ---- */

bool cfir_init(cfir_t *f, int ntaps, float cutoff, float fs, int decim, win_t win, int max_in)
{
    memset(f, 0, sizeof(*f));
    f->h = dsp_design_lpf(ntaps, cutoff, fs, win);
    f->buf = dsp_alloc(sizeof(cf32_t) * (ntaps + max_in));
    f->ntaps = ntaps;
    f->decim = decim;
    f->max_in = max_in;
    return f->h && f->buf;
}

void cfir_free(cfir_t *f)
{
    free(f->h);
    free(f->buf);
    memset(f, 0, sizeof(*f));
}

void cfir_reset(cfir_t *f)
{
    f->fill = 0;
}

int cfir_run(cfir_t *f, const cf32_t *in, int n, cf32_t *out)
{
    if (n > f->max_in) {
        n = f->max_in;
    }
    memcpy(f->buf + f->fill, in, sizeof(cf32_t) * n);
    f->fill += n;
    const int nt = f->ntaps;
    const float *h = f->h;
    int s = 0, nout = 0;
    while (s + nt <= f->fill) {
        const cf32_t *x = f->buf + s;
        float re0 = 0, im0 = 0, re1 = 0, im1 = 0;
        int k = 0;
        for (; k + 1 < nt; k += 2) {
            re0 += h[k] * x[k].re;
            im0 += h[k] * x[k].im;
            re1 += h[k + 1] * x[k + 1].re;
            im1 += h[k + 1] * x[k + 1].im;
        }
        if (k < nt) {
            re0 += h[k] * x[k].re;
            im0 += h[k] * x[k].im;
        }
        out[nout].re = re0 + re1;
        out[nout].im = im0 + im1;
        nout++;
        s += f->decim;
    }
    const int keep = f->fill - s;
    memmove(f->buf, f->buf + s, sizeof(cf32_t) * keep);
    f->fill = keep;
    return nout;
}

/* ---- real FIR ---- */

bool rfir_init(rfir_t *f, int ntaps, float cutoff, float fs, int decim, win_t win, int max_in)
{
    memset(f, 0, sizeof(*f));
    f->h = dsp_design_lpf(ntaps, cutoff, fs, win);
    f->buf = dsp_alloc(sizeof(float) * (ntaps + max_in));
    f->ntaps = ntaps;
    f->decim = decim;
    f->max_in = max_in;
    return f->h && f->buf;
}

void rfir_free(rfir_t *f)
{
    free(f->h);
    free(f->buf);
    memset(f, 0, sizeof(*f));
}

void rfir_reset(rfir_t *f)
{
    f->fill = 0;
}

int rfir_run(rfir_t *f, const float *in, int n, float *out)
{
    if (n > f->max_in) {
        n = f->max_in;
    }
    memcpy(f->buf + f->fill, in, sizeof(float) * n);
    f->fill += n;
    const int nt = f->ntaps;
    const float *h = f->h;
    int s = 0, nout = 0;
    while (s + nt <= f->fill) {
        const float *x = f->buf + s;
        float a0 = 0, a1 = 0;
        int k = 0;
        for (; k + 1 < nt; k += 2) {
            a0 += h[k] * x[k];
            a1 += h[k + 1] * x[k + 1];
        }
        if (k < nt) {
            a0 += h[k] * x[k];
        }
        out[nout++] = a0 + a1;
        s += f->decim;
    }
    const int keep = f->fill - s;
    memmove(f->buf, f->buf + s, sizeof(float) * keep);
    f->fill = keep;
    return nout;
}

/* ---- NCO ---- */

void nco_init(nco_t *n, float shift_hz, float fs)
{
    const float w = -DSP_TWO_PI * shift_hz / fs;
    n->rot.re = cosf(w);
    n->rot.im = sinf(w);
    n->ph.re = 1.0f;
    n->ph.im = 0.0f;
}

static inline void nco_renorm(cf32_t *p)
{
    const float m = sqrtf(p->re * p->re + p->im * p->im);
    if (m > 0.0f) {
        p->re /= m;
        p->im /= m;
    }
}

void nco_mix_cu8(nco_t *n, const uint8_t *iq, int count, cf32_t *out)
{
    cf32_t ph = n->ph;
    const cf32_t rot = n->rot;
    const float k = 1.0f / 127.5f;
    for (int i = 0; i < count; i++) {
        const float xr = ((float)iq[2 * i] - 127.5f) * k;
        const float xi = ((float)iq[2 * i + 1] - 127.5f) * k;
        out[i].re = xr * ph.re - xi * ph.im;
        out[i].im = xr * ph.im + xi * ph.re;
        const float pr = ph.re * rot.re - ph.im * rot.im;
        ph.im = ph.re * rot.im + ph.im * rot.re;
        ph.re = pr;
    }
    nco_renorm(&ph);
    n->ph = ph;
}

void nco_mix(nco_t *n, const cf32_t *in, int count, cf32_t *out)
{
    cf32_t ph = n->ph;
    const cf32_t rot = n->rot;
    for (int i = 0; i < count; i++) {
        const cf32_t x = in[i];
        out[i].re = x.re * ph.re - x.im * ph.im;
        out[i].im = x.re * ph.im + x.im * ph.re;
        const float pr = ph.re * rot.re - ph.im * rot.im;
        ph.im = ph.re * rot.im + ph.im * rot.re;
        ph.re = pr;
    }
    nco_renorm(&ph);
    n->ph = ph;
}
