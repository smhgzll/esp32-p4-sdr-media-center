/*
 * ACARS decoder - see acars.h.
 *
 * Coherent MSK demodulator in the style of acarsdec (msk.c): the envelope
 * (DC removed) is mixed with a 1800 Hz NCO; at each bit instant a half-sine
 * matched filter (one 1200 Hz period, fractionally aligned from an
 * oversampled table) gives v, bits come alternately from Re(v) and Im(v)
 * with the sign pattern + + - -, and the quadrature part drives a 2nd order
 * carrier loop. A 2400 Hz tone therefore means "same bit as before", 1200 Hz
 * "bit changes"; polarity is resolved on the SYN characters.
 *
 * Unlike acarsdec, bit timing is recovered separately from the tone
 * transitions (zero crossings of a smoothed FM discriminator): the pre-key
 * is a steady 2400 Hz tone that carries no timing information, and a clock
 * tied to the carrier phase can hang up a quarter bit off and lose the
 * following SYN characters.
 *
 * Framing (ARINC 618): SYN SYN SOH | mode, address(7), ack, label(2),
 * block id, STX, text, ETX/ETB | BCS(2) DEL. Characters are 7 bit + odd
 * parity, LSB first. BCS is CRC-16 (reflected 0x1021 / 0x8408, init 0, as
 * acarsdec) over mode..ETX including parity bits, transmitted LSB first;
 * running it over the two BCS bytes too yields 0. A single parity error is
 * repaired by trying the 8 bit flips of that character against the CRC.
 */
#include "acars.h"

#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "dsp_util.h"
#include "msglog.h"

#define FS          48000.0f
#define FLEN        41                       /* 48000/1200 + 1: one 1200 Hz period */
#define OVER        12                       /* matched filter oversampling */
#define FLENO       (FLEN * OVER + 1)
#define SPB         (FS / 2400.0f)           /* samples per bit */
#define CAR_KP      0.15f                    /* carrier loop, per bit */
#define CAR_KI      5.0e-4f                  /* rad/sample per bit (= 0.01 rad/bit) */
#define CAR_FMAX    (DSP_TWO_PI * 30.0f / FS)
#define TIM_G_ACQ   0.4f                     /* timing gain while hunting for SYN */
#define TIM_G_TRK   0.08f                    /* ... inside a block */
#define TIM_SNAP    12                       /* bits without a transition -> snap */
#define BOX1        20                       /* discriminator smoothing: boxcar 20 */
#define BOX2        10                       /*   followed by boxcar 10 */
#define DLAG        8                        /* discriminator lag (samples) */
#define DHYST       0.25f                    /* hysteresis, of +-sin(2pi 600 DLAG/FS) = 0.59 */
/* A tone transition shows up as a discriminator zero crossing 14 (boxcars)
 * + DLAG/2 samples later; the matched filter is centred 20 samples before
 * the bit instant, so crossings are expected 2 samples before an instant. */
#define TOFF        (20.0f - 14.0f - DLAG / 2.0f)
#define DC_ALPHA    0.002f
#define MAXTXT      240
#define LINE_MAX    150

#define SYN 0x16
#define SOH 0x01
#define STX 0x02
#define ETX 0x83 /* with odd parity bit */
#define ETB 0x97

enum { WSYN, SYN2, SOH1, TXT, CRC1, CRC2 };

struct acars {
    float *h;
    cf32_t inb[FLEN];
    int idx;
    float dc;
    bool dc_init;
    cf32_t ph, rot, rot0;
    float fi;           /* carrier frequency correction, rad/sample */
    float tclk;         /* samples until the next bit instant */
    int S;
    cf32_t b1[BOX1], b2[BOX2], s1, s2, dl[DLAG];
    int i1, i2, il, resum;
    float dprev;       /* previous discriminator value */
    int dstate;        /* hysteresis state: +1 / -1 */
    float zc_age;      /* samples since the last raw zero crossing */
    int quiet;         /* bits since the last accepted transition */

    int state, nbits;
    uint8_t outbits;
    uint8_t inv;
    uint8_t txt[MAXTXT];
    int len, perr;
    uint8_t crc[2];

    volatile uint32_t msgs_ok;
};

/* NCO step exp(j(w0 + fi)), |fi| <= CAR_FMAX: small-angle rotation of exp(j w0) */
static void set_rate(acars_t *a)
{
    const float c = 1.0f - 0.5f * a->fi * a->fi, sn = a->fi;
    a->rot.re = a->rot0.re * c - a->rot0.im * sn;
    a->rot.im = a->rot0.re * sn + a->rot0.im * c;
}

/* ------------------------------------------------------------------------ */
/* block decoding                                                           */
/* ------------------------------------------------------------------------ */

static uint16_t crc_update(uint16_t crc, uint8_t c)
{
    crc ^= c;
    for (int i = 0; i < 8; i++) {
        crc = (crc & 1) ? (uint16_t)((crc >> 1) ^ 0x8408) : (uint16_t)(crc >> 1);
    }
    return crc;
}

static bool odd_parity(uint8_t c)
{
    return __builtin_popcount(c) & 1;
}

static bool crc_ok(const acars_t *a)
{
    uint16_t crc = 0;
    for (int i = 0; i < a->len; i++) {
        crc = crc_update(crc, a->txt[i]);
    }
    crc = crc_update(crc, a->crc[0]);
    crc = crc_update(crc, a->crc[1]);
    return crc == 0;
}

static char printable(uint8_t c)
{
    return (c >= 0x20 && c <= 0x7E) ? (char)c : '?';
}

static void emit_block(acars_t *a)
{
    if (a->len < 13) {
        return; /* mode .. block id + STX/ETX */
    }
    int bad = -1, npe = 0;
    for (int i = 0; i < a->len; i++) {
        if (!odd_parity(a->txt[i])) {
            npe++;
            bad = i;
        }
    }
    if (npe > 1) {
        return;
    }
    if (!crc_ok(a)) {
        if (npe != 1) {
            return;
        }
        bool fixed = false;
        const uint8_t orig = a->txt[bad];
        for (int b = 0; b < 8 && !fixed; b++) {
            a->txt[bad] = orig ^ (uint8_t)(1u << b);
            fixed = crc_ok(a);
        }
        if (!fixed) {
            return;
        }
    } else if (npe) {
        return;
    }

    uint8_t t[MAXTXT];
    for (int i = 0; i < a->len; i++) {
        t[i] = a->txt[i] & 0x7F;
    }
    char reg[8], label[3], flight[7] = "";
    for (int i = 0; i < 7; i++) {
        reg[i] = printable(t[1 + i]);
    }
    reg[7] = '\0';
    int rl = 7;
    while (rl > 0 && reg[rl - 1] == ' ') {
        reg[--rl] = '\0';
    }
    label[0] = printable(t[9]);
    label[1] = t[10] == 0x7F ? 'd' : printable(t[10]);
    label[2] = '\0';
    const char bid = printable(t[11]);

    int k = 12, end = a->len - 1; /* t[end] is ETX/ETB */
    if (t[k] == STX) {
        k++;
    } else {
        k = end; /* no text */
    }
    if (bid >= '0' && bid <= '9' && end - k >= 10) {
        /* downlink: 4-char message number, 6-char flight id */
        for (int i = 0; i < 6; i++) {
            flight[i] = printable(t[k + 4 + i]);
        }
        flight[6] = '\0';
        k += 10;
        int fl = 6;
        while (fl > 0 && flight[fl - 1] == ' ') {
            flight[--fl] = '\0';
        }
    }

    char line[LINE_MAX + 1];
    int n;
    if (flight[0]) {
        n = snprintf(line, sizeof(line), "REG %s FLT %s LBL %s BLK %c", reg, flight, label, bid);
    } else {
        n = snprintf(line, sizeof(line), "REG %s LBL %s BLK %c", reg, label, bid);
    }
    if (n < 0 || n > LINE_MAX) {
        n = LINE_MAX;
    }
    /* message text: control characters -> single spaces, trimmed */
    bool first = true, space = false;
    for (int i = k; i < end && n < LINE_MAX; i++) {
        const uint8_t c = t[i];
        if (c < 0x20 || c > 0x7E || c == ' ') {
            space = true;
            continue;
        }
        if (first) {
            if (n + 2 >= LINE_MAX) {
                break;
            }
            line[n++] = ':';
            line[n++] = ' ';
            first = false;
        } else if (space) {
            line[n++] = ' ';
            if (n >= LINE_MAX) {
                break;
            }
        }
        space = false;
        line[n++] = (char)c;
    }
    line[n] = '\0';
    a->msgs_ok++;
    msglog_add(MSG_ACARS, "%s", line);
}

/* ------------------------------------------------------------------------ */
/* framing                                                                  */
/* ------------------------------------------------------------------------ */

static void put_bit(acars_t *a, int bit)
{
    a->outbits >>= 1;
    if (bit ^ a->inv) {
        a->outbits |= 0x80;
    }
    if (--a->nbits > 0) {
        return;
    }
    const uint8_t c = a->outbits;
    a->nbits = 8;
    switch (a->state) {
    case WSYN:
        if (c == SYN) {
            a->state = SYN2;
        } else if (c == (uint8_t)~SYN) {
            a->inv ^= 1;
            a->state = SYN2;
        } else {
            a->nbits = 1;
        }
        break;
    case SYN2:
        if (c == SYN) {
            a->state = SOH1;
        } else if (c == (uint8_t)~SYN) {
            a->inv ^= 1;
        } else {
            a->state = WSYN;
            a->nbits = 1;
        }
        break;
    case SOH1:
        if (c == SOH) {
            a->state = TXT;
            a->len = 0;
            a->perr = 0;
        } else {
            a->state = WSYN;
            a->nbits = 1;
        }
        break;
    case TXT:
        a->txt[a->len++] = c;
        if (!odd_parity(c) && ++a->perr > 2) {
            a->state = WSYN; /* noise */
            a->nbits = 1;
        } else if (c == ETX || c == ETB) {
            a->state = CRC1;
        } else if (a->len >= MAXTXT) {
            a->state = WSYN;
            a->nbits = 1;
        }
        break;
    case CRC1:
        a->crc[0] = c;
        a->state = CRC2;
        break;
    default: /* CRC2 */
        a->crc[1] = c;
        emit_block(a);
        a->state = WSYN;
        a->nbits = 1;
        break;
    }
}

/* ------------------------------------------------------------------------ */
/* MSK demodulator                                                          */
/* ------------------------------------------------------------------------ */

/* p: how many samples ago the ideal bit instant was, in (-0.5, 0.5] */
static void bit_instant(acars_t *a, float p)
{
    int o = (int)(OVER * (p + 0.5f));
    if (o > OVER) {
        o = OVER;
    } else if (o < 0) {
        o = 0;
    }
    /* matched filter, oldest sample first */
    const float *h = a->h + o;
    float vr = 0.0f, vi = 0.0f;
    int j = 0;
    for (int i = a->idx; i < FLEN; i++, j += OVER) {
        vr += h[j] * a->inb[i].re;
        vi += h[j] * a->inb[i].im;
    }
    for (int i = 0; i < a->idx; i++, j += OVER) {
        vr += h[j] * a->inb[i].re;
        vi += h[j] * a->inb[i].im;
    }
    const float lvl = sqrtf(vr * vr + vi * vi) + 1e-20f;
    vr /= lvl;
    vi /= lvl;

    float vo, dphi;
    if (a->S & 1) {
        vo = vi;
        dphi = vo >= 0.0f ? -vr : vr;
    } else {
        vo = vr;
        dphi = vo >= 0.0f ? vi : -vi;
    }
    const int bit = ((a->S & 2) ? -vo : vo) > 0.0f;
    a->S = (a->S + 1) & 3;
    if (a->quiet < 1000) {
        a->quiet++;
    }

    /* carrier loop: phase step + frequency integrator */
    a->fi += CAR_KI * dphi;
    if (a->fi > CAR_FMAX) {
        a->fi = CAR_FMAX;
    } else if (a->fi < -CAR_FMAX) {
        a->fi = -CAR_FMAX;
    }
    set_rate(a);
    const float dp = CAR_KP * dphi; /* |dp| <= CAR_KP: small-angle rotation */
    const float cr = 1.0f - 0.5f * dp * dp, ci = dp - dp * dp * dp * (1.0f / 6.0f);
    float pr = a->ph.re * cr - a->ph.im * ci;
    float pi = a->ph.re * ci + a->ph.im * cr;
    const float g = 1.5f - 0.5f * (pr * pr + pi * pi); /* stay on the unit circle */
    a->ph.re = pr * g;
    a->ph.im = pi * g;

    put_bit(a, bit);
}

/* ------------------------------------------------------------------------ */
/* API                                                                      */
/* ------------------------------------------------------------------------ */

acars_t *acars_create(void)
{
    acars_t *a = dsp_alloc(sizeof(acars_t));
    if (!a) {
        return NULL;
    }
    a->h = dsp_alloc(sizeof(float) * FLENO);
    if (!a->h) {
        free(a);
        return NULL;
    }
    a->rot0.re = cosf(DSP_TWO_PI * 1800.0f / FS);
    a->rot0.im = sinf(DSP_TWO_PI * 1800.0f / FS);
    for (int i = 0; i < FLENO; i++) {
        const float t = (float)(i - (FLENO - 1) / 2) / (FS * OVER);
        const float v = cosf(DSP_TWO_PI * 600.0f * t);
        a->h[i] = v > 0.0f ? v : 0.0f;
    }
    acars_reset(a);
    return a;
}

void acars_destroy(acars_t *a)
{
    if (!a) {
        return;
    }
    free(a->h);
    free(a);
}

void acars_reset(acars_t *a)
{
    if (!a) {
        return;
    }
    memset(a->inb, 0, sizeof(a->inb));
    a->idx = 0;
    a->dc = 0.0f;
    a->dc_init = false;
    a->ph.re = 1.0f;
    a->ph.im = 0.0f;
    a->fi = 0.0f;
    set_rate(a);
    a->tclk = SPB;
    a->S = 0;
    memset(a->b1, 0, sizeof(a->b1));
    memset(a->b2, 0, sizeof(a->b2));
    memset(a->dl, 0, sizeof(a->dl));
    a->s1.re = a->s1.im = a->s2.re = a->s2.im = 0.0f;
    a->i1 = a->i2 = a->il = a->resum = 0;
    a->dprev = 0.0f;
    a->dstate = 1;
    a->zc_age = 1e9f;
    a->quiet = 1000;
    a->state = WSYN;
    a->nbits = 1;
    a->outbits = 0;
    a->inv = 0;
    a->len = 0;
    a->perr = 0;
}

void acars_process(acars_t *a, const float *env, size_t n)
{
    if (!a || !env || n == 0) {
        return;
    }
    if (!a->dc_init) {
        a->dc = env[0];
        a->dc_init = true;
    }
    for (size_t i = 0; i < n; i++) {
        const float y = env[i] - a->dc;
        a->dc += DC_ALPHA * y;

        /* mix to baseband around 1800 Hz */
        cf32_t z;
        z.re = y * a->ph.re;
        z.im = -y * a->ph.im;
        a->inb[a->idx] = z;
        if (++a->idx == FLEN) {
            a->idx = 0;
        }
        const float pr = a->ph.re * a->rot.re - a->ph.im * a->rot.im;
        a->ph.im = a->ph.re * a->rot.im + a->ph.im * a->rot.re;
        a->ph.re = pr;

        /* smoothed discriminator for the bit clock */
        a->s1.re += z.re - a->b1[a->i1].re;
        a->s1.im += z.im - a->b1[a->i1].im;
        a->b1[a->i1] = z;
        if (++a->i1 == BOX1) {
            a->i1 = 0;
        }
        a->s2.re += a->s1.re - a->b2[a->i2].re;
        a->s2.im += a->s1.im - a->b2[a->i2].im;
        a->b2[a->i2] = a->s1;
        if (++a->i2 == BOX2) {
            a->i2 = 0;
        }
        if (++a->resum == 4096) { /* flush running-sum rounding drift */
            a->resum = 0;
            cf32_t t1 = {0.0f, 0.0f}, t2 = {0.0f, 0.0f};
            for (int k = 0; k < BOX1; k++) {
                t1.re += a->b1[k].re;
                t1.im += a->b1[k].im;
            }
            for (int k = 0; k < BOX2; k++) {
                t2.re += a->b2[k].re;
                t2.im += a->b2[k].im;
            }
            a->s1 = t1;
            a->s2 = t2;
        }
        /* lag-DLAG discriminator Im(s2 conj(s2[-DLAG])); normalised it is
         * ~ +-0.59 for 2400 / 1200 Hz */
        const cf32_t o = a->dl[a->il];
        a->dl[a->il] = a->s2;
        if (++a->il == DLAG) {
            a->il = 0;
        }
        /* |d| > thr  <=>  normalised value beyond +-DHYST (no division) */
        const float thr = 0.5f * DHYST * (a->s2.re * a->s2.re + a->s2.im * a->s2.im + o.re * o.re + o.im * o.im);
        const float d = a->s2.im * o.re - a->s2.re * o.im;

        a->tclk -= 1.0f;
        if (a->tclk < 0.5f) {
            const float p = -a->tclk;
            a->tclk += SPB;
            bit_instant(a, p);
        }

        a->zc_age += 1.0f;
        if ((d > 0.0f) != (a->dprev > 0.0f)) {
            /* linear interpolation between the previous and this sample */
            a->zc_age = 1.0f - a->dprev / (a->dprev - d);
        }
        if ((a->dstate > 0 && d < -thr) || (a->dstate < 0 && d > thr)) {
            /* confirmed tone transition */
            a->dstate = -a->dstate;
            if (a->zc_age < 0.5f * SPB) {
                float e = a->tclk + a->zc_age - TOFF;
                if (e >= 0.5f * SPB) {
                    e -= SPB;
                } else if (e < -0.5f * SPB) {
                    e += SPB;
                }
                float g = TIM_G_TRK;
                if (a->state == WSYN) {
                    /* after a long steady tone (pre-key) the clock phase is
                     * unknown: take the first transition as it is */
                    g = a->quiet >= TIM_SNAP ? 1.0f : TIM_G_ACQ;
                }
                a->tclk -= g * e;
                a->quiet = 0;
            }
        }
        a->dprev = d;
    }
}

uint32_t acars_msgs_ok(acars_t *a)
{
    return a ? a->msgs_ok : 0;
}
