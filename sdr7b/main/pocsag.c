/*
 * POCSAG decoder. See pocsag.h.
 *
 * Per rate detector, per input sample (48 kS/s):
 *   moving sum over one bit (exact int32 running sum) = NRZ matched filter
 *   -> slicer at the midpoint of a peak/valley envelope tracker (follows
 *      DC from frequency error; unaffected by unbalanced data)
 *   -> PLL on threshold crossings, sample at mid-bit.
 * Per bit: preamble (>= 64 alternating bits) arms the sync search for a
 * while; sync 0x7CD215D8 (or its complement => inverted polarity) with <= 2
 * bit errors starts a batch; 16 codewords follow, then the next sync is
 * expected (<= 4 errors) or the message is flushed and we go back to hunting.
 */
#include "pocsag.h"

#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "dsp_util.h"
#include "msglog.h"

#define FS 48000
#define NRATES 3
#define MA_MAX 94
#define SYNC 0x7CD215D8u
#define IDLE 0x7A89C197u
#define BCH_POLY 0x769u        /* x^10+x^9+x^8+x^6+x^5+x^3+1 */
#define MAXCW 64               /* message codewords kept (20 bits each) */
#define PREAMBLE_BITS 64       /* alternating bits that arm the sync search */
#define PREAMBLE_HOLD 1200     /* bits the arming lasts after the last alternation */
#define SYNC_ERR_HUNT 2
#define SYNC_ERR_BATCH 4
#define TEXT_MAX 130
#define MA_SCALE 1048576.0f

enum { ST_HUNT, ST_BATCH };

typedef struct {
    int rate;
    int ma_len;
    float step;                /* PLL phase step per sample */
    int32_t ring[MA_MAX];
    int32_t acc;
    int rpos;
    float hi, lo;              /* peak / valley envelope of the filter output */
    float att, dec;            /* envelope attack / decay per sample */
    float pll;
    int prev;
    /* bit level */
    uint32_t sr;
    int last_bit;
    int alt_run;
    int pre_timer;
    int state;
    bool inverted;
    int bitcnt;
    int cw_idx;
    /* message */
    bool active;
    uint32_t ric;
    int func;
    int n, ngood, nerr, nerr_pend;
    uint32_t data[MAXCW];
} det_t;

struct pocsag {
    uint16_t syn_tab[1024];    /* syndrome -> (pos1+1) | (pos2+1) << 5, 0 = none */
    det_t det[NRATES];
    uint32_t msgs_ok;
};

static const int k_rates[NRATES] = {512, 1200, 2400};

/* ------------------------------------------------------------------ BCH */

static uint32_t bch_syndrome(uint32_t w31)
{
    for (int i = 30; i >= 10; i--) {
        if (w31 & (1u << i)) {
            w31 ^= BCH_POLY << (i - 10);
        }
    }
    return w31 & 0x3FF;
}

static int popcount32(uint32_t v)
{
    v = v - ((v >> 1) & 0x55555555u);
    v = (v & 0x33333333u) + ((v >> 2) & 0x33333333u);
    return (int)((((v + (v >> 4)) & 0x0F0F0F0Fu) * 0x01010101u) >> 24);
}

/* Returns the number of corrected bits, or -1 if uncorrectable. */
static int bch_fix(const uint16_t *tab, uint32_t *cw)
{
    const uint32_t s = bch_syndrome(*cw >> 1);
    int nb = 0;
    if (s) {
        const uint16_t e = tab[s];
        if (!e) {
            return -1;
        }
        *cw ^= 2u << ((e & 31) - 1);
        nb = 1;
        if (e >> 5) {
            *cw ^= 2u << ((e >> 5) - 1);
            nb = 2;
        }
    }
    if (popcount32(*cw) & 1) { /* parity bit wrong too */
        if (nb == 2) {
            return -1;
        }
        *cw ^= 1u;
        nb++;
    }
    return nb;
}

/* ------------------------------------------------------------- messages */

static void decode_numeric(const det_t *d, char *out, int max)
{
    static const char tab[] = "0123456789*U -)(";
    int k = 0;
    for (int i = 0; i < d->ngood && k < max - 1; i++) {
        for (int j = 0; j < 5 && k < max - 1; j++) {
            const uint32_t nib = (d->data[i] >> (16 - 4 * j)) & 0xF;
            const uint32_t rev = ((nib & 1) << 3) | ((nib & 2) << 1) | ((nib & 4) >> 1) | ((nib & 8) >> 3);
            out[k++] = tab[rev];
        }
    }
    while (k > 0 && out[k - 1] == ' ') {
        k--;
    }
    out[k] = 0;
}

/* Returns true if every kept character was printable ASCII. Trailing
 * non-printables (padding) are dropped. */
static bool decode_alpha(const det_t *d, char *out, int max)
{
    int k = 0, nbit = 0, keep = 0, last_bad = -1;
    unsigned c = 0;
    for (int i = 0; i < d->ngood && k < max - 1; i++) {
        for (int b = 19; b >= 0 && k < max - 1; b--) {
            c |= ((d->data[i] >> b) & 1u) << nbit;
            if (++nbit < 7) {
                continue;
            }
            if (c == 0 || c == 0x03 || c == 0x04) { /* NUL / ETX / EOT */
                i = d->ngood;
                break;
            }
            if (c < 0x20 || c > 0x7E) {
                if (c != '\r' && c != '\n') {
                    last_bad = k;
                }
                out[k++] = '.';
            } else {
                out[k++] = (char)c;
                keep = k;
            }
            c = 0;
            nbit = 0;
        }
    }
    while (keep > 0 && out[keep - 1] == ' ') {
        keep--;
    }
    out[keep] = 0;
    return keep > 0 && last_bad < keep;
}

static bool numeric_clean(const char *s)
{
    for (; *s; s++) {
        if (!((*s >= '0' && *s <= '9') || *s == ' ' || *s == '-' || *s == '(' || *s == ')')) {
            return false;
        }
    }
    return true;
}

static void flush(pocsag_t *p, det_t *d)
{
    if (!d->active) {
        return;
    }
    d->active = false;
    char hdr[32];
    snprintf(hdr, sizeof(hdr), "%u/%d", (unsigned)d->ric, d->func);
    const char *err = d->nerr ? " [ERR]" : "";
    if (d->ngood == 0) {
        msglog_add(MSG_POCSAG, "%s TONE %d%s", hdr, d->rate, err);
        p->msgs_ok++;
        return;
    }
    char num[TEXT_MAX], alp[TEXT_MAX];
    decode_numeric(d, num, sizeof(num));
    const bool alpha_ok = decode_alpha(d, alp, sizeof(alp));
    const bool num_ok = numeric_clean(num);
    bool alpha;
    switch (d->func) {
    case 0:
        alpha = !num_ok && alpha_ok;
        break;
    case 3:
        alpha = alpha_ok || !num_ok;
        break;
    default:
        alpha = !num_ok;
        break;
    }
    msglog_add(MSG_POCSAG, "%s %s %d: %s%s", hdr, alpha ? "ALPHA" : "NUM", d->rate, alpha ? alp : num, err);
    p->msgs_ok++;
}

static void on_codeword(pocsag_t *p, det_t *d, uint32_t cw, int idx)
{
    if (bch_fix(p->syn_tab, &cw) < 0) {
        if (d->active && d->n < MAXCW) {
            d->data[d->n++] = (cw >> 11) & 0xFFFFF;
            d->nerr_pend++;
        }
        return;
    }
    if (cw == IDLE) {
        flush(p, d);
        return;
    }
    if (!(cw & 0x80000000u)) { /* address codeword */
        flush(p, d);
        d->active = true;
        d->ric = (((cw >> 13) & 0x3FFFF) << 3) | (uint32_t)(idx >> 1);
        d->func = (int)((cw >> 11) & 3);
        d->n = d->ngood = d->nerr = d->nerr_pend = 0;
        return;
    }
    if (d->active && d->n < MAXCW) {
        d->data[d->n++] = (cw >> 11) & 0xFFFFF;
        d->ngood = d->n;
        d->nerr += d->nerr_pend;
        d->nerr_pend = 0;
    }
}

static void on_bit(pocsag_t *p, det_t *d, int b)
{
    if (b != d->last_bit) {
        if (++d->alt_run >= PREAMBLE_BITS) {
            d->pre_timer = PREAMBLE_HOLD;
        }
    } else {
        d->alt_run = 0;
    }
    d->last_bit = b;
    if (d->pre_timer > 0) {
        d->pre_timer--;
    }
    d->sr = (d->sr << 1) | (uint32_t)b;

    if (d->state == ST_HUNT) {
        if (d->pre_timer > 0) {
            if (popcount32(d->sr ^ SYNC) <= SYNC_ERR_HUNT) {
                d->inverted = false;
            } else if (popcount32(~d->sr ^ SYNC) <= SYNC_ERR_HUNT) {
                d->inverted = true;
            } else {
                return;
            }
            d->state = ST_BATCH;
            d->bitcnt = 0;
            d->cw_idx = 0;
        }
        return;
    }
    if (++d->bitcnt < 32) {
        return;
    }
    d->bitcnt = 0;
    const uint32_t cw = d->inverted ? ~d->sr : d->sr;
    if (d->cw_idx < 16) {
        on_codeword(p, d, cw, d->cw_idx++);
        return;
    }
    if (popcount32(cw ^ SYNC) <= SYNC_ERR_BATCH) {
        d->cw_idx = 0; /* next batch */
        return;
    }
    flush(p, d);
    d->state = ST_HUNT;
    if (d->pre_timer < 64) {
        d->pre_timer = 64; /* allow a quick re-sync after a slip */
    }
}

static inline void det_sample(pocsag_t *p, det_t *d, float x)
{
    x = x > 8.0f ? 8.0f : (x < -8.0f ? -8.0f : x);
    if (x != x) {
        x = 0.0f;
    }
    const int32_t v = (int32_t)(x * MA_SCALE);
    d->acc += v - d->ring[d->rpos];
    d->ring[d->rpos] = v;
    d->rpos = d->rpos + 1 == d->ma_len ? 0 : d->rpos + 1;
    const float y = (float)d->acc * (1.0f / (MA_SCALE * (float)d->ma_len));
    /* peak/valley envelope: fast attack, slow decay towards the signal */
    d->hi += (y - d->hi) * (y > d->hi ? d->att : d->dec);
    d->lo += (y - d->lo) * (y < d->lo ? d->att : d->dec);
    const int lvl = y > 0.5f * (d->hi + d->lo);
    if (lvl != d->prev) {
        d->prev = lvl;
        const float inertia = d->state == ST_BATCH ? 0.85f : 0.7f;
        d->pll = 0.5f + (d->pll - 0.5f) * inertia;
    }
    d->pll += d->step;
    if (d->pll >= 1.0f) {
        d->pll -= 1.0f;
        on_bit(p, d, lvl);
    }
}

/* ------------------------------------------------------------------ API */

void pocsag_reset(pocsag_t *p)
{
    if (!p) {
        return;
    }
    for (int i = 0; i < NRATES; i++) {
        det_t *d = &p->det[i];
        memset(d, 0, sizeof(*d));
        d->rate = k_rates[i];
        d->ma_len = (FS + k_rates[i] / 2) / k_rates[i];
        d->step = (float)k_rates[i] / (float)FS;
        d->att = 2.0f / (float)d->ma_len;         /* ~ half a bit */
        d->dec = 1.0f / (64.0f * (float)d->ma_len); /* ~ 64 bits */
    }
    p->msgs_ok = 0;
}

pocsag_t *pocsag_create(void)
{
    pocsag_t *p = dsp_alloc(sizeof(*p));
    if (!p) {
        return NULL;
    }
    /* single errors first, then double errors (distinct syndromes, d = 5) */
    for (int i = 0; i < 31; i++) {
        p->syn_tab[bch_syndrome(1u << i)] = (uint16_t)(i + 1);
    }
    for (int i = 0; i < 31; i++) {
        for (int j = i + 1; j < 31; j++) {
            const uint32_t s = bch_syndrome((1u << i) | (1u << j));
            if (!p->syn_tab[s]) {
                p->syn_tab[s] = (uint16_t)((i + 1) | ((j + 1) << 5));
            }
        }
    }
    pocsag_reset(p);
    return p;
}

void pocsag_destroy(pocsag_t *p)
{
    free(p);
}

uint32_t pocsag_msgs_ok(pocsag_t *p)
{
    return p ? p->msgs_ok : 0;
}

void pocsag_process(pocsag_t *p, const float *x, size_t n)
{
    if (!p) {
        return;
    }
    for (int r = 0; r < NRATES; r++) {
        det_t *d = &p->det[r];
        for (size_t i = 0; i < n; i++) {
            det_sample(p, d, x[i]);
        }
    }
}
