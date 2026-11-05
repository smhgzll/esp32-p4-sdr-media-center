#pragma once
/*
 * Host-only DAB+ superframe / PAD *encoder* used by test_dabplus.c and
 * dabplus_tool.c (ETSI TS 102 563, EN 300 401 section 7). Independent of
 * main/dabplus.c (bitwise CRCs, LFSR RS encoder).
 */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

/* ------------------------------------------------------------ CRCs */

static inline uint16_t enc_crc16(uint16_t poly, uint16_t crc, const uint8_t *p, size_t n)
{
    for (size_t i = 0; i < n; i++) {
        crc ^= (uint16_t)(p[i] << 8);
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ poly) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

/* append CRC-CCITT (init 0xFFFF, inverted, MSB first) after p[0..n-1] */
static inline void enc_put_ccitt(uint8_t *p, size_t n)
{
    const uint16_t c = (uint16_t)~enc_crc16(0x1021, 0xFFFF, p, n);
    p[n] = (uint8_t)(c >> 8);
    p[n + 1] = (uint8_t)c;
}

/* ------------------------------------------------------------ RS(120,110) */

typedef struct {
    uint8_t exp[512], log[256];
    uint8_t gen[11]; /* gen[0] = x^10 coefficient (1) .. gen[10] = x^0 */
} enc_rs_t;

static inline uint8_t enc_gmul(const enc_rs_t *r, uint8_t a, uint8_t b)
{
    return (a && b) ? r->exp[r->log[a] + r->log[b]] : 0;
}

static inline void enc_rs_init(enc_rs_t *r)
{
    unsigned x = 1;
    for (int i = 0; i < 255; i++) {
        r->exp[i] = (uint8_t)x;
        r->log[x] = (uint8_t)i;
        x <<= 1;
        if (x & 0x100) x ^= 0x11D;
    }
    for (int i = 255; i < 512; i++) r->exp[i] = r->exp[i - 255];
    /* g(x) = prod_{j=0..9} (x + alpha^j), stored highest degree first */
    uint8_t g[11] = {1};
    int deg = 0;
    for (int j = 0; j < 10; j++) {
        uint8_t ng[11] = {0};
        for (int i = 0; i <= deg; i++) {
            ng[i] ^= g[i];                                /* * x */
            ng[i + 1] ^= enc_gmul(r, g[i], r->exp[j]);    /* * alpha^j */
        }
        deg++;
        memcpy(g, ng, sizeof(g));
    }
    memcpy(r->gen, g, sizeof(g));
}

/* systematic: parity[10] = data(x) * x^10 mod g(x) */
static inline void enc_rs_parity(const enc_rs_t *r, const uint8_t *data, uint8_t *par)
{
    uint8_t reg[10] = {0};
    for (int k = 0; k < 110; k++) {
        const uint8_t fb = data[k] ^ reg[0];
        memmove(reg, reg + 1, 9);
        reg[9] = 0;
        if (fb) {
            for (int i = 0; i < 10; i++) reg[i] ^= enc_gmul(r, fb, r->gen[i + 1]);
        }
    }
    memcpy(par, reg, 10);
}

/* ------------------------------------------------------------ superframe */

/* Build one superframe of 120*s bytes (s = bitrate/8). aus[i] are AU
 * payloads (without CRC). The last AU is zero-padded up to 110*s
 * (the padding becomes part of it). Returns false if it does not fit. */
static inline bool enc_superframe(const enc_rs_t *r, uint8_t *sf, int s, int dac, int sbr, int chm, int ps,
                                  int mps, const uint8_t *const *aus, const size_t *lens)
{
    const int num = dac ? (sbr ? 3 : 6) : (sbr ? 2 : 4);
    const size_t data_len = 110u * (size_t)s;
    size_t start[7];
    start[0] = num == 2 ? 5 : num == 3 ? 6 : num == 4 ? 8 : 11;
    for (int i = 1; i <= num; i++) start[i] = start[i - 1] + lens[i - 1] + 2;
    if (start[num] > data_len || data_len > 4095) return false;
    start[num] = data_len;
    memset(sf, 0, 120u * (size_t)s);
    sf[2] = (uint8_t)((dac << 6) | (sbr << 5) | (chm << 4) | (ps << 3) | (mps & 7));
    for (int i = 1; i < num; i++) {
        const int bit = 24 + (i - 1) * 12;
        uint8_t *p = sf + bit / 8;
        if (bit & 7) {
            p[0] |= (uint8_t)(start[i] >> 8);
            p[1] = (uint8_t)start[i];
        } else {
            p[0] = (uint8_t)(start[i] >> 4);
            p[1] = (uint8_t)((start[i] & 0x0F) << 4);
        }
    }
    for (int i = 0; i < num; i++) {
        memcpy(sf + start[i], aus[i], lens[i]);
        enc_put_ccitt(sf + start[i], start[i + 1] - start[i] - 2);
    }
    const uint16_t fc = enc_crc16(0x782F, 0, sf + 2, 9);
    sf[0] = (uint8_t)(fc >> 8);
    sf[1] = (uint8_t)fc;
    uint8_t cw[110], par[10];
    for (int i = 0; i < s; i++) {
        for (int k = 0; k < 110; k++) cw[k] = sf[i + k * s];
        enc_rs_parity(r, cw, par);
        for (int k = 0; k < 10; k++) sf[i + (110 + k) * s] = par[k];
    }
    return true;
}

/* ------------------------------------------------------------ PAD / DLS */

#define ENC_PAD_Q 2048

typedef struct {
    uint8_t q[ENC_PAD_Q];        /* queued X-PAD payload bytes */
    uint8_t start[ENC_PAD_Q];    /* 1 = first byte of a data group */
    size_t qn;
    int toggle;
    bool use_continuation;       /* send DG continuations without CI */
    bool prev_dls;               /* previous AU carried DLS X-PAD */
} enc_pad_t;

static inline void enc_pad_queue_dg(enc_pad_t *e, const uint8_t *dg, size_t n)
{
    if (e->qn + n > ENC_PAD_Q) return;
    memcpy(e->q + e->qn, dg, n);
    memset(e->start + e->qn, 0, n);
    e->start[e->qn] = 1;
    e->qn += n;
}

/* queue a Dynamic Label (raw bytes in charset cs) as segments of <= 16 bytes */
static inline void enc_pad_queue_dls(enc_pad_t *e, const uint8_t *txt, size_t n, int cs, bool new_toggle)
{
    if (new_toggle) e->toggle ^= 1;
    size_t nseg = (n + 15) / 16;
    if (nseg == 0) nseg = 1;
    for (size_t sg = 0; sg < nseg; sg++) {
        const size_t c = (sg + 1) * 16 <= n ? 16 : n - sg * 16;
        uint8_t dg[20];
        dg[0] = (uint8_t)((e->toggle << 7) | ((sg == 0) << 6) | ((sg == nseg - 1) << 5) | ((c - 1) & 0x0F));
        dg[1] = sg == 0 ? (uint8_t)(cs << 4) : (uint8_t)(sg << 4);
        memcpy(dg + 2, txt + sg * 16, c);
        enc_put_ccitt(dg, 2 + c);
        enc_pad_queue_dg(e, dg, 4 + c);
    }
}

/* Produce the DSE (id 4) + PAD for one AU into out; returns its length.
 * X-PAD: variable size, one 16-byte subfield (CI byte + end marker) or an
 * 18-byte continuation without CI. */
static inline size_t enc_pad_dse(enc_pad_t *e, uint8_t *out)
{
    uint8_t x[64];
    size_t xn = 0;
    bool ci = false;
    int xind = 0;
    if (e->qn) {
        const bool st = e->start[0];
        size_t take;
        if (!st && e->use_continuation && e->prev_dls) {
            take = 18;
            ci = false;
        } else {
            x[xn++] = (uint8_t)((4 << 5) | (st ? 2 : 3)); /* length index 4 = 16 bytes */
            x[xn++] = 0x00;                               /* end marker */
            take = 16;
            ci = true;
        }
        /* never let the next data group start inside this subfield */
        size_t c = 0;
        while (c < take && c < e->qn && (c == 0 || !e->start[c])) c++;
        memcpy(x + xn, e->q, c);
        memset(x + xn + c, 0, take - c);
        xn += take;
        memmove(e->q, e->q + c, e->qn - c);
        memmove(e->start, e->start + c, e->qn - c);
        e->qn -= c;
        xind = 2;
        e->prev_dls = true;
    } else {
        e->prev_dls = false;
    }
    const size_t pad_len = xn + 2;
    size_t o = 0;
    out[o++] = 0x80; /* id_syn_ele 4 (DSE), tag 0, data_byte_align_flag 0 */
    if (pad_len >= 255) {
        out[o++] = 255;
        out[o++] = (uint8_t)(pad_len - 255);
    } else {
        out[o++] = (uint8_t)pad_len;
    }
    for (size_t i = 0; i < xn; i++) out[o + i] = x[xn - 1 - i]; /* byte-reversed X-PAD */
    o += xn;
    out[o++] = (uint8_t)(xind << 4);    /* F-PAD type 00, X-PAD ind, byte L ind 0 */
    out[o++] = ci ? 0x02 : 0x00;        /* CI flag */
    return o;
}
