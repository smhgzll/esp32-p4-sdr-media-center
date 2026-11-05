/*
 * DAB channel decoding: mother code, puncturing, Viterbi, PRBS, CRC.
 * See dab_viterbi.h.
 */
#include "dab_viterbi.h"

#include <stdlib.h>
#include <string.h>

#include "dsp_util.h"

/* ------------------------------------------------------------ puncturing */

/* PI_x (EN 300 401 table 31): 8 groups of 4 bits; each group keeps the first
 * 1..4 bits. Raising x by one adds a bit to the groups in the order below
 * (cycling 3 times). Verified against the published table. */
static uint32_t pi_mask(int pi)
{
    static const uint8_t rank[8] = {0, 4, 2, 6, 1, 5, 3, 7};
    uint32_t m = 0;
    for (int g = 0; g < 8; g++) {
        const int ones = 1 + (pi - rank[g] + 7) / 8;
        for (int j = 0; j < ones; j++) {
            m |= 1u << (31 - (4 * g + j));
        }
    }
    return m;
}

/* VT: 1100 repeated over the 24 tail bits */
#define VT_MASK 0xCCCCCC00u

int dab_punct_info_bits(const dab_punct_t *p)
{
    int n = 0;
    for (int i = 0; i < p->nseg; i++) {
        n += p->seg[i].blocks * 32;
    }
    return n;
}

int dab_punct_coded_bits(const dab_punct_t *p)
{
    int n = 12;
    for (int i = 0; i < p->nseg; i++) {
        n += p->seg[i].blocks * 4 * (8 + p->seg[i].pi);
    }
    return n;
}

static void punct_set(dab_punct_t *p, int l1, int pi1, int l2, int pi2)
{
    memset(p, 0, sizeof(*p));
    if (l1 > 0) {
        p->seg[p->nseg].blocks = (uint16_t)l1;
        p->seg[p->nseg++].pi = (uint8_t)pi1;
    }
    if (l2 > 0) {
        p->seg[p->nseg].blocks = (uint16_t)l2;
        p->seg[p->nseg++].pi = (uint8_t)pi2;
    }
}

void dab_punct_fic(dab_punct_t *p)
{
    punct_set(p, 21, 16, 3, 15);
}

int dab_punct_eep(dab_punct_t *p, int option, int level, int size_cu)
{
    memset(p, 0, sizeof(*p));
    if (option == 0) {
        static const uint8_t div[4] = {12, 8, 6, 4};
        if (level < 1 || level > 4 || size_cu % div[level - 1]) {
            return 0;
        }
        const int n = size_cu / div[level - 1];
        if (n < 1) {
            return 0;
        }
        switch (level) {
        case 1: punct_set(p, 6 * n - 3, 24, 3, 23); break;
        case 2:
            if (n == 1) {
                punct_set(p, 5, 13, 1, 12);
            } else {
                punct_set(p, 2 * n - 3, 14, 4 * n + 3, 13);
            }
            break;
        case 3: punct_set(p, 6 * n - 3, 8, 3, 7); break;
        default: punct_set(p, 4 * n - 3, 3, 2 * n + 3, 2); break;
        }
        return 8 * n;
    }
    if (option == 1) {
        static const uint8_t div[4] = {27, 21, 18, 15};
        static const uint8_t pis[4] = {10, 6, 4, 2};
        if (level < 1 || level > 4 || size_cu % div[level - 1]) {
            return 0;
        }
        const int n = size_cu / div[level - 1];
        if (n < 1) {
            return 0;
        }
        punct_set(p, 24 * n - 3, pis[level - 1], 3, pis[level - 1] - 1);
        return 32 * n;
    }
    return 0;
}

/* UEP table (EN 300 401 table 6 / 7): size CU, level, bitrate, L1..L4, PI1..PI4 */
static const struct {
    uint16_t size;
    uint8_t level;
    uint16_t rate;
    uint8_t l[4];
    uint8_t pi[4];
} uep_tab[64] = {
    {16, 5, 32, {3, 4, 17, 0}, {5, 3, 2, 0}},
    {21, 4, 32, {3, 3, 18, 0}, {11, 6, 5, 0}},
    {24, 3, 32, {3, 4, 14, 3}, {15, 9, 6, 8}},
    {29, 2, 32, {3, 4, 14, 3}, {22, 13, 8, 13}},
    {35, 1, 32, {3, 5, 13, 3}, {24, 17, 12, 17}},
    {24, 5, 48, {4, 3, 26, 3}, {5, 4, 2, 3}},
    {29, 4, 48, {3, 4, 26, 3}, {9, 6, 4, 6}},
    {35, 3, 48, {3, 4, 26, 3}, {15, 10, 6, 9}},
    {42, 2, 48, {3, 4, 26, 3}, {24, 14, 8, 15}},
    {52, 1, 48, {3, 5, 25, 3}, {24, 18, 13, 18}},
    {29, 5, 56, {6, 10, 23, 3}, {5, 4, 2, 3}},
    {35, 4, 56, {6, 10, 23, 3}, {9, 6, 4, 5}},
    {42, 3, 56, {6, 12, 21, 3}, {16, 7, 6, 9}},
    {52, 2, 56, {6, 10, 23, 3}, {23, 13, 8, 13}},
    {32, 5, 64, {6, 9, 31, 2}, {5, 3, 2, 3}},
    {42, 4, 64, {6, 9, 33, 0}, {11, 6, 5, 0}},
    {48, 3, 64, {6, 12, 27, 3}, {16, 8, 6, 9}},
    {58, 2, 64, {6, 10, 29, 3}, {23, 13, 8, 13}},
    {70, 1, 64, {6, 11, 28, 3}, {24, 18, 12, 18}},
    {40, 5, 80, {6, 10, 41, 3}, {6, 3, 2, 3}},
    {52, 4, 80, {6, 10, 41, 3}, {11, 6, 5, 6}},
    {58, 3, 80, {6, 11, 40, 3}, {16, 8, 6, 7}},
    {70, 2, 80, {6, 10, 41, 3}, {23, 13, 8, 13}},
    {84, 1, 80, {6, 10, 41, 3}, {24, 17, 12, 18}},
    {48, 5, 96, {7, 9, 53, 3}, {5, 4, 2, 4}},
    {58, 4, 96, {7, 10, 52, 3}, {9, 6, 4, 6}},
    {70, 3, 96, {6, 12, 51, 3}, {16, 9, 6, 10}},
    {84, 2, 96, {6, 10, 53, 3}, {22, 12, 9, 12}},
    {104, 1, 96, {6, 13, 50, 3}, {24, 18, 13, 19}},
    {58, 5, 112, {14, 17, 50, 3}, {5, 4, 2, 5}},
    {70, 4, 112, {11, 21, 49, 3}, {9, 6, 4, 8}},
    {84, 3, 112, {11, 23, 47, 3}, {16, 8, 6, 9}},
    {104, 2, 112, {11, 21, 49, 3}, {23, 12, 9, 14}},
    {64, 5, 128, {12, 19, 62, 3}, {5, 3, 2, 4}},
    {84, 4, 128, {11, 21, 61, 3}, {11, 6, 5, 7}},
    {96, 3, 128, {11, 22, 60, 3}, {16, 9, 6, 10}},
    {116, 2, 128, {11, 21, 61, 3}, {22, 12, 9, 14}},
    {140, 1, 128, {11, 20, 62, 3}, {24, 17, 13, 19}},
    {80, 5, 160, {11, 19, 87, 3}, {5, 4, 2, 4}},
    {104, 4, 160, {11, 23, 83, 3}, {11, 6, 5, 9}},
    {116, 3, 160, {11, 24, 82, 3}, {16, 8, 6, 11}},
    {140, 2, 160, {11, 21, 85, 3}, {22, 11, 9, 13}},
    {168, 1, 160, {11, 22, 84, 3}, {24, 18, 12, 19}},
    {96, 5, 192, {11, 20, 110, 3}, {6, 4, 2, 5}},
    {116, 4, 192, {11, 22, 108, 3}, {10, 6, 4, 9}},
    {140, 3, 192, {11, 24, 106, 3}, {16, 10, 6, 11}},
    {168, 2, 192, {11, 20, 110, 3}, {22, 13, 9, 13}},
    {208, 1, 192, {11, 21, 109, 3}, {24, 20, 13, 24}},
    {116, 5, 224, {12, 22, 131, 3}, {8, 6, 2, 6}},
    {140, 4, 224, {12, 26, 127, 3}, {12, 8, 4, 11}},
    {168, 3, 224, {11, 20, 134, 3}, {16, 10, 7, 9}},
    {208, 2, 224, {11, 22, 132, 3}, {24, 16, 10, 15}},
    {232, 1, 224, {11, 24, 130, 3}, {24, 20, 12, 20}},
    {128, 5, 256, {11, 24, 154, 3}, {6, 5, 2, 5}},
    {168, 4, 256, {11, 24, 154, 3}, {12, 9, 5, 10}},
    {192, 3, 256, {11, 27, 151, 3}, {16, 10, 7, 10}},
    {232, 2, 256, {11, 22, 156, 3}, {24, 14, 10, 13}},
    {280, 1, 256, {11, 26, 152, 3}, {24, 19, 14, 18}},
    {160, 5, 320, {11, 26, 200, 3}, {8, 5, 2, 6}},
    {208, 4, 320, {11, 25, 201, 3}, {13, 9, 5, 10}},
    {280, 2, 320, {11, 26, 200, 3}, {24, 17, 9, 17}},
    {192, 5, 384, {11, 27, 247, 3}, {8, 6, 2, 7}},
    {280, 3, 384, {11, 24, 250, 3}, {16, 9, 7, 10}},
    {416, 1, 384, {12, 28, 245, 3}, {24, 20, 14, 23}},
};

int dab_punct_uep(dab_punct_t *p, int index, int *size_cu, int *level)
{
    memset(p, 0, sizeof(*p));
    if (index < 0 || index >= 64) {
        return 0;
    }
    for (int i = 0; i < 4; i++) {
        if (uep_tab[index].l[i]) {
            p->seg[p->nseg].blocks = uep_tab[index].l[i];
            p->seg[p->nseg++].pi = uep_tab[index].pi[i];
        }
    }
    const int coded = dab_punct_coded_bits(p);
    p->padding = (uint16_t)(uep_tab[index].size * 64 - coded);
    if (size_cu) {
        *size_cu = uep_tab[index].size;
    }
    if (level) {
        *level = uep_tab[index].level;
    }
    return uep_tab[index].rate;
}

void dab_depuncture(const dab_punct_t *p, const int8_t *in, int8_t *out)
{
    for (int s = 0; s < p->nseg; s++) {
        const uint32_t m = pi_mask(p->seg[s].pi);
        for (int b = 0; b < p->seg[s].blocks * 4; b++) {
            for (int j = 0; j < 32; j++) {
                *out++ = (m & (0x80000000u >> j)) ? *in++ : 0;
            }
        }
    }
    for (int j = 0; j < 24; j++) {
        *out++ = (VT_MASK & (0x80000000u >> j)) ? *in++ : 0;
    }
}

int dab_puncture(const dab_punct_t *p, const uint8_t *in, uint8_t *out)
{
    int n = 0;
    for (int s = 0; s < p->nseg; s++) {
        const uint32_t m = pi_mask(p->seg[s].pi);
        for (int b = 0; b < p->seg[s].blocks * 4; b++) {
            for (int j = 0; j < 32; j++, in++) {
                if (m & (0x80000000u >> j)) {
                    out[n++] = *in;
                }
            }
        }
    }
    for (int j = 0; j < 24; j++, in++) {
        if (VT_MASK & (0x80000000u >> j)) {
            out[n++] = *in;
        }
    }
    return n;
}

/* -------------------------------------------------------- mother code */

/* Register word w: bit d = a(i-d). Generators 0133, 0171, 0145, 0133. */
#define G0 0x6D
#define G1 0x4F
#define G2 0x53

static inline int parity7(unsigned x)
{
    x &= 0x7F;
    x ^= x >> 4;
    x ^= x >> 2;
    x ^= x >> 1;
    return (int)(x & 1);
}

void dab_conv_encode(const uint8_t *bits, int nbits, uint8_t *out)
{
    unsigned w = 0;
    for (int i = 0; i < nbits + 6; i++) {
        const unsigned b = i < nbits ? (bits[i] & 1u) : 0u;
        w = ((w << 1) | b) & 0x7F;
        *out++ = (uint8_t)parity7(w & G0);
        *out++ = (uint8_t)parity7(w & G1);
        *out++ = (uint8_t)parity7(w & G2);
        *out++ = (uint8_t)parity7(w & G0);
    }
}

/* ----------------------------------------------------------- Viterbi */

struct dab_viterbi {
    int max_bits;
    uint32_t *dec; /* 2 words per trellis step */
};

dab_viterbi_t *dab_viterbi_create(int max_bits)
{
    dab_viterbi_t *v = dsp_alloc(sizeof(*v));
    if (!v) {
        return NULL;
    }
    v->max_bits = max_bits;
    v->dec = dsp_alloc(sizeof(uint32_t) * 2 * (size_t)(max_bits + 6));
    if (!v->dec) {
        free(v);
        return NULL;
    }
    return v;
}

void dab_viterbi_destroy(dab_viterbi_t *v)
{
    if (v) {
        free(v->dec);
        free(v);
    }
}

/* output index (x0<<2 | x1<<1 | x2) of state j (0..31) for input 0; state j+32
 * or input 1 give the complement (all generators tap delays 0 and 6) */
static const uint8_t vit_out0[32] = {0, 3, 6, 5, 6, 5, 0, 3, 1, 2, 7, 4, 7, 4, 1, 2,
                                     4, 7, 2, 1, 2, 1, 4, 7, 5, 6, 3, 0, 3, 0, 5, 6};

/* butterfly: predecessors j, j+32 -> successors 2j (input 0), 2j+1 (input 1).
 * Metrics are correlations (larger = better). Branch-free select:
 * new = a1 - (d & (d >> 31)) with d = a1 - a0, i.e. max(a0, a1); the decision
 * bit (1 = predecessor j+32) is (d >> 31) + 1. Decisions are shifted in, so
 * state s ends up in bit 31 - (s & 31) of word s >> 5. */
#define ACS(j, dw)                                         \
    do {                                                   \
        const int32_t mj = m[(j)], mk = m[(j) + 32];       \
        const int32_t b = bm[vit_out0[(j)]];               \
        const int32_t dd = mk - mj;                        \
        const int32_t da = dd - 2 * b, dc = dd + 2 * b;    \
        const int32_t sa = da >> 31, sc = dc >> 31;        \
        nm[2 * (j)] = (mk - b) - (da & sa);                \
        nm[2 * (j) + 1] = (mk + b) - (dc & sc);            \
        dw = (dw << 2) + (uint32_t)(2 * sa + sc);          \
    } while (0)

int dab_viterbi_decode(dab_viterbi_t *v, const int8_t *soft, int nbits, uint8_t *out)
{
    if (nbits > v->max_bits) {
        nbits = v->max_bits;
    }
    int32_t ma[64], mb[64];
    int32_t *m = ma, *nm = mb;
    for (int s = 0; s < 64; s++) {
        m[s] = -(1 << 24);
    }
    m[0] = 0;
    const int steps = nbits + 6;
    uint32_t *dec = v->dec;
    for (int t = 0; t < steps; t++, soft += 4) {
        /* correlation branch metrics; idx bit2 = x0 (and x3), bit1 = x1, bit0 = x2 */
        const int32_t s0 = soft[0] + soft[3], s1 = soft[1], s2 = soft[2];
        int32_t bm[8];
        bm[0] = s0 + s1 + s2;
        bm[1] = s0 + s1 - s2;
        bm[2] = s0 - s1 + s2;
        bm[3] = s0 - s1 - s2;
        bm[4] = -bm[3];
        bm[5] = -bm[2];
        bm[6] = -bm[1];
        bm[7] = -bm[0];
        /* branch-free add-compare-select, fully unrolled so that the output
         * index of every butterfly is a constant */
        uint32_t d0 = 0, d1 = 0;
#pragma GCC unroll 16
        for (int j = 0; j < 16; j++) {
            ACS(j, d0);
        }
#pragma GCC unroll 16
        for (int j = 16; j < 32; j++) {
            ACS(j, d1);
        }
        /* each pair added sa + 1, sc + 1: the 16 deferred "+3"s sum to 2^32 - 1 */
        dec[2 * t] = d0 - 1u;
        dec[2 * t + 1] = d1 - 1u;
        int32_t *tmp = m;
        m = nm;
        nm = tmp;
        if ((t & 1023) == 1023) {
            const int32_t r = m[0];
            for (int s = 0; s < 64; s++) {
                m[s] -= r;
            }
        }
    }
    int32_t best_other = -(1 << 30);
    for (int s = 1; s < 64; s++) {
        if (m[s] > best_other) {
            best_other = m[s];
        }
    }
    /* traceback from state 0 (terminated trellis) */
    memset(out, 0, (size_t)nbits / 8);
    unsigned s = 0;
    for (int t = steps - 1; t >= 0; t--) {
        const unsigned b = s & 1u;
        const unsigned x = (dec[2 * t + (s >> 5)] >> (31u - (s & 31u))) & 1u;
        if (t < nbits && b) {
            out[t >> 3] |= (uint8_t)(0x80u >> (t & 7));
        }
        s = (s >> 1) | (x << 5);
    }
    return m[0] - best_other;
}

/* -------------------------------------------------------- PRBS, CRC */

void dab_prbs_xor(uint8_t *data, size_t bytes)
{
    unsigned r = 0x1FF;
    for (size_t i = 0; i < bytes; i++) {
        unsigned byte = 0;
        for (int k = 0; k < 8; k++) {
            const unsigned b = ((r >> 8) ^ (r >> 4)) & 1u;
            r = ((r << 1) | b) & 0x1FF;
            byte = (byte << 1) | b;
        }
        data[i] ^= (uint8_t)byte;
    }
}

uint16_t dab_crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)(data[i] << 8);
        for (int k = 0; k < 8; k++) {
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
        }
    }
    return (uint16_t)~crc;
}

bool dab_fib_crc_ok(const uint8_t *fib)
{
    return dab_crc16(fib, 30) == (uint16_t)((fib[30] << 8) | fib[31]);
}
