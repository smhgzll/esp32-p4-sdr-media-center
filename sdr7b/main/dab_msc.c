/*
 * DAB MSC sub-channel decoder. See dab_msc.h.
 */
#include "dab_msc.h"

#include <stdlib.h>
#include <string.h>

#include "dsp_util.h"
#include "dab_viterbi.h"

#define CIF_SYMS 18
#define FIRST_MSC_SYM 5
#define MAX_BITS (DAB_MSC_MAX_CU * 64)
#define MAX_INFO (DAB_MSC_MAX_KBPS * 24)

/* Time interleaving (EN 300 401 clause 12): bit i of a sub-channel is
 * delayed by r(i mod 16) CIFs at the transmitter, r = bit-reversed 4-bit
 * index; the receiver delays by 15 - r so every bit sees 15 CIFs in total. */
static const uint8_t ti_rev[16] = {0, 8, 4, 12, 2, 10, 6, 14, 1, 9, 5, 13, 3, 11, 7, 15};

struct dab_msc {
    bool active;
    dab_subch_t sc;
    dab_punct_t punct;
    int nbits;      /* sub-channel bits per CIF (size * 64) */
    int info_bits;  /* 24 * bitrate */
    int s0;         /* first bit in the CIF */
    dab_frame_cb_t cb;
    void *ctx;

    dab_viterbi_t *vit;
    int8_t *cif;    /* current CIF being collected */
    int8_t *ti;     /* 16 * MAX_BITS de-interleaver ring */
    int8_t *deint;  /* de-interleaved CIF */
    int8_t *mother; /* depunctured, 4 * (info + 6) */
    uint8_t *out;   /* logical frame */

    uint32_t cur_cif;   /* global CIF number being collected (frame * 4 + n) */
    int collected;
    bool have_last;
    uint32_t last_cif;  /* last completed global CIF number */
    uint32_t seq;       /* de-interleaver write counter */
    int fill;

    dab_msc_stats_t stats;
};

dab_msc_t *dab_msc_create(void)
{
    dab_msc_t *m = dsp_alloc(sizeof(*m));
    if (!m) {
        return NULL;
    }
    m->vit = dab_viterbi_create(MAX_INFO);
    m->cif = dsp_alloc(MAX_BITS);
    m->ti = dsp_alloc(16u * MAX_BITS);
    m->deint = dsp_alloc(MAX_BITS);
    m->mother = dsp_alloc(4u * (MAX_INFO + 6));
    m->out = dsp_alloc(MAX_INFO / 8);
    if (!m->vit || !m->cif || !m->ti || !m->deint || !m->mother || !m->out) {
        dab_msc_destroy(m);
        return NULL;
    }
    return m;
}

void dab_msc_destroy(dab_msc_t *m)
{
    if (m) {
        dab_viterbi_destroy(m->vit);
        free(m->cif);
        free(m->ti);
        free(m->deint);
        free(m->mother);
        free(m->out);
        free(m);
    }
}

bool dab_msc_select(dab_msc_t *m, const dab_subch_t *sc, dab_frame_cb_t cb, void *ctx)
{
    m->active = false;
    m->fill = 0;
    m->have_last = false;
    m->collected = 0;
    m->stats.breaks++;
    if (!sc) {
        return true;
    }
    dab_punct_t p;
    int rate;
    if (sc->uep) {
        rate = dab_punct_uep(&p, sc->uep_index, NULL, NULL);
    } else {
        rate = dab_punct_eep(&p, sc->eep_option, sc->level, sc->size_cu);
    }
    const int nbits = sc->size_cu * 64;
    if (rate <= 0 || rate > DAB_MSC_MAX_KBPS || sc->size_cu > DAB_MSC_MAX_CU ||
        sc->start_cu + sc->size_cu > 864 || dab_punct_coded_bits(&p) + p.padding != nbits ||
        dab_punct_info_bits(&p) != 24 * rate) {
        return false;
    }
    m->sc = *sc;
    m->punct = p;
    m->nbits = nbits;
    m->info_bits = 24 * rate;
    m->s0 = sc->start_cu * 64;
    m->cb = cb;
    m->ctx = ctx;
    m->active = true;
    return true;
}

void dab_msc_symbols_needed(const dab_msc_t *m, uint8_t need[DAB_SYMS + 1])
{
    if (!m->active) {
        return;
    }
    const int a = m->s0 / DAB_SYM_BITS, b = (m->s0 + m->nbits - 1) / DAB_SYM_BITS;
    for (int n = 0; n < 4; n++) {
        for (int k = a; k <= b; k++) {
            need[FIRST_MSC_SYM + n * CIF_SYMS + k] = 1;
        }
    }
}

static void process_cif(dab_msc_t *m)
{
    const int nb = m->nbits;
    memcpy(m->ti + (size_t)(m->seq & 15) * (size_t)nb, m->cif, (size_t)nb);
    if (m->fill < 16) {
        m->fill++;
    }
    m->stats.cifs++;
    if (m->fill < 16) {
        m->seq++;
        return;
    }
    const int8_t *src[16];
    for (int j = 0; j < 16; j++) {
        src[j] = m->ti + (size_t)((m->seq - (15u - ti_rev[j])) & 15) * (size_t)nb;
    }
    m->seq++;
    for (int i = 0; i < nb; i += 16) {
        for (int j = 0; j < 16; j++) {
            m->deint[i + j] = src[j][i + j];
        }
    }
    dab_depuncture(&m->punct, m->deint, m->mother);
    dab_viterbi_decode(m->vit, m->mother, m->info_bits, m->out);
    const size_t len = (size_t)m->info_bits / 8;
    dab_prbs_xor(m->out, len);
    m->stats.frames_out++;
    if (m->cb) {
        m->cb(m->ctx, m->out, len);
    }
}

void dab_msc_symbol(dab_msc_t *m, int l, const int8_t *soft, uint32_t frame)
{
    if (!m->active || !soft || l < FIRST_MSC_SYM || l > DAB_SYMS) {
        return;
    }
    const int n = (l - FIRST_MSC_SYM) / CIF_SYMS;
    const int off = ((l - FIRST_MSC_SYM) % CIF_SYMS) * DAB_SYM_BITS;
    const int lo = off > m->s0 ? off : m->s0;
    const int hi = (off + DAB_SYM_BITS) < (m->s0 + m->nbits) ? (off + DAB_SYM_BITS) : (m->s0 + m->nbits);
    if (lo >= hi) {
        return;
    }
    const uint32_t g = frame * 4u + (uint32_t)n;
    if (g != m->cur_cif || lo == m->s0) {
        m->cur_cif = g;
        m->collected = 0;
        if (lo != m->s0) {
            return; /* missed the start of this CIF's data */
        }
    }
    memcpy(m->cif + (lo - m->s0), soft + (lo - off), (size_t)(hi - lo));
    m->collected += hi - lo;
    if (m->collected < m->nbits) {
        return;
    }
    m->collected = 0;
    if (!m->have_last || g != m->last_cif + 1u) {
        if (m->have_last) {
            m->stats.breaks++;
        }
        m->fill = 0; /* discontinuity: restart the de-interleaver */
    }
    m->have_last = true;
    m->last_cif = g;
    process_cif(m);
}

void dab_msc_get_stats(const dab_msc_t *m, dab_msc_stats_t *st)
{
    *st = m->stats;
}
