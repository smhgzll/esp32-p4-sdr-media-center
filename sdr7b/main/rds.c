/*
 * RDS decoder - see rds.h for the signal chain.
 *
 * Front end (per 240 kS/s input sample): one 1024-entry cosine table drives
 * both the 19 kHz pilot NCO and the 57 kHz mixer (phase = 3x pilot phase,
 * exact in uint32 arithmetic). The pilot PLL is updated every 20 samples
 * from an integrate-and-dump phasor; when no pilot is detected the NCO runs
 * at nominal frequency and the Costas loop at 12 kS/s does all the carrier
 * tracking (wider loop bandwidth).
 */
#include "rds.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "dsp_util.h"
#include "msglog.h"

#define FS_IN       240000.0f
#define CHUNK       960                       /* input samples per front-end pass */
#define D1          10                        /* 240k -> 24k */
#define D2          2                         /* 24k  -> 12k */
#define FS2         (FS_IN / (D1 * D2))       /* 12 kS/s */
#define F1_TAPS     64
#define F2_TAPS     97
#define MID_MAX     128                       /* >= outputs of one FIR pass */
#define PILOT_DEC   20                        /* pilot PLL update every 20 samples */

#define LUT_N       1024
#define LUT_SHIFT   22                        /* 32 - log2(LUT_N) */
#define LUT_QUARTER (LUT_N / 4)
#define PH2U        (4294967296.0f / DSP_TWO_PI)

#define HALF_SPS    (FS2 / 2375.0f)           /* samples per biphase half-symbol */
#define MF_LEN      5

/* pilot PLL (update rate 12 kHz): wn = 2*pi*4 Hz, zeta 0.7 */
#define PLL_KP      0.0029f
#define PLL_KI      4.4e-6f
#define PLL_WMAX    (DSP_TWO_PI * 15.0f / 12000.0f)
#define PILOT_ON    0.020f                    /* |pilot phasor| = A/2, A ~ 0.08..0.1 */
#define PILOT_OFF   0.012f

/* Costas loop at 12 kHz: wide without pilot, narrow when pilot-locked */
#define CL_A_WIDE   0.0059f                   /* wn = 2*pi*8 Hz */
#define CL_B_WIDE   1.76e-5f
#define CL_A_NARROW 0.0011f                   /* wn = 2*pi*1.5 Hz */
#define CL_B_NARROW 6.2e-7f
#define CL_FMAX     (DSP_TWO_PI * 20.0f / 12000.0f)

#define TIM_K       0.04f                     /* Gardner loop gain */

#define POLY        0x5B9u                    /* x^10+x^8+x^7+x^5+x^4+x^3+1 */
#define N_CORR      51                        /* 26 single + 25 adjacent double */
#define N_HITS      8

static const uint16_t s_offset[5] = {0x0FC, 0x198, 0x168, 0x1B4, 0x350}; /* A B C D C' */

typedef struct {
    uint32_t pos;
    int8_t blk;
} hit_t;

struct rds {
    portMUX_TYPE mux;
    rds_info_t info; /* published snapshot, guarded by mux */

    float *lut;
    cf32_t *mix, *mid, *bb;
    cfir_t f1, f2;

    /* pilot PLL / NCO */
    uint32_t acc, inc, inc_nom;
    float wu;
    float pI, pQ;
    int pcnt;
    cf32_t pf, pslow;
    bool pilot;

    /* Costas */
    uint32_t cacc;
    float cfrq, cpwr;

    /* matched filter + timing */
    float mf[MF_LEN];
    int mfi;
    float ring[8];
    uint32_t ri;
    float tau, tpwr, prev;
    uint32_t nstrobe;
    float pacc[2];
    int psel;
    int last_d;

    /* block sync */
    uint32_t reg, nbits;
    int synced; /* 0 searching, 1 tentative, 2 confirmed */
    int exp_blk, bitcnt, good, consec_bad;
    uint64_t badhist;
    hit_t hits[N_HITS];
    int nhits;
    uint16_t grp[4];
    bool gok[4], cprime;
    uint16_t corr_syn[N_CORR];
    uint32_t corr_pat[N_CORR];

    /* application layer */
    uint16_t pi_cand, pi;
    int pi_cnt;
    bool pi_known;
    uint8_t pty;
    uint8_t ps_raw[8], ps_cnt[4];
    uint8_t rt_raw[64], rt_cnt[16];
    int rt_ab, rt_ver;
    char ps_hist[8][9];
    int ps_hist_n;
};

/* ------------------------------------------------------------------------ */
/* character set: EN 50067 Annex E (EBU Latin), mapped to printable ASCII    */
/* ------------------------------------------------------------------------ */

static const char s_hi[129] =
    "aaeeiioouuNCS?!?"  /* 0x80 a' a` e' e` i' i` o' o` u' u` N~ C, S, beta inv! IJ */
    "aaeeiioouuncsgi?"  /* 0x90 a^ a: e^ e: i^ i: o^ o: u^ u: n~ c, s, g( dotless-i ij */
    "????Geno???$????"  /* 0xA0 a_ alpha (c) permille G( e< n< o\" pi euro pound $ arrows */
    "?123?Inu????????"  /* 0xB0 o_ 1 2 3 +- I. n' u\" mu inv? div deg 1/4 1/2 3/4 sect */
    "AAEEIIOOUURCSZDL"  /* 0xC0 A' A` E' E` I' I` O' O` U' U` R< C< S< Z< ETH L. */
    "AAEEIIOOUUrcszdl"  /* 0xD0 A^ A: E^ E: I^ I: O^ O: U^ U: r< c< s< z< d- l. */
    "AA??yYOO??RCSZTd"  /* 0xE0 A~ Ao AE OE y^ Y' O~ O/ THORN ENG R' C' S' Z' T- eth */
    "aa??wyoo??rcszt?"; /* 0xF0 a~ ao ae oe w^ y' o~ o/ thorn eng r' c' s' z' t- -- */

static char rds_char(uint8_t c)
{
    if (c >= 0x80) {
        return s_hi[c - 0x80];
    }
    switch (c) {
    case 0x0A: case 0x0B: case 0x1F: case 0x7F:
        return ' ';
    case 0x5E: /* horizontal bar */
        return '-';
    case 0x60: /* double vertical bar */
        return '|';
    case 0x7E: /* overline */
        return '-';
    default:
        break;
    }
    if (c < 0x20) {
        return '?';
    }
    return (char)c; /* 0x24 is the currency sign; '$' is the closest ASCII */
}

/* ------------------------------------------------------------------------ */
/* helpers                                                                  */
/* ------------------------------------------------------------------------ */

static uint16_t syndrome(uint32_t w)
{
    for (int i = 25; i >= 10; i--) {
        if (w & (1u << i)) {
            w ^= POLY << (i - 10);
        }
    }
    return (uint16_t)(w & 0x3FF);
}

static void trim_copy(char *dst, size_t dsz, const char *src)
{
    while (*src == ' ') {
        src++;
    }
    size_t n = strlen(src);
    while (n > 0 && src[n - 1] == ' ') {
        n--;
    }
    if (n >= dsz) {
        n = dsz - 1;
    }
    memcpy(dst, src, n);
    dst[n] = '\0';
}

static void app_clear(rds_t *r)
{
    r->pi_cand = 0;
    r->pi_cnt = 0;
    r->pi = 0;
    r->pi_known = false;
    r->pty = 0;
    memset(r->ps_raw, 0, sizeof(r->ps_raw));
    memset(r->ps_cnt, 0, sizeof(r->ps_cnt));
    memset(r->rt_raw, 0, sizeof(r->rt_raw));
    memset(r->rt_cnt, 0, sizeof(r->rt_cnt));
    r->rt_ab = -1;
    r->rt_ver = -1;
    r->ps_hist_n = 0;
}

static void sync_clear(rds_t *r)
{
    r->synced = 0;
    r->nhits = 0;
    r->bitcnt = 0;
    r->good = 0;
    r->consec_bad = 0;
    r->badhist = 0;
    memset(r->gok, 0, sizeof(r->gok));
    r->cprime = false;
}

static void demod_clear(rds_t *r)
{
    cfir_reset(&r->f1);
    cfir_reset(&r->f2);
    r->acc = 0;
    r->inc = r->inc_nom;
    r->wu = 0.0f;
    r->pI = r->pQ = 0.0f;
    r->pcnt = 0;
    r->pf.re = r->pf.im = 0.0f;
    r->pslow.re = r->pslow.im = 0.0f;
    r->pilot = false;
    r->cacc = 0;
    r->cfrq = 0.0f;
    r->cpwr = 1e-6f;
    memset(r->mf, 0, sizeof(r->mf));
    r->mfi = 0;
    memset(r->ring, 0, sizeof(r->ring));
    r->ri = 0;
    r->tau = HALF_SPS;
    r->tpwr = 1e-6f;
    r->prev = 0.0f;
    r->nstrobe = 0;
    r->pacc[0] = r->pacc[1] = 0.0f;
    r->psel = 0;
    r->last_d = 0;
    r->reg = 0;
    r->nbits = 0;
}

/* ------------------------------------------------------------------------ */
/* group layer                                                              */
/* ------------------------------------------------------------------------ */

static void publish_status(rds_t *r)
{
    portENTER_CRITICAL(&r->mux);
    r->info.valid = r->synced == 2 && r->pi_known;
    portEXIT_CRITICAL(&r->mux);
}

static void pi_update(rds_t *r, uint16_t p)
{
    if (p == r->pi_cand) {
        if (r->pi_cnt < 3) {
            r->pi_cnt++;
        }
    } else {
        r->pi_cand = p;
        r->pi_cnt = 1;
    }
    if (r->pi_cnt >= 2 && (!r->pi_known || r->pi != p)) {
        const bool changed = r->pi_known;
        if (changed) { /* different station on the same frequency */
            app_clear(r);
            r->pi_cand = p;
            r->pi_cnt = 2;
        }
        r->pi = p;
        r->pi_known = true;
        portENTER_CRITICAL(&r->mux);
        r->info.pi = p;
        if (changed) {
            r->info.ps[0] = '\0';
            r->info.rt[0] = '\0';
        }
        portEXIT_CRITICAL(&r->mux);
    }
}

static void ps_segment(rds_t *r, int seg, uint8_t c0, uint8_t c1)
{
    uint8_t *p = &r->ps_raw[2 * seg];
    if (r->ps_cnt[seg] && p[0] == c0 && p[1] == c1) {
        if (r->ps_cnt[seg] < 2) {
            r->ps_cnt[seg]++;
        }
    } else {
        p[0] = c0;
        p[1] = c1;
        /* content changed: every segment must be confirmed again */
        for (int i = 0; i < 4; i++) {
            if (r->ps_cnt[i] > 1) {
                r->ps_cnt[i] = 1;
            }
        }
        r->ps_cnt[seg] = 1;
    }
    for (int i = 0; i < 4; i++) {
        if (r->ps_cnt[i] < 2) {
            return;
        }
    }
    char ps[9];
    for (int i = 0; i < 8; i++) {
        ps[i] = rds_char(r->ps_raw[i]);
    }
    ps[8] = '\0';

    bool changed;
    portENTER_CRITICAL(&r->mux);
    changed = strcmp(ps, r->info.ps) != 0;
    if (changed) {
        memcpy(r->info.ps, ps, sizeof(ps));
    }
    portEXIT_CRITICAL(&r->mux);
    if (!changed || !r->pi_known) {
        return;
    }
    /* log each distinct PS once (dynamic/scrolling PS would flood the log) */
    for (int i = 0; i < r->ps_hist_n; i++) {
        if (strcmp(r->ps_hist[i], ps) == 0) {
            return;
        }
    }
    if (r->ps_hist_n < 8) {
        r->ps_hist_n++;
    }
    memmove(r->ps_hist[1], r->ps_hist[0], sizeof(r->ps_hist[0]) * (size_t)(r->ps_hist_n - 1));
    memcpy(r->ps_hist[0], ps, sizeof(ps));
    char t[9];
    trim_copy(t, sizeof(t), ps);
    msglog_add(MSG_RDS, "PI %04X PS '%s' PTY %u", r->pi, t, r->pty);
}

static void rt_segment(rds_t *r, int ver, int ab, int seg, const uint8_t *c, int nch)
{
    if (ver != r->rt_ver || ab != r->rt_ab) { /* A/B toggle: new text */
        memset(r->rt_raw, 0, sizeof(r->rt_raw));
        memset(r->rt_cnt, 0, sizeof(r->rt_cnt));
        r->rt_ver = ver;
        r->rt_ab = ab;
    }
    uint8_t *p = &r->rt_raw[seg * nch];
    if (r->rt_cnt[seg] && memcmp(p, c, (size_t)nch) == 0) {
        if (r->rt_cnt[seg] < 2) {
            r->rt_cnt[seg]++;
        }
    } else {
        memcpy(p, c, (size_t)nch);
        r->rt_cnt[seg] = 1;
    }

    const int maxlen = 16 * nch;
    int end = maxlen;
    for (int s = 0; s < 16 && end == maxlen; s++) {
        if (r->rt_cnt[s] < 2) {
            return; /* incomplete or unconfirmed */
        }
        for (int k = 0; k < nch; k++) {
            if (r->rt_raw[s * nch + k] == 0x0D) {
                end = s * nch + k;
                break;
            }
        }
    }
    char raw[65], rt[65];
    for (int i = 0; i < end; i++) {
        raw[i] = rds_char(r->rt_raw[i]);
    }
    raw[end] = '\0';
    trim_copy(rt, sizeof(rt), raw);
    if (rt[0] == '\0') {
        return;
    }
    bool changed;
    portENTER_CRITICAL(&r->mux);
    changed = strcmp(rt, r->info.rt) != 0;
    if (changed) {
        memcpy(r->info.rt, rt, sizeof(rt));
    }
    portEXIT_CRITICAL(&r->mux);
    if (changed && r->pi_known) {
        msglog_add(MSG_RDS, "PI %04X RT: %s", r->pi, rt);
    }
}

static void handle_group(rds_t *r)
{
    if (r->gok[0]) {
        pi_update(r, r->grp[0]);
    }
    if (r->gok[2] && r->cprime) {
        pi_update(r, r->grp[2]);
    }
    if (!r->gok[1]) {
        return;
    }
    const uint16_t b = r->grp[1];
    const int type = b >> 12;
    const int ver = (b >> 11) & 1;
    r->pty = (uint8_t)((b >> 5) & 31);

    portENTER_CRITICAL(&r->mux);
    r->info.tp = (b >> 10) & 1;
    r->info.pty = r->pty;
    if (type == 0) {
        r->info.ta = (b >> 4) & 1;
        r->info.ms = (b >> 3) & 1;
    }
    portEXIT_CRITICAL(&r->mux);

    if (type == 0 && r->gok[3]) {
        ps_segment(r, b & 3, (uint8_t)(r->grp[3] >> 8), (uint8_t)r->grp[3]);
    } else if (type == 2) {
        const int ab = (b >> 4) & 1;
        const int seg = b & 15;
        uint8_t c[4];
        if (ver == 0 && r->gok[2] && !r->cprime && r->gok[3]) {
            c[0] = (uint8_t)(r->grp[2] >> 8);
            c[1] = (uint8_t)r->grp[2];
            c[2] = (uint8_t)(r->grp[3] >> 8);
            c[3] = (uint8_t)r->grp[3];
            rt_segment(r, 0, ab, seg, c, 4);
        } else if (ver == 1 && r->gok[3]) {
            c[0] = (uint8_t)(r->grp[3] >> 8);
            c[1] = (uint8_t)r->grp[3];
            rt_segment(r, 1, ab, seg, c, 2);
        }
    }
}

/* ------------------------------------------------------------------------ */
/* block layer                                                              */
/* ------------------------------------------------------------------------ */

static bool try_correct(const rds_t *r, uint32_t *w, uint16_t syn, uint16_t off)
{
    const uint16_t e = syn ^ off;
    for (int i = 0; i < N_CORR; i++) {
        if (r->corr_syn[i] == e) {
            *w ^= r->corr_pat[i];
            return true;
        }
    }
    return false;
}

static void lose_sync(rds_t *r)
{
    sync_clear(r);
    publish_status(r);
}

static void process_block(rds_t *r, uint32_t w, int blk)
{
    const uint16_t s = syndrome(w);
    bool ok = false, cp = false;
    if (blk == 2) {
        if (s == s_offset[2]) {
            ok = true;
        } else if (s == s_offset[4]) {
            ok = cp = true;
        }
    } else {
        ok = s == s_offset[blk];
    }
    if (!ok && r->synced == 2) {
        if (blk == 2) {
            /* C' only follows a version-B type in block B */
            const bool vb = r->gok[1] && ((r->grp[1] >> 11) & 1);
            ok = try_correct(r, &w, s, s_offset[vb ? 4 : 2]);
            cp = ok && vb;
        } else {
            ok = try_correct(r, &w, s, s_offset[blk]);
        }
    }

    r->badhist = ((r->badhist << 1) | (ok ? 0u : 1u)) & ((1ull << 50) - 1);
    if (ok) {
        r->consec_bad = 0;
        if (r->synced == 1 && ++r->good >= 2) {
            r->synced = 2;
        }
    } else {
        r->consec_bad++;
        if (r->synced == 2) {
            portENTER_CRITICAL(&r->mux);
            r->info.blocks_bad++;
            portEXIT_CRITICAL(&r->mux);
        }
        if (r->synced == 1 || r->consec_bad >= 10 || __builtin_popcountll(r->badhist) > 30) {
            lose_sync(r);
            return;
        }
    }

    if (blk == 0) {
        memset(r->gok, 0, sizeof(r->gok));
        r->cprime = false;
    }
    r->grp[blk] = (uint16_t)(w >> 10);
    r->gok[blk] = ok;
    if (blk == 2) {
        r->cprime = cp;
    }
    if (blk == 3) {
        if (r->synced == 2) {
            if (r->gok[0] && r->gok[1] && r->gok[2] && r->gok[3]) {
                portENTER_CRITICAL(&r->mux);
                r->info.groups_ok++;
                portEXIT_CRITICAL(&r->mux);
            }
            handle_group(r);
        }
        memset(r->gok, 0, sizeof(r->gok));
    }
    publish_status(r);
}

static void block_bit(rds_t *r, int bit)
{
    r->reg = ((r->reg << 1) | (uint32_t)bit) & 0x3FFFFFFu;
    r->nbits++;
    if (r->synced) {
        if (++r->bitcnt < 26) {
            return;
        }
        r->bitcnt = 0;
        const int blk = r->exp_blk;
        r->exp_blk = (r->exp_blk + 1) & 3;
        process_block(r, r->reg, blk);
        return;
    }
    if (r->nbits < 26) {
        return;
    }
    const uint16_t s = syndrome(r->reg);
    int blk = -1;
    for (int t = 0; t < 5; t++) {
        if (s == s_offset[t]) {
            blk = t == 4 ? 2 : t;
            break;
        }
    }
    if (blk < 0) {
        return;
    }
    for (int i = 0; i < r->nhits; i++) {
        const uint32_t d = r->nbits - r->hits[i].pos;
        if (d % 26 == 0 && d / 26 >= 1 && d / 26 <= 6 && (r->hits[i].blk + (int)(d / 26)) % 4 == blk) {
            /* two offset words at a consistent distance: tentative sync */
            r->synced = 1;
            r->good = 0;
            r->consec_bad = 0;
            r->badhist = 0;
            r->bitcnt = 0;
            r->exp_blk = (blk + 1) & 3;
            memset(r->gok, 0, sizeof(r->gok));
            r->cprime = false;
            r->grp[blk] = (uint16_t)(r->reg >> 10);
            r->gok[blk] = true;
            if (blk == 2) {
                r->cprime = s == s_offset[4];
            }
            r->nhits = 0;
            return;
        }
    }
    if (r->nhits < N_HITS) {
        r->nhits++;
    }
    memmove(&r->hits[1], &r->hits[0], sizeof(hit_t) * (size_t)(r->nhits - 1));
    r->hits[0].pos = r->nbits;
    r->hits[0].blk = (int8_t)blk;
}

/* ------------------------------------------------------------------------ */
/* symbol layer (12 kS/s)                                                   */
/* ------------------------------------------------------------------------ */

static inline float ring_at(const rds_t *r, float p)
{
    /* p <= 0: position relative to the newest sample */
    const float fl = floorf(p);
    const float f = p - fl;
    const uint32_t i0 = r->ri - 1u + (uint32_t)(int32_t)fl;
    return r->ring[i0 & 7] * (1.0f - f) + r->ring[(i0 + 1) & 7] * f;
}

static void on_strobe(rds_t *r, float cur, float mid)
{
    r->tpwr += 0.01f * (cur * cur - r->tpwr);
    const float diff = r->prev - cur;
    float e = mid * diff / (r->tpwr + 1e-20f);
    if (e > 1.0f) {
        e = 1.0f;
    } else if (e < -1.0f) {
        e = -1.0f;
    }
    r->tau += TIM_K * e;

    /* biphase pairing: the mid-bit transition is always present */
    const int par = (int)(r->nstrobe & 1);
    r->pacc[par] = r->pacc[par] * 0.97f + fabsf(diff);
    if (par == r->psel) {
        const int d = diff > 0.0f;
        block_bit(r, d ^ r->last_d); /* differential decoding */
        r->last_d = d;
    }
    if (r->pacc[r->psel ^ 1] > 1.3f * r->pacc[r->psel]) {
        r->psel ^= 1;
    }
    r->nstrobe++;
    r->prev = cur;
}

static void baseband_sample(rds_t *r, cf32_t z)
{
    /* Costas loop */
    const uint32_t ci = r->cacc >> LUT_SHIFT;
    const float c = r->lut[ci], s = r->lut[(ci - LUT_QUARTER) & (LUT_N - 1)];
    const float yr = z.re * c + z.im * s;
    const float yi = z.im * c - z.re * s;
    r->cpwr += 0.002f * (yr * yr + yi * yi - r->cpwr);
    float e = yr * yi / (r->cpwr + 1e-20f);
    if (e > 1.0f) {
        e = 1.0f;
    } else if (e < -1.0f) {
        e = -1.0f;
    }
    const float ka = r->pilot ? CL_A_NARROW : CL_A_WIDE;
    const float kb = r->pilot ? CL_B_NARROW : CL_B_WIDE;
    r->cfrq += kb * e;
    if (r->cfrq > CL_FMAX) {
        r->cfrq = CL_FMAX;
    } else if (r->cfrq < -CL_FMAX) {
        r->cfrq = -CL_FMAX;
    }
    r->cacc += (uint32_t)(int32_t)((r->cfrq + ka * e) * PH2U);

    /* half-symbol matched filter (boxcar) */
    r->mf[r->mfi] = yr;
    r->mfi = r->mfi + 1 == MF_LEN ? 0 : r->mfi + 1;
    float x = 0.0f;
    for (int i = 0; i < MF_LEN; i++) {
        x += r->mf[i];
    }

    /* Gardner timing recovery on half-symbols */
    r->ring[r->ri & 7] = x;
    r->ri++;
    r->tau -= 1.0f;
    if (r->tau <= 0.0f) {
        const float cur = ring_at(r, r->tau);
        const float mid = ring_at(r, r->tau - 0.5f * HALF_SPS);
        r->tau += HALF_SPS;
        on_strobe(r, cur, mid);
        if (r->tau < 0.5f) { /* keep the strobe schedule sane after a big correction */
            r->tau = 0.5f;
        }
    }
}

/* ------------------------------------------------------------------------ */
/* front end (240 kS/s)                                                     */
/* ------------------------------------------------------------------------ */

static void pilot_update(rds_t *r)
{
    const float k = 1.0f / PILOT_DEC;
    const float pr = r->pI * k, pq = r->pQ * k;
    r->pI = r->pQ = 0.0f;
    r->pf.re += 0.1f * (pr - r->pf.re);
    r->pf.im += 0.1f * (pq - r->pf.im);
    r->pslow.re += 0.003f * (pr - r->pslow.re);
    r->pslow.im += 0.003f * (pq - r->pslow.im);
    const float m2 = r->pslow.re * r->pslow.re + r->pslow.im * r->pslow.im;
    if (!r->pilot && m2 > PILOT_ON * PILOT_ON) {
        r->pilot = true;
    } else if (r->pilot && m2 < PILOT_OFF * PILOT_OFF) {
        r->pilot = false;
    }
    if (r->pilot) {
        const float err = fast_atan2f(r->pf.im, r->pf.re);
        r->acc += (uint32_t)(int32_t)(PLL_KP * err * PH2U);
        r->wu += PLL_KI * err;
        if (r->wu > PLL_WMAX) {
            r->wu = PLL_WMAX;
        } else if (r->wu < -PLL_WMAX) {
            r->wu = -PLL_WMAX;
        }
    } else {
        r->wu *= 0.999f;
    }
    r->inc = r->inc_nom + (uint32_t)(int32_t)(r->wu * (PH2U / PILOT_DEC));
}

static void front_end(rds_t *r, const float *x, int n)
{
    const float *lut = r->lut;
    cf32_t *mix = r->mix;
    uint32_t acc = r->acc;
    float pI = r->pI, pQ = r->pQ;
    for (int i = 0; i < n; i++) {
        const float v = x[i];
        const uint32_t i1 = acc >> LUT_SHIFT;
        pI += v * lut[i1];
        pQ -= v * lut[(i1 - LUT_QUARTER) & (LUT_N - 1)];
        const uint32_t i3 = (acc * 3u) >> LUT_SHIFT;
        mix[i].re = v * lut[i3];
        mix[i].im = -v * lut[(i3 - LUT_QUARTER) & (LUT_N - 1)];
        acc += r->inc;
        if (++r->pcnt == PILOT_DEC) {
            r->pcnt = 0;
            r->acc = acc;
            r->pI = pI;
            r->pQ = pQ;
            pilot_update(r);
            acc = r->acc;
            pI = pQ = 0.0f;
        }
    }
    r->acc = acc;
    r->pI = pI;
    r->pQ = pQ;

    const int n1 = cfir_run(&r->f1, mix, n, r->mid);
    const int n2 = cfir_run(&r->f2, r->mid, n1, r->bb);
    for (int i = 0; i < n2; i++) {
        baseband_sample(r, r->bb[i]);
    }
}

/* ------------------------------------------------------------------------ */
/* API                                                                      */
/* ------------------------------------------------------------------------ */

rds_t *rds_create(void)
{
    rds_t *r = dsp_alloc(sizeof(rds_t));
    if (!r) {
        return NULL;
    }
    portMUX_INITIALIZE(&r->mux);
    r->lut = dsp_alloc(sizeof(float) * LUT_N);
    r->mix = dsp_alloc(sizeof(cf32_t) * CHUNK);
    r->mid = dsp_alloc(sizeof(cf32_t) * MID_MAX);
    r->bb = dsp_alloc(sizeof(cf32_t) * MID_MAX);
    const bool f1 = cfir_init(&r->f1, F1_TAPS, 8000.0f, FS_IN, D1, WIN_HAMMING, CHUNK);
    const bool f2 = cfir_init(&r->f2, F2_TAPS, 2600.0f, FS_IN / D1, D2, WIN_BLACKMAN, MID_MAX);
    if (!r->lut || !r->mix || !r->mid || !r->bb || !f1 || !f2) {
        rds_destroy(r);
        return NULL;
    }
    for (int i = 0; i < LUT_N; i++) {
        r->lut[i] = cosf(DSP_TWO_PI * (float)i / LUT_N);
    }
    r->inc_nom = (uint32_t)(19000.0 / 240000.0 * 4294967296.0 + 0.5);

    /* burst-error syndromes (1 bit and 2 adjacent bits) */
    int k = 0;
    for (int i = 0; i < 26; i++) {
        r->corr_pat[k] = 1u << i;
        r->corr_syn[k] = syndrome(r->corr_pat[k]);
        k++;
    }
    for (int i = 0; i < 25; i++) {
        r->corr_pat[k] = 3u << i;
        r->corr_syn[k] = syndrome(r->corr_pat[k]);
        k++;
    }
    rds_reset(r);
    return r;
}

void rds_destroy(rds_t *r)
{
    if (!r) {
        return;
    }
    cfir_free(&r->f1);
    cfir_free(&r->f2);
    free(r->lut);
    free(r->mix);
    free(r->mid);
    free(r->bb);
    free(r);
}

void rds_reset(rds_t *r)
{
    if (!r) {
        return;
    }
    demod_clear(r);
    sync_clear(r);
    app_clear(r);
    portENTER_CRITICAL(&r->mux);
    memset(&r->info, 0, sizeof(r->info));
    portEXIT_CRITICAL(&r->mux);
}

void rds_process(rds_t *r, const float *mpx, size_t n)
{
    if (!r || !mpx) {
        return;
    }
    while (n > 0) {
        const int m = n > CHUNK ? CHUNK : (int)n;
        front_end(r, mpx, m);
        mpx += m;
        n -= (size_t)m;
    }
}

void rds_get(rds_t *r, rds_info_t *out)
{
    if (!r || !out) {
        if (out) {
            memset(out, 0, sizeof(*out));
        }
        return;
    }
    portENTER_CRITICAL(&r->mux);
    *out = r->info;
    portEXIT_CRITICAL(&r->mux);
}
