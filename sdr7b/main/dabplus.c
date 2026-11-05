/*
 * DAB+ audio superframe decoder (ETSI TS 102 563) with PAD / Dynamic Label
 * (ETSI EN 300 401 section 7). See dabplus.h.
 *
 * Superframe (5 logical frames, 120*s bytes, s = bitrate / 8):
 *   [0..1]   firecode (CRC-16 0x782F, init 0, over bytes 2..10, MSB first)
 *   [2]      rfa | dac_rate | sbr_flag | aac_channel_mode | ps_flag | mps(3)
 *   [3..]    num_aus - 1 AU start addresses, 12 bits each
 *   AUs      au_start[i] .. au_start[i+1]-1, last 2 bytes = CRC-CCITT
 *            (init 0xFFFF, inverted); au_start[num_aus] = 110*s
 *   [110*s..] RS parity. Codeword i (0 <= i < s) = bytes i + k*s, k = 0..119
 *            (k < 110 data, k >= 110 parity); RS(120,110) shortened from
 *            RS(255,245), GF(2^8) poly 0x11D, generator roots alpha^0..9.
 *
 * Sync: the last 5 frames are kept as a sliding window. Without sync every
 * frame boundary is tested; once locked only every 5th, until a miss, after
 * which every boundary is tested again (catches frame slips). Sync is lost
 * after 3 consecutive misses. A candidate passes if the firecode matches
 * (either raw or after RS correction), the header is plausible and - unless
 * it is the expected position while locked - at least one AU CRC is good.
 */
#include "dabplus.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "dsp_util.h"
#include "msglog.h"

#define NFRAMES 5
#define MAX_FRAME (DABPLUS_MAX_BITRATE * 3)
#define MAX_SF (NFRAMES * MAX_FRAME)
#define RS_N 120
#define RS_K 110
#define RS_NROOTS 10
#define RS_T 5
#define MAX_AUS 6
#define LOST_AFTER 15        /* frames since the last good superframe (3 misses) */
#define DG_MAX 40            /* DLS data group: 2 prefix + <= 16 chars + 2 CRC */
#define XPAD_MAX 512
#define DLS_SEGS 8
#define DLS_SEG_CHARS 16

struct dabplus {
    dabplus_au_cb cb;
    void *ctx;
    portMUX_TYPE mux;
    dabplus_info_t info; /* working copy (DSP task only) */
    dabplus_info_t pub;  /* published snapshot, guarded by mux */

    size_t flen;
    int nhist;
    uint32_t since_good;
    bool clean; /* locked and no miss since the last good superframe */
    uint8_t hist[MAX_SF];
    uint8_t sf[MAX_SF];

    uint8_t glog[256];
    uint8_t gexp[512];
    uint16_t crc_ccitt[256];
    uint16_t crc_fire[256];

    /* PAD */
    dabplus_xpad_cb xpad_cb;
    void *xpad_ctx;
    int last_app;          /* X-PAD application type continued without CI, -1 = none */
    uint8_t xpad[XPAD_MAX];
    uint8_t dg[DG_MAX];
    size_t dg_len;
    bool dg_active;

    /* DLS reassembly */
    uint8_t seg[DLS_SEGS][DLS_SEG_CHARS];
    uint8_t seg_len[DLS_SEGS];
    uint8_t seg_mask;
    int seg_last;          /* -1 = unknown */
    int toggle;            /* -1 = unknown */
    uint8_t charset;
};

/* ------------------------------------------------------------ tables */

static void build_crc_table(uint16_t *tab, uint16_t poly)
{
    for (int i = 0; i < 256; i++) {
        uint16_t c = (uint16_t)(i << 8);
        for (int b = 0; b < 8; b++) {
            c = (c & 0x8000) ? (uint16_t)((c << 1) ^ poly) : (uint16_t)(c << 1);
        }
        tab[i] = c;
    }
}

static uint16_t crc16(const uint16_t *tab, uint16_t crc, const uint8_t *p, size_t n)
{
    for (size_t i = 0; i < n; i++) {
        crc = (uint16_t)((crc << 8) ^ tab[(crc >> 8) ^ p[i]]);
    }
    return crc;
}

/* CRC-CCITT as used for AUs and PAD data groups: init 0xFFFF, inverted,
 * stored MSB first after the data. */
static bool ccitt_ok(const dabplus_t *d, const uint8_t *p, size_t n)
{
    const uint16_t c = (uint16_t)~crc16(d->crc_ccitt, 0xFFFF, p, n);
    return c == (uint16_t)((p[n] << 8) | p[n + 1]);
}

static void build_gf(dabplus_t *d)
{
    unsigned x = 1;
    for (int i = 0; i < 255; i++) {
        d->gexp[i] = (uint8_t)x;
        d->glog[x] = (uint8_t)i;
        x <<= 1;
        if (x & 0x100) {
            x ^= 0x11D;
        }
    }
    for (int i = 255; i < 512; i++) {
        d->gexp[i] = d->gexp[i - 255];
    }
    d->glog[0] = 0; /* never used for 0 */
}

static inline uint8_t gmul(const dabplus_t *d, uint8_t a, uint8_t b)
{
    return (a && b) ? d->gexp[d->glog[a] + d->glog[b]] : 0;
}

/* ------------------------------------------------------------ Reed-Solomon */

/* Decode one RS(120,110) codeword in place (c[0] = highest degree).
 * Returns the number of corrected bytes, or -1 if uncorrectable. */
static int rs_decode(const dabplus_t *d, uint8_t *c)
{
    uint8_t S[RS_NROOTS] = {0};
    for (int k = 0; k < RS_N; k++) {
        const uint8_t x = c[k];
        S[0] ^= x;
        for (int j = 1; j < RS_NROOTS; j++) {
            S[j] = (S[j] ? d->gexp[d->glog[S[j]] + j] : 0) ^ x;
        }
    }
    uint8_t any = 0;
    for (int j = 0; j < RS_NROOTS; j++) {
        any |= S[j];
    }
    if (!any) {
        return 0;
    }

    /* Berlekamp-Massey */
    uint8_t C[RS_NROOTS + 1] = {1}, B[RS_NROOTS + 1] = {1}, T[RS_NROOTS + 1];
    int L = 0, m = 1;
    uint8_t b = 1;
    for (int n = 0; n < RS_NROOTS; n++) {
        uint8_t delta = S[n];
        for (int i = 1; i <= L; i++) {
            delta ^= gmul(d, C[i], S[n - i]);
        }
        if (!delta) {
            m++;
            continue;
        }
        const uint8_t coef = d->gexp[d->glog[delta] + 255 - d->glog[b]];
        if (2 * L <= n) {
            memcpy(T, C, sizeof(C));
            for (int i = 0; i + m <= RS_NROOTS; i++) {
                C[i + m] ^= gmul(d, coef, B[i]);
            }
            L = n + 1 - L;
            memcpy(B, T, sizeof(B));
            b = delta;
            m = 1;
        } else {
            for (int i = 0; i + m <= RS_NROOTS; i++) {
                C[i + m] ^= gmul(d, coef, B[i]);
            }
            m++;
        }
    }
    if (L > RS_T || C[L] == 0) {
        return -1;
    }

    /* error evaluator Omega = S * Lambda mod x^10 */
    uint8_t O[RS_NROOTS];
    for (int i = 0; i < RS_NROOTS; i++) {
        uint8_t v = 0;
        for (int j = 0; j <= i && j <= L; j++) {
            v ^= gmul(d, C[j], S[i - j]);
        }
        O[i] = v;
    }

    /* Chien search over the 120 valid positions (degree p = 0..119) */
    uint8_t t[RS_T + 1];
    memcpy(t, C, (size_t)L + 1);
    int found = 0;
    int pos[RS_T];
    uint8_t val[RS_T];
    for (int p = 0; p < RS_N; p++) {
        uint8_t v = t[0];
        for (int i = 1; i <= L; i++) {
            v ^= t[i];
            t[i] = t[i] ? d->gexp[d->glog[t[i]] + 255 - i] : 0;
        }
        if (v) {
            continue;
        }
        if (found == L) {
            return -1;
        }
        /* Forney (first consecutive root alpha^0): Y = X * Omega(X^-1) / Lambda'(X^-1) */
        const int xinv = (255 - p) % 255; /* log of X^-1 */
        uint8_t num = 0, den = 0;
        for (int i = 0; i < RS_NROOTS; i++) {
            if (O[i]) {
                num ^= d->gexp[(d->glog[O[i]] + xinv * i) % 255];
            }
        }
        for (int i = 1; i <= L; i += 2) {
            if (C[i]) {
                den ^= d->gexp[(d->glog[C[i]] + xinv * (i - 1)) % 255];
            }
        }
        if (!num || !den) {
            return -1;
        }
        pos[found] = RS_N - 1 - p;
        val[found] = d->gexp[(p + d->glog[num] + 255 - d->glog[den]) % 255];
        found++;
    }
    if (found != L) {
        return -1; /* roots outside the shortened code or repeated */
    }
    for (int i = 0; i < found; i++) {
        c[pos[i]] ^= val[i];
    }
    return found;
}

static void rs_superframe(const dabplus_t *d, uint8_t *sf, size_t s, uint32_t *corr, uint32_t *unc)
{
    uint8_t cw[RS_N];
    for (size_t i = 0; i < s; i++) {
        for (int k = 0; k < RS_N; k++) {
            cw[k] = sf[i + (size_t)k * s];
        }
        const int r = rs_decode(d, cw);
        if (r < 0) {
            (*unc)++;
        } else if (r > 0) {
            *corr += (uint32_t)r;
            for (int k = 0; k < RS_K; k++) { /* parity need not be written back */
                sf[i + (size_t)k * s] = cw[k];
            }
        }
    }
}

static bool firecode_ok(const dabplus_t *d, const uint8_t *sf)
{
    uint8_t any = 0;
    for (int i = 0; i < 11; i++) {
        any |= sf[i];
    }
    if (!any) {
        return false; /* all-zero passes trivially */
    }
    return crc16(d->crc_fire, 0, sf + 2, 9) == (uint16_t)((sf[0] << 8) | sf[1]);
}

/* ------------------------------------------------------------ text */

static char map_cp(uint32_t cp)
{
    if (cp >= 0x20 && cp < 0x7F) {
        return (char)cp;
    }
    switch (cp) {
    case 0x0A: case 0x0B: return ' ';   /* preferred line break / end of headline */
    case 0x00: case 0x1F: return 0;     /* padding / preferred word break: drop */
    case 0x015F: return 's';
    case 0x015E: return 'S';
    case 0x011F: return 'g';
    case 0x011E: return 'G';
    case 0x0131: return 'i';
    case 0x0130: return 'I';
    case 0x00E7: return 'c';
    case 0x00C7: return 'C';
    case 0x00F6: return 'o';
    case 0x00D6: return 'O';
    case 0x00FC: return 'u';
    case 0x00DC: return 'U';
    default: return '?';
    }
}

/* EBU Latin based repertoire (TS 101 756 annex C) -> ASCII */
static char map_ebu(uint8_t c)
{
    switch (c) {
    case 0x24: case 0x5C: case 0x5E: case 0x60: return '?'; /* l-stroke, U-ring, L-stroke, A-ogonek */
    case 0x8C: return 'S';
    case 0x9C: return 's';
    case 0x9D: return 'g';
    case 0xA4: return 'G';
    case 0x9E: return 'i';
    case 0xB5: return 'I';
    case 0x8B: return 'C';
    case 0x9B: return 'c';
    case 0x97: return 'o';
    case 0xD7: return 'O';
    case 0x99: return 'u';
    case 0xD9: return 'U';
    case 0xAB: return '$';
    default: break;
    }
    if (c >= 0x20 && c <= 0x7A) {
        return (char)c;
    }
    if (c == 0x0A || c == 0x0B || c == 0x00 || c == 0x1F) {
        return map_cp(c);
    }
    return '?';
}

/* charset: 0 = EBU Latin, 6 = UCS-2 BE, 15 = UTF-8; others treated as EBU */
static void label_to_ascii(const uint8_t *raw, size_t n, uint8_t charset, char *out, size_t outsz)
{
    size_t o = 0;
    size_t i = 0;
    while (i < n && o + 1 < outsz) {
        char ch;
        if (charset == 15) {
            const uint8_t b = raw[i];
            uint32_t cp;
            int extra;
            if (b < 0x80) {
                cp = b;
                extra = 0;
            } else if ((b & 0xE0) == 0xC0) {
                cp = b & 0x1F;
                extra = 1;
            } else if ((b & 0xF0) == 0xE0) {
                cp = b & 0x0F;
                extra = 2;
            } else if ((b & 0xF8) == 0xF0) {
                cp = b & 0x07;
                extra = 3;
            } else {
                cp = 0xFFFD;
                extra = 0;
            }
            i++;
            for (int k = 0; k < extra; k++) {
                if (i >= n || (raw[i] & 0xC0) != 0x80) {
                    cp = 0xFFFD;
                    break;
                }
                cp = (cp << 6) | (raw[i++] & 0x3F);
            }
            ch = map_cp(cp);
        } else if (charset == 6) {
            if (i + 1 >= n) {
                break;
            }
            ch = map_cp((uint32_t)((raw[i] << 8) | raw[i + 1]));
            i += 2;
        } else {
            ch = map_ebu(raw[i++]);
        }
        if (ch) {
            out[o++] = ch;
        }
    }
    while (o > 0 && out[o - 1] == ' ') {
        o--;
    }
    out[o] = 0;
    size_t lead = 0;
    while (out[lead] == ' ') {
        lead++;
    }
    if (lead) {
        memmove(out, out + lead, o - lead + 1);
    }
}

/* ------------------------------------------------------------ PAD / DLS */

static void dls_reset_segs(dabplus_t *d)
{
    d->seg_mask = 0;
    d->seg_last = -1;
}

static void dls_set(dabplus_t *d, const char *text)
{
    if (strcmp(text, d->info.dls) == 0) {
        return;
    }
    snprintf(d->info.dls, sizeof(d->info.dls), "%s", text);
    if (text[0]) {
        msglog_add(MSG_SYS, "DAB+ DLS: %s", text);
    }
}

static void dls_data_group(dabplus_t *d, const uint8_t *g, size_t n)
{
    if (!ccitt_ok(d, g, n - 2)) {
        return;
    }
    if (g[0] & 0x10) { /* command */
        if ((g[0] & 0x0F) == 0x01) { /* remove label */
            dls_reset_segs(d);
            dls_set(d, "");
        }
        return; /* DL Plus and others: ignored */
    }
    const int toggle = g[0] >> 7;
    const bool first = g[0] & 0x40, last = g[0] & 0x20;
    const size_t nch = (size_t)(g[0] & 0x0F) + 1;
    const int segno = first ? 0 : (g[1] >> 4) & 7;
    const uint8_t *chars = g + 2;

    if (toggle != d->toggle) {
        dls_reset_segs(d);
        d->toggle = toggle;
    }
    if ((d->seg_mask & (1u << segno)) &&
        (d->seg_len[segno] != nch || memcmp(d->seg[segno], chars, nch) != 0)) {
        dls_reset_segs(d); /* new label without toggle change */
    }
    memcpy(d->seg[segno], chars, nch);
    d->seg_len[segno] = (uint8_t)nch;
    d->seg_mask |= (uint8_t)(1u << segno);
    if (first) {
        d->charset = g[1] >> 4;
    }
    if (last) {
        d->seg_last = segno;
    }
    if (d->seg_last < 0) {
        return;
    }
    const unsigned need = (2u << d->seg_last) - 1;
    if ((d->seg_mask & need) != need) {
        return;
    }
    uint8_t raw[DLS_SEGS * DLS_SEG_CHARS];
    size_t len = 0;
    for (int i = 0; i <= d->seg_last; i++) {
        memcpy(raw + len, d->seg[i], d->seg_len[i]);
        len += d->seg_len[i];
    }
    char text[DABPLUS_DLS_MAX + 1];
    label_to_ascii(raw, len, d->charset, text, sizeof(text));
    dls_set(d, text);
}

/* Required DLS data group size from what has arrived, 0 = not yet known,
 * SIZE_MAX = unsupported. */
static size_t dg_needed(const dabplus_t *d)
{
    if (d->dg_len < 2) {
        return 0;
    }
    const uint8_t b0 = d->dg[0];
    if (!(b0 & 0x10)) {
        return 2 + (size_t)(b0 & 0x0F) + 1 + 2;
    }
    switch (b0 & 0x0F) {
    case 0x01: return 4;
    case 0x02: return 2 + (size_t)(d->dg[1] & 0x0F) + 1 + 2;
    default: return SIZE_MAX;
    }
}

static void dls_subfield(dabplus_t *d, bool start, const uint8_t *p, size_t n)
{
    if (start) {
        d->dg_len = 0;
        d->dg_active = true;
    } else if (!d->dg_active) {
        return;
    }
    const size_t room = DG_MAX - d->dg_len;
    const size_t c = n < room ? n : room;
    memcpy(d->dg + d->dg_len, p, c);
    d->dg_len += c;
    const size_t need = dg_needed(d);
    if (need == SIZE_MAX || (need == 0 && d->dg_len == DG_MAX)) {
        d->dg_active = false;
    } else if (need && d->dg_len >= need) {
        d->dg_active = false;
        dls_data_group(d, d->dg, need);
    }
}

/* PAD bytes of one AU: X-PAD (byte-reversed) followed by 2 bytes F-PAD */
static void process_pad(dabplus_t *d, const uint8_t *pad, size_t n)
{
    static const uint8_t ci_len[8] = {4, 6, 8, 12, 16, 24, 32, 48};
    const uint8_t *fpad = pad + n - 2;
    const size_t xlen = n - 2 < XPAD_MAX ? n - 2 : XPAD_MAX;
    if ((fpad[0] >> 6) != 0) {
        return; /* F-PAD type != 00 */
    }
    const int xind = (fpad[0] >> 4) & 3;
    const bool ci = fpad[1] & 0x02;
    if (xind == 0 || xind == 3 || xlen == 0) {
        return;
    }
    for (size_t i = 0; i < xlen; i++) {
        d->xpad[i] = pad[n - 3 - i];
    }

    int types[4];
    size_t lens[4];
    int ncis = 0;
    size_t off = 0;
    if (ci) {
        if (xind == 1) { /* short X-PAD: 1 CI byte + 3 data bytes */
            off = 1;
            if (d->xpad[0] & 0x1F) {
                types[0] = d->xpad[0] & 0x1F;
                lens[0] = 3;
                ncis = 1;
            }
        } else {
            for (int i = 0; i < 4 && (size_t)i < xlen; i++) {
                const uint8_t c = d->xpad[i];
                off = (size_t)i + 1;
                if ((c & 0x1F) == 0) {
                    break; /* end marker */
                }
                types[ncis] = c & 0x1F;
                lens[ncis] = ci_len[c >> 5];
                ncis++;
            }
        }
        d->last_app = -1;
    } else {
        if (d->last_app < 0) {
            return;
        }
        types[0] = d->last_app;
        lens[0] = xlen;
        ncis = 1;
    }

    for (int i = 0; i < ncis && off < xlen; i++) {
        const size_t avail = xlen - off;
        const size_t len = lens[i] < avail ? lens[i] : avail;
        const int t = types[i];
        if (t == 2 || t == 3) {
            dls_subfield(d, t == 2, d->xpad + off, len);
            d->last_app = 3;
        } else {
            /* DGLI (1), MOT (12/13), ...: handed to the hook; continuation = odd type */
            if (d->xpad_cb) {
                d->xpad_cb(d->xpad_ctx, t, d->xpad + off, len);
            }
            d->last_app = (t >= 2 && !(t & 1)) ? t + 1 : t;
        }
        off += lens[i];
    }
}

/* ------------------------------------------------------------ superframe */

static const uint32_t s_core_rate[2][2] = {{32000, 16000}, {48000, 24000}}; /* [dac][sbr] */

static uint8_t sr_index(uint32_t r)
{
    switch (r) {
    case 48000: return 3;
    case 32000: return 5;
    case 24000: return 6;
    default: return 8; /* 16000 */
    }
}

static void update_config(dabplus_t *d, uint8_t h, int num_aus)
{
    dabplus_info_t *in = &d->info;
    const uint8_t dac = (h >> 6) & 1, sbr = (h >> 5) & 1, chm = (h >> 4) & 1, ps = (h >> 3) & 1;
    in->num_aus = (uint8_t)num_aus;
    in->dac_rate = dac;
    in->sbr = sbr;
    in->ps = ps;
    in->stereo = chm || ps;
    in->mpeg_surround = h & 7;
    in->core_sample_rate = s_core_rate[dac][sbr];
    in->output_sample_rate = dac ? 48000 : 32000;

    uint8_t asc[8] = {0};
    size_t n = 2;
    const uint8_t idx = sr_index(in->core_sample_rate);
    const uint8_t ch = chm ? 2 : 1;
    asc[0] = (uint8_t)((2 << 3) | (idx >> 1));                 /* AOT 2 = AAC LC */
    asc[1] = (uint8_t)(((idx & 1) << 7) | (ch << 3) | 0x04);   /* frameLengthFlag = 1 (960) */
    if (sbr) {
        const uint8_t eidx = sr_index(in->output_sample_rate);
        asc[2] = 0x56;                                           /* sync 0x2B7, AOT 5 */
        asc[3] = 0xE5;
        asc[4] = (uint8_t)(0x80 | (eidx << 3));                  /* sbrPresent, ext. rate */
        n = 5;
        if (ps) {
            asc[4] |= 0x05;                                      /* sync 0x548, psPresent */
            asc[5] = 0x48;
            asc[6] = 0x80;
            n = 7;
        }
    }
    if (n != in->asc_len || memcmp(asc, in->asc, n) != 0) {
        memcpy(in->asc, asc, sizeof(asc));
        in->asc_len = n;
        in->config_seq++;
    }
}

static bool try_superframe(dabplus_t *d)
{
    const size_t s = d->flen / 24;
    const size_t sflen = NFRAMES * d->flen;
    uint8_t *sf = d->sf;
    memcpy(sf, d->hist, sflen);

    uint32_t corr = 0, unc = 0;
    bool fc = firecode_ok(d, sf);
    bool rs_done = false;
    if (!fc) {
        rs_superframe(d, sf, s, &corr, &unc);
        rs_done = true;
        fc = firecode_ok(d, sf);
        if (!fc) {
            return false;
        }
    }
    if (!rs_done) {
        rs_superframe(d, sf, s, &corr, &unc);
    }

    /* header */
    const uint8_t h = sf[2];
    const int dac = (h >> 6) & 1, sbr = (h >> 5) & 1;
    const int num_aus = dac ? (sbr ? 3 : 6) : (sbr ? 2 : 4);
    uint16_t start[MAX_AUS + 1];
    start[0] = (uint16_t)(num_aus == 2 ? 5 : num_aus == 3 ? 6 : num_aus == 4 ? 8 : 11);
    for (int i = 1; i < num_aus; i++) {
        const int bit = 24 + (i - 1) * 12;
        const uint8_t *p = sf + bit / 8;
        start[i] = (bit & 7) ? (uint16_t)(((p[0] & 0x0F) << 8) | p[1])
                             : (uint16_t)((p[0] << 4) | (p[1] >> 4));
    }
    start[num_aus] = (uint16_t)(RS_K * s);
    for (int i = 0; i < num_aus; i++) {
        if (start[i + 1] < start[i] + 3) {
            return false; /* implausible header */
        }
    }

    bool ok[MAX_AUS];
    int nok = 0;
    for (int i = 0; i < num_aus; i++) {
        ok[i] = ccitt_ok(d, sf + start[i], (size_t)(start[i + 1] - start[i] - 2));
        nok += ok[i];
    }
    if (nok == 0 && !(d->info.sync && d->clean)) {
        return false; /* (re)acquisition at an unexpected position needs a good AU */
    }

    dabplus_info_t *in = &d->info;
    in->sync = true;
    in->superframes_ok++;
    in->rs_corrected += corr;
    in->rs_uncorrectable += unc;
    update_config(d, h, num_aus);

    for (int i = 0; i < num_aus; i++) {
        if (!ok[i]) {
            in->au_crc_fail++;
            continue;
        }
        in->au_ok++;
        const uint8_t *au = sf + start[i];
        const size_t len = (size_t)(start[i + 1] - start[i] - 2);
        if (len >= 2 && (au[0] >> 5) == 4) { /* data_stream_element carrying PAD */
            size_t pl = au[1], ps0 = 2;
            if (pl == 255 && len >= 3) {
                pl += au[2];
                ps0 = 3;
            }
            if (pl >= 2 && ps0 + pl <= len) {
                process_pad(d, au + ps0, pl);
            }
        }
        if (d->cb) {
            d->cb(d->ctx, au, len, in);
        }
    }
    return true;
}

/* ------------------------------------------------------------ API */

static void reset_state(dabplus_t *d)
{
    d->nhist = 0;
    d->since_good = UINT32_MAX / 2;
    d->clean = false;
    d->last_app = -1;
    d->dg_len = 0;
    d->dg_active = false;
    d->toggle = -1;
    d->charset = 0;
    dls_reset_segs(d);
    memset(&d->info, 0, sizeof(d->info));
    d->info.bitrate = (uint16_t)(d->flen / 3);
}

static void publish(dabplus_t *d)
{
    portENTER_CRITICAL(&d->mux);
    d->pub = d->info;
    portEXIT_CRITICAL(&d->mux);
}

dabplus_t *dabplus_create(dabplus_au_cb cb, void *ctx)
{
    dabplus_t *d = dsp_alloc(sizeof(*d));
    if (!d) {
        return NULL;
    }
    d->cb = cb;
    d->ctx = ctx;
    portMUX_INITIALIZE(&d->mux);
    build_gf(d);
    build_crc_table(d->crc_ccitt, 0x1021);
    build_crc_table(d->crc_fire, 0x782F);
    reset_state(d);
    publish(d);
    return d;
}

void dabplus_destroy(dabplus_t *d)
{
    free(d);
}

void dabplus_reset(dabplus_t *d)
{
    d->flen = 0;
    reset_state(d);
    publish(d);
}

void dabplus_process(dabplus_t *d, const uint8_t *frame, size_t len)
{
    if (len == 0 || len % 24 || len > MAX_FRAME) {
        return;
    }
    if (len != d->flen) {
        d->flen = len;
        reset_state(d);
    }
    if (d->nhist == NFRAMES) {
        memmove(d->hist, d->hist + len, (NFRAMES - 1) * len);
    } else {
        d->nhist++;
    }
    memcpy(d->hist + (size_t)(d->nhist - 1) * len, frame, len);
    if (d->since_good < UINT32_MAX / 2) {
        d->since_good++;
    }

    if (d->nhist == NFRAMES && d->since_good >= NFRAMES && (!d->clean || d->since_good == NFRAMES)) {
        if (try_superframe(d)) {
            d->since_good = 0;
            d->clean = true;
        } else {
            d->clean = false;
            if (d->info.sync && d->since_good % NFRAMES == 0) {
                d->info.firecode_fail++;
                if (d->since_good >= LOST_AFTER) {
                    d->info.sync = false;
                }
            }
        }
    }
    publish(d);
}

void dabplus_set_xpad_cb(dabplus_t *d, dabplus_xpad_cb cb, void *ctx)
{
    d->xpad_cb = cb;
    d->xpad_ctx = ctx;
}

void dabplus_get_info(dabplus_t *d, dabplus_info_t *out)
{
    portENTER_CRITICAL(&d->mux);
    *out = d->pub;
    portEXIT_CRITICAL(&d->mux);
}
