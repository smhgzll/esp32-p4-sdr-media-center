/*
 * APRS / AX.25 AFSK1200 decoder. See aprs.h.
 *
 * Signal path (48 kS/s in):
 *   band-pass FIR 600..2900 Hz (also removes DC / frequency offset),
 *   decimated by 2 to 24 kS/s
 *   -> mark/space quadrature mix (LUT) -> 20-sample (1 bit) running sums in
 *      int32 (exact, no float drift) -> tone envelopes |M|, |S|
 *   -> NSLICE slicers: d = f(|M|) - g*|S| with different twist handling
 *      -> bit-clock PLL (transition tracking) -> NRZI -> HDLC (flags,
 *         de-stuffing, abort) -> FCS check.
 * Good frames are deduplicated over all slicers for DEDUPE_SAMPLES.
 */
#include "aprs.h"

#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#include "dsp_util.h"
#include "msglog.h"

#define FS 48000
#define DECIM 2
#define FSD (FS / DECIM)        /* demodulator rate, 24 kS/s */
#define BAUD 1200
#define SPB (FSD / BAUD)       /* 20 samples per bit */
#define LUT_LEN 120            /* common period of 1200 Hz (20) and 2200 Hz (120/11) at FSD */
#define BPF_TAPS 65            /* odd, with BPF_TAPS / 2 even (folded loop) */
_Static_assert(BPF_TAPS % 2 == 1 && (BPF_TAPS / 2) % 2 == 0, "BPF_TAPS");
#define NSLICE 4
#define MAX_FRAME 330          /* bytes incl. FCS */
#define MIN_FRAME 17           /* 2 addresses + control + FCS */
#define DEDUPE_N 16
#define DEDUPE_SAMPLES (5u * FSD)
#define CORR_SCALE 1048576.0f  /* float -> int32 product scale (2^20) */
#define LINE_MAX 152

typedef struct {
    float space_gain;          /* <= 0: per-tone AGC normalised slicer */
    float pll;                 /* bit phase, sample at wrap 1 -> 0 */
    int prev;                  /* last demod sign (1 = mark) */
    int last_level;            /* NRZI reference */
    uint32_t bits;             /* HDLC bit history, newest in bit 0 */
    bool in_frame;
    uint16_t bitbuf;
    int len;
    uint8_t buf[MAX_FRAME];
} slicer_t;

typedef struct {
    uint16_t fcs, len;
    uint32_t t;
    bool used;
} dedupe_t;

struct aprs {
    float h[BPF_TAPS];
    float hist[2 * BPF_TAPS];
    int hpos;
    int dphase;                /* decimation phase */
    float lut[LUT_LEN][4];     /* cos/sin mark, cos/sin space */
    int lpos;
    int32_t ring[SPB][4];
    int32_t acc[4];
    int rpos;
    float space_eq;            /* equalises the prefilter's 1200/2200 gain */
    float m_pk, m_vl, s_pk, s_vl;
    slicer_t sl[NSLICE];
    dedupe_t dd[DEDUPE_N];
    int dd_next;
    uint32_t t;                /* sample counter */
    uint32_t frames_ok;
};

static const float k_space_gain[NSLICE] = {0.0f, 1.0f, 0.5f, 2.0f};

/* ---------------------------------------------------------------- utils */

static uint16_t crc_x25_residue(const uint8_t *p, int n)
{
    uint16_t crc = 0xFFFF;
    for (int i = 0; i < n; i++) {
        crc ^= p[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc & 1) ? (uint16_t)((crc >> 1) ^ 0x8408) : (uint16_t)(crc >> 1);
        }
    }
    return crc; /* 0xF0B8 when the trailing FCS is correct */
}

static float bpf_gain(const float *h, int n, float f)
{
    float re = 0.0f, im = 0.0f;
    for (int k = 0; k < n; k++) {
        re += h[k] * cosf(DSP_TWO_PI * f / FS * (float)k);
        im -= h[k] * sinf(DSP_TWO_PI * f / FS * (float)k);
    }
    return sqrtf(re * re + im * im);
}

/* ---------------------------------------------------------- APRS parse */

static int dig(char c)
{
    if (c >= '0' && c <= '9') {
        return c - '0';
    }
    return c == ' ' ? 0 : -1; /* position ambiguity */
}

/* "DDMM.hhN/DDDMM.hhE" (symbol table char between) */
static bool parse_uncompressed(const char *p, int n, float *lat, float *lon)
{
    if (n < 18 || p[4] != '.' || p[14] != '.') {
        return false;
    }
    const int la[6] = {dig(p[0]), dig(p[1]), dig(p[2]), dig(p[3]), dig(p[5]), dig(p[6])};
    const int lo[7] = {dig(p[9]), dig(p[10]), dig(p[11]), dig(p[12]), dig(p[13]), dig(p[15]), dig(p[16])};
    for (int i = 0; i < 6; i++) {
        if (la[i] < 0) return false;
    }
    for (int i = 0; i < 7; i++) {
        if (lo[i] < 0) return false;
    }
    const char ns = p[7], ew = p[17];
    if ((ns != 'N' && ns != 'S') || (ew != 'E' && ew != 'W')) {
        return false;
    }
    const int ladeg = la[0] * 10 + la[1], lamin = la[2] * 10 + la[3];
    const int lodeg = lo[0] * 100 + lo[1] * 10 + lo[2], lomin = lo[3] * 10 + lo[4];
    if (ladeg > 90 || lamin > 59 || lodeg > 180 || lomin > 59) {
        return false;
    }
    float la_f = (float)ladeg + ((float)lamin + (float)(la[4] * 10 + la[5]) * 0.01f) / 60.0f;
    float lo_f = (float)lodeg + ((float)lomin + (float)(lo[5] * 10 + lo[6]) * 0.01f) / 60.0f;
    *lat = ns == 'S' ? -la_f : la_f;
    *lon = ew == 'W' ? -lo_f : lo_f;
    return true;
}

/* sym-table, YYYY, XXXX (base 91), sym-code, cs, type */
static bool parse_compressed(const char *p, int n, float *lat, float *lon)
{
    if (n < 13) {
        return false;
    }
    const char t = p[0];
    if (!(t == '/' || t == '\\' || (t >= 'A' && t <= 'Z') || (t >= 'a' && t <= 'j'))) {
        return false;
    }
    uint32_t y = 0, x = 0;
    for (int i = 0; i < 4; i++) {
        const int cy = (uint8_t)p[1 + i] - 33, cx = (uint8_t)p[5 + i] - 33;
        if (cy < 0 || cy > 90 || cx < 0 || cx > 90) {
            return false;
        }
        y = y * 91 + (uint32_t)cy;
        x = x * 91 + (uint32_t)cx;
    }
    *lat = 90.0f - (float)y / 380926.0f;
    *lon = -180.0f + (float)x / 190463.0f;
    return *lat >= -90.0f && *lat <= 90.0f && *lon >= -180.0f && *lon <= 180.0f;
}

static bool parse_position(const char *info, int n, float *lat, float *lon)
{
    int off;
    switch (n > 0 ? info[0] : 0) {
    case '!':
    case '=':
        off = 1;
        break;
    case '/':
    case '@':
        off = 8; /* 7-char timestamp */
        break;
    case ';':
        off = 18; /* object: 9 name + '*'/'_' + 7 timestamp */
        break;
    default:
        return false;
    }
    if (n <= off) {
        return false;
    }
    if (info[off] >= '0' && info[off] <= '9') {
        return parse_uncompressed(info + off, n - off, lat, lon);
    }
    return parse_compressed(info + off, n - off, lat, lon);
}

static int mice_digit(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'J') return c - 'A';
    if (c >= 'P' && c <= 'Y') return c - 'P';
    if (c == 'K' || c == 'L' || c == 'Z') return 0; /* ambiguity */
    return -1;
}

/* dst: 6 destination address chars (already >> 1) */
static bool parse_mice(const char *dst, const uint8_t *info, int n, float *lat, float *lon)
{
    if (n < 9 || !(info[0] == '`' || info[0] == '\'' || info[0] == 0x1c || info[0] == 0x1d)) {
        return false;
    }
    int d[6];
    for (int i = 0; i < 6; i++) {
        d[i] = mice_digit(dst[i]);
        if (d[i] < 0) {
            return false;
        }
    }
    const int ladeg = d[0] * 10 + d[1], lamin = d[2] * 10 + d[3];
    if (ladeg > 89 || lamin > 59) {
        return false;
    }
    const bool north = dst[3] >= 'P', lon100 = dst[4] >= 'P', west = dst[5] >= 'P';
    int lodeg = info[1] - 28;
    if (lon100) {
        lodeg += 100;
    }
    if (lodeg >= 180 && lodeg <= 189) {
        lodeg -= 80;
    } else if (lodeg >= 190 && lodeg <= 199) {
        lodeg -= 190;
    }
    int lomin = info[2] - 28;
    if (lomin >= 60) {
        lomin -= 60;
    }
    const int lohun = info[3] - 28;
    if (lodeg < 0 || lodeg > 179 || lomin < 0 || lomin > 59 || lohun < 0 || lohun > 99) {
        return false;
    }
    const float la = (float)ladeg + ((float)lamin + (float)(d[4] * 10 + d[5]) * 0.01f) / 60.0f;
    const float lo = (float)lodeg + ((float)lomin + (float)lohun * 0.01f) / 60.0f;
    *lat = north ? la : -la;
    *lon = west ? -lo : lo;
    return true;
}

/* "CALL-SSID"; returns false if the address is not a plausible callsign */
static bool addr_str(const uint8_t *p, char *out)
{
    int k = 0;
    bool ended = false;
    for (int i = 0; i < 6; i++) {
        const char c = (char)(p[i] >> 1);
        if (c == ' ') {
            ended = true;
            continue;
        }
        if (ended || !((c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9'))) {
            return false;
        }
        out[k++] = c;
    }
    if (k == 0) {
        return false;
    }
    const int ssid = (p[6] >> 1) & 0x0F;
    if (ssid) {
        out[k++] = '-';
        if (ssid >= 10) {
            out[k++] = '1';
        }
        out[k++] = (char)('0' + ssid % 10);
    }
    out[k] = 0;
    return true;
}

/* Returns false if the frame is not a plausible AX.25 frame (not logged). */
static bool format_frame(const uint8_t *f, int len, char *line)
{
    const int body = len - 2; /* without FCS */
    int na = 0;
    while (na < 10 && (na + 1) * 7 <= body) {
        na++;
        if (f[na * 7 - 1] & 1) {
            break;
        }
    }
    if (na < 2 || !(f[na * 7 - 1] & 1) || na * 7 + 1 > body) {
        return false;
    }
    char calls[10][10];
    for (int i = 0; i < na; i++) {
        if (!addr_str(f + i * 7, calls[i])) {
            return false;
        }
    }
    int last_h = -1;
    for (int i = 2; i < na; i++) {
        if (f[i * 7 + 6] & 0x80) {
            last_h = i;
        }
    }
    int k = snprintf(line, LINE_MAX, "%s>%s", calls[1], calls[0]);
    for (int i = 2; i < na; i++) {
        k += snprintf(line + k, (size_t)(LINE_MAX - k), ",%s%s", calls[i], i == last_h ? "*" : "");
    }
    const int ctl_pos = na * 7;
    const uint8_t ctl = f[ctl_pos];
    if ((ctl & 0xEF) != 0x03) { /* not a UI frame */
        snprintf(line + k, (size_t)(LINE_MAX - k), " [ctl %02X]", ctl);
        return true;
    }
    const int ipos = ctl_pos + 2; /* skip PID */
    const int ilen = body - ipos > 0 ? body - ipos : 0;
    const uint8_t *info = f + ipos;

    char pos[32] = "";
    float lat, lon;
    bool have = false;
    if (ilen > 0) {
        char dst[6];
        for (int i = 0; i < 6; i++) {
            dst[i] = (char)(f[i] >> 1);
        }
        have = parse_mice(dst, info, ilen, &lat, &lon) ||
               parse_position((const char *)info, ilen, &lat, &lon);
    }
    if (have) {
        snprintf(pos, sizeof(pos), " [%.4f,%.4f]", (double)lat, (double)lon);
    }
    const int room = LINE_MAX - 1 - k - 2 - (int)strlen(pos);
    k += snprintf(line + k, (size_t)(LINE_MAX - k), ": ");
    int n = ilen;
    while (n > 0 && (info[n - 1] == '\r' || info[n - 1] == '\n')) {
        n--;
    }
    if (n > room) {
        n = room > 0 ? room : 0;
    }
    for (int i = 0; i < n; i++) {
        const uint8_t c = info[i];
        line[k++] = (c >= 0x20 && c <= 0x7E) ? (char)c : '.';
    }
    line[k] = 0;
    strncat(line, pos, (size_t)(LINE_MAX - 1 - k));
    return true;
}

/* ------------------------------------------------------------- deframe */

static void frame_done(aprs_t *a, slicer_t *s)
{
    if (s->len < MIN_FRAME || crc_x25_residue(s->buf, s->len) != 0xF0B8) {
        return;
    }
    const uint16_t fcs = (uint16_t)(s->buf[s->len - 2] | (s->buf[s->len - 1] << 8));
    for (int i = 0; i < DEDUPE_N; i++) {
        const dedupe_t *d = &a->dd[i];
        if (d->used && d->fcs == fcs && d->len == s->len && (uint32_t)(a->t - d->t) < DEDUPE_SAMPLES) {
            return;
        }
    }
    char line[LINE_MAX];
    if (!format_frame(s->buf, s->len, line)) {
        return;
    }
    dedupe_t *d = &a->dd[a->dd_next];
    a->dd_next = (a->dd_next + 1) % DEDUPE_N;
    d->fcs = fcs;
    d->len = (uint16_t)s->len;
    d->t = a->t;
    d->used = true;
    a->frames_ok++;
    msglog_add(MSG_APRS, "%s", line);
}

static void hdlc_bit(aprs_t *a, slicer_t *s, int b)
{
    s->bits = (s->bits << 1) | (uint32_t)b;
    if ((s->bits & 0xFF) == 0x7E) {
        if (s->in_frame) {
            frame_done(a, s);
        }
        s->in_frame = true;
        s->len = 0;
        s->bitbuf = 0x80;
        return;
    }
    if ((s->bits & 0x7F) == 0x7F) { /* abort / idle */
        s->in_frame = false;
        return;
    }
    if (!s->in_frame || (s->bits & 0x3F) == 0x3E) { /* stuffed zero */
        return;
    }
    if (b) {
        s->bitbuf |= 0x100;
    }
    if (s->bitbuf & 1) {
        if (s->len >= MAX_FRAME) {
            s->in_frame = false;
            return;
        }
        s->buf[s->len++] = (uint8_t)(s->bitbuf >> 1);
        s->bitbuf = 0x80;
        return;
    }
    s->bitbuf >>= 1;
}

static inline void slicer_step(aprs_t *a, slicer_t *s, float d)
{
    const int lvl = d > 0.0f;
    if (lvl != s->prev) {
        s->prev = lvl;
        /* pull the transition towards mid-way between sampling instants */
        const float inertia = s->in_frame ? 0.74f : 0.5f;
        s->pll = 0.5f + (s->pll - 0.5f) * inertia;
    }
    s->pll += 1.0f / SPB;
    if (s->pll >= 1.0f) {
        s->pll -= 1.0f;
        const int b = lvl == s->last_level; /* NRZI: no change = 1 */
        s->last_level = lvl;
        hdlc_bit(a, s, b);
    }
}

/* ----------------------------------------------------------------- API */

void aprs_reset(aprs_t *a)
{
    if (!a) {
        return;
    }
    memset(a->hist, 0, sizeof(a->hist));
    a->hpos = 0;
    a->dphase = 0;
    a->lpos = 0;
    memset(a->ring, 0, sizeof(a->ring));
    memset(a->acc, 0, sizeof(a->acc));
    a->rpos = 0;
    a->m_pk = a->s_pk = 0.0f;
    a->m_vl = a->s_vl = 0.0f;
    for (int i = 0; i < NSLICE; i++) {
        slicer_t *s = &a->sl[i];
        memset(s, 0, sizeof(*s));
        s->space_gain = k_space_gain[i];
    }
    memset(a->dd, 0, sizeof(a->dd));
    a->dd_next = 0;
    a->t = 0;
    a->frames_ok = 0;
}

aprs_t *aprs_create(void)
{
    aprs_t *a = dsp_alloc(sizeof(*a));
    if (!a) {
        return NULL;
    }
    /* band-pass = LPF(2900) - LPF(600), Hamming; exactly zero gain at DC */
    const float f1 = 600.0f / FS, f2 = 2900.0f / FS;
    const float m = (float)(BPF_TAPS - 1);
    for (int i = 0; i < BPF_TAPS; i++) {
        const float x = (float)i - m / 2.0f;
        const float w = 0.54f - 0.46f * cosf(DSP_TWO_PI * (float)i / m);
        float v;
        if (fabsf(x) < 1e-6f) {
            v = 2.0f * (f2 - f1);
        } else {
            v = (sinf(DSP_TWO_PI * f2 * x) - sinf(DSP_TWO_PI * f1 * x)) / ((float)M_PI * x);
        }
        a->h[i] = v * w;
    }
    const float g1 = bpf_gain(a->h, BPF_TAPS, 1200.0f), g2 = bpf_gain(a->h, BPF_TAPS, 2200.0f);
    a->space_eq = g1 / g2;
    for (int i = 0; i < BPF_TAPS; i++) {
        a->h[i] /= g1;
    }
    for (int i = 0; i < LUT_LEN; i++) {
        const float pm = DSP_TWO_PI * 1200.0f / FSD * (float)i;
        const float ps = DSP_TWO_PI * 2200.0f / FSD * (float)i;
        a->lut[i][0] = cosf(pm) * CORR_SCALE;
        a->lut[i][1] = sinf(pm) * CORR_SCALE;
        a->lut[i][2] = cosf(ps) * CORR_SCALE;
        a->lut[i][3] = sinf(ps) * CORR_SCALE;
    }
    aprs_reset(a);
    return a;
}

void aprs_destroy(aprs_t *a)
{
    free(a);
}

uint32_t aprs_frames_ok(aprs_t *a)
{
    return a ? a->frames_ok : 0;
}

static inline void agc(float v, float *pk, float *vl)
{
    const float attack = 0.5f, decay = 0.0001f;
    *pk += (v - *pk) * (v >= *pk ? attack : decay);
    *vl += (v - *vl) * (v <= *vl ? attack : decay);
}

void aprs_process(aprs_t *a, const float *x, size_t n)
{
    if (!a) {
        return;
    }
    const float env_scale = 1.0f / (CORR_SCALE * SPB);
    for (size_t i = 0; i < n; i++) {
        /* band-pass */
        a->hpos = a->hpos ? a->hpos - 1 : BPF_TAPS - 1;
        a->hist[a->hpos] = a->hist[a->hpos + BPF_TAPS] = x[i];
        if (++a->dphase < DECIM) {
            continue;
        }
        a->dphase = 0;
        const float *hp = a->hist + a->hpos;
        /* symmetric taps: fold */
        float y0 = a->h[BPF_TAPS / 2] * hp[BPF_TAPS / 2], y1 = 0.0f;
        for (int k = 0; k + 1 < BPF_TAPS / 2; k += 2) {
            y0 += a->h[k] * (hp[k] + hp[BPF_TAPS - 1 - k]);
            y1 += a->h[k + 1] * (hp[k + 1] + hp[BPF_TAPS - 2 - k]);
        }
        float y = y0 + y1;
        y = y > 16.0f ? 16.0f : (y < -16.0f ? -16.0f : y);
        if (y != y) {
            y = 0.0f; /* NaN guard */
        }

        /* 1-bit sliding quadrature correlators, exact integer running sums */
        const float *l = a->lut[a->lpos];
        a->lpos = a->lpos + 1 == LUT_LEN ? 0 : a->lpos + 1;
        int32_t *r = a->ring[a->rpos];
        a->rpos = a->rpos + 1 == SPB ? 0 : a->rpos + 1;
        for (int c = 0; c < 4; c++) {
            const int32_t p = (int32_t)(y * l[c]);
            a->acc[c] += p - r[c];
            r[c] = p;
        }
        const float mi = (float)a->acc[0], mq = (float)a->acc[1];
        const float si = (float)a->acc[2], sq = (float)a->acc[3];
        const float me = sqrtf(mi * mi + mq * mq) * env_scale;
        const float se = sqrtf(si * si + sq * sq) * env_scale * a->space_eq;

        agc(me, &a->m_pk, &a->m_vl);
        agc(se, &a->s_pk, &a->s_vl);
        float dn = 0.0f;
        const float mr = a->m_pk - a->m_vl, sr = a->s_pk - a->s_vl;
        if (mr > 1e-6f && sr > 1e-6f) {
            dn = (me - 0.5f * (a->m_pk + a->m_vl)) / mr - (se - 0.5f * (a->s_pk + a->s_vl)) / sr;
        }
        a->t++;
        slicer_step(a, &a->sl[0], dn);
        for (int s = 1; s < NSLICE; s++) {
            slicer_step(a, &a->sl[s], me - a->sl[s].space_gain * se);
        }
    }
}
