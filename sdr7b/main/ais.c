/*
 * AIS receiver, see ais.h.
 *
 * Front end (per 2048-sample chunk):
 *   CU8 960k --NCO(mid of A/B)--> FIR 28 taps /5 --> 192k (both channels, +-25 kHz)
 *   per channel: NCO(+-25 kHz) --> FIR 24 taps /4 (anti-alias, rejects the
 *   other channel) --> 48k --> FIR 32 taps, -6 dB at 6 kHz (channel filter)
 *   --> 5 samples/symbol
 * If the two offsets are more than 60 kHz apart, each channel gets its own
 * 960k NCO + /5 FIR instead (no hard-coded tuning).
 *
 * Demodulation: polar discriminator, 3-sample moving sum, quantised to int. The 5 sample phases
 * of each channel feed 5 independent symbol decoders (transmitter clocks are
 * good to +-50 ppm, so a fixed phase stays within 0.02 symbol over a
 * 5-slot frame); whichever passes CRC wins, duplicates are dropped.
 *
 * Carrier offset: each decoder keeps the mean of the 16 soft symbols ending
 * 8 symbols back. When the 8-symbol start flag completes, that window holds
 * exactly the last 16 bits of the 0101.. training sequence (zero-mean in
 * NRZI/GMSK), so its mean is the frequency offset; the slicer threshold is
 * frozen at that value for the frame.
 */
#include "ais.h"

#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "dsp_util.h"
#include "msglog.h"

#define FS_IN 960000.0f
#define FS_MID 192000.0f
#define CHUNK 2048
#define D1 5
#define D2 4
#define S1_TAPS 28
#define S1_CUT 95000.0f
#define S2_TAPS 24             /* anti-alias only: kills the other channel (+-50 kHz) */
#define S2_CUT 20000.0f
#define S3_TAPS 32             /* channel filter at 48k, -6 dB at 6 kHz */
#define S3_CUT 6000.0f
#define POST_L 3               /* post-detection moving sum (samples) */
#define MID_MAX (CHUNK / D1 + S1_TAPS / D1 + 4)
#define OUT_MAX (MID_MAX / D2 + S2_TAPS / D2 + 4)
#define SHARED_MAX_SEP 60000

#define NPH 5
#define MIN_BITS 88            /* 72-bit message + CRC */
#define MAX_BITS 1040          /* 5-slot message + CRC */
#define MAX_BYTES (MAX_BITS / 8 + 1)

#define SOFT_SCALE 8192.0f     /* rad/sample -> int */
#define SOFT_CLIP 6554         /* 0.8 rad (deviation is 0.314 rad) */

#define ERR_HOLD 480           /* 10 ms at 48k: CRC failure counted if no phase succeeds */
#define DEDUP_N 16
#define DEDUP_MS 1000u
#define STALE_MS 600000u
#define LOG_INTERVAL_MS 60000u

typedef struct {
    int16_t ring[32];
    uint32_t pos;
    int32_t sum;       /* sum of ring[pos-23 .. pos-8] */
    int32_t thr;
    bool locked;
    bool in_frame;
    bool pre_ok;       /* clean training sequence before the current frame's start flag */
    uint8_t last_level;
    uint8_t sr;
    uint8_t ones;
    uint32_t hist;
    int nbits;
    uint8_t buf[MAX_BYTES];
} hdlc_t;

typedef struct {
    nco_t nco;
    cfir_t s1;
} front_t;

typedef struct {
    int front;
    bool use_nco;
    nco_t nco;
    cfir_t s2;
    cfir_t s3;
    cf32_t prev;
    int phase;
    int post[POST_L];
    int post_sum, post_i;
    uint32_t t48;
    uint32_t last_good_t48;
    uint32_t err_t48;
    bool err_pending;
    hdlc_t ph[NPH];
} chan_t;

typedef struct {
    ais_vessel_t v;
    uint32_t last_log_ms;
    bool used;
} vrec_t;

typedef struct {
    uint32_t hash;
    uint32_t t_ms;
    uint16_t len;
    bool used;
} dedup_t;

struct ais {
    front_t fr[2];
    chan_t ch[2];
    bool cfg_valid, shared;
    int32_t off_a, off_b;
    cf32_t *b960, *b192[2], *t192, *b48, *c48;
    uint8_t carry;
    bool has_carry;
    uint32_t now_ms;
    dedup_t dd[DEDUP_N];
    int dd_pos;
    portMUX_TYPE mux;
    vrec_t *vt;
    uint32_t frames_ok, crc_errors;
};

/* ---------------- helpers ---------------- */

static uint16_t crc16_x25(const uint8_t *p, int n)
{
    uint16_t c = 0xFFFF;
    for (int i = 0; i < n; i++) {
        c ^= p[i];
        for (int k = 0; k < 8; k++) {
            c = (c & 1) ? (uint16_t)((c >> 1) ^ 0x8408) : (uint16_t)(c >> 1);
        }
    }
    return c;
}

/* Message bits are MSB-first within each byte (bytes go on air LSB first). */
static uint32_t getu(const uint8_t *d, int nb, int start, int len)
{
    uint32_t v = 0;
    for (int i = start; i < start + len; i++) {
        const uint32_t b = (i < nb) ? ((d[i >> 3] >> (7 - (i & 7))) & 1u) : 0u;
        v = (v << 1) | b;
    }
    return v;
}

static int32_t gets_(const uint8_t *d, int nb, int start, int len)
{
    const uint32_t u = getu(d, nb, start, len);
    if (u & (1u << (len - 1))) {
        return (int32_t)u - (int32_t)(1u << (len - 1)) - (int32_t)(1u << (len - 1));
    }
    return (int32_t)u;
}

/* 6-bit ASCII, stops at '@' or end of message, trailing blanks trimmed. */
static void text6(const uint8_t *d, int nb, int start, int nchars, char *out, size_t outsz)
{
    size_t n = 0;
    for (int i = 0; i < nchars && n + 1 < outsz; i++) {
        const int pos = start + 6 * i;
        if (pos + 6 > nb) {
            break;
        }
        const uint32_t v = getu(d, nb, pos, 6);
        const char c = (char)(v < 32 ? v + 64 : v);
        if (c == '@') {
            break;
        }
        out[n++] = c;
    }
    while (n > 0 && out[n - 1] == ' ') {
        n--;
    }
    out[n] = '\0';
}

/* ---------------- HDLC symbol decoder ---------------- */

static void hdlc_reset(hdlc_t *h)
{
    memset(h, 0, sizeof(*h));
}

/* Returns the bit count of a completed frame candidate (CRC included), else 0.
 * The candidate is in h->buf and stays valid until the next call. */
static inline int hdlc_symbol(hdlc_t *h, int q, bool *pre_ok)
{
    h->ring[h->pos & 31] = (int16_t)q;
    h->sum += h->ring[(h->pos - 8) & 31] - h->ring[(h->pos - 24) & 31];
    h->pos++;
    const int32_t thr = h->locked ? h->thr : h->sum / 16;
    const uint8_t level = q > thr;
    const uint8_t bit = level == h->last_level; /* NRZI: no transition = 1 */
    h->last_level = level;
    h->hist = (h->hist << 1) | bit;
    h->sr = (uint8_t)((h->sr >> 1) | (bit << 7));

    if (h->sr == 0x7E) {
        int ret = 0;
        if (h->in_frame && h->nbits >= MIN_BITS + 6) {
            ret = h->nbits - 6; /* flag's leading 0 + five 1s were appended */
            *pre_ok = h->pre_ok;
        }
        const uint32_t pre = (h->hist >> 8) & 0xFFFFu;
        h->pre_ok = pre == 0x5555u || pre == 0xAAAAu;
        h->in_frame = true;
        h->nbits = 0;
        h->ones = 0;
        h->thr = h->sum / 16;
        h->locked = true;
        return ret;
    }
    if (!h->in_frame) {
        return 0;
    }
    if (bit) {
        if (++h->ones >= 6) {
            if (h->ones >= 7) { /* abort */
                h->in_frame = false;
                h->locked = false;
            }
            return 0;
        }
    } else {
        if (h->ones == 5) { /* stuffed zero */
            h->ones = 0;
            return 0;
        }
        h->ones = 0;
    }
    if (h->nbits >= MAX_BITS) {
        h->in_frame = false;
        h->locked = false;
        return 0;
    }
    if ((h->nbits & 7) == 0) {
        h->buf[h->nbits >> 3] = 0;
    }
    h->buf[h->nbits >> 3] |= (uint8_t)(bit << (h->nbits & 7));
    h->nbits++;
    return 0;
}

/* ---------------- vessel table ---------------- */

typedef struct {
    bool pos, kin, base, aton;
    int32_t lat, lon;     /* 1/600000 deg */
    int sog10, cog10, hdg;
    char name[21];
    char cs[8];
    char dest[21];
    int ship_type;        /* -1 = not in message */
} upd_t;

static int vessel_slot(ais_t *a, uint32_t mmsi, bool *isnew)
{
    int free_i = -1, oldest = 0;
    uint32_t oldest_age = 0;
    for (int i = 0; i < AIS_MAX_VESSELS; i++) {
        const vrec_t *r = &a->vt[i];
        if (!r->used) {
            if (free_i < 0) {
                free_i = i;
            }
            continue;
        }
        if (r->v.mmsi == mmsi) {
            *isnew = false;
            return i;
        }
        const uint32_t age = a->now_ms - r->v.last_seen_ms;
        if (age >= oldest_age) {
            oldest_age = age;
            oldest = i;
        }
    }
    *isnew = true;
    if (free_i >= 0) {
        return free_i;
    }
    return oldest;
}

static void fmt_pos(char *s, size_t n, double lat, double lon)
{
    snprintf(s, n, " %.4f%c %.4f%c", lat < 0 ? -lat : lat, lat < 0 ? 'S' : 'N', lon < 0 ? -lon : lon,
             lon < 0 ? 'W' : 'E');
}

static void vessel_update(ais_t *a, int ch, unsigned type, uint32_t mmsi, const upd_t *u)
{
    bool isnew;
    const int idx = vessel_slot(a, mmsi, &isnew);
    vrec_t r;
    if (isnew) {
        memset(&r, 0, sizeof(r));
        r.used = true;
        r.v.mmsi = mmsi;
        r.v.sog_kt = -1.0f;
        r.v.cog_deg = -1.0f;
        r.v.heading = 511;
    } else {
        r = a->vt[idx]; /* only this task writes the table */
    }
    ais_vessel_t *v = &r.v;
    const bool name_new = u->name[0] && !v->name[0];
    if (u->name[0]) {
        memcpy(v->name, u->name, sizeof(v->name));
    }
    if (u->cs[0]) {
        memcpy(v->callsign, u->cs, sizeof(v->callsign));
    }
    if (u->dest[0]) {
        memcpy(v->dest, u->dest, sizeof(v->dest));
    }
    if (u->ship_type >= 0) {
        v->ship_type = (uint8_t)u->ship_type;
    }
    if (u->pos) {
        v->lat = u->lat / 600000.0;
        v->lon = u->lon / 600000.0;
        v->has_pos = true;
    }
    if (u->kin) {
        v->sog_kt = u->sog10 < 1023 ? (float)u->sog10 * 0.1f : -1.0f;
        v->cog_deg = u->cog10 < 3600 ? (float)u->cog10 * 0.1f : -1.0f;
        v->heading = (int16_t)(u->hdg < 360 ? u->hdg : 511);
    }
    v->msg_type_last = (uint8_t)type;
    v->msgs++;
    v->last_seen_ms = a->now_ms;
    v->channel = ch ? 'B' : 'A';
    const bool log = isnew || name_new || (a->now_ms - r.last_log_ms) >= LOG_INTERVAL_MS;
    if (log) {
        r.last_log_ms = a->now_ms;
    }

    portENTER_CRITICAL(&a->mux);
    a->vt[idx] = r;
    portEXIT_CRITICAL(&a->mux);

    if (!log) {
        return;
    }
    char line[128];
    size_t n = (size_t)snprintf(line, sizeof(line), "%09" PRIu32, mmsi);
    if (v->name[0]) {
        n += (size_t)snprintf(line + n, sizeof(line) - n, " '%s'", v->name);
    }
    if (u->base) {
        n += (size_t)snprintf(line + n, sizeof(line) - n, " base");
    }
    if (u->aton) {
        n += (size_t)snprintf(line + n, sizeof(line) - n, " AtoN");
    }
    if (u->cs[0] || u->ship_type >= 0) {
        if (v->callsign[0]) {
            n += (size_t)snprintf(line + n, sizeof(line) - n, " %s", v->callsign);
        }
        if (v->ship_type) {
            n += (size_t)snprintf(line + n, sizeof(line) - n, " type%u", (unsigned)v->ship_type);
        }
        if (u->dest[0]) {
            n += (size_t)snprintf(line + n, sizeof(line) - n, " >%s", v->dest);
        }
    }
    if (v->has_pos && n < sizeof(line)) {
        fmt_pos(line + n, sizeof(line) - n, v->lat, v->lon);
        n = strlen(line);
    }
    if (u->kin && v->sog_kt >= 0.0f && n < sizeof(line)) {
        n += (size_t)snprintf(line + n, sizeof(line) - n, " %.1fkn", (double)v->sog_kt);
    }
    if (u->kin && v->cog_deg >= 0.0f && n < sizeof(line)) {
        n += (size_t)snprintf(line + n, sizeof(line) - n, " %.0fdeg", (double)v->cog_deg);
    }
    msglog_add(MSG_AIS, "%s", line);
}

/* ---------------- message decode ---------------- */

static void get_pos(const uint8_t *d, int nb, int lon_at, upd_t *u)
{
    const int32_t lon = gets_(d, nb, lon_at, 28);
    const int32_t lat = gets_(d, nb, lon_at + 28, 27);
    if (lon >= -180 * 600000 && lon <= 180 * 600000 && lat >= -90 * 600000 && lat <= 90 * 600000) {
        u->pos = true;
        u->lat = lat;
        u->lon = lon;
    }
}

static void decode_msg(ais_t *a, int ch, const uint8_t *d, int nbytes)
{
    const int nb = nbytes * 8;
    const unsigned type = getu(d, nb, 0, 6);
    const uint32_t mmsi = getu(d, nb, 8, 30);
    upd_t u;
    memset(&u, 0, sizeof(u));
    u.ship_type = -1;

    switch (type) {
    case 1:
    case 2:
    case 3:
        if (nb < 168) {
            return;
        }
        u.kin = true;
        u.sog10 = (int)getu(d, nb, 50, 10);
        get_pos(d, nb, 61, &u);
        u.cog10 = (int)getu(d, nb, 116, 12);
        u.hdg = (int)getu(d, nb, 128, 9);
        break;
    case 4:
        if (nb < 168) {
            return;
        }
        u.base = true;
        get_pos(d, nb, 79, &u);
        break;
    case 5:
        if (nb < 416) {
            return;
        }
        text6(d, nb, 70, 7, u.cs, sizeof(u.cs));
        text6(d, nb, 112, 20, u.name, sizeof(u.name));
        u.ship_type = (int)getu(d, nb, 232, 8);
        text6(d, nb, 302, 20, u.dest, sizeof(u.dest));
        break;
    case 18:
    case 19:
        if (nb < (type == 18 ? 168 : 312)) {
            return;
        }
        u.kin = true;
        u.sog10 = (int)getu(d, nb, 46, 10);
        get_pos(d, nb, 57, &u);
        u.cog10 = (int)getu(d, nb, 112, 12);
        u.hdg = (int)getu(d, nb, 124, 9);
        if (type == 19) {
            text6(d, nb, 143, 20, u.name, sizeof(u.name));
            u.ship_type = (int)getu(d, nb, 263, 8);
        }
        break;
    case 21:
        if (nb < 272) {
            return;
        }
        u.aton = true;
        text6(d, nb, 43, 20, u.name, sizeof(u.name)); /* name extension (272+) dropped: 20-char field */
        get_pos(d, nb, 164, &u);
        break;
    case 24: {
        const unsigned part = getu(d, nb, 38, 2);
        if (part == 0 && nb >= 160) {
            text6(d, nb, 40, 20, u.name, sizeof(u.name));
        } else if (part == 1 && nb >= 162) {
            u.ship_type = (int)getu(d, nb, 40, 8);
            text6(d, nb, 90, 7, u.cs, sizeof(u.cs));
        } else {
            return;
        }
        break;
    }
    default:
        return;
    }
    if (mmsi == 0) {
        return;
    }
    vessel_update(a, ch, type, mmsi, &u);
}

static void frame_candidate(ais_t *a, int c, const uint8_t *buf, int nbits, bool pre_ok)
{
    chan_t *ch = &a->ch[c];
    const int nbytes = nbits / 8;
    const bool good = (nbits & 7) == 0 && crc16_x25(buf, nbytes) == 0xF0B8;
    if (!good) {
        if (pre_ok && !ch->err_pending && ch->t48 - ch->last_good_t48 > ERR_HOLD) {
            ch->err_pending = true;
            ch->err_t48 = ch->t48;
        }
        return;
    }
    ch->err_pending = false;
    ch->last_good_t48 = ch->t48;

    /* dedupe across phases and channels */
    uint32_t hsh = 2166136261u;
    for (int i = 0; i < nbytes; i++) {
        hsh = (hsh ^ buf[i]) * 16777619u;
    }
    for (int i = 0; i < DEDUP_N; i++) {
        const dedup_t *e = &a->dd[i];
        if (e->used && e->hash == hsh && e->len == nbytes && a->now_ms - e->t_ms < DEDUP_MS) {
            return;
        }
    }
    dedup_t *e = &a->dd[a->dd_pos];
    a->dd_pos = (a->dd_pos + 1) % DEDUP_N;
    e->hash = hsh;
    e->len = (uint16_t)nbytes;
    e->t_ms = a->now_ms;
    e->used = true;

    portENTER_CRITICAL(&a->mux);
    a->frames_ok++;
    portEXIT_CRITICAL(&a->mux);
    decode_msg(a, c, buf, nbytes - 2);
}

/* ---------------- DSP ---------------- */

static void demod_chan(ais_t *a, int c, const cf32_t *x, int n)
{
    chan_t *ch = &a->ch[c];
    cf32_t p = ch->prev;
    int ph = ch->phase;
    for (int i = 0; i < n; i++) {
        const float re = x[i].re * p.re + x[i].im * p.im;
        const float im = x[i].im * p.re - x[i].re * p.im;
        p = x[i];
        int q = (int)(fast_atan2f(im, re) * SOFT_SCALE);
        ch->post_sum += q - ch->post[ch->post_i];
        ch->post[ch->post_i] = q;
        if (++ch->post_i == POST_L) ch->post_i = 0;
        q = ch->post_sum / POST_L;
        q = q > SOFT_CLIP ? SOFT_CLIP : (q < -SOFT_CLIP ? -SOFT_CLIP : q);
        ch->t48++;
        bool pre_ok = false;
        hdlc_t *h = &ch->ph[ph];
        const int nb = hdlc_symbol(h, q, &pre_ok);
        if (nb) {
            frame_candidate(a, c, h->buf, nb, pre_ok);
        }
        if (++ph == NPH) {
            ph = 0;
        }
    }
    ch->prev = p;
    ch->phase = ph;
    if (ch->err_pending && ch->t48 - ch->err_t48 > ERR_HOLD) {
        ch->err_pending = false;
        portENTER_CRITICAL(&a->mux);
        a->crc_errors++;
        portEXIT_CRITICAL(&a->mux);
    }
}

static void reset_dsp(ais_t *a)
{
    for (int f = 0; f < 2; f++) {
        cfir_reset(&a->fr[f].s1);
    }
    for (int c = 0; c < 2; c++) {
        chan_t *ch = &a->ch[c];
        cfir_reset(&ch->s2);
        cfir_reset(&ch->s3);
        memset(ch->post, 0, sizeof(ch->post));
        ch->post_sum = 0;
        ch->post_i = 0;
        ch->prev.re = ch->prev.im = 0.0f;
        ch->phase = 0;
        ch->err_pending = false;
        ch->last_good_t48 = ch->t48 - 10 * ERR_HOLD;
        for (int k = 0; k < NPH; k++) {
            hdlc_reset(&ch->ph[k]);
        }
    }
    a->has_carry = false;
}

static void configure(ais_t *a, int32_t off_a, int32_t off_b)
{
    a->off_a = off_a;
    a->off_b = off_b;
    a->cfg_valid = true;
    const int64_t sep = (int64_t)off_b - off_a;
    a->shared = sep <= SHARED_MAX_SEP && sep >= -SHARED_MAX_SEP;
    if (a->shared) {
        const int32_t mid = (int32_t)(((int64_t)off_a + off_b) / 2);
        nco_init(&a->fr[0].nco, (float)mid, FS_IN);
        for (int c = 0; c < 2; c++) {
            a->ch[c].front = 0;
            a->ch[c].use_nco = true;
            nco_init(&a->ch[c].nco, (float)((c ? off_b : off_a) - mid), FS_MID);
        }
    } else {
        for (int c = 0; c < 2; c++) {
            nco_init(&a->fr[c].nco, (float)(c ? off_b : off_a), FS_IN);
            a->ch[c].front = c;
            a->ch[c].use_nco = false;
        }
    }
    reset_dsp(a);
}

static void run_chunk(ais_t *a, const uint8_t *iq, int n)
{
    int m[2] = {0, 0};
    const int nf = a->shared ? 1 : 2;
    for (int f = 0; f < nf; f++) {
        nco_mix_cu8(&a->fr[f].nco, iq, n, a->b960);
        m[f] = cfir_run(&a->fr[f].s1, a->b960, n, a->b192[f]);
    }
    for (int c = 0; c < 2; c++) {
        chan_t *ch = &a->ch[c];
        const cf32_t *src = a->b192[ch->front];
        const int m1 = m[ch->front];
        if (ch->use_nco) {
            nco_mix(&ch->nco, src, m1, a->t192);
            src = a->t192;
        }
        int n48 = cfir_run(&ch->s2, src, m1, a->b48);
        n48 = cfir_run(&ch->s3, a->b48, n48, a->c48);
        demod_chan(a, c, a->c48, n48);
    }
}

/* ---------------- API ---------------- */

ais_t *ais_create(void)
{
    ais_t *a = dsp_alloc(sizeof(*a));
    if (!a) {
        return NULL;
    }
    portMUX_INITIALIZE(&a->mux);
    bool ok = true;
    for (int f = 0; f < 2; f++) {
        ok &= cfir_init(&a->fr[f].s1, S1_TAPS, S1_CUT, FS_IN, D1, WIN_HAMMING, CHUNK);
    }
    for (int c = 0; c < 2; c++) {
        ok &= cfir_init(&a->ch[c].s2, S2_TAPS, S2_CUT, FS_MID, D2, WIN_HAMMING, MID_MAX);
        ok &= cfir_init(&a->ch[c].s3, S3_TAPS, S3_CUT, FS_MID / D2, 1, WIN_HAMMING, OUT_MAX);
    }
    a->b960 = dsp_alloc(sizeof(cf32_t) * CHUNK);
    a->b192[0] = dsp_alloc(sizeof(cf32_t) * MID_MAX);
    a->b192[1] = dsp_alloc(sizeof(cf32_t) * MID_MAX);
    a->t192 = dsp_alloc(sizeof(cf32_t) * MID_MAX);
    a->b48 = dsp_alloc(sizeof(cf32_t) * OUT_MAX);
    a->c48 = dsp_alloc(sizeof(cf32_t) * OUT_MAX);
    a->vt = dsp_alloc(sizeof(vrec_t) * AIS_MAX_VESSELS);
    if (!ok || !a->b960 || !a->b192[0] || !a->b192[1] || !a->t192 || !a->b48 || !a->c48 || !a->vt) {
        ais_destroy(a);
        return NULL;
    }
    configure(a, 175000, 225000);
    a->cfg_valid = false;
    return a;
}

void ais_destroy(ais_t *a)
{
    if (!a) {
        return;
    }
    for (int f = 0; f < 2; f++) {
        cfir_free(&a->fr[f].s1);
    }
    for (int c = 0; c < 2; c++) {
        cfir_free(&a->ch[c].s2);
        cfir_free(&a->ch[c].s3);
    }
    free(a->b960);
    free(a->b192[0]);
    free(a->b192[1]);
    free(a->t192);
    free(a->b48);
    free(a->c48);
    free(a->vt);
    free(a);
}

void ais_reset(ais_t *a)
{
    if (!a) {
        return;
    }
    reset_dsp(a);
    a->cfg_valid = false;
    memset(a->dd, 0, sizeof(a->dd));
    a->dd_pos = 0;
    for (int i = 0; i < AIS_MAX_VESSELS; i++) {
        portENTER_CRITICAL(&a->mux);
        a->vt[i].used = false;
        portEXIT_CRITICAL(&a->mux);
    }
    portENTER_CRITICAL(&a->mux);
    a->frames_ok = 0;
    a->crc_errors = 0;
    portEXIT_CRITICAL(&a->mux);
}

void ais_process(ais_t *a, const uint8_t *iq, size_t bytes, int32_t off_a_hz, int32_t off_b_hz, uint32_t now_ms)
{
    if (!a || !iq || !bytes) {
        return;
    }
    a->now_ms = now_ms;
    if (!a->cfg_valid || off_a_hz != a->off_a || off_b_hz != a->off_b) {
        configure(a, off_a_hz, off_b_hz);
    }
    if (a->has_carry) {
        const uint8_t pair[2] = {a->carry, iq[0]};
        run_chunk(a, pair, 1);
        iq++;
        bytes--;
        a->has_carry = false;
    }
    size_t n = bytes / 2;
    while (n) {
        const int c = n > CHUNK ? CHUNK : (int)n;
        run_chunk(a, iq, c);
        iq += 2 * c;
        n -= (size_t)c;
    }
    if (bytes & 1) {
        a->carry = iq[0];
        a->has_carry = true;
    }
}

size_t ais_get_vessels(ais_t *a, ais_vessel_t *out, size_t max, uint32_t now_ms)
{
    if (!a || !out || !max) {
        return 0;
    }
    size_t n = 0;
    for (int i = 0; i < AIS_MAX_VESSELS; i++) {
        vrec_t r;
        portENTER_CRITICAL(&a->mux);
        r = a->vt[i];
        portEXIT_CRITICAL(&a->mux);
        if (!r.used || (int32_t)(now_ms - r.v.last_seen_ms) > (int32_t)STALE_MS) {
            continue;
        }
        /* insertion into out[], most recent first, keeping at most max */
        size_t k = n;
        while (k > 0 && (int32_t)(r.v.last_seen_ms - out[k - 1].last_seen_ms) > 0) {
            k--;
        }
        if (k >= max) {
            continue;
        }
        const size_t last = n < max ? n : max - 1;
        memmove(&out[k + 1], &out[k], sizeof(out[0]) * (last - k));
        out[k] = r.v;
        if (n < max) {
            n++;
        }
    }
    return n;
}

void ais_get_stats(ais_t *a, uint32_t *frames_ok, uint32_t *crc_errors)
{
    uint32_t f = 0, e = 0;
    if (a) {
        portENTER_CRITICAL(&a->mux);
        f = a->frames_ok;
        e = a->crc_errors;
        portEXIT_CRITICAL(&a->mux);
    }
    if (frames_ok) {
        *frames_ok = f;
    }
    if (crc_errors) {
        *crc_errors = e;
    }
}
