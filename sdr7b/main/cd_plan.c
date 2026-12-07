/*
 * Audio CD play logic (no I/O). See cd_plan.h.
 *
 * The SHA-1, the disc ID and the de-emphasis coefficients follow esp32_usb_cd_player (discid.c, player.c) by
 * Andre Bernet, released as "Unlicense OR CC0-1.0".
 */
#include "cd_plan.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

/* ------------------------------------------------------------------ disc */

int cd_first_audio(const cd_disc_t *d)
{
    for (int i = 0; i < d->count; i++) {
        if (d->t[i].audio) {
            return i;
        }
    }
    return -1;
}

int cd_audio_count(const cd_disc_t *d)
{
    int n = 0;
    for (int i = 0; i < d->count; i++) {
        n += d->t[i].audio;
    }
    return n;
}

int cd_track_at(const cd_disc_t *d, uint32_t lba)
{
    for (int i = d->count - 1; i >= 0; i--) {
        if (lba >= d->t[i].lba) {
            return lba < d->t[i].end_lba ? i : -1;
        }
    }
    return -1;
}

uint32_t cd_track_len(const cd_disc_t *d, int idx)
{
    if (idx < 0 || idx >= d->count || d->t[idx].end_lba <= d->t[idx].lba) {
        return 0;
    }
    return d->t[idx].end_lba - d->t[idx].lba;
}

uint32_t cd_audio_sectors(const cd_disc_t *d)
{
    uint32_t n = 0;
    for (int i = 0; i < d->count; i++) {
        if (d->t[i].audio) {
            n += cd_track_len(d, i);
        }
    }
    return n;
}

int cd_track_by_number(const cd_disc_t *d, int number)
{
    for (int i = 0; i < d->count; i++) {
        if (d->t[i].number == number) {
            return i;
        }
    }
    return -1;
}

const char *cd_repeat_name(cd_repeat_t r)
{
    static const char *n[CD_REPEAT_COUNT] = {"off", "all", "one"};
    return (unsigned)r < CD_REPEAT_COUNT ? n[r] : "?";
}

/* ------------------------------------------------------------------ order */

static uint32_t rng_next(uint32_t *s)
{
    /* xorshift32 */
    uint32_t x = *s ? *s : 0x9E3779B9u;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *s = x;
    return x;
}

void cd_order_init(cd_order_t *o, const cd_disc_t *d, bool shuffle, cd_repeat_t repeat, uint32_t seed, int current)
{
    memset(o, 0, sizeof(*o));
    o->shuffle = shuffle;
    o->repeat = repeat;
    o->rng = seed ? seed : 1;
    for (int i = 0; i < d->count && o->n < CD_MAX_TRACKS; i++) {
        if (d->t[i].audio && cd_track_len(d, i) > 0) {
            o->order[o->n++] = (uint8_t)i;
        }
    }
    if (!shuffle || o->n < 2) {
        return;
    }
    for (int i = o->n - 1; i > 0; i--) { /* Fisher-Yates */
        const int j = (int)(rng_next(&o->rng) % (uint32_t)(i + 1));
        const uint8_t t = o->order[i];
        o->order[i] = o->order[j];
        o->order[j] = t;
    }
    for (int i = 0; i < o->n; i++) { /* the playing track goes first */
        if (o->order[i] == current) {
            const uint8_t t = o->order[0];
            o->order[0] = o->order[i];
            o->order[i] = t;
            break;
        }
    }
}

static int order_pos(const cd_order_t *o, int idx)
{
    for (int i = 0; i < o->n; i++) {
        if (o->order[i] == idx) {
            return i;
        }
    }
    return -1;
}

int cd_order_next(const cd_order_t *o, int idx, bool user)
{
    if (o->n == 0) {
        return -1;
    }
    const int p = order_pos(o, idx);
    if (p < 0) {
        /* not an audio track of the order (a data track): the first audio track after it in disc order */
        for (int i = 0; i < o->n; i++) {
            if (o->order[i] > idx) {
                return o->shuffle ? o->order[0] : o->order[i];
            }
        }
        return o->repeat == CD_REPEAT_ALL || user ? o->order[0] : -1;
    }
    if (!user && o->repeat == CD_REPEAT_ONE) {
        return idx;
    }
    if (p + 1 < o->n) {
        return o->order[p + 1];
    }
    return o->repeat != CD_REPEAT_OFF || user ? o->order[0] : -1;
}

int cd_order_prev(const cd_order_t *o, int idx)
{
    if (o->n == 0) {
        return -1;
    }
    const int p = order_pos(o, idx);
    if (p <= 0) {
        return p == 0 && o->repeat == CD_REPEAT_ALL ? o->order[o->n - 1] : o->order[0];
    }
    return o->order[p - 1];
}

/* ------------------------------------------------------------------ segments */

void cd_segs_reset(cd_segs_t *q)
{
    q->n = 0;
}

bool cd_segs_push(cd_segs_t *q, int idx, uint32_t lba, uint64_t at, uint64_t played)
{
    if (q->n == CD_SEGS) {
        /* drop the oldest entry if the next one has started playing (so the oldest is over) */
        if (q->s[1].at > played) {
            return false;
        }
        memmove(&q->s[0], &q->s[1], sizeof(q->s[0]) * (CD_SEGS - 1));
        q->n--;
    }
    q->s[q->n].idx = idx;
    q->s[q->n].lba = lba;
    q->s[q->n].at = at;
    q->n++;
    return true;
}

bool cd_segs_locate(const cd_segs_t *q, uint64_t played, int *idx, uint32_t *lba)
{
    if (q->n == 0) {
        return false;
    }
    int k = 0;
    for (int i = q->n - 1; i >= 0; i--) {
        if (q->s[i].at <= played) {
            k = i;
            break;
        }
    }
    const cd_seg_t *s = &q->s[k];
    const uint64_t in = played > s->at ? played - s->at : 0;
    *idx = s->idx;
    *lba = s->lba + (uint32_t)(in / CD_FRAMES_PER_SECTOR);
    return true;
}

/* ------------------------------------------------------------------ de-emphasis */

#define DEEMPH_B0 0.460405558f
#define DEEMPH_B1 -0.089248819f
#define DEEMPH_A1 -0.628843262f

void cd_deemph_reset(cd_deemph_t *s)
{
    memset(s, 0, sizeof(*s));
}

void cd_deemph_run(cd_deemph_t *s, int16_t *lr, size_t frames)
{
    for (size_t i = 0; i < frames; i++) {
        for (int ch = 0; ch < 2; ch++) {
            const float x = lr[2 * i + ch];
            const float y = DEEMPH_B0 * x + DEEMPH_B1 * s->x1[ch] - DEEMPH_A1 * s->y1[ch];
            s->x1[ch] = x;
            s->y1[ch] = y;
            lr[2 * i + ch] = (int16_t)(y > 32767.0f ? 32767 : y < -32768.0f ? -32768 : lrintf(y));
        }
    }
}

float cd_deemph_gain_db(float f_hz)
{
    const double w = 2.0 * M_PI * f_hz / CD_RATE;
    /* H(e^jw) = (b0 + b1 e^-jw) / (1 + a1 e^-jw) */
    const double nr = DEEMPH_B0 + DEEMPH_B1 * cos(w), ni = -DEEMPH_B1 * sin(w);
    const double dr = 1.0 + DEEMPH_A1 * cos(w), di = -DEEMPH_A1 * sin(w);
    return (float)(10.0 * log10((nr * nr + ni * ni) / (dr * dr + di * di)));
}

/* ------------------------------------------------------------------ disc ID (SHA-1, FIPS 180-1) */

typedef struct {
    uint32_t h[5];
    uint64_t len;
    uint8_t buf[64];
    size_t fill;
} sha1_t;

#define ROL(x, n) (((x) << (n)) | ((x) >> (32 - (n))))

static void sha1_block(sha1_t *c, const uint8_t *p)
{
    uint32_t w[80];
    for (int i = 0; i < 16; i++) {
        w[i] = (uint32_t)p[4 * i] << 24 | (uint32_t)p[4 * i + 1] << 16 | (uint32_t)p[4 * i + 2] << 8 | p[4 * i + 3];
    }
    for (int i = 16; i < 80; i++) {
        w[i] = ROL(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 1);
    }
    uint32_t a = c->h[0], b = c->h[1], cc = c->h[2], d = c->h[3], e = c->h[4];
    for (int i = 0; i < 80; i++) {
        uint32_t f, k;
        if (i < 20) {
            f = (b & cc) | (~b & d);
            k = 0x5A827999;
        } else if (i < 40) {
            f = b ^ cc ^ d;
            k = 0x6ED9EBA1;
        } else if (i < 60) {
            f = (b & cc) | (b & d) | (cc & d);
            k = 0x8F1BBCDC;
        } else {
            f = b ^ cc ^ d;
            k = 0xCA62C1D6;
        }
        const uint32_t t = ROL(a, 5) + f + e + k + w[i];
        e = d;
        d = cc;
        cc = ROL(b, 30);
        b = a;
        a = t;
    }
    c->h[0] += a;
    c->h[1] += b;
    c->h[2] += cc;
    c->h[3] += d;
    c->h[4] += e;
}

static void sha1_init(sha1_t *c)
{
    static const uint32_t init[5] = {0x67452301, 0xEFCDAB89, 0x98BADCFE, 0x10325476, 0xC3D2E1F0};
    memcpy(c->h, init, sizeof(init));
    c->len = 0;
    c->fill = 0;
}

static void sha1_update(sha1_t *c, const void *data, size_t n)
{
    const uint8_t *p = data;
    c->len += n;
    while (n--) {
        c->buf[c->fill++] = *p++;
        if (c->fill == 64) {
            sha1_block(c, c->buf);
            c->fill = 0;
        }
    }
}

static void sha1_final(sha1_t *c, uint8_t out[20])
{
    const uint64_t bits = c->len * 8;
    uint8_t pad = 0x80;
    sha1_update(c, &pad, 1);
    pad = 0;
    while (c->fill != 56) {
        sha1_update(c, &pad, 1);
    }
    for (int i = 7; i >= 0; i--) {
        const uint8_t b = (uint8_t)(bits >> (8 * i));
        sha1_update(c, &b, 1);
    }
    for (int i = 0; i < 20; i++) {
        out[i] = (uint8_t)(c->h[i / 4] >> (24 - 8 * (i % 4)));
    }
}

static void sha1_hex(sha1_t *c, uint32_t v, int digits)
{
    char s[9];
    snprintf(s, sizeof(s), "%0*lX", digits, (unsigned long)v);
    sha1_update(c, s, (size_t)digits);
}

int cd_discid(const cd_disc_t *d, char id[CD_DISCID_LEN + 1], char *toc_str, size_t toc_cap)
{
    enum { PREGAP = 150 };
    int n = d->count;
    uint32_t leadout = d->leadout;
    while (n > 1 && !d->t[n - 1].audio) { /* Enhanced CD: the data session is not part of the ID */
        leadout = d->t[n - 1].lba - CD_SESSION_GAP;
        n--;
    }
    if (n < 1 || (n == 1 && !d->t[0].audio)) {
        id[0] = 0;
        return 0;
    }
    const int first = d->t[0].number, last = d->t[n - 1].number;
    sha1_t c;
    sha1_init(&c);
    sha1_hex(&c, (uint32_t)first, 2);
    sha1_hex(&c, (uint32_t)last, 2);
    sha1_hex(&c, leadout + PREGAP, 8);
    for (int t = 1; t <= 99; t++) {
        uint32_t off = 0;
        for (int i = 0; i < n; i++) {
            if (d->t[i].number == t) {
                off = d->t[i].lba + PREGAP;
            }
        }
        sha1_hex(&c, off, 8);
    }
    uint8_t digest[21] = {0};
    sha1_final(&c, digest);
    /* base64 with '+' -> '.', '/' -> '_', '=' -> '-' (20 bytes: 27 characters and one pad) */
    static const char alphabet[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789._";
    int o = 0;
    for (int i = 0; i < 21; i += 3) {
        const uint32_t v = (uint32_t)digest[i] << 16 | (uint32_t)digest[i + 1] << 8 | digest[i + 2];
        id[o++] = alphabet[(v >> 18) & 63];
        id[o++] = alphabet[(v >> 12) & 63];
        id[o++] = alphabet[(v >> 6) & 63];
        id[o++] = alphabet[v & 63];
    }
    id[CD_DISCID_LEN - 1] = '-';
    id[CD_DISCID_LEN] = 0;
    if (toc_str && toc_cap) {
        int len = snprintf(toc_str, toc_cap, "%d+%d+%lu", first, last, (unsigned long)(leadout + PREGAP));
        for (int i = 0; i < n && len > 0 && (size_t)len < toc_cap; i++) {
            len += snprintf(toc_str + len, toc_cap - (size_t)len, "+%lu", (unsigned long)(d->t[i].lba + PREGAP));
        }
    }
    return n;
}

void cd_fmt_time(char *b, size_t cap, uint32_t s)
{
    snprintf(b, cap, "%u:%02u", (unsigned)(s / 60), (unsigned)(s % 60));
}
