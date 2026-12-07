/* PCM helpers of the music file player - see media_pcm.h. */
#include "media_pcm.h"

#include <math.h>
#include <string.h>

#include "media_tags.h"

static uint16_t le16(const uint8_t *p)
{
    return (uint16_t)(p[0] | p[1] << 8);
}

static uint32_t le32(const uint8_t *p)
{
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static uint16_t be16(const uint8_t *p)
{
    return (uint16_t)(p[0] << 8 | p[1]);
}

static uint32_t be32(const uint8_t *p)
{
    return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | (uint32_t)p[3];
}

static bool sane(const mp_pcm_info_t *o)
{
    return o->rate >= 4000 && o->rate <= 384000 && o->channels >= 1 && o->channels <= 8 &&
           (o->bits == 8 || o->bits == 16 || o->bits == 24 || o->bits == 32) &&
           (o->fmt == MP_FMT_INT || o->bits == 32) && o->block_align == o->channels * o->bits / 8;
}

/* ------------------------------------------------------------------ WAV */

static void riff_chunk(const uint8_t *body, uint32_t size, uint64_t off, mp_pcm_info_t *o, const char *id)
{
    if (!memcmp(id, "LIST", 4) && size >= 4 && !memcmp(body, "INFO", 4)) {
        o->info_off = off + 4;
        o->info_len = size - 4;
    } else if (!memcmp(id, "id3 ", 4) || !memcmp(id, "ID3 ", 4)) {
        o->id3_off = off;
        o->id3_len = size;
    }
}

bool mp_wav_parse(const uint8_t *p, size_t n, mp_pcm_info_t *o)
{
    memset(o, 0, sizeof(*o));
    if (n < 12 || memcmp(p, "RIFF", 4) || memcmp(p + 8, "WAVE", 4)) {
        return false;
    }
    bool fmt = false;
    size_t i = 12;
    while (i + 8 <= n) {
        const uint8_t *id = p + i;
        const uint32_t size = le32(p + i + 4);
        const size_t body = i + 8;
        if (!memcmp(id, "fmt ", 4)) {
            if (size < 16 || body + 16 > n) {
                return false;
            }
            const uint16_t tag = le16(p + body);
            o->channels = le16(p + body + 2);
            o->rate = le32(p + body + 4);
            o->block_align = le16(p + body + 12);
            o->bits = le16(p + body + 14);
            uint16_t sub = tag;
            if (tag == 0xFFFE) {
                if (size < 40 || body + 26 > n) {
                    return false;
                }
                sub = le16(p + body + 24); /* first two bytes of the sub-format GUID */
            }
            if (sub == 1) {
                o->fmt = MP_FMT_INT;
            } else if (sub == 3) {
                o->fmt = MP_FMT_FLOAT;
            } else {
                return false; /* ADPCM, A-law, mu-law, MP3-in-WAV ... */
            }
            o->unsigned8 = o->bits == 8;
            fmt = true;
        } else if (!memcmp(id, "data", 4)) {
            if (!fmt || !sane(o)) {
                return false;
            }
            o->data_off = body;
            o->data_len = (size == 0 || size == 0xFFFFFFFFu) ? UINT64_MAX : size; /* streamed: to the end */
            return true;
        } else if (body + size <= n) {
            riff_chunk(p + body, size, body, o, (const char *)id);
        }
        i = body + size + (size & 1);
    }
    return false;
}

void mp_wav_tail_parse(const uint8_t *p, size_t n, uint64_t base_off, mp_pcm_info_t *o)
{
    size_t i = 0;
    while (i + 8 <= n) {
        const uint32_t size = le32(p + i + 4);
        if (size > 0x7FFFFFFF) {
            return;
        }
        if (i + 8 + size <= n) {
            riff_chunk(p + i + 8, size, base_off + i + 8, o, (const char *)p + i);
        }
        i += 8 + size + (size & 1);
    }
}

static long lead_num(const char *s)
{
    long v = 0;
    while (*s == ' ') {
        s++;
    }
    for (int i = 0; s[i] >= '0' && s[i] <= '9' && i < 9; i++) {
        v = v * 10 + (s[i] - '0');
    }
    return v;
}

void mp_wav_info_tags(const uint8_t *p, size_t n, char *title, char *artist, char *album, size_t cap, int *track,
                      int *year)
{
    size_t i = 0;
    char tmp[16];
    while (i + 8 <= n) {
        const uint32_t size = le32(p + i + 4);
        const size_t body = i + 8;
        if (body + size > n) {
            return;
        }
        const uint8_t *id = p + i, *d = p + body;
        if (!memcmp(id, "INAM", 4) && !title[0]) {
            media_text_8bit(d, size, title, cap);
        } else if (!memcmp(id, "IART", 4) && !artist[0]) {
            media_text_8bit(d, size, artist, cap);
        } else if (!memcmp(id, "IPRD", 4) && !album[0]) {
            media_text_8bit(d, size, album, cap);
        } else if ((!memcmp(id, "ITRK", 4) || !memcmp(id, "IPRT", 4)) && !*track) {
            media_text_8bit(d, size, tmp, sizeof(tmp));
            *track = (int)lead_num(tmp);
        } else if (!memcmp(id, "ICRD", 4) && !*year) {
            media_text_8bit(d, size, tmp, sizeof(tmp));
            *year = (int)lead_num(tmp);
        }
        i = body + size + (size & 1);
    }
}

/* ------------------------------------------------------------------ AIFF */

static uint32_t ext80_rate(const uint8_t *e)
{
    const int expo = ((e[0] & 0x7F) << 8 | e[1]) - 16383;
    uint64_t mant = 0;
    for (int i = 0; i < 8; i++) {
        mant = mant << 8 | e[2 + i];
    }
    if (e[0] & 0x80 || expo < 0 || expo > 63) {
        return 0;
    }
    return (uint32_t)(mant >> (63 - expo));
}

bool mp_aiff_parse(const uint8_t *p, size_t n, mp_pcm_info_t *o)
{
    memset(o, 0, sizeof(*o));
    if (n < 12 || memcmp(p, "FORM", 4) || (memcmp(p + 8, "AIFF", 4) && memcmp(p + 8, "AIFC", 4))) {
        return false;
    }
    const bool aifc = !memcmp(p + 8, "AIFC", 4);
    bool comm = false;
    o->big_endian = true;
    size_t i = 12;
    while (i + 8 <= n) {
        const uint8_t *id = p + i;
        const uint32_t size = be32(p + i + 4);
        const size_t body = i + 8;
        if (!memcmp(id, "COMM", 4)) {
            if (size < 18 || body + 18 > n) {
                return false;
            }
            o->channels = be16(p + body);
            o->bits = (be16(p + body + 6) + 7) / 8 * 8;
            o->rate = ext80_rate(p + body + 8);
            o->fmt = MP_FMT_INT;
            if (aifc) {
                if (size < 22 || body + 22 > n) {
                    return false;
                }
                const uint8_t *c = p + body + 18;
                if (!memcmp(c, "sowt", 4)) {
                    o->big_endian = false;
                } else if (!memcmp(c, "fl32", 4) || !memcmp(c, "FL32", 4)) {
                    o->fmt = MP_FMT_FLOAT;
                } else if (memcmp(c, "NONE", 4) && memcmp(c, "twos", 4)) {
                    return false; /* ulaw, alaw, ima4, fl64 ... */
                }
            }
            o->block_align = o->channels * o->bits / 8;
            comm = true;
        } else if (!memcmp(id, "SSND", 4)) {
            if (!comm || !sane(o) || size < 8 || body + 8 > n) {
                return false;
            }
            const uint32_t offset = be32(p + body);
            o->data_off = body + 8 + offset;
            o->data_len = size >= 8 + offset ? size - 8 - offset : 0;
            return true;
        } else if (!memcmp(id, "ID3 ", 4) || !memcmp(id, "id3 ", 4)) {
            o->id3_off = body;
            o->id3_len = size;
        }
        i = body + size + (size & 1);
    }
    return false;
}

/* ------------------------------------------------------------------ samples */

static inline int16_t clip16(int32_t v)
{
    return (int16_t)(v > 32767 ? 32767 : v < -32768 ? -32768 : v);
}

static inline int16_t sample(const mp_pcm_info_t *f, const uint8_t *p)
{
    const bool be = f->big_endian;
    switch (f->bits) {
    case 8:
        return (int16_t)(f->unsigned8 ? (p[0] - 128) * 256 : (int8_t)p[0] * 256);
    case 16:
        return (int16_t)(be ? be16(p) : le16(p));
    case 24: {
        const int32_t v = be ? (int32_t)((uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8) >> 8
                             : (int32_t)((uint32_t)p[2] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[0] << 8) >> 8;
        return clip16((v + 128) >> 8);
    }
    default: { /* 32 */
        const uint32_t u = be ? be32(p) : le32(p);
        if (f->fmt == MP_FMT_FLOAT) {
            float x;
            memcpy(&x, &u, 4);
            if (!(x == x)) {
                return 0; /* NaN */
            }
            const float s = x * 32768.0f;
            return clip16((int32_t)lrintf(s > 40000.0f ? 40000.0f : s < -40000.0f ? -40000.0f : s));
        }
        return clip16(((int32_t)u + 32768) >> 16);
    }
    }
}

void mp_to_s16_stereo(const mp_pcm_info_t *f, const uint8_t *in, uint32_t frames, int16_t *out)
{
    const int bps = f->bits / 8;
    const int r = f->channels > 1 ? bps : 0; /* mono: both from channel 0 */
    for (uint32_t i = 0; i < frames; i++) {
        const uint8_t *p = in + (size_t)i * (size_t)f->block_align;
        out[2 * i] = sample(f, p);
        out[2 * i + 1] = sample(f, p + r);
    }
}

/* ------------------------------------------------------------------ 2:1 decimator */

static float s_hb[MP_HB_TAPS];
static int s_hb_nz[MP_HB_TAPS]; /* indices of the non-zero taps */
static int s_hb_n;

static double bessel_i0(double x)
{
    double s = 1.0, t = 1.0;
    for (int k = 1; k < 40; k++) {
        t *= (x / (2.0 * k)) * (x / (2.0 * k));
        s += t;
        if (t < 1e-12 * s) {
            break;
        }
    }
    return s;
}

static void hb_design(void)
{
    if (s_hb_n) {
        return;
    }
    const int m = (MP_HB_TAPS - 1) / 2;
    const double beta = 7.857; /* ~80 dB */
    double sum = 0.0;
    double h[MP_HB_TAPS];
    for (int i = 0; i < MP_HB_TAPS; i++) {
        const int k = i - m;
        const double s = k == 0 ? 0.5 : (k % 2 == 0 ? 0.0 : sin(M_PI * k / 2.0) / (M_PI * k));
        const double r = (double)k / m;
        h[i] = s * bessel_i0(beta * sqrt(1.0 - r * r)) / bessel_i0(beta);
        sum += h[i];
    }
    int n = 0;
    for (int i = 0; i < MP_HB_TAPS; i++) {
        s_hb[i] = (float)(h[i] / sum);
        if (h[i] != 0.0) {
            s_hb_nz[n++] = i;
        }
    }
    s_hb_n = n;
}

void mp_decim2_reset(mp_decim2_t *d)
{
    hb_design();
    memset(d, 0, sizeof(*d));
}

uint32_t mp_decim2_run(mp_decim2_t *d, const int16_t *in, uint32_t frames, int16_t *out)
{
    uint32_t o = 0;
    for (uint32_t i = 0; i < frames; i++) {
        const float l = in[2 * i], r = in[2 * i + 1];
        d->hist[0][d->w] = d->hist[0][d->w + MP_HB_TAPS] = l;
        d->hist[1][d->w] = d->hist[1][d->w + MP_HB_TAPS] = r;
        d->w = d->w + 1 == MP_HB_TAPS ? 0 : d->w + 1;
        if (d->phase == 0) {
            const float *hl = &d->hist[0][d->w], *hr = &d->hist[1][d->w];
            float yl = 0.0f, yr = 0.0f;
            for (int j = 0; j < s_hb_n; j++) {
                const int k = s_hb_nz[j];
                yl += s_hb[k] * hl[k];
                yr += s_hb[k] * hr[k];
            }
            out[2 * o] = clip16((int32_t)lrintf(yl));
            out[2 * o + 1] = clip16((int32_t)lrintf(yr));
            o++;
        }
        d->phase ^= 1;
    }
    return o;
}

/* ------------------------------------------------------------------ MP3 */

bool mp_mp3_header(const uint8_t *p, uint32_t *rate, uint32_t *spf, uint32_t *frame_bytes, int *channels,
                   uint32_t *kbps)
{
    static const uint16_t br_v1[3][16] = {
        {0, 32, 64, 96, 128, 160, 192, 224, 256, 288, 320, 352, 384, 416, 448, 0}, /* layer I */
        {0, 32, 48, 56, 64, 80, 96, 112, 128, 160, 192, 224, 256, 320, 384, 0},    /* layer II */
        {0, 32, 40, 48, 56, 64, 80, 96, 112, 128, 160, 192, 224, 256, 320, 0},     /* layer III */
    };
    static const uint16_t br_v2[3][16] = {
        {0, 32, 48, 56, 64, 80, 96, 112, 128, 144, 160, 176, 192, 224, 256, 0},
        {0, 8, 16, 24, 32, 40, 48, 56, 64, 80, 96, 112, 128, 144, 160, 0},
        {0, 8, 16, 24, 32, 40, 48, 56, 64, 80, 96, 112, 128, 144, 160, 0},
    };
    static const uint32_t rates[3] = {44100, 48000, 32000};
    if (p[0] != 0xFF || (p[1] & 0xE0) != 0xE0) {
        return false;
    }
    const int ver = (p[1] >> 3) & 3;   /* 3 = MPEG-1, 2 = MPEG-2, 0 = MPEG-2.5 */
    const int layer = (p[1] >> 1) & 3; /* 3 = I, 2 = II, 1 = III */
    const int bri = p[2] >> 4, sri = (p[2] >> 2) & 3, pad = (p[2] >> 1) & 1;
    if (ver == 1 || layer == 0 || bri == 0 || bri == 15 || sri == 3) {
        return false; /* reserved, or free format */
    }
    const int li = 3 - layer; /* 0 = I, 1 = II, 2 = III */
    const uint32_t br = ver == 3 ? br_v1[li][bri] : br_v2[li][bri];
    const uint32_t sr = rates[sri] >> (ver == 3 ? 0 : ver == 2 ? 1 : 2);
    uint32_t s, bytes;
    if (li == 0) {
        s = 384;
        bytes = (12u * br * 1000u / sr + (uint32_t)pad) * 4u;
    } else {
        s = (li == 2 && ver != 3) ? 576 : 1152;
        bytes = s / 8u * br * 1000u / sr + (uint32_t)pad;
    }
    if (rate) {
        *rate = sr;
    }
    if (spf) {
        *spf = s;
    }
    if (frame_bytes) {
        *frame_bytes = bytes;
    }
    if (channels) {
        *channels = (p[3] >> 6) == 3 ? 1 : 2;
    }
    if (kbps) {
        *kbps = br;
    }
    return true;
}

bool mp_mp3_xing(const uint8_t *p, size_t n, mp_mp3_info_t *x)
{
    memset(x, 0, sizeof(*x));
    uint32_t rate, spf, fb;
    int ch;
    if (n < 4 || !mp_mp3_header(p, &rate, &spf, &fb, &ch, NULL)) {
        return false;
    }
    x->rate = rate;
    x->samples_per_frame = spf;
    const bool v1 = ((p[1] >> 3) & 3) == 3;
    const size_t side = v1 ? (ch == 1 ? 17 : 32) : (ch == 1 ? 9 : 17);
    const size_t xo = 4 + side;
    if (xo + 8 <= n && (!memcmp(p + xo, "Xing", 4) || !memcmp(p + xo, "Info", 4))) {
        const uint32_t flags = be32(p + xo + 4);
        size_t k = xo + 8;
        x->xing = true;
        if (flags & 1) {
            if (k + 4 > n) {
                return true;
            }
            x->frames = be32(p + k);
            k += 4;
        }
        if (flags & 2) {
            if (k + 4 > n) {
                return true;
            }
            x->bytes = be32(p + k);
            k += 4;
        }
        if (flags & 4) {
            if (k + 100 > n) {
                return true;
            }
            memcpy(x->toc_v, p + k, 100);
            x->toc = true;
            for (int i = 1; i < 100; i++) {
                if (x->toc_v[i] < x->toc_v[i - 1]) {
                    x->toc = false; /* not monotonic: ignore */
                }
            }
            k += 100;
        }
        if (flags & 8) {
            k += 4;
        }
        /* LAME / Lavc tag: 9 bytes of version, then 12 bits of encoder delay and 12 of padding at +21 */
        if (k + 24 <= n && (!memcmp(p + k, "LAME", 4) || !memcmp(p + k, "Lavc", 4) || !memcmp(p + k, "Lavf", 4) ||
                            !memcmp(p + k, "L3.9", 4))) {
            const uint8_t *d = p + k + 21;
            x->enc_delay = (uint16_t)(d[0] << 4 | d[1] >> 4);
            x->enc_padding = (uint16_t)((d[1] & 0x0F) << 8 | d[2]);
            if (x->enc_delay > 4096 || x->enc_padding > 4096) {
                x->enc_delay = x->enc_padding = 0;
            }
        }
        return true;
    }
    const size_t vo = 4 + 32;
    if (vo + 18 <= n && !memcmp(p + vo, "VBRI", 4)) {
        x->xing = true;
        x->bytes = be32(p + vo + 10);
        x->frames = be32(p + vo + 14);
        return true;
    }
    return false;
}

uint64_t mp_mp3_seek_offset(const mp_mp3_info_t *x, uint64_t audio_bytes, double frac)
{
    if (frac <= 0.0) {
        return 0;
    }
    if (frac >= 1.0) {
        frac = 0.999;
    }
    const uint64_t total = x->bytes ? x->bytes : audio_bytes;
    if (x->toc) {
        const double pct = frac * 100.0;
        const int a = (int)pct;
        const double fa = x->toc_v[a];
        const double fb = a < 99 ? x->toc_v[a + 1] : 256.0;
        const double fx = fa + (fb - fa) * (pct - a);
        return (uint64_t)(fx / 256.0 * (double)total);
    }
    return (uint64_t)(frac * (double)total);
}

bool mp_adts_header(const uint8_t *p, uint32_t *rate, int *channels, uint32_t *frame_bytes)
{
    static const uint32_t rates[13] = {96000, 88200, 64000, 48000, 44100, 32000, 24000,
                                       22050, 16000, 12000, 11025, 8000,  7350};
    if (p[0] != 0xFF || (p[1] & 0xF6) != 0xF0) {
        return false;
    }
    const int sfi = (p[2] >> 2) & 0x0F;
    const int ch = ((p[2] & 1) << 2) | (p[3] >> 6);
    const uint32_t len = ((uint32_t)(p[3] & 3) << 11) | ((uint32_t)p[4] << 3) | (p[5] >> 5);
    if (sfi >= 13 || len < 7) {
        return false;
    }
    if (rate) {
        *rate = rates[sfi];
    }
    if (channels) {
        *channels = ch;
    }
    if (frame_bytes) {
        *frame_bytes = len;
    }
    return true;
}
