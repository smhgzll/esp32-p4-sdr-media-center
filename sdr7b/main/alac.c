#include "alac.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ------------------------------------------------------------------ bit reader (MSB first, bounds-checked) */

typedef struct {
    const uint8_t *p;
    size_t bits; /* total */
    size_t pos;
    bool over;
} br_t;

static uint32_t peek32(const br_t *b)
{
    /* 32 bits from pos, zero past the end */
    const size_t byte = b->pos >> 3;
    const size_t nbytes = (b->bits + 7) >> 3;
    uint64_t v = 0;
    for (int i = 0; i < 5; i++) {
        v = (v << 8) | (byte + (size_t)i < nbytes ? b->p[byte + (size_t)i] : 0);
    }
    return (uint32_t)(v >> (8 - (b->pos & 7)));
}

static uint32_t getbits(br_t *b, int n)
{
    if (n == 0) {
        return 0;
    }
    if (b->pos + (size_t)n > b->bits) {
        b->over = true;
        b->pos = b->bits;
        return 0;
    }
    const uint32_t w = peek32(b);
    const uint32_t v = n == 32 ? w : w >> (32 - n);
    b->pos += (size_t)n;
    return v;
}

static int32_t getsbits(br_t *b, int n)
{
    const uint32_t v = getbits(b, n);
    if (n == 0 || n >= 32) {
        return (int32_t)v;
    }
    const uint32_t m = 1u << (n - 1);
    return (int32_t)((v ^ m) - m);
}

static void skip(br_t *b, int n)
{
    if (b->pos + (size_t)n > b->bits) {
        b->over = true;
        b->pos = b->bits;
    } else {
        b->pos += (size_t)n;
    }
}

static size_t left(const br_t *b)
{
    return b->bits - b->pos;
}

/* number of leading 1 bits (0..9), consuming the terminating 0 if fewer than 9 */
static unsigned unary_0_9(br_t *b)
{
    unsigned n = 0;
    while (n < 9) {
        if (b->pos >= b->bits) {
            b->over = true;
            return n;
        }
        const unsigned bit = (b->p[b->pos >> 3] >> (7 - (b->pos & 7))) & 1u;
        b->pos++;
        if (!bit) {
            return n;
        }
        n++;
    }
    return n; /* 9: escape (no terminator) */
}

static int ilog2(uint32_t v)
{
    return v ? 31 - __builtin_clz(v) : 0;
}

static int32_t sign_extend(int32_t v, int bits)
{
    const int s = 32 - bits;
    return (int32_t)((uint32_t)v << s) >> s;
}

static int sign_only(int v)
{
    return v > 0 ? 1 : v < 0 ? -1 : 0;
}

/* ------------------------------------------------------------------ config */

bool alac_config_from_fmtp(alac_config_t *c, const char *fmtp)
{
    unsigned v[12];
    int n = sscanf(fmtp, "%u %u %u %u %u %u %u %u %u %u %u %u", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5], &v[6],
                   &v[7], &v[8], &v[9], &v[10], &v[11]);
    const unsigned *f = v;
    if (n == 12) {
        f = v + 1; /* skip the payload type */
    } else if (n != 11) {
        return false;
    }
    memset(c, 0, sizeof(*c));
    c->frame_length = f[0];
    c->bit_depth = (uint8_t)f[2];
    c->pb = (uint8_t)f[3];
    c->mb = (uint8_t)f[4];
    c->kb = (uint8_t)f[5];
    c->channels = (uint8_t)f[6];
    c->max_run = (uint16_t)f[7];
    c->sample_rate = f[10];
    return true;
}

bool alac_config_from_cookie(alac_config_t *c, const uint8_t *k, size_t len)
{
    if (len < 24) {
        return false;
    }
    memset(c, 0, sizeof(*c));
    c->frame_length = (uint32_t)k[0] << 24 | (uint32_t)k[1] << 16 | (uint32_t)k[2] << 8 | k[3];
    c->bit_depth = k[5];
    c->pb = k[6];
    c->mb = k[7];
    c->kb = k[8];
    c->channels = k[9];
    c->max_run = (uint16_t)(k[10] << 8 | k[11]);
    c->sample_rate = (uint32_t)k[20] << 24 | (uint32_t)k[21] << 16 | (uint32_t)k[22] << 8 | k[23];
    return true;
}

bool alac_init(alac_t *a, const alac_config_t *c)
{
    if (c->frame_length == 0 || c->frame_length > ALAC_MAX_FRAME || c->bit_depth != 16 || c->channels < 1 ||
        c->channels > 2 || c->kb > 31) { /* kb 0: an encoder that only writes uncompressed frames */
        return false;
    }
    a->cfg = *c;
    return true;
}

/* ------------------------------------------------------------------ entropy decoding */

static uint32_t decode_scalar(br_t *b, int k, int bps)
{
    uint32_t x = unary_0_9(b);
    if (x > 8) {
        return getbits(b, bps); /* escape: the value itself */
    }
    if (k != 1) {
        const uint32_t extra = peek32(b) >> (32 - k); /* 2 <= k <= 31 */
        x = (x << k) - x; /* x * (2^k - 1) */
        if (extra > 1) {
            x += extra - 1;
            skip(b, k);
        } else {
            skip(b, k - 1);
        }
    }
    return x;
}

static bool rice_decompress(alac_t *a, br_t *b, int32_t *out, int n, int bps, unsigned history_mult)
{
    unsigned history = a->cfg.mb;
    unsigned sign_mod = 0;
    const int limit = a->cfg.kb;
    for (int i = 0; i < n; i++) {
        if (left(b) == 0) {
            return false;
        }
        int k = ilog2((history >> 9) + 3);
        if (k > limit) {
            k = limit;
        }
        uint32_t x = decode_scalar(b, k, bps);
        x += sign_mod;
        sign_mod = 0;
        out[i] = (int32_t)(x >> 1) ^ -(int32_t)(x & 1);
        if (x > 0xFFFF) {
            history = 0xFFFF;
        } else {
            history += x * history_mult - ((history * history_mult) >> 9);
        }
        /* runs of zeros */
        if (history < 128 && i + 1 < n) {
            k = 7 - ilog2(history) + (int)((history + 16) >> 6);
            if (k > limit) {
                k = limit;
            }
            uint32_t block = decode_scalar(b, k, 16);
            if (block > 0) {
                if ((int)block >= n - i) {
                    block = (uint32_t)(n - i - 1);
                }
                memset(&out[i + 1], 0, block * sizeof(int32_t));
                i += (int)block;
            }
            if (block <= 0xFFFF) {
                sign_mod = 1;
            }
            history = 0;
        }
        if (b->over) {
            return false;
        }
    }
    return true;
}

/* adaptive FIR; coefs[j] belongs to the j-th oldest of the `order` previous samples */
static void lpc_predict(const int32_t *err, int32_t *out, int n, int bps, int16_t *coefs, int order, int quant)
{
    out[0] = err[0];
    if (n <= 1) {
        return;
    }
    if (order == 0) {
        memcpy(&out[1], &err[1], (size_t)(n - 1) * sizeof(int32_t));
        return;
    }
    if (order == 31) {
        for (int i = 1; i < n; i++) {
            out[i] = sign_extend(out[i - 1] + err[i], bps);
        }
        return;
    }
    int i;
    for (i = 1; i <= order && i < n; i++) {
        out[i] = sign_extend(out[i - 1] + err[i], bps);
    }
    for (; i < n; i++) {
        const int32_t *pred = &out[i - order];
        const int32_t d = out[i - order - 1];
        uint32_t acc = 0; /* 32-bit wrap-around, like the reference */
        for (int j = 0; j < order; j++) {
            acc += (uint32_t)((pred[j] - d) * coefs[j]);
        }
        int32_t val = (int32_t)(((int64_t)(int32_t)acc + ((int64_t)1 << (quant - 1))) >> quant);
        int32_t e = err[i];
        val += d + e;
        out[i] = sign_extend(val, bps);
        /* adapt the coefficients towards a smaller error */
        const int es = sign_only(e);
        if (es) {
            for (int j = 0; j < order && e * es > 0; j++) {
                int32_t v = d - pred[j];
                const int s = sign_only(v) * es;
                coefs[j] = (int16_t)(coefs[j] - s);
                v *= s;
                e -= (v >> quant) * (j + 1);
            }
        }
    }
}

/* ------------------------------------------------------------------ frame */

static int decode_element(alac_t *a, br_t *b, int channels, int16_t *pcm, int ch_base, int out_ch)
{
    skip(b, 4);  /* element instance tag */
    skip(b, 12); /* unused */
    const bool has_size = getbits(b, 1);
    const int extra_bits = (int)getbits(b, 2) << 3;
    const int sample_size = a->cfg.bit_depth;
    const int bps = sample_size - extra_bits + channels - 1;
    const bool compressed = !getbits(b, 1);
    uint32_t n = a->cfg.frame_length;
    if (has_size) {
        n = getbits(b, 32);
    }
    if (b->over || n == 0 || n > a->cfg.frame_length || bps < 1 || bps > 32) {
        return -1;
    }
    int shift = 0, weight = 0;
    if (compressed && a->cfg.kb == 0) {
        return -1; /* no rice parameters for compressed frames */
    }
    if (compressed) {
        int16_t coefs[2][32];
        int order[2], type[2], quant[2], mult[2];
        shift = (int)getbits(b, 8);
        weight = (int)getbits(b, 8);
        if (channels == 2 && weight && shift > 31) {
            return -1;
        }
        for (int ch = 0; ch < channels; ch++) {
            type[ch] = (int)getbits(b, 4);
            quant[ch] = (int)getbits(b, 4);
            mult[ch] = (int)getbits(b, 3);
            order[ch] = (int)getbits(b, 5);
            if (!quant[ch] || (uint32_t)order[ch] >= n) {
                return -1;
            }
            /* stored newest-first; kept oldest-first */
            for (int i = order[ch] - 1; i >= 0; i--) {
                coefs[ch][i] = (int16_t)getsbits(b, 16);
            }
        }
        if (extra_bits) {
            for (uint32_t i = 0; i < n; i++) {
                for (int ch = 0; ch < channels; ch++) {
                    a->extra[ch][i] = (uint16_t)getbits(b, extra_bits);
                }
            }
        }
        if (b->over) {
            return -1;
        }
        for (int ch = 0; ch < channels; ch++) {
            if (!rice_decompress(a, b, a->err[ch], (int)n, bps, (unsigned)(mult[ch] * a->cfg.pb / 4))) {
                return -1;
            }
            if (type[ch] == 15) {
                lpc_predict(a->err[ch], a->err[ch], (int)n, bps, NULL, 31, 0); /* first pass of type 15 */
            } else if (type[ch] != 0) {
                return -1;
            }
            lpc_predict(a->err[ch], a->out[ch], (int)n, bps, coefs[ch], order[ch], quant[ch]);
        }
    } else {
        for (uint32_t i = 0; i < n; i++) {
            for (int ch = 0; ch < channels; ch++) {
                a->out[ch][i] = getsbits(b, sample_size);
            }
        }
        if (b->over) {
            return -1;
        }
    }
    if (channels == 2 && compressed && weight) {
        for (uint32_t i = 0; i < n; i++) {
            int32_t l = a->out[0][i], r = a->out[1][i];
            l -= (int32_t)(((int64_t)r * weight) >> shift);
            r += l;
            a->out[0][i] = r;
            a->out[1][i] = l;
        }
    }
    if (compressed && extra_bits) {
        for (uint32_t i = 0; i < n; i++) {
            for (int ch = 0; ch < channels; ch++) {
                a->out[ch][i] = (a->out[ch][i] << extra_bits) | a->extra[ch][i];
            }
        }
    }
    for (uint32_t i = 0; i < n; i++) {
        for (int ch = 0; ch < channels && ch_base + ch < out_ch; ch++) {
            int32_t v = a->out[ch][i];
            v = v > 32767 ? 32767 : v < -32768 ? -32768 : v;
            pcm[i * (uint32_t)out_ch + (uint32_t)(ch_base + ch)] = (int16_t)v;
        }
    }
    return (int)n;
}

int alac_decode(alac_t *a, const uint8_t *in, size_t len, int16_t *pcm, size_t pcm_cap_frames)
{
    if (pcm_cap_frames < a->cfg.frame_length) {
        return -1;
    }
    br_t b = {.p = in, .bits = len * 8, .pos = 0, .over = false};
    int ch_base = 0, frames = -1;
    const int out_ch = a->cfg.channels;
    while (left(&b) >= 3) {
        const uint32_t el = getbits(&b, 3);
        if (el == 7) {
            break; /* end */
        }
        if (el != 0 && el != 1 && el != 3) {
            return -1; /* only SCE / CPE / LFE carry audio */
        }
        const int ch = el == 1 ? 2 : 1;
        if (ch_base + ch > out_ch) {
            return -1;
        }
        const int n = decode_element(a, &b, ch, pcm, ch_base, out_ch);
        if (n < 0 || (frames >= 0 && n != frames)) {
            return -1;
        }
        frames = n;
        ch_base += ch;
        if (ch_base >= out_ch) {
            break;
        }
    }
    if (frames > 0 && ch_base == 1 && out_ch == 2) {
        for (int i = 0; i < frames; i++) {
            pcm[2 * i + 1] = pcm[2 * i]; /* mono element in a stereo stream */
        }
    }
    return frames;
}
