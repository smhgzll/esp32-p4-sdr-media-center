/*
 * Host tool for main/dabplus.c.
 *
 *   dec  <frames.bin> <frame_len> <out.aac> [--loas out.loas] [--wav out.wav] [--asc1024]
 *        Feeds a file of concatenated logical frames (frame_len = bitrate*3
 *        bytes) to dabplus_process() and writes the AUs as ADTS (AAC-LC
 *        profile, core sample rate, core channel config: a decoder applies
 *        implicit SBR/PS). Note: ADTS cannot signal DAB+'s 960-sample frames
 *        (frameLengthFlag), so real DAB+ audio needs --loas, which writes
 *        LOAS/LATM carrying the full AudioSpecificConfig from dabplus_info_t.
 *        --wav decodes the AUs with faad2 (libfaad.so.2, loaded with dlopen)
 *        configured with the ASC - the reference path for real DAB+ audio
 *        (960-sample frames with SBR/PS; ffmpeg's native decoder lacks
 *        960+SBR). --asc1024 clears frameLengthFlag in the ASC used for
 *        LOAS/faad2 (for 1024-sample test AUs).
 *        Prints stats and the DLS.
 *
 *   pack <in.adts> <bitrate> <dac> <sbr> <chm> <ps> <out.bin> [--junk N]
 *        [--dls "text"] [--errors N] [--seed S]
 *        Builds a DAB+ sub-channel stream (logical frames) from an ADTS file:
 *        num_aus AUs per superframe (2/3/4/6 per dac/sbr), each prefixed with
 *        a DSE carrying PAD (DLS as UTF-8 if given), N junk frames first,
 *        N random byte errors per RS codeword (<= 5 correctable).
 *
 *   cc -O2 -Wall -Wextra -I stubs -I ../../main dabplus_tool.c ../../main/dabplus.c \
 *      ../../main/dsp_util.c stubs/msglog_stub.c -lm -o dabplus_tool
 */
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <dlfcn.h>
#include "dabplus.h"
#include "dabplus_enc.h"
#include "msglog.h"

/* ------------------------------------------------------------ dec */

typedef struct {
    FILE *adts, *loas;
    bool asc1024;
    unsigned long aus;
    /* faad2 via dlopen (no headers needed) */
    FILE *wav;
    void *faad;
    uint32_t wav_rate, wav_ch;
    unsigned long wav_samples, faad_err;
    uint32_t cfg_seq;
} dec_ctx_t;

typedef struct { /* leading fields of faad2's NeAACDecFrameInfo (stable ABI) */
    unsigned long bytesconsumed, samples;
    unsigned char channels, error;
    unsigned long samplerate;
    unsigned char rest[256];
} faad_info_t;
static void *(*p_open)(void);
static void (*p_close)(void *);
static char (*p_init2)(void *, unsigned char *, unsigned long, unsigned long *, unsigned char *);
static void *(*p_decode)(void *, faad_info_t *, unsigned char *, unsigned long);

static void wav_header(FILE *f, uint32_t rate, uint32_t ch, uint32_t bytes)
{
    uint8_t h[44];
    const uint32_t v[] = {36 + bytes, 16, rate, rate * ch * 2, bytes};
    memcpy(h, "RIFF", 4);
    memcpy(h + 8, "WAVEfmt ", 8);
    memcpy(h + 36, "data", 4);
    for (int i = 0; i < 4; i++) {
        h[4 + i] = (uint8_t)(v[0] >> (8 * i));
        h[16 + i] = (uint8_t)(v[1] >> (8 * i));
        h[24 + i] = (uint8_t)(v[2] >> (8 * i));
        h[28 + i] = (uint8_t)(v[3] >> (8 * i));
        h[40 + i] = (uint8_t)(v[4] >> (8 * i));
    }
    h[20] = 1; h[21] = 0;                       /* PCM */
    h[22] = (uint8_t)ch; h[23] = 0;
    h[32] = (uint8_t)(ch * 2); h[33] = 0;       /* block align */
    h[34] = 16; h[35] = 0;
    fseek(f, 0, SEEK_SET);
    fwrite(h, 1, 44, f);
    fseek(f, 0, SEEK_END);
}

static void faad_au(dec_ctx_t *c, const uint8_t *au, size_t len, const dabplus_info_t *in)
{
    if (!c->faad || c->cfg_seq != in->config_seq) {
        if (c->faad) p_close(c->faad);
        c->faad = p_open();
        uint8_t asc[8];
        memcpy(asc, in->asc, sizeof(asc));
        if (c->asc1024) asc[1] &= (uint8_t)~0x04;
        unsigned long rate = 0;
        unsigned char ch = 0;
        if (p_init2(c->faad, asc, (unsigned long)in->asc_len, &rate, &ch) < 0) {
            fprintf(stderr, "faad2: init failed\n");
            p_close(c->faad);
            c->faad = NULL;
            return;
        }
        c->cfg_seq = in->config_seq;
    }
    static uint8_t buf[8192];
    memcpy(buf, au, len);
    faad_info_t fi;
    memset(&fi, 0, sizeof(fi));
    const int16_t *pcm = p_decode(c->faad, &fi, buf, (unsigned long)len);
    if (fi.error || !pcm) {
        c->faad_err++;
        return;
    }
    if (fi.samples == 0) return;
    if (!c->wav_rate) {
        c->wav_rate = (uint32_t)fi.samplerate;
        c->wav_ch = fi.channels;
        wav_header(c->wav, c->wav_rate, c->wav_ch, 0);
    }
    if (fi.channels == c->wav_ch && fi.samplerate == c->wav_rate) {
        fwrite(pcm, 2, fi.samples, c->wav);
        c->wav_samples += fi.samples;
    }
}

static uint8_t sr_index(uint32_t r)
{
    static const uint32_t t[] = {96000, 88200, 64000, 48000, 44100, 32000, 24000, 22050, 16000, 12000, 11025, 8000};
    for (unsigned i = 0; i < sizeof(t) / sizeof(t[0]); i++)
        if (t[i] == r) return (uint8_t)i;
    return 15;
}

typedef struct {
    uint8_t *p;
    size_t bit;
} bw_t;

static void bw_put(bw_t *w, uint32_t v, int n)
{
    for (int i = n - 1; i >= 0; i--) {
        if ((v >> i) & 1) w->p[w->bit >> 3] |= (uint8_t)(0x80 >> (w->bit & 7));
        w->bit++;
    }
}

static void write_loas(dec_ctx_t *c, const uint8_t *au, size_t len, const dabplus_info_t *in)
{
    static uint8_t buf[8192];
    memset(buf, 0, sizeof(buf));
    bw_t w = {buf + 3, 0};
    bw_put(&w, 0, 1); /* useSameStreamMux = 0: config in every frame */
    /* audioMuxVersion 1: the ASC is preceded by its bit length, so decoders
     * also consume the trailing explicit SBR/PS sync extensions */
    bw_put(&w, 1, 1);    /* audioMuxVersion */
    bw_put(&w, 0, 1);    /* audioMuxVersionA */
    bw_put(&w, 0, 2);    /* taraBufferFullness = LatmGetValue: 1 byte */
    bw_put(&w, 0xFF, 8);
    bw_put(&w, 1, 1);    /* allStreamsSameTimeFraming */
    bw_put(&w, 0, 6);    /* numSubFrames */
    bw_put(&w, 0, 4);    /* numProgram */
    bw_put(&w, 0, 3);    /* numLayer */
    const int asc_bits = in->asc_len == 2 ? 16 : in->asc_len == 5 ? 37 : 49;
    bw_put(&w, 0, 2);    /* ascLen = LatmGetValue: 1 byte */
    bw_put(&w, (uint32_t)asc_bits, 8);
    for (int i = 0; i < asc_bits; i++) {
        uint8_t b = in->asc[i / 8];
        if (i / 8 == 1 && c->asc1024) b &= (uint8_t)~0x04;
        bw_put(&w, (b >> (7 - i % 8)) & 1, 1);
    }
    bw_put(&w, 0, 3);    /* frameLengthType 0 */
    bw_put(&w, 0xFF, 8); /* latmBufferFullness */
    bw_put(&w, 0, 1);    /* otherDataPresent */
    bw_put(&w, 0, 1);    /* crcCheckPresent */
    size_t l = len;
    while (l >= 255) {
        bw_put(&w, 255, 8);
        l -= 255;
    }
    bw_put(&w, (uint32_t)l, 8);
    for (size_t i = 0; i < len; i++) bw_put(&w, au[i], 8);
    const size_t n = (w.bit + 7) / 8;
    buf[0] = 0x56; /* 0x2B7 << 5 | length */
    buf[1] = (uint8_t)(0xE0 | (n >> 8));
    buf[2] = (uint8_t)n;
    fwrite(buf, 1, n + 3, c->loas);
}

static void on_au(void *ctx, const uint8_t *au, size_t len, const dabplus_info_t *in)
{
    dec_ctx_t *c = ctx;
    c->aus++;
    const uint8_t sfi = sr_index(in->core_sample_rate);
    const uint8_t ch = (in->asc[1] >> 3) & 0x0F;
    const size_t fl = len + 7;
    if (fl < 8192) {
        const uint8_t h[7] = {0xFF, 0xF1, (uint8_t)((1 << 6) | (sfi << 2) | (ch >> 2)),
                              (uint8_t)(((ch & 3) << 6) | (fl >> 11)), (uint8_t)(fl >> 3),
                              (uint8_t)(((fl & 7) << 5) | 0x1F), 0xFC};
        fwrite(h, 1, 7, c->adts);
        fwrite(au, 1, len, c->adts);
    }
    if (c->loas && len < 8000) write_loas(c, au, len, in);
    if (c->wav && len <= 8192) faad_au(c, au, len, in);
}

static int cmd_dec(int argc, char **argv)
{
    if (argc < 5) return 2;
    const size_t flen = (size_t)atoi(argv[3]);
    FILE *f = fopen(argv[2], "rb");
    dec_ctx_t c = {0};
    c.adts = fopen(argv[4], "wb");
    for (int i = 5; i < argc; i++) {
        if (!strcmp(argv[i], "--loas") && i + 1 < argc) c.loas = fopen(argv[++i], "wb");
        else if (!strcmp(argv[i], "--asc1024")) c.asc1024 = true;
        else if (!strcmp(argv[i], "--wav") && i + 1 < argc) c.wav = fopen(argv[++i], "wb");
    }
    if (c.wav) {
        void *lib = dlopen("libfaad.so.2", RTLD_NOW);
        if (!lib) {
            fprintf(stderr, "--wav needs libfaad.so.2 (faad2)\n");
            return 1;
        }
        *(void **)&p_open = dlsym(lib, "NeAACDecOpen");
        *(void **)&p_close = dlsym(lib, "NeAACDecClose");
        *(void **)&p_init2 = dlsym(lib, "NeAACDecInit2");
        *(void **)&p_decode = dlsym(lib, "NeAACDecDecode");
        if (!p_open || !p_close || !p_init2 || !p_decode) {
            fprintf(stderr, "faad2 symbols missing\n");
            return 1;
        }
    }
    if (!f || !c.adts || flen == 0 || flen > 1152) {
        fprintf(stderr, "bad args/files\n");
        return 1;
    }
    dabplus_t *d = dabplus_create(on_au, &c);
    uint8_t fr[1152];
    unsigned long frames = 0;
    while (fread(fr, 1, flen, f) == flen) {
        dabplus_process(d, fr, flen);
        frames++;
    }
    dabplus_info_t in;
    dabplus_get_info(d, &in);
    if (c.wav && !c.wav_rate) wav_header(c.wav, 48000, 2, 0);
    printf("frames %lu (%.1f s), bitrate %u kbit/s, sync %d\n", frames, frames * 0.024, in.bitrate, in.sync);
    printf("superframes ok %u, firecode fail %u, RS corrected %u bytes, RS uncorrectable %u codewords\n",
           in.superframes_ok, in.firecode_fail, in.rs_corrected, in.rs_uncorrectable);
    printf("AUs ok %u, AU CRC fail %u\n", in.au_ok, in.au_crc_fail);
    if (in.asc_len) {
        printf("audio: %u AUs/sf, dac %s, sbr %d, ps %d, stereo %d, mps %u, core %u Hz, out %u Hz, ASC", in.num_aus,
               in.dac_rate ? "48k" : "32k", in.sbr, in.ps, in.stereo, in.mpeg_surround, in.core_sample_rate,
               in.output_sample_rate);
        for (size_t i = 0; i < in.asc_len; i++) printf(" %02X", in.asc[i]);
        printf("\n");
    }
    printf("DLS: \"%s\"\n", in.dls);
    dabplus_destroy(d);
    fclose(f);
    fclose(c.adts);
    if (c.loas) fclose(c.loas);
    if (c.wav) {
        if (c.wav_rate) wav_header(c.wav, c.wav_rate, c.wav_ch, (uint32_t)(c.wav_samples * 2));
        printf("faad2: %lu samples, %u Hz, %u ch, %lu decode errors\n", c.wav_samples / (c.wav_ch ? c.wav_ch : 1),
               c.wav_rate, c.wav_ch, c.faad_err);
        fclose(c.wav);
        if (c.faad) p_close(c.faad);
    }
    return 0;
}

/* ------------------------------------------------------------ pack */

static uint32_t g_seed = 1;
static uint32_t rnd(void)
{
    g_seed ^= g_seed << 13;
    g_seed ^= g_seed >> 17;
    g_seed ^= g_seed << 5;
    return g_seed;
}

static int cmd_pack(int argc, char **argv)
{
    if (argc < 9) return 2;
    const int bitrate = atoi(argv[3]), dac = atoi(argv[4]), sbr = atoi(argv[5]), chm = atoi(argv[6]),
              ps = atoi(argv[7]);
    int junk = 0, errors = 0;
    const char *dls = NULL;
    for (int i = 9; i < argc; i++) {
        if (!strcmp(argv[i], "--junk") && i + 1 < argc) junk = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--errors") && i + 1 < argc) errors = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--dls") && i + 1 < argc) dls = argv[++i];
        else if (!strcmp(argv[i], "--seed") && i + 1 < argc) g_seed = (uint32_t)atoi(argv[++i]) | 1;
    }
    FILE *f = fopen(argv[2], "rb");
    FILE *o = fopen(argv[8], "wb");
    if (!f || !o || bitrate % 8 || bitrate < 8 || bitrate > 296) {
        fprintf(stderr, "bad args/files\n");
        return 1;
    }
    fseek(f, 0, SEEK_END);
    const long fsz = ftell(f);
    fseek(f, 0, SEEK_SET);
    uint8_t *in = malloc((size_t)fsz);
    if (fread(in, 1, (size_t)fsz, f) != (size_t)fsz) return 1;
    fclose(f);

    enc_rs_t rs;
    enc_rs_init(&rs);
    static enc_pad_t pad;
    const int s = bitrate / 8, flen = bitrate * 3;
    const int num = dac ? (sbr ? 3 : 6) : (sbr ? 2 : 4);
    for (int i = 0; i < junk * flen; i++) fputc((int)(rnd() & 0xFF), o);

    static uint8_t aub[6][8192], sf[5 * 1152];
    const uint8_t *aus[6];
    size_t lens[6];
    long pos = 0;
    int k = 0, nsf = 0, overflow = 0;
    while (pos + 7 <= fsz) {
        const uint8_t *h = in + pos;
        if (h[0] != 0xFF || (h[1] & 0xF0) != 0xF0) {
            fprintf(stderr, "ADTS sync lost at %ld\n", pos);
            break;
        }
        const size_t fl = (size_t)(((h[3] & 3) << 11) | (h[4] << 3) | (h[5] >> 5));
        const size_t hl = (h[1] & 1) ? 7 : 9;
        if (pos + (long)fl > fsz || fl <= hl) break;
        if (dls && pad.qn == 0) enc_pad_queue_dls(&pad, (const uint8_t *)dls, strlen(dls), 15, false);
        size_t n = enc_pad_dse(&pad, aub[k]);
        memcpy(aub[k] + n, h + hl, fl - hl);
        lens[k] = n + fl - hl;
        aus[k] = aub[k];
        pos += (long)fl;
        if (++k == num) {
            k = 0;
            /* fill the superframe exactly (as a real encoder does): padding
             * DSE(s) after the PAD DSE of the last AU, not trailing bytes */
            const size_t start0 = num == 2 ? 5 : num == 3 ? 6 : num == 4 ? 8 : 11;
            size_t used = start0;
            for (int i = 0; i < num; i++) used += lens[i] + 2;
            if (used + 2 <= (size_t)(110 * s)) {
                size_t rem = (size_t)(110 * s) - used;
                uint8_t *a = aub[num - 1];
                const size_t pl = a[1] == 255 ? 3u + 255u + a[2] : 2u + a[1];
                uint8_t fill[1200];
                size_t fn = 0;
                while (rem > 0 && fn + rem <= sizeof(fill)) {
                    size_t c = rem <= 256 ? rem : (rem - 256 == 1 ? 255 : 256); /* bytes in this DSE */
                    fill[fn++] = 0x82;                                          /* DSE, tag 1 */
                    fill[fn++] = (uint8_t)(c - 2);
                    memset(fill + fn, 0, c - 2);
                    fn += c - 2;
                    rem -= c;
                }
                if (rem == 0 && lens[num - 1] + fn <= sizeof(aub[0])) {
                    memmove(a + pl + fn, a + pl, lens[num - 1] - pl);
                    memcpy(a + pl, fill, fn);
                    lens[num - 1] += fn;
                }
            }
            if (!enc_superframe(&rs, sf, s, dac, sbr, chm, ps, 0, aus, lens)) {
                overflow++;
                continue;
            }
            for (int cw = 0; cw < s; cw++) {
                int used[120] = {0};
                for (int e = 0; e < errors && e < 120; e++) {
                    int kk;
                    do kk = (int)(rnd() % 120); while (used[kk]);
                    used[kk] = 1;
                    sf[cw + kk * s] ^= (uint8_t)(1 + rnd() % 255);
                }
            }
            fwrite(sf, 1, (size_t)(5 * flen), o);
            nsf++;
        }
    }
    fclose(o);
    free(in);
    printf("packed %d superframes (%d dropped: AUs too big for %d kbit/s), frame_len %d\n", nsf, overflow, bitrate,
           flen);
    return 0;
}

int main(int argc, char **argv)
{
    int r = 2;
    if (argc > 1 && !strcmp(argv[1], "dec")) r = cmd_dec(argc, argv);
    else if (argc > 1 && !strcmp(argv[1], "pack")) r = cmd_pack(argc, argv);
    if (r == 2) {
        fprintf(stderr, "usage:\n  %s dec <frames.bin> <frame_len> <out.aac> [--loas out.loas] [--wav out.wav] [--asc1024]\n"
                        "  %s pack <in.adts> <bitrate> <dac> <sbr> <chm> <ps> <out.bin> [--junk N] [--dls text] "
                        "[--errors N] [--seed S]\n", argv[0], argv[0]);
    }
    return r;
}
