/*
 * Host tests of the PCM helpers of the music file player (main/media_pcm.c): WAV / AIFF / AIFC headers and INFO
 * tags, sample conversion, the 2:1 half-band decimator (frequency response), MP3 frame headers, the Xing / LAME
 * header and its seek table, ADTS headers.
 *
 * cc -O2 -Wall -I ../../main test_media_pcm.c ../../main/media_pcm.c ../../main/media_tags.c -lm
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "media_pcm.h"

static int g_fail, g_pass;

#define CHECK(cond, ...)                                                                                     \
    do {                                                                                                     \
        if (cond) {                                                                                          \
            g_pass++;                                                                                        \
        } else {                                                                                             \
            g_fail++;                                                                                        \
            printf("  FAIL %s:%d: ", __FILE__, __LINE__);                                                    \
            printf(__VA_ARGS__);                                                                             \
            printf("\n");                                                                                    \
        }                                                                                                    \
    } while (0)

static uint8_t b[4096];
static size_t n;

static void put(const void *p, size_t k)
{
    memcpy(b + n, p, k);
    n += k;
}
static void le16(unsigned v)
{
    uint8_t x[2] = {(uint8_t)v, (uint8_t)(v >> 8)};
    put(x, 2);
}
static void le32(uint32_t v)
{
    uint8_t x[4] = {(uint8_t)v, (uint8_t)(v >> 8), (uint8_t)(v >> 16), (uint8_t)(v >> 24)};
    put(x, 4);
}
static void be16(unsigned v)
{
    uint8_t x[2] = {(uint8_t)(v >> 8), (uint8_t)v};
    put(x, 2);
}
static void be32(uint32_t v)
{
    uint8_t x[4] = {(uint8_t)(v >> 24), (uint8_t)(v >> 16), (uint8_t)(v >> 8), (uint8_t)v};
    put(x, 4);
}

static void test_wav(void)
{
    mp_pcm_info_t f;
    /* 16-bit stereo 44.1 kHz with LIST/INFO before "data" (odd INFO text length: padding byte) */
    n = 0;
    put("RIFF", 4);
    le32(0);
    put("WAVE", 4);
    put("fmt ", 4);
    le32(16);
    le16(1);
    le16(2);
    le32(44100);
    le32(44100 * 4);
    le16(4);
    le16(16);
    put("LIST", 4);
    const size_t list_size_at = n;
    le32(0);
    put("INFO", 4);
    put("INAM", 4);
    le32(5);
    put("Song\0\0", 6); /* 5 + pad */
    put("IART", 4);
    le32(7);
    put("K\xf6nig\0\0", 8); /* Latin-1 */
    put("ITRK", 4);
    le32(3);
    put("12\0\0", 4);
    const uint32_t list_size = (uint32_t)(n - list_size_at - 4);
    memcpy(b + list_size_at, (uint8_t[]){(uint8_t)list_size, (uint8_t)(list_size >> 8), 0, 0}, 4);
    put("data", 4);
    le32(8);
    const size_t data_at = n;
    le16(0x1234);
    le16(0x8000);
    le16(0xFFFF);
    le16(0x7FFF);
    CHECK(mp_wav_parse(b, n, &f), "wav16");
    CHECK(f.rate == 44100 && f.channels == 2 && f.bits == 16 && f.fmt == MP_FMT_INT && !f.big_endian, "wav16 fmt");
    CHECK(f.data_off == data_at && f.data_len == 8, "data %llu %llu", (unsigned long long)f.data_off,
          (unsigned long long)f.data_len);
    CHECK(f.info_off && f.info_len == list_size - 4, "info chunk %llu %u", (unsigned long long)f.info_off,
          f.info_len);
    char t[32] = "", a[32] = "", al[32] = "";
    int tr = 0, yr = 0;
    mp_wav_info_tags(b + f.info_off, f.info_len, t, a, al, sizeof(t), &tr, &yr);
    CHECK(!strcmp(t, "Song") && !strcmp(a, "K\xc3\xb6nig") && tr == 12, "info tags '%s' '%s' %d", t, a, tr);
    int16_t o[8];
    mp_to_s16_stereo(&f, b + f.data_off, 2, o);
    CHECK(o[0] == 0x1234 && o[1] == -32768 && o[2] == -1 && o[3] == 32767, "s16 samples");

    /* EXTENSIBLE 24-bit mono */
    n = 0;
    put("RIFF", 4);
    le32(0);
    put("WAVE", 4);
    put("fmt ", 4);
    le32(40);
    le16(0xFFFE);
    le16(1);
    le32(96000);
    le32(96000 * 3);
    le16(3);
    le16(24);
    le16(22);
    le16(24);
    le32(4);
    le16(1); /* KSDATAFORMAT_SUBTYPE_PCM */
    put("\x00\x00\x00\x00\x10\x00\x80\x00\x00\xAA\x00\x38\x9B\x71", 14);
    put("data", 4);
    le32(0xFFFFFFFF);
    put("\xFF\xFF\x7F", 3); /* +max */
    put("\x00\x00\x80", 3); /* -max */
    put("\x80\x00\x00", 3); /* +128 -> rounds to +1 */
    CHECK(mp_wav_parse(b, n, &f) && f.bits == 24 && f.channels == 1 && f.rate == 96000, "extensible");
    CHECK(f.data_len == UINT64_MAX, "streamed length");
    mp_to_s16_stereo(&f, b + f.data_off, 3, o);
    CHECK(o[0] == 32767 && o[1] == 32767 && o[2] == -32768 && o[3] == -32768 && o[4] == 1 && o[5] == 1,
          "24 bit mono %d %d %d", o[0], o[2], o[4]);

    /* float 32 */
    n = 0;
    put("RIFF", 4);
    le32(0);
    put("WAVE", 4);
    put("fmt ", 4);
    le32(18);
    le16(3);
    le16(2);
    le32(48000);
    le32(48000 * 8);
    le16(8);
    le16(32);
    le16(0);
    put("data", 4);
    le32(16);
    const float fv[4] = {0.5f, -1.0f, 2.0f, -0.25f};
    put(fv, 16); /* the host is little-endian */
    CHECK(mp_wav_parse(b, n, &f) && f.fmt == MP_FMT_FLOAT && f.bits == 32, "float");
    mp_to_s16_stereo(&f, b + f.data_off, 2, o);
    CHECK(o[0] == 16384 && o[1] == -32768 && o[2] == 32767 && o[3] == -8192, "float samples %d %d %d %d", o[0], o[1],
          o[2], o[3]);

    /* 8-bit unsigned */
    mp_pcm_info_t u8 = {.rate = 8000, .channels = 1, .bits = 8, .unsigned8 = true, .block_align = 1};
    const uint8_t s8[3] = {128, 255, 0};
    mp_to_s16_stereo(&u8, s8, 3, o);
    CHECK(o[0] == 0 && o[2] == 127 * 256 && o[4] == -32768, "8 bit");

    /* rejected: ADPCM, no data chunk, not RIFF */
    n = 0;
    put("RIFF", 4);
    le32(0);
    put("WAVE", 4);
    put("fmt ", 4);
    le32(16);
    le16(2);
    le16(2);
    le32(44100);
    le32(0);
    le16(4);
    le16(4);
    put("data", 4);
    le32(4);
    CHECK(!mp_wav_parse(b, n, &f), "adpcm rejected");
    CHECK(!mp_wav_parse((const uint8_t *)"RIFX....WAVE", 12, &f), "not riff");

    /* chunks after the data */
    n = 0;
    put("LIST", 4);
    le32(4 + 8 + 4);
    put("INFO", 4);
    put("IPRD", 4);
    le32(4);
    put("Alb\0", 4);
    put("id3 ", 4);
    le32(10);
    put("ID3\x03\0\0\0\0\0\0", 10);
    memset(&f, 0, sizeof(f));
    mp_wav_tail_parse(b, n, 1000, &f);
    CHECK(f.info_off == 1012 && f.info_len == 12 && f.id3_off == 1000 + 24 + 8 && f.id3_len == 10,
          "tail %llu %u %llu", (unsigned long long)f.info_off, f.info_len, (unsigned long long)f.id3_off);
}

static void test_aiff(void)
{
    mp_pcm_info_t f;
    n = 0;
    put("FORM", 4);
    be32(0);
    put("AIFF", 4);
    put("COMM", 4);
    be32(18);
    be16(2);
    be32(1);
    be16(16);
    put("\x40\x0E\xAC\x44\x00\x00\x00\x00\x00\x00", 10); /* 44100 */
    put("SSND", 4);
    be32(8 + 4);
    be32(0);
    be32(0);
    be16(0x1234);
    be16(0xFFFE);
    CHECK(mp_aiff_parse(b, n, &f), "aiff");
    CHECK(f.rate == 44100 && f.channels == 2 && f.bits == 16 && f.big_endian && f.data_len == 4, "aiff fmt %u",
          f.rate);
    int16_t o[2];
    mp_to_s16_stereo(&f, b + f.data_off, 1, o);
    CHECK(o[0] == 0x1234 && o[1] == -2, "aiff samples");

    /* AIFC sowt 48 kHz with an SSND offset */
    n = 0;
    put("FORM", 4);
    be32(0);
    put("AIFC", 4);
    put("FVER", 4);
    be32(4);
    be32(0xA2805140);
    put("COMM", 4);
    be32(24);
    be16(1);
    be32(1);
    be16(16);
    put("\x40\x0E\xBB\x80\x00\x00\x00\x00\x00\x00", 10); /* 48000 */
    put("sowt", 4);
    put("\0\0", 2);
    put("SSND", 4);
    be32(8 + 4 + 2);
    be32(4);
    be32(0);
    put("\0\0\0\0", 4);
    put("\x34\x12", 2);
    CHECK(mp_aiff_parse(b, n, &f) && f.rate == 48000 && !f.big_endian && f.channels == 1, "aifc sowt %u", f.rate);
    mp_to_s16_stereo(&f, b + f.data_off, 1, o);
    CHECK(o[0] == 0x1234 && o[1] == 0x1234 && f.data_len == 2, "sowt sample");

    b[n - 30] = 'u'; /* "sowt" -> "uowt": unknown compression */
    n = 0;
    put("FORM", 4);
    be32(0);
    put("AIFC", 4);
    put("COMM", 4);
    be32(24);
    be16(1);
    be32(1);
    be16(8);
    put("\x40\x0E\xBB\x80\x00\x00\x00\x00\x00\x00", 10);
    put("ulaw", 4);
    put("\0\0", 2);
    CHECK(!mp_aiff_parse(b, n, &f), "ulaw rejected");
}

static double tone_gain(double f_in, double fs)
{
    static int16_t in[2 * 8192], out[2 * 4096];
    for (int i = 0; i < 8192; i++) {
        const int16_t v = (int16_t)lrint(16000.0 * sin(2.0 * M_PI * f_in / fs * i));
        in[2 * i] = v;
        in[2 * i + 1] = (int16_t)-v;
    }
    mp_decim2_t d;
    mp_decim2_reset(&d);
    const uint32_t k = mp_decim2_run(&d, in, 8192, out);
    double e = 0.0;
    for (uint32_t i = 1024; i < k; i++) {
        e += (double)out[2 * i] * out[2 * i];
    }
    const double rms = sqrt(e / (k - 1024));
    return 20.0 * log10(rms / (16000.0 / sqrt(2.0)) + 1e-9);
}

static int16_t *out_dummy(void)
{
    static int16_t o[64];
    return o;
}

static void test_decim(void)
{
    static int16_t in[2 * 1000];
    for (int i = 0; i < 1000; i++) {
        in[2 * i] = 10000;
        in[2 * i + 1] = -10000;
    }
    mp_decim2_t d;
    mp_decim2_reset(&d);
    const uint32_t k = mp_decim2_run(&d, in, 1000, in); /* in place */
    CHECK(k == 500, "frames %u", k);
    CHECK(abs(in[2 * 400] - 10000) <= 2 && abs(in[2 * 400 + 1] + 10000) <= 2, "dc gain %d", in[2 * 400]);
    const double g1 = tone_gain(1000, 96000), g20 = tone_gain(20000, 96000), g19 = tone_gain(19000, 88200);
    const double s30 = tone_gain(30000, 96000), s27 = tone_gain(27000, 88200), s40 = tone_gain(40000, 96000);
    printf("  decimator: 1k %.2f dB, 20k@96k %.2f dB, 19k@88.2k %.2f dB, 30k@96k %.1f dB, 27k@88.2k %.1f dB, "
           "40k@96k %.1f dB\n",
           g1, g20, g19, s30, s27, s40);
    CHECK(fabs(g1) < 0.05 && fabs(g20) < 0.3 && fabs(g19) < 0.3, "pass band");
    CHECK(s30 < -70.0 && s27 < -60.0 && s40 < -70.0, "stop band");
    /* odd lengths keep the phase across calls */
    mp_decim2_reset(&d);
    uint32_t total = 0;
    for (int i = 0; i < 10; i++) {
        total += mp_decim2_run(&d, in, 7, out_dummy());
    }
    CHECK(total == 35, "phase across calls %u", total);
}

static void test_mp3(void)
{
    uint32_t rate, spf, fb, kbps;
    int ch;
    CHECK(mp_mp3_header((const uint8_t *)"\xFF\xFB\x90\x64", &rate, &spf, &fb, &ch, &kbps), "mpeg1 l3");
    CHECK(rate == 44100 && spf == 1152 && fb == 417 && ch == 2 && kbps == 128, "mpeg1 l3 %u %u %u", rate, spf, fb);
    CHECK(mp_mp3_header((const uint8_t *)"\xFF\xFB\x92\xC4", &rate, &spf, &fb, &ch, &kbps) && fb == 418 && ch == 1,
          "padding, mono %u", fb);
    CHECK(mp_mp3_header((const uint8_t *)"\xFF\xF3\x84\x64", &rate, &spf, &fb, &ch, &kbps), "mpeg2 l3");
    CHECK(rate == 24000 && spf == 576 && kbps == 64 && fb == 192, "mpeg2 %u %u %u", rate, spf, fb);
    CHECK(!mp_mp3_header((const uint8_t *)"\xFF\xFB\xF0\x64", &rate, &spf, &fb, &ch, &kbps), "bad bitrate");
    CHECK(!mp_mp3_header((const uint8_t *)"\xFF\xEB\x90\x64", &rate, &spf, &fb, &ch, &kbps), "reserved version");

    /* Xing + LAME in a MPEG-1 stereo frame */
    memset(b, 0, sizeof(b));
    memcpy(b, "\xFF\xFB\x90\x64", 4);
    n = 36;
    put("Xing", 4);
    be32(0x0F);
    be32(1000);
    be32(400000);
    for (int i = 0; i < 100; i++) {
        const uint8_t v = (uint8_t)(i * 256 / 100);
        put(&v, 1);
    }
    be32(50);
    put("LAME3.100", 9);
    memset(b + n, 0, 12);
    n += 12;
    put("\x24\x03\xE8", 3); /* delay 576, padding 1000 */
    mp_mp3_info_t x;
    CHECK(mp_mp3_xing(b, n + 20, &x), "xing");
    CHECK(x.frames == 1000 && x.bytes == 400000 && x.toc && x.samples_per_frame == 1152, "xing fields");
    CHECK(x.enc_delay == 576 && x.enc_padding == 1000, "lame %u %u", x.enc_delay, x.enc_padding);
    const uint64_t half = mp_mp3_seek_offset(&x, 999999, 0.5);
    CHECK(half > 199000 && half < 201000, "toc seek %llu", (unsigned long long)half);
    x.toc = false;
    x.bytes = 0;
    CHECK(mp_mp3_seek_offset(&x, 1000, 0.25) == 250, "cbr seek");
    memcpy(b + 36, "Nope", 4);
    CHECK(!mp_mp3_xing(b, n, &x), "no xing");
}

static void test_adts(void)
{
    uint32_t rate, len;
    int ch;
    /* AAC LC, 44.1 kHz (index 4), 2 channels, 371-byte frame */
    const uint32_t L = 371;
    uint8_t h[7] = {0xFF, 0xF1, 0x50, (uint8_t)(0x80 | (L >> 11)), (uint8_t)(L >> 3), (uint8_t)((L & 7) << 5 | 0x1F),
                    0xFC};
    CHECK(mp_adts_header(h, &rate, &ch, &len) && rate == 44100 && ch == 2 && len == L, "adts %u %d %u", rate, ch,
          len);
    h[1] = 0xF7; /* layer != 0 */
    CHECK(!mp_adts_header(h, &rate, &ch, &len), "bad layer");
}

int main(void)
{
    test_wav();
    test_aiff();
    test_decim();
    test_mp3();
    test_adts();
    printf("media_pcm: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
