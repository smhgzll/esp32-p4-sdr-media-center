/*
 * Host tests of the AirPlay helpers (main/raop_util.c): RTSP parsing (split reads, bodies, limits), SDP of an
 * ALAC ANNOUNCE, Transport ports, volume / progress / RTP-Info, DMAP metadata, base64 round trips, the
 * Apple-Challenge message, RTP sequence wrap-around.
 *
 * cc -O2 -Wall -I ../../main test_raop.c ../../main/raop_util.c -o test_raop && ./test_raop
 */
#include <stdio.h>
#include <string.h>

#include "raop_util.h"

static int g_fail, g_pass;

#define CHECK(cond, ...)                                                                            \
    do {                                                                                            \
        if (cond) {                                                                                 \
            g_pass++;                                                                               \
        } else {                                                                                    \
            g_fail++;                                                                               \
            printf("  FAIL %s:%d: ", __FILE__, __LINE__);                                           \
            printf(__VA_ARGS__);                                                                    \
            printf("\n");                                                                           \
        }                                                                                           \
    } while (0)

static const char k_sdp[] = "v=0\r\n"
                            "o=iTunes 3413821438 0 IN IP4 192.168.1.20\r\n"
                            "s=iTunes\r\n"
                            "c=IN IP4 192.168.1.30\r\n"
                            "t=0 0\r\n"
                            "m=audio 0 RTP/AVP 96\r\n"
                            "a=rtpmap:96 AppleLossless\r\n"
                            "a=fmtp:96 352 0 16 40 10 14 2 255 0 0 44100\r\n"
                            "a=rsaaeskey:5QYIqmdZGTONY5SHjEJrqAhaa0W9wzDC5i6q221mdGZJ5ubO6Kg0Ss1lTVd4rJ3XAsbJ4pT0AQ\r\n"
                            "a=aesiv:zcZmAZtqh7uGcEwPXk0QeA\r\n"
                            "a=min-latency:11025\r\n";

static rtsp_req_t g_r;

static void test_rtsp(void)
{
    char req[1024];
    const int n = snprintf(req, sizeof(req),
                           "ANNOUNCE rtsp://192.168.1.30/3413821438 RTSP/1.0\r\n"
                           "CSeq: 3\r\n"
                           "Content-Type: application/sdp\r\n"
                           "Content-Length: %zu\r\n"
                           "User-Agent: AirPlay/381.13\r\n"
                           "Apple-Challenge: OKMv6qsZ6FEIjFIhW1qx1g\r\n"
                           "\r\n%s",
                           strlen(k_sdp), k_sdp);
    /* every split point: incomplete until the last byte */
    int early = 0;
    for (int cut = 0; cut < n; cut++) {
        if (rtsp_parse((const uint8_t *)req, (size_t)cut, 4096, &g_r) != 0) {
            early++;
        }
    }
    CHECK(early == 0, "incomplete requests wait for more (%d early)", early);
    const long used = rtsp_parse((const uint8_t *)req, (size_t)n, 4096, &g_r);
    CHECK(used == n, "complete: %ld of %d", used, n);
    CHECK(!strcmp(g_r.method, "ANNOUNCE") && g_r.cseq == 3, "method %s cseq %d", g_r.method, g_r.cseq);
    CHECK(!strcmp(g_r.uri, "rtsp://192.168.1.30/3413821438"), "uri");
    CHECK(g_r.body_len == strlen(k_sdp) && !memcmp(g_r.body, k_sdp, g_r.body_len), "body");
    CHECK(rtsp_header(&g_r, "apple-challenge") && !strcmp(rtsp_header(&g_r, "Apple-Challenge"), "OKMv6qsZ6FEIjFIhW1qx1g"),
          "header lookup is case-insensitive");
    CHECK(!rtsp_header(&g_r, "DACP-ID"), "missing header");
    /* two requests in one read */
    char two[512];
    const int n1 = snprintf(two, sizeof(two), "OPTIONS * RTSP/1.0\r\nCSeq: 1\r\n\r\n");
    const int n2 = snprintf(two + n1, sizeof(two) - (size_t)n1, "SETUP rtsp://x/1 RTSP/1.0\r\nCSeq: 2\r\n\r\n");
    CHECK(rtsp_parse((const uint8_t *)two, (size_t)(n1 + n2), 0, &g_r) == n1 && !strcmp(g_r.method, "OPTIONS"),
          "first of two");
    CHECK(rtsp_parse((const uint8_t *)two + n1, (size_t)n2, 0, &g_r) == n2 && g_r.cseq == 2, "second of two");
    /* limits */
    const long hl = rtsp_parse((const uint8_t *)req, (size_t)n, 10, &g_r);
    CHECK(hl > 0 && g_r.body_skipped && g_r.body_len == strlen(k_sdp) && hl + (long)g_r.body_len == n && !g_r.body,
          "body over the limit: head only, body to skip (%ld)", hl);
    CHECK(rtsp_parse((const uint8_t *)"GARBAGE\r\n\r\n", 11, 0, &g_r) == -1, "not RTSP");
    static uint8_t big[4096];
    memset(big, 'a', sizeof(big));
    CHECK(rtsp_parse(big, sizeof(big), 0, &g_r) == -1, "endless head refused");
    CHECK(rtsp_parse((const uint8_t *)"POST /feedback RTSP/1.0\r\nCSeq: 9\r\nContent-Length: -5\r\n\r\n", 56, 99,
                     &g_r) == -1,
          "negative length refused");
}

static void test_sdp(void)
{
    raop_sdp_t s;
    CHECK(raop_sdp_parse(k_sdp, strlen(k_sdp), &s), "SDP parses");
    CHECK(!strcmp(s.codec, "AppleLossless") && s.payload == 96, "codec %s pt %d", s.codec, s.payload);
    CHECK(!strcmp(s.fmtp, "352 0 16 40 10 14 2 255 0 0 44100"), "fmtp '%s'", s.fmtp);
    CHECK(s.rate == 44100 && s.channels == 2, "rate %u ch %d", (unsigned)s.rate, s.channels);
    CHECK(s.has_iv && s.aesiv[0] == 0xCD && s.aesiv[15] == 0x78, "aesiv decoded (%02x..%02x)", s.aesiv[0], s.aesiv[15]);
    CHECK(s.aeskey_enc_len == 55, "rsaaeskey decoded: %zu bytes", s.aeskey_enc_len); /* 74 base64 chars */
    CHECK(s.min_latency == 11025, "min latency");
    const char pcm[] = "v=0\r\nm=audio 0 RTP/AVP 96\r\na=rtpmap:96 L16/44100/2\r\n";
    CHECK(raop_sdp_parse(pcm, strlen(pcm), &s) && !strcmp(s.codec, "L16") && s.rate == 44100 && s.channels == 2 &&
              !s.has_iv,
          "L16 without encryption");
    CHECK(!raop_sdp_parse("v=0\r\n", 5, &s), "no media");
}

static void test_params(void)
{
    int c, t;
    raop_transport_ports("RTP/AVP/UDP;unicast;interleaved=0-1;mode=record;control_port=6001;timing_port=6002", &c, &t);
    CHECK(c == 6001 && t == 6002, "ports %d %d", c, t);
    raop_transport_ports("RTP/AVP/UDP;unicast", &c, &t);
    CHECK(c == 0 && t == 0, "no ports");
    raop_transport_ports(NULL, &c, &t);
    CHECK(c == 0 && t == 0, "NULL transport");
    float db;
    const char v[] = "volume: -11.468750\r\n";
    CHECK(raop_param_volume(v, strlen(v), &db) && db < -11.46f && db > -11.47f, "volume %f", db);
    CHECK(raop_param_volume("volume: -144.000000", 19, &db) && db == -144.0f, "mute");
    CHECK(!raop_param_volume("progress: 1/2/3", 15, &db), "no volume");
    uint32_t a, b, e;
    const char pr[] = "progress: 1146221540/1146549156/1167741124\r\n";
    CHECK(raop_param_progress(pr, strlen(pr), &a, &b, &e) && a == 1146221540u && b == 1146549156u && e == 1167741124u,
          "progress");
    uint16_t sq;
    CHECK(raop_rtp_info_seq("seq=24545;rtptime=1146221540", &sq) && sq == 24545, "RTP-Info seq");
    CHECK(!raop_rtp_info_seq("rtptime=1", &sq) && !raop_rtp_info_seq(NULL, &sq), "no seq");
}

static size_t tag(uint8_t *p, const char *t, const char *val)
{
    const size_t n = strlen(val);
    memcpy(p, t, 4);
    p[4] = (uint8_t)(n >> 24);
    p[5] = (uint8_t)(n >> 16);
    p[6] = (uint8_t)(n >> 8);
    p[7] = (uint8_t)n;
    memcpy(p + 8, val, n);
    return 8 + n;
}

static void test_dmap(void)
{
    uint8_t in[512], buf[600];
    size_t n = 0;
    n += tag(in + n, "mper", "\x01\x02\x03\x04\x05\x06\x07\x08");
    n += tag(in + n, "asal", "Album ü");
    n += tag(in + n, "asar", "Sezen Aksu");
    n += tag(in + n, "minm", "Gülümse");
    n += tag(in + n, "caps", "\x01");
    /* wrapped in mlit */
    memcpy(buf, "mlit", 4);
    buf[4] = 0;
    buf[5] = 0;
    buf[6] = (uint8_t)(n >> 8);
    buf[7] = (uint8_t)n;
    memcpy(buf + 8, in, n);
    raop_meta_t m;
    CHECK(raop_dmap_parse(buf, n + 8, &m), "mlit parses");
    CHECK(!strcmp(m.title, "Gülümse") && !strcmp(m.artist, "Sezen Aksu") && !strcmp(m.album, "Album ü"),
          "fields: %s / %s / %s", m.title, m.artist, m.album);
    CHECK(raop_dmap_parse(in, n, &m) && !strcmp(m.title, "Gülümse"), "bare items parse");
    CHECK(!raop_dmap_parse(buf, 20, &m), "truncated: nothing, no crash");
    uint8_t longt[8 + 200];
    memcpy(longt, "minm", 4);
    longt[4] = longt[5] = 0;
    longt[6] = 0;
    longt[7] = 200;
    memset(longt + 8, 'x', 200);
    longt[8 + 94] = (char)0xC3; /* a 2-byte character across the cut */
    longt[8 + 95] = (char)0xBC;
    CHECK(raop_dmap_parse(longt, sizeof(longt), &m) && strlen(m.title) == 94, "long title cut before a UTF-8 char: %zu",
          strlen(m.title));
}

static void test_b64(void)
{
    uint8_t out[64];
    CHECK(b64_decode("aGVsbG8", 7, out, sizeof(out)) == 5 && !memcmp(out, "hello", 5), "no padding");
    CHECK(b64_decode("aGVsbG8=", 8, out, sizeof(out)) == 5, "padding");
    CHECK(b64_decode("aGVs\r\nbG8", 9, out, sizeof(out)) == 5, "whitespace");
    CHECK(b64_decode("aGV*bG8", 7, out, sizeof(out)) == -1, "bad character");
    CHECK(b64_decode("aGVsbG8", 7, out, 4) == -1, "too long for the buffer");
    char e[64];
    for (size_t len = 0; len < 40; len++) {
        uint8_t in[40], back[40];
        for (size_t i = 0; i < len; i++) {
            in[i] = (uint8_t)(i * 37 + 11);
        }
        const size_t el = b64_encode_nopad(in, len, e, sizeof(e));
        const long dl = b64_decode(e, el, back, sizeof(back));
        if (dl != (long)len || memcmp(in, back, len) || strchr(e, '=')) {
            CHECK(0, "round trip %zu", len);
        }
    }
    CHECK(b64_encode_nopad((const uint8_t *)"hello", 5, e, sizeof(e)) == 7 && !strcmp(e, "aGVsbG8"), "encode: %s", e);
}

static void test_challenge(void)
{
    uint8_t ch[16], mac[6] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66}, ip4[4] = {192, 168, 1, 30}, ip6[16] = {0xfe, 0x80};
    uint8_t out[64];
    for (int i = 0; i < 16; i++) {
        ch[i] = (uint8_t)i;
    }
    size_t n = raop_challenge_msg(ch, 16, ip4, 4, mac, out, sizeof(out));
    CHECK(n == 32 && out[15] == 15 && out[16] == 192 && out[19] == 30 && out[20] == 0x11 && out[25] == 0x66 &&
              out[26] == 0 && out[31] == 0,
          "IPv4: padded to 32");
    n = raop_challenge_msg(ch, 16, ip6, 16, mac, out, sizeof(out));
    CHECK(n == 38 && out[16] == 0xfe && out[32] == 0x11, "IPv6: 38 bytes");
    CHECK(raop_challenge_msg(ch, 15, ip4, 4, mac, out, sizeof(out)) == 0, "bad challenge length");
    CHECK(raop_challenge_msg(ch, 16, ip4, 4, mac, out, 20) == 0, "small buffer");
    /* the real header value decodes to 16 bytes */
    uint8_t c[32];
    CHECK(b64_decode("OKMv6qsZ6FEIjFIhW1qx1g", 22, c, sizeof(c)) == 16, "challenge header is 16 bytes");
}

static void test_seq(void)
{
    CHECK(rtp_seq_diff(5, 3) == 2 && rtp_seq_diff(3, 5) == -2, "simple");
    CHECK(rtp_seq_diff(2, 65534) == 4 && rtp_seq_diff(65534, 2) == -4, "wrap");
    CHECK(rtp_seq_diff(32767, 0) == 32767 && rtp_seq_diff(32768, 0) == -32768, "half range");
}

int main(void)
{
    test_rtsp();
    test_sdp();
    test_params();
    test_dmap();
    test_b64();
    test_challenge();
    test_seq();
    printf("%s: %d passed, %d failed\n", g_fail ? "FAIL" : "OK", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
