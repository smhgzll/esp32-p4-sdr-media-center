/*
 * AirPlay 1 (RAOP) receiver - see raop.h.
 *
 * Tasks (core 0, PSRAM stacks - they never write flash):
 *  - "raop_rtsp": listens on TCP 5000, one sender at a time (a new connection takes over), runs the RTSP dialogue:
 *    OPTIONS (Apple-Challenge -> Apple-Response), ANNOUNCE (SDP: codec, AES key/IV), SETUP (UDP ports), RECORD,
 *    FLUSH, SET_PARAMETER (volume, DMAP metadata, progress, cover art - skipped), GET_PARAMETER, TEARDOWN.
 *  - "raop_rtp": the three UDP sockets (audio 6000, control 6001, timing 6002): decrypts, decodes, puts packets back
 *    in order (128-packet window), asks the sender to resend missing ones once, fills gaps it gives up on with
 *    silence, answers timing requests and sends its own every 3 s.
 */
#include "esp_attr.h"
#include "raop.h"

#include <stdio.h>
#include <string.h>
#include <strings.h>
#include <sys/time.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "lwip/sockets.h"
#include "mbedtls/pk.h"
#include "mbedtls/rsa.h"
#include "mdns.h"
#include "nvs.h"

#include "aes128.h"
#include "alac.h"
#include "msglog.h"
#include "net_audio.h"
#include "raop_key.h"
#include "raop_selftest.h"
#include "raop_util.h"
#include "wifi_manager.h"

static const char *TAG = "airplay";

#define RTSP_PORT 5000
#define DATA_PORT 6000
#define CTRL_PORT 6001
#define TIMING_PORT 6002
#define RX_CAP (1100 * 1024)    /* RTSP receive buffer (PSRAM): cover art comes in one request */
#define MAX_BODY (1024 * 1024)  /* bodies kept (SDP, parameters, DMAP, cover art); longer ones are skipped */
#define BUFFER_MS 1000          /* playback buffer */
#define RB 128                  /* reorder window (packets) */
#define GIVE_UP 48              /* missing packet given up once this many newer ones wait (~380 ms) */
#define FRAME_MAX 4096
#define AP_NAME "SDR7B"

typedef struct {
    uint16_t seq;
    uint16_t n;
    bool used;
    int16_t pcm[2 * 352];
} slot_t;

/* session (s_lock) */
static SemaphoreHandle_t s_lock;
static volatile bool s_enabled = true, s_running, s_session, s_streaming, s_kick;
static int s_listen = -1, s_client = -1;
static int s_udp_data = -1, s_udp_ctrl = -1, s_udp_timing = -1;
static struct sockaddr_in s_peer;          /* sender address (RTSP peer) */
static int s_peer_ctrl, s_peer_timing;     /* sender's UDP ports */
static bool s_encrypted;
static aes128_t s_aes;         /* software: the hardware AES needs internal DMA memory per packet */
static uint8_t s_iv[16];
static bool s_alac_codec, s_l16_codec;
static alac_t *s_alac;                     /* PSRAM */
static uint32_t s_rate = 44100;
static uint32_t s_frame = 352;
static char s_client_name[48];
static char s_codec[16];
static float s_volume_db;

/* RTP side (raop_rtp task) */
static slot_t *s_rb;                       /* PSRAM, RB slots */
static bool s_have_next;
static uint16_t s_next, s_max, s_resend_to;
static volatile bool s_flush_pending;
static volatile uint16_t s_flush_seq;
static uint16_t s_ctrl_seq;
static uint8_t *s_pkt, *s_dec;             /* PSRAM packet buffers */
static int16_t *s_pcm;                     /* PSRAM */
static volatile uint32_t s_packets, s_lost, s_resent, s_resent_rx, s_late, s_decode_err;

static uint8_t *s_rx;                      /* PSRAM, RX_CAP */
static mbedtls_pk_context s_pk;
static bool s_pk_ok;
static bool s_mdns_added;
static TaskHandle_t s_rtsp_task, s_rtp_task;

/* ------------------------------------------------------------------ crypto */

static int rng(void *ctx, unsigned char *buf, size_t len)
{
    (void)ctx;
    esp_fill_random(buf, len);
    return 0;
}

static bool key_load(void)
{
    if (s_pk_ok) {
        return true;
    }
    mbedtls_pk_init(&s_pk);
    const int rc = mbedtls_pk_parse_key(&s_pk, (const unsigned char *)k_airport_key_pem, sizeof(k_airport_key_pem),
                                        NULL, 0, rng, NULL);
    if (rc != 0 || mbedtls_pk_get_type(&s_pk) != MBEDTLS_PK_RSA) {
        ESP_LOGE(TAG, "RSA key: parse error -0x%04x", -rc);
        mbedtls_pk_free(&s_pk);
        return false;
    }
    s_pk_ok = true;
    return true;
}

/* PKCS#1 v1.5 signature of the raw message (no DigestInfo): the Apple-Response */
static bool rsa_sign_raw(const uint8_t *msg, size_t len, uint8_t sig[256])
{
    mbedtls_rsa_context *rsa = mbedtls_pk_rsa(s_pk);
    mbedtls_rsa_set_padding(rsa, MBEDTLS_RSA_PKCS_V15, MBEDTLS_MD_NONE);
    return mbedtls_rsa_pkcs1_sign(rsa, rng, NULL, MBEDTLS_MD_NONE, (unsigned)len, msg, sig) == 0;
}

/* RSA-OAEP (SHA-1): the stream's AES key */
static bool rsa_oaep_decrypt(const uint8_t *in, size_t len, uint8_t *out, size_t cap, size_t *olen)
{
    mbedtls_rsa_context *rsa = mbedtls_pk_rsa(s_pk);
    if (len != mbedtls_rsa_get_len(rsa)) {
        return false;
    }
    mbedtls_rsa_set_padding(rsa, MBEDTLS_RSA_PKCS_V21, MBEDTLS_MD_SHA1);
    return mbedtls_rsa_rsaes_oaep_decrypt(rsa, rng, NULL, NULL, 0, olen, in, out, cap) == 0;
}

bool raop_selftest(void)
{
    if (!key_load()) {
        printf("RSA key does not parse\n");
        return false;
    }
    uint8_t out[256];
    size_t olen = 0;
    const bool dec = rsa_oaep_decrypt(k_st_aes_enc, sizeof(k_st_aes_enc), out, sizeof(out), &olen) && olen == 16 &&
                     !memcmp(out, k_st_aes_plain, 16);
    printf("RSA-OAEP decrypt of a known AES key: %s\n", dec ? "ok" : "FAILED");
    const int64_t t0 = esp_timer_get_time();
    const bool sig = rsa_sign_raw(k_st_msg, sizeof(k_st_msg), out) && !memcmp(out, k_st_sig, 256);
    printf("PKCS#1 v1.5 raw signature (Apple-Response): %s (%lld ms)\n", sig ? "ok" : "FAILED",
           (long long)((esp_timer_get_time() - t0) / 1000));
    /* software AES-128 (the stream's decryption): FIPS-197 C.1 */
    static const uint8_t fk[16] = {0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07,
                                   0x08, 0x09, 0x0a, 0x0b, 0x0c, 0x0d, 0x0e, 0x0f};
    static const uint8_t fc[16] = {0x69, 0xc4, 0xe0, 0xd8, 0x6a, 0x7b, 0x04, 0x30,
                                   0xd8, 0xcd, 0xb7, 0x80, 0x70, 0xb4, 0xc5, 0x5a};
    static const uint8_t fp[16] = {0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77,
                                   0x88, 0x99, 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xff};
    aes128_t a;
    uint8_t back[16];
    aes128_set_key(&a, fk);
    aes128_decrypt_block(&a, fc, back);
    const bool aes = !memcmp(fp, back, 16);
    printf("AES-128 (software, FIPS-197): %s\n", aes ? "ok" : "FAILED");
    return dec && sig && aes;
}

/* ------------------------------------------------------------------ UDP */

static int udp_bind(int port)
{
    int s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (s < 0) {
        return -1;
    }
    int one = 1;
    setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    struct sockaddr_in a = {.sin_family = AF_INET, .sin_port = htons(port), .sin_addr.s_addr = htonl(INADDR_ANY)};
    if (bind(s, (struct sockaddr *)&a, sizeof(a)) != 0) {
        close(s);
        return -1;
    }
    return s;
}

static void udp_open(void)
{
    if (s_udp_data < 0) {
        s_udp_data = udp_bind(DATA_PORT);
    }
    if (s_udp_ctrl < 0) {
        s_udp_ctrl = udp_bind(CTRL_PORT);
    }
    if (s_udp_timing < 0) {
        s_udp_timing = udp_bind(TIMING_PORT);
    }
}

static void send_to_peer(int sock, int port, const uint8_t *p, size_t n)
{
    if (sock < 0 || port <= 0) {
        return;
    }
    struct sockaddr_in a = s_peer;
    a.sin_port = htons(port);
    sendto(sock, p, n, 0, (struct sockaddr *)&a, sizeof(a));
}

/* NTP-style time (seconds since 1900 . fraction) */
static void ntp_now(uint8_t *p)
{
    struct timeval tv;
    gettimeofday(&tv, NULL);
    const uint32_t sec = (uint32_t)tv.tv_sec + 2208988800u;
    const uint32_t frac = (uint32_t)(((uint64_t)tv.tv_usec << 32) / 1000000u);
    p[0] = (uint8_t)(sec >> 24);
    p[1] = (uint8_t)(sec >> 16);
    p[2] = (uint8_t)(sec >> 8);
    p[3] = (uint8_t)sec;
    p[4] = (uint8_t)(frac >> 24);
    p[5] = (uint8_t)(frac >> 16);
    p[6] = (uint8_t)(frac >> 8);
    p[7] = (uint8_t)frac;
}

static void timing_request(void)
{
    uint8_t p[32] = {0x80, 0xD2, 0x00, 0x07};
    ntp_now(p + 24);
    send_to_peer(s_udp_timing, s_peer_timing, p, sizeof(p));
}

static void timing_reply(const uint8_t *req, int len, const struct sockaddr_in *from)
{
    if (len < 32) {
        return;
    }
    uint8_t p[32] = {0x80, 0xD3, 0x00, 0x07};
    memcpy(p + 8, req + 24, 8); /* their transmit time = our origin */
    ntp_now(p + 16);
    ntp_now(p + 24);
    sendto(s_udp_timing, p, sizeof(p), 0, (const struct sockaddr *)from, sizeof(*from));
}

static void resend_request(uint16_t first, uint16_t count)
{
    uint8_t p[8] = {0x80, 0xD5};
    s_ctrl_seq++;
    p[2] = (uint8_t)(s_ctrl_seq >> 8);
    p[3] = (uint8_t)s_ctrl_seq;
    p[4] = (uint8_t)(first >> 8);
    p[5] = (uint8_t)first;
    p[6] = (uint8_t)(count >> 8);
    p[7] = (uint8_t)count;
    send_to_peer(s_udp_ctrl, s_peer_ctrl, p, sizeof(p));
    s_resent += count;
}

/* ------------------------------------------------------------------ reorder + play */

static void rb_clear(void)
{
    for (int i = 0; i < RB; i++) {
        s_rb[i].used = false;
    }
    s_have_next = false;
}

static void deliver(const int16_t *pcm, uint32_t n)
{
    net_audio_write(NET_SRC_AIRPLAY, pcm, n, 0);
}

static void drain(void)
{
    for (;;) {
        slot_t *sl = &s_rb[s_next % RB];
        if (!sl->used || sl->seq != s_next) {
            return;
        }
        deliver(sl->pcm, sl->n);
        sl->used = false;
        s_next++;
    }
}

static void rb_put(uint16_t seq, const int16_t *pcm, uint32_t n)
{
    if (n > 352) {
        n = 352; /* AirPlay frames are 352 samples; longer ones are played directly */
    }
    if (!s_have_next) {
        s_have_next = true;
        s_next = seq;
        s_max = seq;
        s_resend_to = seq;
    }
    int16_t d = rtp_seq_diff(seq, s_next);
    if (d < 0) {
        s_late++; /* late or a duplicate */
        return;
    }
    if (d >= RB) {
        /* a jump (the sender restarted, or a long outage): start over at this packet */
        s_lost += (uint32_t)d;
        rb_clear();
        s_have_next = true;
        s_next = s_max = s_resend_to = seq;
        d = 0;
    }
    slot_t *sl = &s_rb[seq % RB];
    sl->seq = seq;
    sl->n = (uint16_t)n;
    memcpy(sl->pcm, pcm, n * 2 * sizeof(int16_t));
    sl->used = true;
    if (rtp_seq_diff(seq, s_max) > 0) {
        /* packets between the old newest and this one are missing: ask once */
        const int16_t gap = rtp_seq_diff(seq, s_max) - 1;
        if (gap > 0 && rtp_seq_diff(seq, s_resend_to) > 0) {
            resend_request((uint16_t)(s_max + 1), (uint16_t)gap);
            s_resend_to = seq;
        }
        s_max = seq;
    }
    drain();
    /* give up on a missing packet when too many newer ones wait: silence instead */
    static EXT_RAM_BSS_ATTR int16_t silence[2 * 352];
    while (s_have_next && rtp_seq_diff(s_max, s_next) >= GIVE_UP) {
        if (!s_rb[s_next % RB].used || s_rb[s_next % RB].seq != s_next) {
            deliver(silence, s_frame <= 352 ? s_frame : 352);
            s_lost++;
            s_next++;
        }
        drain();
    }
}

/* one RTP audio packet (also the inner packet of a resend reply) */
static void on_audio(const uint8_t *p, int len)
{
    if (len < 13 || !s_streaming) {
        return;
    }
    const uint16_t seq = (uint16_t)(p[2] << 8 | p[3]);
    if (s_flush_pending) {
        if (rtp_seq_diff(seq, s_flush_seq) < 0) {
            return; /* from before the flush */
        }
        s_flush_pending = false;
        rb_clear();
    }
    s_packets++;
    const uint8_t *pay = p + 12;
    size_t plen = (size_t)len - 12;
    if (plen > 8192) {
        return;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_encrypted) {
        uint8_t iv[16];
        memcpy(iv, s_iv, 16);
        const size_t enc = plen & ~(size_t)15;
        if (enc) {
            aes128_cbc_decrypt(&s_aes, iv, pay, s_dec, enc);
        }
        memcpy(s_dec + enc, pay + enc, plen - enc); /* the tail is not encrypted */
        pay = s_dec;
    }
    int n = -1;
    if (s_alac_codec && s_alac) {
        n = alac_decode(s_alac, pay, plen, s_pcm, FRAME_MAX);
    } else if (s_l16_codec) {
        n = (int)(plen / 4);
        for (int i = 0; i < 2 * n; i++) {
            s_pcm[i] = (int16_t)(pay[2 * i] << 8 | pay[2 * i + 1]); /* big-endian */
        }
    }
    xSemaphoreGive(s_lock);
    if (n <= 0) {
        s_decode_err++;
        return;
    }
    if (n > 352) {
        /* not the AirPlay frame size: no reordering for these */
        deliver(s_pcm, (uint32_t)n);
        return;
    }
    rb_put(seq, s_pcm, (uint32_t)n);
}

static void rtp_task(void *arg)
{
    (void)arg;
    struct sockaddr_in from;
    int64_t last_timing = 0;
    for (;;) {
        if (s_udp_data < 0) {
            vTaskDelay(pdMS_TO_TICKS(200));
            continue;
        }
        fd_set fds;
        FD_ZERO(&fds);
        int maxfd = -1;
        const int socks[3] = {s_udp_data, s_udp_ctrl, s_udp_timing};
        for (int i = 0; i < 3; i++) {
            if (socks[i] >= 0) {
                FD_SET(socks[i], &fds);
                if (socks[i] > maxfd) {
                    maxfd = socks[i];
                }
            }
        }
        struct timeval tv = {.tv_sec = 0, .tv_usec = 100000};
        const int r = select(maxfd + 1, &fds, NULL, NULL, &tv);
        if (s_streaming && esp_timer_get_time() - last_timing > 3000000) {
            last_timing = esp_timer_get_time();
            timing_request();
        }
        if (r <= 0) {
            continue;
        }
        for (int i = 0; i < 3; i++) {
            if (socks[i] < 0 || !FD_ISSET(socks[i], &fds)) {
                continue;
            }
            socklen_t fl = sizeof(from);
            const int len = recvfrom(socks[i], s_pkt, 8192, 0, (struct sockaddr *)&from, &fl);
            if (len < 4 || (s_pkt[0] & 0xC0) != 0x80) {
                continue;
            }
            const uint8_t type = s_pkt[1] & 0x7F;
            if (i == 0 && type == 0x60) {
                on_audio(s_pkt, len);
            } else if (i == 1 && type == 0x56 && len > 4 + 12) {
                s_resent_rx++;
                on_audio(s_pkt + 4, len - 4); /* resent packet */
            } else if (i == 2 && type == 0x52) {
                timing_reply(s_pkt, len, &from);
            }
            /* 0x54 sync and 0x53 timing replies: not used (audio plays as it comes, buffered) */
        }
    }
}

/* ------------------------------------------------------------------ RTSP */

static void send_all(int s, const char *p, size_t n)
{
    while (n > 0) {
        const int w = send(s, p, n, 0);
        if (w <= 0) {
            return;
        }
        p += w;
        n -= (size_t)w;
    }
}

static void reply(int s, const rtsp_req_t *r, int code, const char *extra, const char *body, const char *ctype)
{
    char h[1024];
    const size_t blen = body ? strlen(body) : 0;
    int n = snprintf(h, sizeof(h), "RTSP/1.0 %d %s\r\nCSeq: %d\r\nServer: AirTunes/105.1\r\n%s", code,
                     code == 200 ? "OK" : code == 501 ? "Not Implemented" : code == 453 ? "Not Enough Bandwidth"
                                                                                         : "Bad Request",
                     r->cseq, extra ? extra : "");
    if (blen) {
        n += snprintf(h + n, sizeof(h) - (size_t)n, "Content-Type: %s\r\nContent-Length: %u\r\n",
                      ctype ? ctype : "text/parameters", (unsigned)blen);
    }
    n += snprintf(h + n, sizeof(h) - (size_t)n, "\r\n");
    send_all(s, h, (size_t)n);
    if (blen) {
        send_all(s, body, blen);
    }
}

static bool parse_mac(const char *s, uint8_t mac[6])
{
    unsigned v[6];
    if (sscanf(s, "%x:%x:%x:%x:%x:%x", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) != 6) {
        return false;
    }
    for (int i = 0; i < 6; i++) {
        mac[i] = (uint8_t)v[i];
    }
    return true;
}

/* "Apple-Response: <base64>\r\n" for the Apple-Challenge header, "" when there is none */
static void apple_response(int sock, const rtsp_req_t *r, char *out, size_t cap)
{
    out[0] = '\0';
    const char *ch = rtsp_header(r, "Apple-Challenge");
    if (!ch || !key_load()) {
        return;
    }
    uint8_t chal[32];
    const long cl = b64_decode(ch, strlen(ch), chal, sizeof(chal));
    struct sockaddr_in me;
    socklen_t ml = sizeof(me);
    if (cl != 16 || getsockname(sock, (struct sockaddr *)&me, &ml) != 0) {
        return;
    }
    wifi_status_t ws;
    wifi_manager_get_status(&ws);
    uint8_t mac[6];
    if (!parse_mac(ws.mac, mac)) {
        return;
    }
    uint8_t msg[48], sig[256];
    const size_t ml2 = raop_challenge_msg(chal, 16, (const uint8_t *)&me.sin_addr.s_addr, 4, mac, msg, sizeof(msg));
    if (!ml2 || !rsa_sign_raw(msg, ml2, sig)) {
        ESP_LOGW(TAG, "Apple-Response not made");
        return;
    }
    char b64[360];
    b64_encode_nopad(sig, sizeof(sig), b64, sizeof(b64));
    snprintf(out, cap, "Apple-Response: %s\r\n", b64);
}

static void end_stream(void)
{
    if (s_streaming) {
        s_streaming = false;
        net_audio_end(NET_SRC_AIRPLAY);
        msglog_add(MSG_SYS, "AirPlay: %s stopped", s_client_name[0] ? s_client_name : "sender");
    }
}

/* net_audio: another stream took the output, or STOP on the device */
static void stop_cb(void)
{
    s_kick = true;
    s_streaming = false;
    const int c = s_client;
    if (c >= 0) {
        shutdown(c, SHUT_RDWR); /* the RTSP task sees the close */
    }
}

static void on_announce(int sock, const rtsp_req_t *r)
{
    static EXT_RAM_BSS_ATTR raop_sdp_t sdp; /* RTSP task only */
    if (!r->body || !raop_sdp_parse((const char *)r->body, r->body_len, &sdp)) {
        reply(sock, r, 400, NULL, NULL, NULL);
        return;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_alac_codec = !strcmp(sdp.codec, "AppleLossless");
    s_l16_codec = !strcmp(sdp.codec, "L16");
    snprintf(s_codec, sizeof(s_codec), "%s", s_alac_codec ? "ALAC" : sdp.codec);
    s_rate = sdp.rate;
    bool ok = s_alac_codec || s_l16_codec;
    if (s_alac_codec) {
        alac_config_t cfg;
        ok = alac_config_from_fmtp(&cfg, sdp.fmtp) && alac_init(s_alac, &cfg);
        s_frame = cfg.frame_length;
    }
    s_encrypted = false;
    if (ok && sdp.aeskey_enc_len) {
        uint8_t key[32];
        size_t kl = 0;
        ok = key_load() && sdp.has_iv && rsa_oaep_decrypt(sdp.aeskey_enc, sdp.aeskey_enc_len, key, sizeof(key), &kl) &&
             kl == 16;
        if (ok) {
            aes128_set_key(&s_aes, key);
            memcpy(s_iv, sdp.aesiv, 16);
            s_encrypted = true;
        }
        memset(key, 0, sizeof(key));
    }
    xSemaphoreGive(s_lock);
    if (!ok) {
        ESP_LOGW(TAG, "ANNOUNCE refused: codec %s fmtp '%s' key %u B", sdp.codec, sdp.fmtp,
                 (unsigned)sdp.aeskey_enc_len);
        reply(sock, r, 453, NULL, NULL, NULL);
        return;
    }
    ESP_LOGI(TAG, "ANNOUNCE: %s %u Hz, %s", s_codec, (unsigned)s_rate, s_encrypted ? "encrypted" : "plain");
    reply(sock, r, 200, NULL, NULL, NULL);
}

static void on_set_parameter(int sock, const rtsp_req_t *r)
{
    const char *ct = rtsp_header(r, "Content-Type");
    if (r->body && ct && !strncasecmp(ct, "text/parameters", 15)) {
        float db;
        uint32_t a, b, c;
        if (raop_param_volume((const char *)r->body, r->body_len, &db)) {
            s_volume_db = db;
            /* AirPlay sends -30..0 dB (-144 = mute); spread it over -45..0 dB for a usable range */
            net_audio_set_volume_db(NET_SRC_AIRPLAY, db <= -100.0f ? -144.0f : db * 1.5f);
        }
        if (raop_param_progress((const char *)r->body, r->body_len, &a, &b, &c) && s_rate) {
            ESP_LOGI(TAG, "progress %u / %u s", (unsigned)((uint32_t)(b - a) / s_rate),
                     (unsigned)((uint32_t)(c - a) / s_rate));
            net_audio_set_progress(NET_SRC_AIRPLAY, (uint32_t)(b - a) / s_rate, (uint32_t)(c - a) / s_rate);
        }
    } else if (ct && !strncasecmp(ct, "image/", 6)) {
        /* cover art: image/jpeg, image/png; image/none = no art */
        const bool none = !strncasecmp(ct, "image/none", 10) || !r->body || r->body_skipped;
        ESP_LOGI(TAG, "cover art %s, %u bytes", ct, (unsigned)r->body_len);
        net_audio_set_art(NET_SRC_AIRPLAY, none ? NULL : r->body, none ? 0 : r->body_len);
    } else if (r->body && ct && !strncasecmp(ct, "application/x-dmap-tagged", 25)) {
        raop_meta_t m;
        if (raop_dmap_parse(r->body, r->body_len, &m)) {
            net_audio_set_meta(NET_SRC_AIRPLAY, m.title, m.artist, m.album);
            if (m.title[0]) {
                msglog_add(MSG_SYS, "AirPlay: %s%s%s", m.title, m.artist[0] ? " - " : "", m.artist);
            }
        }
    }
    reply(sock, r, 200, NULL, NULL, NULL);
}

static void handle(int sock, const rtsp_req_t *r)
{
    char extra[512];
    apple_response(sock, r, extra, sizeof(extra));
    const char *m = r->method;
    if (!strcmp(m, "OPTIONS")) {
        strlcat(extra, "Public: ANNOUNCE, SETUP, RECORD, PAUSE, FLUSH, TEARDOWN, OPTIONS, GET_PARAMETER, SET_PARAMETER\r\n",
                sizeof(extra));
        reply(sock, r, 200, extra, NULL, NULL);
    } else if (!strcmp(m, "ANNOUNCE")) {
        const char *ua = rtsp_header(r, "User-Agent");
        const char *dn = rtsp_header(r, "X-Apple-Client-Name");
        snprintf(s_client_name, sizeof(s_client_name), "%s", dn ? dn : ua ? ua : "AirPlay sender");
        on_announce(sock, r);
    } else if (!strcmp(m, "SETUP")) {
        raop_transport_ports(rtsp_header(r, "Transport"), &s_peer_ctrl, &s_peer_timing);
        udp_open();
        if (s_udp_data < 0 || s_udp_ctrl < 0 || s_udp_timing < 0) {
            reply(sock, r, 453, NULL, NULL, NULL);
            return;
        }
        char t[256];
        snprintf(t, sizeof(t),
                 "%sTransport: RTP/AVP/UDP;unicast;mode=record;server_port=%d;control_port=%d;timing_port=%d\r\n"
                 "Session: 1\r\nAudio-Jack-Status: connected; type=analog\r\n",
                 extra, DATA_PORT, CTRL_PORT, TIMING_PORT);
        reply(sock, r, 200, t, NULL, NULL);
    } else if (!strcmp(m, "RECORD")) {
        if (!s_streaming) {
            rb_clear();
            s_flush_pending = false;
            if (!net_audio_begin(NET_SRC_AIRPLAY, s_rate, BUFFER_MS, s_client_name, stop_cb)) {
                reply(sock, r, 453, NULL, NULL, NULL);
                return;
            }
            s_streaming = true;
            net_audio_set_volume_db(NET_SRC_AIRPLAY, s_volume_db <= -100.0f ? -144.0f : s_volume_db * 1.5f);
            msglog_add(MSG_SYS, "AirPlay: playing from %s (%s %u Hz)", s_client_name, s_codec, (unsigned)s_rate);
        }
        char t[160];
        snprintf(t, sizeof(t), "%sAudio-Latency: %u\r\n", extra, (unsigned)(BUFFER_MS * s_rate / 1000));
        reply(sock, r, 200, t, NULL, NULL);
    } else if (!strcmp(m, "FLUSH")) {
        uint16_t seq;
        if (raop_rtp_info_seq(rtsp_header(r, "RTP-Info"), &seq)) {
            s_flush_seq = seq;
            s_flush_pending = true;
        }
        net_audio_flush(NET_SRC_AIRPLAY);
        reply(sock, r, 200, extra, NULL, NULL);
    } else if (!strcmp(m, "SET_PARAMETER")) {
        on_set_parameter(sock, r);
    } else if (!strcmp(m, "GET_PARAMETER")) {
        char b[48];
        snprintf(b, sizeof(b), "volume: %.6f\r\n", s_volume_db);
        reply(sock, r, 200, extra, r->body_len ? b : NULL, "text/parameters");
    } else if (!strcmp(m, "TEARDOWN")) {
        end_stream();
        reply(sock, r, 200, "Connection: close\r\n", NULL, NULL);
        s_kick = true;
    } else if (!strcmp(m, "POST") || !strcmp(m, "PAUSE")) {
        reply(sock, r, 200, extra, NULL, NULL);
    } else {
        reply(sock, r, 501, extra, NULL, NULL);
    }
}

static void session_end(void)
{
    end_stream();
    if (s_client >= 0) {
        close(s_client);
        s_client = -1;
    }
    s_session = false;
    s_kick = false;
    s_client_name[0] = '\0';
}

static void serve_client(int c)
{
    static EXT_RAM_BSS_ATTR rtsp_req_t req; /* RTSP task only */
    size_t have = 0, skip = 0;
    for (;;) {
        if (s_kick) {
            return;
        }
        fd_set fds;
        FD_ZERO(&fds);
        FD_SET(c, &fds);
        FD_SET(s_listen, &fds);
        struct timeval tv = {.tv_sec = 1, .tv_usec = 0};
        const int r = select((c > s_listen ? c : s_listen) + 1, &fds, NULL, NULL, &tv);
        if (r < 0) {
            return;
        }
        if (r == 0) {
            continue;
        }
        if (FD_ISSET(s_listen, &fds)) {
            return; /* a new sender: it takes over */
        }
        const int n = recv(c, s_rx + have, RX_CAP - have, 0);
        if (n <= 0) {
            return;
        }
        have += (size_t)n;
        for (;;) {
            if (skip) {
                const size_t k = skip < have ? skip : have;
                memmove(s_rx, s_rx + k, have - k);
                have -= k;
                skip -= k;
                if (skip) {
                    break;
                }
            }
            const long used = rtsp_parse(s_rx, have, MAX_BODY, &req);
            if (used < 0) {
                ESP_LOGW(TAG, "bad RTSP request - closing");
                return;
            }
            if (used == 0) {
                if (have >= RX_CAP) {
                    return;
                }
                break;
            }
            ESP_LOGD(TAG, "%s %s", req.method, req.uri);
            if (req.body_skipped) {
                skip = req.body_len; /* cover art: thrown away */
            }
            handle(c, &req);
            memmove(s_rx, s_rx + used, have - (size_t)used);
            have -= (size_t)used;
            if (s_kick) {
                return;
            }
        }
    }
}

static int listen_open(void)
{
    int s = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (s < 0) {
        return -1;
    }
    int one = 1;
    setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    struct sockaddr_in a = {.sin_family = AF_INET, .sin_port = htons(RTSP_PORT), .sin_addr.s_addr = htonl(INADDR_ANY)};
    if (bind(s, (struct sockaddr *)&a, sizeof(a)) != 0 || listen(s, 2) != 0) {
        close(s);
        return -1;
    }
    return s;
}

static void rtsp_task(void *arg)
{
    (void)arg;
    for (;;) {
        if (!s_enabled || !wifi_manager_connected()) {
            if (s_client >= 0) {
                session_end();
            }
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }
        if (s_listen < 0) {
            s_listen = listen_open();
            if (s_listen < 0) {
                ESP_LOGE(TAG, "cannot listen on %d", RTSP_PORT);
                vTaskDelay(pdMS_TO_TICKS(5000));
                continue;
            }
            s_running = true;
        }
        fd_set fds;
        FD_ZERO(&fds);
        FD_SET(s_listen, &fds);
        struct timeval tv = {.tv_sec = 1, .tv_usec = 0};
        if (select(s_listen + 1, &fds, NULL, NULL, &tv) <= 0) {
            continue;
        }
        struct sockaddr_in peer;
        socklen_t pl = sizeof(peer);
        const int c = accept(s_listen, (struct sockaddr *)&peer, &pl);
        if (c < 0) {
            continue;
        }
        if (s_client >= 0) {
            session_end(); /* the previous sender */
        }
        int one = 1;
        setsockopt(c, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
        s_peer = peer;
        s_client = c;
        s_session = true;
        s_kick = false;
        ESP_LOGI(TAG, "sender %s connected", inet_ntoa(peer.sin_addr));
        serve_client(c); /* returns when the sender leaves, is kicked, or a new one connects (it takes over) */
        session_end();
    }
}

/* ------------------------------------------------------------------ mDNS / API */

static void announce(bool up, const char *ip)
{
    (void)ip;
    if (!up || !s_enabled || s_mdns_added) {
        return;
    }
    wifi_status_t ws;
    wifi_manager_get_status(&ws);
    uint8_t mac[6];
    if (!parse_mac(ws.mac, mac)) {
        ESP_LOGW(TAG, "no MAC address - not announced");
        return;
    }
    esp_err_t err = mdns_init();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGW(TAG, "mDNS: %s", esp_err_to_name(err));
        return;
    }
    char inst[40];
    snprintf(inst, sizeof(inst), "%02X%02X%02X%02X%02X%02X@" AP_NAME, mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    mdns_txt_item_t txt[] = {
        {"txtvers", "1"}, {"ch", "2"},    {"cn", "0,1"},    {"et", "0,1"},     {"ek", "1"},
        {"sv", "false"},  {"da", "true"}, {"sr", "44100"},  {"ss", "16"},      {"pw", "false"},
        {"vn", "3"},      {"tp", "UDP"},  {"md", "0,1,2"},  {"vs", "130.14"},  {"am", "SDR7B"},
        {"sf", "0x4"},
    };
    err = mdns_service_add(inst, "_raop", "_tcp", RTSP_PORT, txt, sizeof(txt) / sizeof(txt[0]));
    if (err == ESP_OK) {
        s_mdns_added = true;
        ESP_LOGI(TAG, "announced as %s", inst);
        msglog_add(MSG_SYS, "AirPlay: ready as \"" AP_NAME "\"");
    } else {
        ESP_LOGW(TAG, "mDNS service: %s", esp_err_to_name(err));
    }
}

void raop_set_enabled(bool on)
{
    s_enabled = on;
    nvs_handle_t h;
    if (nvs_open("airplay", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, "on", on ? 1 : 0);
        nvs_commit(h);
        nvs_close(h);
    }
    if (!on) {
        if (s_client >= 0) {
            s_kick = true;
            shutdown(s_client, SHUT_RDWR);
        }
        if (s_mdns_added) {
            mdns_service_remove("_raop", "_tcp");
            s_mdns_added = false;
        }
        if (s_listen >= 0) {
            close(s_listen);
            s_listen = -1;
        }
        s_running = false;
    } else if (wifi_manager_connected()) {
        wifi_status_t ws;
        wifi_manager_get_status(&ws);
        announce(true, ws.ip);
    }
}

void raop_get_status(raop_status_t *o)
{
    memset(o, 0, sizeof(*o));
    o->enabled = s_enabled;
    o->running = s_running;
    o->session = s_session;
    o->streaming = s_streaming;
    snprintf(o->client, sizeof(o->client), "%s", s_client_name);
    snprintf(o->codec, sizeof(o->codec), "%s", s_codec);
    o->packets = s_packets;
    o->lost = s_lost;
    o->resent = s_resent;
    o->resent_rx = s_resent_rx;
    o->peer_ctrl = s_peer_ctrl;
    o->peer_timing = s_peer_timing;
    o->late = s_late;
    o->decode_errors = s_decode_err;
    snprintf(o->name, sizeof(o->name), "%s", AP_NAME);
}

void raop_init(void)
{
    if (s_rtsp_task) {
        return;
    }
    nvs_handle_t h;
    if (nvs_open("airplay", NVS_READONLY, &h) == ESP_OK) {
        uint8_t v;
        if (nvs_get_u8(h, "on", &v) == ESP_OK) {
            s_enabled = v != 0;
        }
        nvs_close(h);
    }
    s_lock = xSemaphoreCreateMutex();
    s_alac = heap_caps_calloc(1, sizeof(alac_t), MALLOC_CAP_SPIRAM);
    s_rb = heap_caps_calloc(RB, sizeof(slot_t), MALLOC_CAP_SPIRAM);
    s_pkt = heap_caps_malloc(8192 + 16, MALLOC_CAP_SPIRAM);
    s_dec = heap_caps_malloc(8192 + 16, MALLOC_CAP_SPIRAM);
    s_pcm = heap_caps_malloc(2 * FRAME_MAX * sizeof(int16_t), MALLOC_CAP_SPIRAM);
    s_rx = heap_caps_malloc(RX_CAP, MALLOC_CAP_SPIRAM);
    if (!s_lock || !s_alac || !s_rb || !s_pkt || !s_dec || !s_pcm || !s_rx) {
        ESP_LOGE(TAG, "out of memory - no AirPlay");
        return;
    }
    if (xTaskCreatePinnedToCoreWithCaps(rtsp_task, "raop_rtsp", 10 * 1024, NULL, 6, &s_rtsp_task, 0,
                                        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS ||
        xTaskCreatePinnedToCoreWithCaps(rtp_task, "raop_rtp", 8 * 1024, NULL, 14, &s_rtp_task, 0,
                                        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS) {
        ESP_LOGE(TAG, "no task - no AirPlay");
        return;
    }
    wifi_manager_on_ip(announce);
    ESP_LOGI(TAG, "AirPlay receiver %s", s_enabled ? "on" : "off");
}
