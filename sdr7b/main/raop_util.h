/*
 * AirPlay (RAOP) helpers without ESP-IDF dependencies (host-tested, tests/host/test_raop.c): RTSP request parsing,
 * SDP / Transport / parameter parsing, DMAP metadata, base64 (AirPlay leaves out the '=' padding), the
 * Apple-Challenge message, RTP sequence arithmetic.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RTSP_MAX_HEADERS 24

typedef struct {
    char method[24];
    char uri[160];
    int cseq;
    int nhdr;
    char *name[RTSP_MAX_HEADERS];
    char *value[RTSP_MAX_HEADERS];
    const uint8_t *body; /* points into the parse buffer */
    size_t body_len;
    bool body_skipped;   /* longer than max_body: not kept - the caller discards body_len bytes after the head */
    char head[2048];     /* copy of the request line + headers (names / values point here) */
} rtsp_req_t;

/** Parse one request from buf[0..len). Returns the bytes it occupies (head + body) when complete, 0 when more data
 * is needed, -1 when it is not RTSP / the head is too big (> 2 KB). A body longer than max_body (cover art) is not
 * kept: body_skipped is set, the return value covers the head only and body_len bytes follow to be thrown away. */
long rtsp_parse(const uint8_t *buf, size_t len, size_t max_body, rtsp_req_t *r);
/** Header value (case-insensitive name), NULL if absent. */
const char *rtsp_header(const rtsp_req_t *r, const char *name);

typedef struct {
    char codec[24];      /* "AppleLossless", "L16", "mpeg4-generic" */
    int payload;         /* RTP payload type */
    uint32_t rate;
    int channels;
    char fmtp[96];       /* after "a=fmtp:<pt> " */
    uint8_t aeskey_enc[512]; /* RSA-encrypted AES key (decoded) */
    size_t aeskey_enc_len;
    uint8_t aesiv[16];
    bool has_iv;
    uint32_t min_latency;
} raop_sdp_t;

bool raop_sdp_parse(const char *sdp, size_t len, raop_sdp_t *out);
/** "...;control_port=6001;timing_port=6002" -> ports (0 if absent). */
void raop_transport_ports(const char *transport, int *control_port, int *timing_port);
/** "volume: -11.5" -> dB (true if found). */
bool raop_param_volume(const char *body, size_t len, float *db);
/** "progress: start/current/end" (RTP time) -> true if found. */
bool raop_param_progress(const char *body, size_t len, uint32_t *start, uint32_t *cur, uint32_t *end);
/** "RTP-Info: seq=123;rtptime=456" -> seq (true if found). */
bool raop_rtp_info_seq(const char *rtp_info, uint16_t *seq);

typedef struct {
    char title[96], artist[64], album[64];
} raop_meta_t;
/** DMAP-tagged metadata (an 'mlit' item or its contents): minm / asar / asal. Unknown tags are skipped. */
bool raop_dmap_parse(const uint8_t *p, size_t len, raop_meta_t *m);

/** Base64 decode, padding optional, whitespace skipped. Returns the bytes written, or -1 (bad input / too long). */
long b64_decode(const char *in, size_t in_len, uint8_t *out, size_t cap);
/** Base64 encode without '=' padding (the AirPlay way). Returns the length (out NUL-terminated). */
size_t b64_encode_nopad(const uint8_t *in, size_t len, char *out, size_t cap);

/** The Apple-Challenge message to sign: challenge + IP (4 or 16 bytes) + MAC (6), zero-padded to 32 bytes.
 * Returns its length (>= 32), 0 if the challenge is not 16 bytes. */
size_t raop_challenge_msg(const uint8_t *challenge, size_t clen, const uint8_t *ip, size_t ip_len,
                          const uint8_t mac[6], uint8_t *out, size_t cap);

/** a - b for 16-bit RTP sequence numbers (-32768..32767). */
static inline int16_t rtp_seq_diff(uint16_t a, uint16_t b)
{
    return (int16_t)(uint16_t)(a - b);
}

#ifdef __cplusplus
}
#endif
