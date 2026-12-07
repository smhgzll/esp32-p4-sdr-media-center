#include "raop_util.h"

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

/* ------------------------------------------------------------------ RTSP */

static const uint8_t *find_crlfcrlf(const uint8_t *p, size_t len)
{
    for (size_t i = 0; i + 3 < len; i++) {
        if (p[i] == '\r' && p[i + 1] == '\n' && p[i + 2] == '\r' && p[i + 3] == '\n') {
            return p + i;
        }
    }
    return NULL;
}

static char *trim(char *s)
{
    while (*s == ' ' || *s == '\t') {
        s++;
    }
    char *e = s + strlen(s);
    while (e > s && (e[-1] == ' ' || e[-1] == '\t' || e[-1] == '\r')) {
        *--e = '\0';
    }
    return s;
}

long rtsp_parse(const uint8_t *buf, size_t len, size_t max_body, rtsp_req_t *r)
{
    const uint8_t *end = find_crlfcrlf(buf, len);
    if (!end) {
        return len > sizeof(r->head) ? -1 : 0;
    }
    const size_t head_len = (size_t)(end - buf);
    if (head_len + 1 > sizeof(r->head)) {
        return -1;
    }
    memcpy(r->head, buf, head_len);
    r->head[head_len] = '\0';
    r->nhdr = 0;
    r->cseq = -1;
    r->body = NULL;
    r->body_len = 0;
    r->body_skipped = false;
    /* request line */
    char *save = NULL;
    char *line = strtok_r(r->head, "\n", &save);
    if (!line) {
        return -1;
    }
    char proto[16];
    if (sscanf(line, "%23s %159s %15s", r->method, r->uri, proto) != 3 ||
        (strncmp(proto, "RTSP/", 5) != 0 && strncmp(proto, "HTTP/", 5) != 0)) {
        return -1;
    }
    size_t clen = 0;
    while ((line = strtok_r(NULL, "\n", &save)) != NULL) {
        char *colon = strchr(line, ':');
        if (!colon) {
            continue;
        }
        *colon = '\0';
        char *name = trim(line), *value = trim(colon + 1);
        if (r->nhdr < RTSP_MAX_HEADERS) {
            r->name[r->nhdr] = name;
            r->value[r->nhdr] = value;
            r->nhdr++;
        }
        if (!strcasecmp(name, "CSeq")) {
            r->cseq = atoi(value);
        } else if (!strcasecmp(name, "Content-Length")) {
            const long v = strtol(value, NULL, 10);
            if (v < 0) {
                return -1;
            }
            clen = (size_t)v;
        }
    }
    if (clen > max_body) {
        r->body_len = clen;
        r->body_skipped = true;
        return (long)(head_len + 4);
    }
    const size_t total = head_len + 4 + clen;
    if (len < total) {
        return 0;
    }
    r->body = clen ? buf + head_len + 4 : NULL;
    r->body_len = clen;
    return (long)total;
}

const char *rtsp_header(const rtsp_req_t *r, const char *name)
{
    for (int i = 0; i < r->nhdr; i++) {
        if (!strcasecmp(r->name[i], name)) {
            return r->value[i];
        }
    }
    return NULL;
}

/* ------------------------------------------------------------------ SDP / parameters */

/* copy the line at p (until \r or \n) into b */
static const char *get_line(const char *p, const char *end, char *b, size_t cap)
{
    size_t n = 0;
    while (p < end && *p != '\r' && *p != '\n') {
        if (n + 1 < cap) {
            b[n++] = *p;
        }
        p++;
    }
    b[n] = '\0';
    while (p < end && (*p == '\r' || *p == '\n')) {
        p++;
    }
    return p;
}

bool raop_sdp_parse(const char *sdp, size_t len, raop_sdp_t *o)
{
    memset(o, 0, sizeof(*o));
    o->payload = -1;
    const char *p = sdp, *end = sdp + len;
    char line[768];
    bool media = false;
    while (p < end) {
        p = get_line(p, end, line, sizeof(line));
        if (!strncmp(line, "m=audio", 7)) {
            media = true;
            const char *last = strrchr(line, ' ');
            if (last) {
                o->payload = atoi(last + 1);
            }
        } else if (!strncmp(line, "a=rtpmap:", 9)) {
            const char *sp = strchr(line + 9, ' ');
            if (sp) {
                char codec[64] = "";
                unsigned rate = 0, ch = 0;
                const int n = sscanf(sp + 1, "%63[^/]/%u/%u", codec, &rate, &ch);
                if (n >= 1) {
                    snprintf(o->codec, sizeof(o->codec), "%s", codec);
                }
                if (n >= 2) {
                    o->rate = rate;
                }
                if (n >= 3) {
                    o->channels = (int)ch;
                }
            }
        } else if (!strncmp(line, "a=fmtp:", 7)) {
            const char *sp = strchr(line + 7, ' ');
            snprintf(o->fmtp, sizeof(o->fmtp), "%s", sp ? sp + 1 : "");
        } else if (!strncmp(line, "a=rsaaeskey:", 12)) {
            const long n = b64_decode(line + 12, strlen(line + 12), o->aeskey_enc, sizeof(o->aeskey_enc));
            o->aeskey_enc_len = n > 0 ? (size_t)n : 0;
        } else if (!strncmp(line, "a=aesiv:", 8)) {
            uint8_t iv[32];
            const long n = b64_decode(line + 8, strlen(line + 8), iv, sizeof(iv));
            if (n == 16) {
                memcpy(o->aesiv, iv, 16);
                o->has_iv = true;
            }
        } else if (!strncmp(line, "a=min-latency:", 14)) {
            o->min_latency = (uint32_t)strtoul(line + 14, NULL, 10);
        }
    }
    if (!strcmp(o->codec, "AppleLossless") && o->fmtp[0]) {
        /* rate and channels from the fmtp: frame, version, depth, pb, mb, kb, channels, run, max, avg, rate */
        unsigned v[11];
        if (sscanf(o->fmtp, "%u %u %u %u %u %u %u %u %u %u %u", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5], &v[6],
                   &v[7], &v[8], &v[9], &v[10]) == 11) {
            o->channels = (int)v[6];
            o->rate = v[10];
        }
    }
    if (!o->rate) {
        o->rate = 44100;
    }
    if (!o->channels) {
        o->channels = 2;
    }
    return media && o->codec[0];
}

void raop_transport_ports(const char *t, int *control_port, int *timing_port)
{
    *control_port = *timing_port = 0;
    if (!t) {
        return;
    }
    const char *c = strstr(t, "control_port=");
    const char *m = strstr(t, "timing_port=");
    if (c) {
        *control_port = atoi(c + 13);
    }
    if (m) {
        *timing_port = atoi(m + 12);
    }
}

static bool find_param(const char *body, size_t len, const char *key, char *val, size_t cap)
{
    const char *p = body, *end = body + len;
    char line[160];
    const size_t kl = strlen(key);
    while (p < end) {
        p = get_line(p, end, line, sizeof(line));
        if (!strncasecmp(line, key, kl) && line[kl] == ':') {
            snprintf(val, cap, "%s", trim(line + kl + 1));
            return true;
        }
    }
    return false;
}

bool raop_param_volume(const char *body, size_t len, float *db)
{
    char v[32];
    if (!find_param(body, len, "volume", v, sizeof(v))) {
        return false;
    }
    char *e;
    const float f = strtof(v, &e);
    if (e == v) {
        return false;
    }
    *db = f;
    return true;
}

bool raop_param_progress(const char *body, size_t len, uint32_t *start, uint32_t *cur, uint32_t *end)
{
    char v[64];
    unsigned long a, b, c;
    if (!find_param(body, len, "progress", v, sizeof(v)) || sscanf(v, "%lu/%lu/%lu", &a, &b, &c) != 3) {
        return false;
    }
    *start = (uint32_t)a;
    *cur = (uint32_t)b;
    *end = (uint32_t)c;
    return true;
}

bool raop_rtp_info_seq(const char *ri, uint16_t *seq)
{
    if (!ri) {
        return false;
    }
    const char *s = strstr(ri, "seq=");
    if (!s) {
        return false;
    }
    *seq = (uint16_t)strtoul(s + 4, NULL, 10);
    return true;
}

/* ------------------------------------------------------------------ DMAP */

static void copy_utf8(char *dst, size_t cap, const uint8_t *src, size_t n)
{
    if (n > cap - 1) {
        n = cap - 1;
        /* do not cut a UTF-8 character */
        while (n > 0 && (src[n] & 0xC0) == 0x80) {
            n--;
        }
    }
    for (size_t i = 0; i < n; i++) {
        dst[i] = src[i] < 0x20 ? ' ' : (char)src[i];
    }
    dst[n] = '\0';
}

static bool dmap_walk(const uint8_t *p, size_t len, raop_meta_t *m, int depth)
{
    bool any = false;
    size_t off = 0;
    while (off + 8 <= len) {
        const uint8_t *t = p + off;
        const uint32_t n = (uint32_t)t[4] << 24 | (uint32_t)t[5] << 16 | (uint32_t)t[6] << 8 | t[7];
        if (n > len - off - 8) {
            break; /* truncated */
        }
        const uint8_t *v = t + 8;
        if (!memcmp(t, "mlit", 4) && depth < 3) {
            any |= dmap_walk(v, n, m, depth + 1);
        } else if (!memcmp(t, "minm", 4)) {
            copy_utf8(m->title, sizeof(m->title), v, n);
            any = true;
        } else if (!memcmp(t, "asar", 4)) {
            copy_utf8(m->artist, sizeof(m->artist), v, n);
            any = true;
        } else if (!memcmp(t, "asal", 4)) {
            copy_utf8(m->album, sizeof(m->album), v, n);
            any = true;
        }
        off += 8 + n;
    }
    return any;
}

bool raop_dmap_parse(const uint8_t *p, size_t len, raop_meta_t *m)
{
    memset(m, 0, sizeof(*m));
    return dmap_walk(p, len, m, 0);
}

/* ------------------------------------------------------------------ base64 */

static int b64v(int c)
{
    if (c >= 'A' && c <= 'Z') {
        return c - 'A';
    }
    if (c >= 'a' && c <= 'z') {
        return c - 'a' + 26;
    }
    if (c >= '0' && c <= '9') {
        return c - '0' + 52;
    }
    if (c == '+') {
        return 62;
    }
    if (c == '/') {
        return 63;
    }
    return -1;
}

long b64_decode(const char *in, size_t n, uint8_t *out, size_t cap)
{
    uint32_t acc = 0;
    int bits = 0;
    size_t w = 0;
    for (size_t i = 0; i < n; i++) {
        const int c = (unsigned char)in[i];
        if (c == '=') {
            break;
        }
        if (isspace(c)) {
            continue;
        }
        const int v = b64v(c);
        if (v < 0) {
            return -1;
        }
        acc = (acc << 6) | (uint32_t)v;
        bits += 6;
        if (bits >= 8) {
            bits -= 8;
            if (w >= cap) {
                return -1;
            }
            out[w++] = (uint8_t)(acc >> bits);
        }
    }
    return (long)w;
}

size_t b64_encode_nopad(const uint8_t *in, size_t len, char *out, size_t cap)
{
    static const char t[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    size_t w = 0;
    uint32_t acc = 0;
    int bits = 0;
    for (size_t i = 0; i < len; i++) {
        acc = (acc << 8) | in[i];
        bits += 8;
        while (bits >= 6) {
            bits -= 6;
            if (w + 1 < cap) {
                out[w++] = t[(acc >> bits) & 63];
            }
        }
    }
    if (bits > 0 && w + 1 < cap) {
        out[w++] = t[(acc << (6 - bits)) & 63];
    }
    if (cap) {
        out[w < cap ? w : cap - 1] = '\0';
    }
    return w;
}

/* ------------------------------------------------------------------ Apple-Challenge */

size_t raop_challenge_msg(const uint8_t *challenge, size_t clen, const uint8_t *ip, size_t ip_len,
                          const uint8_t mac[6], uint8_t *out, size_t cap)
{
    if (clen != 16 || (ip_len != 4 && ip_len != 16)) {
        return 0;
    }
    const size_t n = clen + ip_len + 6;
    const size_t total = n < 32 ? 32 : n;
    if (cap < total) {
        return 0;
    }
    memset(out, 0, total);
    memcpy(out, challenge, clen);
    memcpy(out + clen, ip, ip_len);
    memcpy(out + clen + ip_len, mac, 6);
    return total;
}
