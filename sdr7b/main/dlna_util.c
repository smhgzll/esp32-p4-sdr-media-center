#include "dlna_util.h"

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

/* ------------------------------------------------------------------ XML */

/* is p at "<tag" or "<prefix:tag" followed by '>', ' ' or '/' ? returns the end of the name */
static const char *open_tag(const char *p, const char *end, const char *tag)
{
    if (p >= end || *p != '<' || p[1] == '/' || p[1] == '?' || p[1] == '!') {
        return NULL;
    }
    const char *n = p + 1, *e = n;
    while (e < end && *e != '>' && *e != ' ' && *e != '/' && *e != '\t' && *e != '\r' && *e != '\n') {
        e++;
    }
    const char *local = n;
    for (const char *q = n; q < e; q++) {
        if (*q == ':') {
            local = q + 1;
        }
    }
    const size_t tl = strlen(tag);
    if ((size_t)(e - local) != tl || strncmp(local, tag, tl) != 0) {
        return NULL;
    }
    return e;
}

static void copy_out(char *out, size_t cap, const char *s, size_t n)
{
    if (!cap) {
        return;
    }
    if (n > cap - 1) {
        n = cap - 1;
    }
    memcpy(out, s, n);
    out[n] = '\0';
}

bool xml_get(const char *xml, size_t len, const char *tag, char *out, size_t cap)
{
    const char *end = xml + len;
    for (const char *p = xml; p < end; p++) {
        if (*p != '<') {
            continue;
        }
        const char *ne = open_tag(p, end, tag);
        if (!ne) {
            continue;
        }
        const char *gt = memchr(ne, '>', (size_t)(end - ne));
        if (!gt) {
            return false;
        }
        if (gt > ne && gt[-1] == '/') {
            copy_out(out, cap, "", 0); /* <tag/> */
            return true;
        }
        const char *body = gt + 1;
        /* the matching close tag "</...tag>" */
        for (const char *q = body; q < end; q++) {
            if (q[0] == '<' && q + 1 < end && q[1] == '/') {
                const char *n = q + 2, *e = n;
                while (e < end && *e != '>') {
                    e++;
                }
                const char *local = n;
                for (const char *r = n; r < e; r++) {
                    if (*r == ':') {
                        local = r + 1;
                    }
                }
                if ((size_t)(e - local) == strlen(tag) && !strncmp(local, tag, strlen(tag))) {
                    copy_out(out, cap, body, (size_t)(q - body));
                    return true;
                }
            }
        }
        return false;
    }
    return false;
}

bool xml_get_attr(const char *xml, size_t len, const char *tag, const char *attr, char *out, size_t cap)
{
    const char *end = xml + len;
    const size_t al = strlen(attr);
    for (const char *p = xml; p < end; p++) {
        if (*p != '<') {
            continue;
        }
        const char *ne = open_tag(p, end, tag);
        if (!ne) {
            continue;
        }
        const char *gt = memchr(ne, '>', (size_t)(end - ne));
        if (!gt) {
            return false;
        }
        for (const char *q = ne; q + al + 2 < gt; q++) {
            if ((q[-1] == ' ' || q[-1] == '\t' || q[-1] == '\n') && !strncmp(q, attr, al) && q[al] == '=' &&
                (q[al + 1] == '"' || q[al + 1] == '\'')) {
                const char quote = q[al + 1];
                const char *v = q + al + 2;
                const char *ve = memchr(v, quote, (size_t)(gt - v));
                if (!ve) {
                    return false;
                }
                copy_out(out, cap, v, (size_t)(ve - v));
                return true;
            }
        }
        return false;
    }
    return false;
}

static size_t utf8_put(char *d, uint32_t c)
{
    if (c < 0x80) {
        d[0] = (char)c;
        return 1;
    }
    if (c < 0x800) {
        d[0] = (char)(0xC0 | (c >> 6));
        d[1] = (char)(0x80 | (c & 0x3F));
        return 2;
    }
    if (c < 0x10000) {
        d[0] = (char)(0xE0 | (c >> 12));
        d[1] = (char)(0x80 | ((c >> 6) & 0x3F));
        d[2] = (char)(0x80 | (c & 0x3F));
        return 3;
    }
    if (c < 0x110000) {
        d[0] = (char)(0xF0 | (c >> 18));
        d[1] = (char)(0x80 | ((c >> 12) & 0x3F));
        d[2] = (char)(0x80 | ((c >> 6) & 0x3F));
        d[3] = (char)(0x80 | (c & 0x3F));
        return 4;
    }
    d[0] = '?';
    return 1;
}

size_t xml_unescape(char *s)
{
    char *r = s, *w = s;
    while (*r) {
        if (*r != '&') {
            *w++ = *r++;
            continue;
        }
        const char *semi = strchr(r, ';');
        if (!semi || semi - r > 10) {
            *w++ = *r++;
            continue;
        }
        const size_t n = (size_t)(semi - r - 1);
        const char *e = r + 1;
        if (n == 2 && !strncmp(e, "lt", 2)) {
            *w++ = '<';
        } else if (n == 2 && !strncmp(e, "gt", 2)) {
            *w++ = '>';
        } else if (n == 3 && !strncmp(e, "amp", 3)) {
            *w++ = '&';
        } else if (n == 4 && !strncmp(e, "quot", 4)) {
            *w++ = '"';
        } else if (n == 4 && !strncmp(e, "apos", 4)) {
            *w++ = '\'';
        } else if (n >= 2 && e[0] == '#') {
            char *endp;
            const unsigned long c = (e[1] == 'x' || e[1] == 'X') ? strtoul(e + 2, &endp, 16) : strtoul(e + 1, &endp, 10);
            if (endp != semi || c == 0) {
                *w++ = *r++;
                continue;
            }
            w += utf8_put(w, (uint32_t)c); /* never longer than the entity */
        } else {
            *w++ = *r++;
            continue;
        }
        r = (char *)semi + 1;
    }
    *w = '\0';
    return (size_t)(w - s);
}

size_t xml_escape(char *out, size_t cap, const char *in)
{
    size_t w = 0;
    if (!cap) {
        return 0;
    }
    for (const char *p = in ? in : ""; *p; p++) {
        const char *rep = NULL;
        switch (*p) {
        case '&':
            rep = "&amp;";
            break;
        case '<':
            rep = "&lt;";
            break;
        case '>':
            rep = "&gt;";
            break;
        case '"':
            rep = "&quot;";
            break;
        case '\'':
            rep = "&apos;";
            break;
        default:
            break;
        }
        const size_t n = rep ? strlen(rep) : 1;
        if (w + n + 1 > cap) {
            break;
        }
        if (rep) {
            memcpy(out + w, rep, n);
        } else {
            out[w] = *p;
        }
        w += n;
    }
    out[w] = '\0';
    return w;
}

/* ------------------------------------------------------------------ times */

bool dlna_parse_time(const char *s, uint32_t *ms)
{
    if (!s) {
        return false;
    }
    while (*s == ' ' || *s == '+') {
        s++;
    }
    unsigned long f[3] = {0, 0, 0};
    int nf = 0;
    const char *p = s;
    while (nf < 3) {
        if (!isdigit((unsigned char)*p)) {
            return false;
        }
        char *e;
        f[nf++] = strtoul(p, &e, 10);
        p = e;
        if (*p != ':') {
            break;
        }
        p++;
    }
    unsigned long frac_ms = 0;
    if (*p == '.') {
        p++;
        unsigned long scale = 100;
        while (isdigit((unsigned char)*p)) {
            frac_ms += (unsigned long)(*p - '0') * scale;
            scale /= 10;
            p++;
        }
    }
    if (*p && *p != ' ') {
        return false;
    }
    unsigned long h = 0, m = 0, sec = 0;
    if (nf == 3) {
        h = f[0];
        m = f[1];
        sec = f[2];
    } else if (nf == 2) {
        m = f[0];
        sec = f[1];
    } else {
        sec = f[0];
    }
    if (m > 59 && nf == 3) {
        return false;
    }
    *ms = (uint32_t)(((h * 60 + m) * 60 + sec) * 1000 + frac_ms);
    return true;
}

void dlna_fmt_time(uint32_t s, char *out, size_t cap)
{
    snprintf(out, cap, "%u:%02u:%02u", (unsigned)(s / 3600), (unsigned)(s / 60 % 60), (unsigned)(s % 60));
}

/* ------------------------------------------------------------------ formats */

const char *dlna_fmt_name(dlna_fmt_t f)
{
    static const char *n[] = {"unknown", "MP3", "AAC", "FLAC", "WAV", "PCM", "MP4/M4A", "Ogg"};
    return (unsigned)f < sizeof(n) / sizeof(n[0]) ? n[f] : "?";
}

static bool ends_with(const char *url, const char *ext)
{
    if (!url) {
        return false;
    }
    const char *q = strpbrk(url, "?#");
    const size_t n = q ? (size_t)(q - url) : strlen(url), el = strlen(ext);
    return n >= el && !strncasecmp(url + n - el, ext, el);
}

dlna_fmt_t dlna_format(const char *mime, const char *url, const uint8_t *h, size_t n)
{
    if (h && n >= 4) {
        if (!memcmp(h, "fLaC", 4)) {
            return DLNA_FMT_FLAC;
        }
        if (!memcmp(h, "OggS", 4)) {
            return DLNA_FMT_OGG;
        }
        if (n >= 12 && !memcmp(h, "RIFF", 4) && !memcmp(h + 8, "WAVE", 4)) {
            return DLNA_FMT_WAV;
        }
        if (n >= 8 && !memcmp(h + 4, "ftyp", 4)) {
            return DLNA_FMT_MP4;
        }
        if (!memcmp(h, "ID3", 3)) {
            return DLNA_FMT_MP3;
        }
        if (h[0] == 0xFF && (h[1] & 0xF6) == 0xF0) {
            return DLNA_FMT_AAC; /* ADTS sync, layer 0 */
        }
        if (h[0] == 0xFF && (h[1] & 0xE0) == 0xE0 && (h[1] & 0x06) != 0) {
            return DLNA_FMT_MP3; /* MPEG audio sync, layer I-III */
        }
    }
    if (mime) {
        if (!strncasecmp(mime, "audio/mpeg", 10) || !strncasecmp(mime, "audio/mp3", 9)) {
            return DLNA_FMT_MP3;
        }
        if (!strncasecmp(mime, "audio/aac", 9) || !strncasecmp(mime, "audio/aacp", 10) ||
            !strncasecmp(mime, "audio/x-aac", 11)) {
            return DLNA_FMT_AAC;
        }
        if (!strncasecmp(mime, "audio/flac", 10) || !strncasecmp(mime, "audio/x-flac", 12)) {
            return DLNA_FMT_FLAC;
        }
        if (!strncasecmp(mime, "audio/wav", 9) || !strncasecmp(mime, "audio/x-wav", 11) ||
            !strncasecmp(mime, "audio/wave", 10)) {
            return DLNA_FMT_WAV;
        }
        if (!strncasecmp(mime, "audio/L16", 9)) {
            return DLNA_FMT_L16;
        }
        if (!strncasecmp(mime, "audio/mp4", 9) || !strncasecmp(mime, "audio/x-m4a", 11)) {
            return DLNA_FMT_MP4;
        }
        if (!strncasecmp(mime, "audio/ogg", 9) || !strncasecmp(mime, "application/ogg", 15)) {
            return DLNA_FMT_OGG;
        }
    }
    if (ends_with(url, ".mp3")) {
        return DLNA_FMT_MP3;
    }
    if (ends_with(url, ".aac")) {
        return DLNA_FMT_AAC;
    }
    if (ends_with(url, ".flac")) {
        return DLNA_FMT_FLAC;
    }
    if (ends_with(url, ".wav")) {
        return DLNA_FMT_WAV;
    }
    if (ends_with(url, ".m4a") || ends_with(url, ".mp4")) {
        return DLNA_FMT_MP4;
    }
    if (ends_with(url, ".ogg") || ends_with(url, ".opus")) {
        return DLNA_FMT_OGG;
    }
    return DLNA_FMT_UNKNOWN;
}

void dlna_l16_params(const char *mime, uint32_t *rate, int *channels)
{
    *rate = 44100;
    *channels = 2;
    if (!mime) {
        return;
    }
    const char *r = strcasestr(mime, "rate=");
    const char *c = strcasestr(mime, "channels=");
    if (r) {
        *rate = (uint32_t)strtoul(r + 5, NULL, 10);
    }
    if (c) {
        *channels = atoi(c + 9);
    }
}

bool dlna_didl_meta(const char *d, size_t len, dlna_meta_t *m)
{
    memset(m, 0, sizeof(*m));
    bool any = xml_get(d, len, "title", m->title, sizeof(m->title));
    if (!xml_get(d, len, "artist", m->artist, sizeof(m->artist))) {
        xml_get(d, len, "creator", m->artist, sizeof(m->artist));
    }
    xml_get(d, len, "album", m->album, sizeof(m->album));
    xml_unescape(m->title);
    xml_unescape(m->artist);
    xml_unescape(m->album);
    char dur[32];
    if (xml_get_attr(d, len, "res", "duration", dur, sizeof(dur))) {
        dlna_parse_time(dur, &m->duration_ms);
    }
    return any || m->artist[0];
}

bool icy_title(const char *meta, size_t len, char *out, size_t cap)
{
    const char *k = "StreamTitle='";
    const size_t kl = strlen(k);
    for (size_t i = 0; i + kl <= len; i++) {
        if (!memcmp(meta + i, k, kl)) {
            const char *v = meta + i + kl;
            const char *end = meta + len;
            /* the value ends at "';" (titles may contain a single quote) */
            const char *q = v;
            while (q < end && !(q[0] == '\'' && (q + 1 == end || q[1] == ';' || q[1] == '\0'))) {
                q++;
            }
            copy_out(out, cap, v, (size_t)(q - v));
            return true;
        }
    }
    return false;
}

bool ssdp_msearch(const char *pkt, size_t len, char *st, size_t cap, int *mx)
{
    if (len < 10 || strncasecmp(pkt, "M-SEARCH ", 9) != 0) {
        return false;
    }
    st[0] = '\0';
    *mx = 1;
    char line[256];
    const char *p = pkt, *end = pkt + len;
    bool disc = false;
    while (p < end) {
        size_t n = 0;
        while (p < end && *p != '\n') {
            if (n + 1 < sizeof(line) && *p != '\r') {
                line[n++] = *p;
            }
            p++;
        }
        line[n] = '\0';
        p++;
        if (!strncasecmp(line, "ST:", 3)) {
            const char *v = line + 3;
            while (*v == ' ') {
                v++;
            }
            copy_out(st, cap, v, strlen(v));
        } else if (!strncasecmp(line, "MX:", 3)) {
            *mx = atoi(line + 3);
        } else if (!strncasecmp(line, "MAN:", 4) && strstr(line, "ssdp:discover")) {
            disc = true;
        }
    }
    return disc && st[0];
}

bool soap_action(const char *h, char *out, size_t cap)
{
    if (!h) {
        return false;
    }
    const char *hash = strrchr(h, '#');
    if (!hash) {
        return false;
    }
    const char *v = hash + 1;
    size_t n = 0;
    while (v[n] && v[n] != '"' && v[n] != ' ') {
        n++;
    }
    if (!n) {
        return false;
    }
    copy_out(out, cap, v, n);
    return true;
}

static uint32_t le32(const uint8_t *p)
{
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

bool wav_parse(const uint8_t *p, size_t n, uint32_t *rate, int *channels, int *bits, size_t *data_off)
{
    if (n < 12 || memcmp(p, "RIFF", 4) || memcmp(p + 8, "WAVE", 4)) {
        return false;
    }
    size_t off = 12;
    bool fmt = false;
    while (off + 8 <= n) {
        const uint32_t sz = le32(p + off + 4);
        if (!memcmp(p + off, "fmt ", 4) && off + 8 + 16 <= n) {
            const uint16_t tag = (uint16_t)(p[off + 8] | p[off + 9] << 8);
            *channels = p[off + 10] | p[off + 11] << 8;
            *rate = le32(p + off + 12);
            *bits = p[off + 22] | p[off + 23] << 8;
            fmt = tag == 1 || tag == 0xFFFE; /* PCM / extensible */
        } else if (!memcmp(p + off, "data", 4)) {
            *data_off = off + 8;
            return fmt;
        }
        off += 8 + sz + (sz & 1);
    }
    return false;
}
