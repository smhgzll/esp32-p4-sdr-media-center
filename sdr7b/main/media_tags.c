/*
 * Music file metadata without I/O. See media_tags.h.
 */
#include "media_tags.h"

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

/* ------------------------------------------------------------------ kinds */

static const char *ext_of(const char *name)
{
    const char *d = strrchr(name, '.');
    return d ? d + 1 : "";
}

mf_kind_t media_kind(const char *name)
{
    const char *e = ext_of(name);
    static const struct {
        const char *ext;
        mf_kind_t kind;
    } map[] = {
        {"wav", MF_KIND_WAV},   {"wave", MF_KIND_WAV},  {"aif", MF_KIND_AIFF},  {"aiff", MF_KIND_AIFF},
        {"mp3", MF_KIND_MP3},   {"mp2", MF_KIND_MP3},   {"flac", MF_KIND_FLAC}, {"aac", MF_KIND_AAC},
        {"adts", MF_KIND_AAC},  {"m3u", MF_KIND_M3U},   {"m3u8", MF_KIND_M3U},  {"m4a", MF_KIND_UNSUPPORTED_AUDIO},
        {"mp4", MF_KIND_UNSUPPORTED_AUDIO}, {"alac", MF_KIND_UNSUPPORTED_AUDIO}, {"ogg", MF_KIND_UNSUPPORTED_AUDIO},
        {"oga", MF_KIND_UNSUPPORTED_AUDIO}, {"opus", MF_KIND_UNSUPPORTED_AUDIO}, {"wma", MF_KIND_UNSUPPORTED_AUDIO},
        {"mod", MF_KIND_UNSUPPORTED_AUDIO}, {"xm", MF_KIND_UNSUPPORTED_AUDIO},   {"s3m", MF_KIND_UNSUPPORTED_AUDIO},
        {"it", MF_KIND_UNSUPPORTED_AUDIO},  {"mid", MF_KIND_UNSUPPORTED_AUDIO},  {"midi", MF_KIND_UNSUPPORTED_AUDIO},
        {"ape", MF_KIND_UNSUPPORTED_AUDIO}, {"wv", MF_KIND_UNSUPPORTED_AUDIO},   {"jpg", MF_KIND_IMAGE},
        {"jpeg", MF_KIND_IMAGE},            {"png", MF_KIND_IMAGE},              {"bmp", MF_KIND_IMAGE},
    };
    for (size_t i = 0; i < sizeof(map) / sizeof(map[0]); i++) {
        if (!strcasecmp(e, map[i].ext)) {
            return map[i].kind;
        }
    }
    return MF_KIND_NONE;
}

const char *media_kind_name(mf_kind_t k)
{
    switch (k) {
    case MF_KIND_WAV: return "WAV";
    case MF_KIND_AIFF: return "AIFF";
    case MF_KIND_MP3: return "MP3";
    case MF_KIND_FLAC: return "FLAC";
    case MF_KIND_AAC: return "AAC";
    case MF_KIND_M3U: return "M3U";
    case MF_KIND_IMAGE: return "Image";
    case MF_KIND_UNSUPPORTED_AUDIO: return "not supported";
    default: return "";
    }
}

bool media_kind_playable(mf_kind_t k)
{
    return k == MF_KIND_WAV || k == MF_KIND_AIFF || k == MF_KIND_MP3 || k == MF_KIND_FLAC || k == MF_KIND_AAC;
}

/* ------------------------------------------------------------------ text conversion */

static size_t put_utf8(char *o, size_t k, size_t cap, uint32_t c)
{
    char b[4];
    size_t n;
    if (c < 0x80) {
        b[0] = (char)c;
        n = 1;
    } else if (c < 0x800) {
        b[0] = (char)(0xC0 | (c >> 6));
        b[1] = (char)(0x80 | (c & 0x3F));
        n = 2;
    } else if (c < 0x10000) {
        b[0] = (char)(0xE0 | (c >> 12));
        b[1] = (char)(0x80 | ((c >> 6) & 0x3F));
        b[2] = (char)(0x80 | (c & 0x3F));
        n = 3;
    } else {
        b[0] = (char)(0xF0 | (c >> 18));
        b[1] = (char)(0x80 | ((c >> 12) & 0x3F));
        b[2] = (char)(0x80 | ((c >> 6) & 0x3F));
        b[3] = (char)(0x80 | (c & 0x3F));
        n = 4;
    }
    if (k + n >= cap) {
        return k; /* no partial sequences */
    }
    memcpy(o + k, b, n);
    return k + n;
}

/* ID3 text (encoding byte already removed) to UTF-8; stops at the terminator */
static void id3_text(int enc, const uint8_t *p, size_t len, char *out, size_t cap)
{
    size_t k = 0;
    if (enc == 0) { /* ISO-8859-1 */
        for (size_t i = 0; i < len && p[i]; i++) {
            k = put_utf8(out, k, cap, p[i]);
        }
    } else if (enc == 3) { /* UTF-8 */
        for (size_t i = 0; i < len && p[i] && k + 1 < cap; i++) {
            out[k++] = (char)p[i];
        }
        while (k > 0 && ((unsigned char)out[k - 1] & 0xC0) == 0x80) { /* cut sequence at the end? */
            size_t s = k - 1;
            while (s > 0 && ((unsigned char)out[s] & 0xC0) == 0x80) {
                s--;
            }
            const unsigned char lead = (unsigned char)out[s];
            const size_t need = lead >= 0xF0 ? 4 : lead >= 0xE0 ? 3 : lead >= 0xC0 ? 2 : 1;
            if (k - s < need) {
                k = s;
            }
            break;
        }
    } else { /* UTF-16 with BOM (1) or big-endian (2) */
        bool be = enc == 2;
        size_t i = 0;
        if (enc == 1 && len >= 2) {
            if (p[0] == 0xFF && p[1] == 0xFE) {
                be = false;
                i = 2;
            } else if (p[0] == 0xFE && p[1] == 0xFF) {
                be = true;
                i = 2;
            }
        }
        for (; i + 1 < len; i += 2) {
            uint32_t c = be ? (uint32_t)(p[i] << 8 | p[i + 1]) : (uint32_t)(p[i + 1] << 8 | p[i]);
            if (!c) {
                break;
            }
            if (c >= 0xD800 && c < 0xDC00 && i + 3 < len) {
                const uint32_t lo = be ? (uint32_t)(p[i + 2] << 8 | p[i + 3]) : (uint32_t)(p[i + 3] << 8 | p[i + 2]);
                if (lo >= 0xDC00 && lo < 0xE000) {
                    c = 0x10000 + ((c - 0xD800) << 10) + (lo - 0xDC00);
                    i += 2;
                }
            }
            k = put_utf8(out, k, cap, c);
        }
    }
    out[k] = 0;
    while (k > 0 && out[k - 1] == ' ') { /* ID3v1-style padding */
        out[--k] = 0;
    }
}

static bool valid_utf8(const uint8_t *p, size_t len)
{
    for (size_t i = 0; i < len && p[i];) {
        const uint8_t c = p[i];
        const size_t n = c < 0x80 ? 1 : (c & 0xE0) == 0xC0 ? 2 : (c & 0xF0) == 0xE0 ? 3 : (c & 0xF8) == 0xF0 ? 4 : 0;
        if (n == 0 || (n == 2 && c < 0xC2) || i + n > len) {
            return false;
        }
        for (size_t j = 1; j < n; j++) {
            if ((p[i + j] & 0xC0) != 0x80) {
                return false;
            }
        }
        i += n;
    }
    return true;
}

void media_text_8bit(const uint8_t *p, size_t len, char *out, size_t cap)
{
    if (!cap) {
        return;
    }
    id3_text(valid_utf8(p, len) ? 3 : 0, p, len, out, cap);
}

/* ------------------------------------------------------------------ ID3v2 */

static uint32_t syncsafe(const uint8_t *p)
{
    return (uint32_t)(p[0] & 0x7F) << 21 | (uint32_t)(p[1] & 0x7F) << 14 | (uint32_t)(p[2] & 0x7F) << 7 | (p[3] & 0x7F);
}

static uint32_t be32(const uint8_t *p)
{
    return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
}

size_t media_id3_size(const uint8_t *b, size_t len)
{
    if (len < 10 || memcmp(b, "ID3", 3) || b[3] < 2 || b[3] > 4 || (b[6] | b[7] | b[8] | b[9]) & 0x80) {
        return 0;
    }
    return 10 + syncsafe(b + 6) + ((b[5] & 0x10) ? 10 : 0);
}

/* FF 00 -> FF in place; returns the new length */
static size_t unsync(uint8_t *p, size_t len)
{
    size_t o = 0;
    for (size_t i = 0; i < len; i++) {
        p[o++] = p[i];
        if (p[i] == 0xFF && i + 1 < len && p[i + 1] == 0x00) {
            i++;
        }
    }
    return o;
}

static void text_frame(const uint8_t *d, size_t n, char *out, size_t cap)
{
    if (n >= 1) {
        id3_text(d[0], d + 1, n - 1, out, cap);
    }
}

static void picture_frame(const uint8_t *base, const uint8_t *d, size_t n, bool v22, media_tags_t *t)
{
    if (n < 4) {
        return;
    }
    const int enc = d[0];
    size_t i = 1;
    char mime[24] = "";
    if (v22) { /* "JPG" / "PNG" */
        if (n < 5) {
            return;
        }
        snprintf(mime, sizeof(mime), "image/%s", !strncasecmp((const char *)d + 1, "PNG", 3) ? "png" : "jpeg");
        i = 4;
    } else {
        size_t m = 0;
        while (i < n && d[i]) {
            if (m + 1 < sizeof(mime)) {
                mime[m++] = (char)tolower(d[i]);
            }
            i++;
        }
        mime[m] = 0;
        i++; /* NUL */
    }
    if (i >= n) {
        return;
    }
    const int type = d[i++];
    /* description, terminated by one NUL (or two for UTF-16) */
    if (enc == 1 || enc == 2) {
        while (i + 1 < n && (d[i] || d[i + 1])) {
            i += 2;
        }
        i += 2;
    } else {
        while (i < n && d[i]) {
            i++;
        }
        i++;
    }
    if (i >= n) {
        return;
    }
    /* front cover wins over other pictures; otherwise the first one */
    if (t->pic_len && (t->pic_type == 3 || type != 3)) {
        return;
    }
    if (!strcmp(mime, "image/jpg")) {
        snprintf(mime, sizeof(mime), "image/jpeg");
    }
    t->pic_off = (size_t)(d + i - base);
    t->pic_len = n - i;
    t->pic_type = type;
    snprintf(t->pic_mime, sizeof(t->pic_mime), "%s", mime);
}

bool media_id3_parse(uint8_t *buf, size_t len, media_tags_t *t)
{
    const size_t total = media_id3_size(buf, len);
    if (!total || total > len) {
        return false;
    }
    const int ver = buf[3];
    const uint8_t flags = buf[5];
    size_t end = 10 + syncsafe(buf + 6);
    size_t pos = 10;
    if (ver < 4 && (flags & 0x80)) { /* whole tag unsynchronised (2.2 / 2.3) */
        end = 10 + unsync(buf + 10, end - 10);
    }
    if (flags & 0x40) { /* extended header */
        if (ver == 3 && pos + 4 <= end) {
            pos += 4 + be32(buf + pos);
        } else if (ver == 4 && pos + 4 <= end) {
            pos += syncsafe(buf + pos);
        }
    }
    const bool v22 = ver == 2;
    const size_t hdr = v22 ? 6 : 10;
    while (pos + hdr <= end) {
        const uint8_t *h = buf + pos;
        if (!h[0]) {
            break; /* padding */
        }
        char id[5] = {0};
        memcpy(id, h, v22 ? 3 : 4);
        size_t fsize;
        uint16_t fflags = 0;
        if (v22) {
            fsize = (size_t)h[3] << 16 | (size_t)h[4] << 8 | h[5];
        } else {
            fsize = ver == 4 ? syncsafe(h + 4) : be32(h + 4);
            fflags = (uint16_t)(h[8] << 8 | h[9]);
        }
        pos += hdr;
        if (fsize == 0 || pos + fsize > end) {
            break;
        }
        uint8_t *d = buf + pos;
        size_t n = fsize;
        if (ver == 4) {
            if (fflags & 0x0001) { /* data length indicator */
                if (n < 4) {
                    pos += fsize;
                    continue;
                }
                d += 4;
                n -= 4;
            }
            if (fflags & 0x0002) {
                n = unsync(d, n);
            }
            if (fflags & 0x000C) { /* compressed / encrypted: skip */
                pos += fsize;
                continue;
            }
        } else if (ver == 3 && (fflags & 0x00C0)) {
            pos += fsize;
            continue;
        }
        char num[16];
        if (!strcmp(id, "TIT2") || !strcmp(id, "TT2")) {
            text_frame(d, n, t->title, sizeof(t->title));
        } else if (!strcmp(id, "TPE1") || !strcmp(id, "TP1")) {
            text_frame(d, n, t->artist, sizeof(t->artist));
        } else if ((!strcmp(id, "TPE2") || !strcmp(id, "TP2")) && !t->artist[0]) {
            text_frame(d, n, t->artist, sizeof(t->artist));
        } else if (!strcmp(id, "TALB") || !strcmp(id, "TAL")) {
            text_frame(d, n, t->album, sizeof(t->album));
        } else if (!strcmp(id, "TCON") || !strcmp(id, "TCO")) {
            text_frame(d, n, t->genre, sizeof(t->genre));
            /* "(13)Pop" / "(13)": keep the text part */
            if (t->genre[0] == '(') {
                const char *c = strchr(t->genre, ')');
                if (c && c[1]) {
                    memmove(t->genre, c + 1, strlen(c + 1) + 1);
                }
            }
        } else if (!strcmp(id, "TRCK") || !strcmp(id, "TRK")) {
            text_frame(d, n, num, sizeof(num));
            t->track = atoi(num);
        } else if (!strcmp(id, "TYER") || !strcmp(id, "TYE") || !strcmp(id, "TDRC")) {
            text_frame(d, n, num, sizeof(num));
            t->year = atoi(num);
        } else if (!strcmp(id, "APIC") || !strcmp(id, "PIC")) {
            picture_frame(buf, d, n, v22, t);
        }
        pos += fsize;
    }
    return true;
}

/* ------------------------------------------------------------------ Vorbis / FLAC */

void media_vorbis_comment(const char *c, size_t len, media_tags_t *t)
{
    const char *eq = memchr(c, '=', len);
    if (!eq) {
        return;
    }
    const size_t kl = (size_t)(eq - c), vl = len - kl - 1;
    char *dst = NULL;
    size_t cap = 0;
    char num[16];
    if (kl == 5 && !strncasecmp(c, "TITLE", 5)) {
        dst = t->title, cap = sizeof(t->title);
    } else if (kl == 6 && !strncasecmp(c, "ARTIST", 6)) {
        dst = t->artist, cap = sizeof(t->artist);
    } else if (kl == 11 && !strncasecmp(c, "ALBUMARTIST", 11) && !t->artist[0]) {
        dst = t->artist, cap = sizeof(t->artist);
    } else if (kl == 5 && !strncasecmp(c, "ALBUM", 5)) {
        dst = t->album, cap = sizeof(t->album);
    } else if (kl == 5 && !strncasecmp(c, "GENRE", 5)) {
        dst = t->genre, cap = sizeof(t->genre);
    } else if ((kl == 11 && !strncasecmp(c, "TRACKNUMBER", 11)) || (kl == 4 && !strncasecmp(c, "DATE", 4))) {
        dst = num, cap = sizeof(num);
    }
    if (!dst) {
        return;
    }
    size_t n = vl < cap - 1 ? vl : cap - 1;
    while (n > 0 && n < vl && ((unsigned char)eq[1 + n] & 0xC0) == 0x80) {
        n--; /* whole UTF-8 sequences only */
    }
    memcpy(dst, eq + 1, n);
    dst[n] = 0;
    if (dst == num) {
        if (kl == 4) {
            t->year = atoi(num);
        } else {
            t->track = atoi(num);
        }
    }
}

bool media_flac_picture(const uint8_t *b, size_t len, media_tags_t *t)
{
    if (len < 32) {
        return false;
    }
    const uint32_t type = be32(b);
    size_t i = 4;
    const uint32_t ml = be32(b + i);
    i += 4;
    if (ml > len - i) {
        return false;
    }
    char mime[24];
    const size_t mc = ml < sizeof(mime) - 1 ? ml : sizeof(mime) - 1;
    memcpy(mime, b + i, mc);
    mime[mc] = 0;
    i += ml;
    if (i + 4 > len) {
        return false;
    }
    const uint32_t dl = be32(b + i);
    i += 4;
    if (dl > len - i || i + dl + 20 > len) {
        return false;
    }
    i += dl + 16; /* description, width, height, depth, colours */
    const uint32_t pl = be32(b + i);
    i += 4;
    if (pl > len - i || pl == 0) {
        return false;
    }
    if (t->pic_len && (t->pic_type == 3 || type != 3)) {
        return true;
    }
    t->pic_off = i;
    t->pic_len = pl;
    t->pic_type = (int)type;
    snprintf(t->pic_mime, sizeof(t->pic_mime), "%s", mime);
    return true;
}

/* ------------------------------------------------------------------ names */

int media_name_cmp(const char *a, const char *b)
{
    while (*a && *b) {
        if (isdigit((unsigned char)*a) && isdigit((unsigned char)*b)) {
            while (*a == '0' && isdigit((unsigned char)a[1])) {
                a++;
            }
            while (*b == '0' && isdigit((unsigned char)b[1])) {
                b++;
            }
            size_t la = 0, lb = 0;
            while (isdigit((unsigned char)a[la])) {
                la++;
            }
            while (isdigit((unsigned char)b[lb])) {
                lb++;
            }
            if (la != lb) {
                return la < lb ? -1 : 1;
            }
            const int c = strncmp(a, b, la);
            if (c) {
                return c;
            }
            a += la;
            b += lb;
            continue;
        }
        const int ca = tolower((unsigned char)*a), cb = tolower((unsigned char)*b);
        if (ca != cb) {
            return ca < cb ? -1 : 1;
        }
        a++;
        b++;
    }
    return *a ? 1 : *b ? -1 : 0;
}

void media_tags_from_name(const char *path, media_tags_t *t)
{
    const char *name = strrchr(path, '/');
    name = name ? name + 1 : path;
    char base[MT_TEXT];
    snprintf(base, sizeof(base), "%s", name);
    char *dot = strrchr(base, '.');
    if (dot) {
        *dot = 0;
    }
    /* leading track number: "01 ", "01. ", "01 - ", "1-" */
    char *s = base;
    if (isdigit((unsigned char)s[0])) {
        char *p = s;
        while (isdigit((unsigned char)*p)) {
            p++;
        }
        if (p - s <= 3 && (*p == ' ' || *p == '.' || *p == '-' || *p == '_')) {
            if (!t->track) {
                t->track = atoi(s);
            }
            while (*p == ' ' || *p == '.' || *p == '-' || *p == '_') {
                p++;
            }
            if (*p) {
                s = p;
            }
        }
    }
    char *sep = strstr(s, " - ");
    if (sep && !t->artist[0] && !t->title[0]) {
        *sep = 0;
        snprintf(t->artist, sizeof(t->artist), "%s", s);
        snprintf(t->title, sizeof(t->title), "%s", sep + 3);
    } else if (!t->title[0]) {
        snprintf(t->title, sizeof(t->title), "%s", s);
    }
}
