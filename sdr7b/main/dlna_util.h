/*
 * DLNA / UPnP helpers without ESP-IDF dependencies (host-tested, tests/host/test_dlna.c): XML element lookup and
 * escaping, UPnP times, media format detection, DIDL-Lite metadata, ICY stream titles, SSDP M-SEARCH, SOAPACTION,
 * WAV headers.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Text of the first element whose local name is `tag` (any namespace prefix), still XML-escaped. */
bool xml_get(const char *xml, size_t len, const char *tag, char *out, size_t cap);
/** Value of attribute `attr` of the first element with local name `tag`. */
bool xml_get_attr(const char *xml, size_t len, const char *tag, const char *attr, char *out, size_t cap);
/** Decode &lt; &gt; &amp; &quot; &apos; &#N; &#xH; in place (UTF-8 for numeric ones). Returns the new length. */
size_t xml_unescape(char *s);
/** Escape & < > " ' . Returns the length (out always NUL-terminated, cut on a whole entity). */
size_t xml_escape(char *out, size_t cap, const char *in);

/** "H:MM:SS", "H:MM:SS.mmm", "MM:SS" -> milliseconds. */
bool dlna_parse_time(const char *s, uint32_t *ms);
/** seconds -> "H:MM:SS" */
void dlna_fmt_time(uint32_t s, char *out, size_t cap);

typedef enum {
    DLNA_FMT_UNKNOWN = 0,
    DLNA_FMT_MP3,
    DLNA_FMT_AAC,  /* ADTS */
    DLNA_FMT_FLAC,
    DLNA_FMT_WAV,
    DLNA_FMT_L16,  /* raw big-endian PCM (audio/L16;rate=..;channels=..) */
    DLNA_FMT_MP4,  /* not supported (moov atom) */
    DLNA_FMT_OGG,  /* not supported */
} dlna_fmt_t;

const char *dlna_fmt_name(dlna_fmt_t f);
/** From the content type, the URL's extension and the first bytes (magic numbers win). */
dlna_fmt_t dlna_format(const char *mime, const char *url, const uint8_t *head, size_t n);
/** "audio/L16;rate=48000;channels=2" -> rate / channels (defaults 44100 / 2). */
void dlna_l16_params(const char *mime, uint32_t *rate, int *channels);

typedef struct {
    char title[96], artist[64], album[64];
    uint32_t duration_ms;
} dlna_meta_t;
/** DIDL-Lite (unescaped) -> dc:title, upnp:artist (or dc:creator), upnp:album, res@duration. */
bool dlna_didl_meta(const char *didl, size_t len, dlna_meta_t *m);

/** ICY metadata block "StreamTitle='Artist - Title';StreamUrl='';" -> the title. */
bool icy_title(const char *meta, size_t len, char *out, size_t cap);

/** An SSDP M-SEARCH: true and the ST (search target) / MX if it is one. */
bool ssdp_msearch(const char *pkt, size_t len, char *st, size_t cap, int *mx);
/** SOAPACTION: "\"urn:schemas-upnp-org:service:AVTransport:1#Play\"" -> "Play". */
bool soap_action(const char *hdr, char *out, size_t cap);

/** WAV (RIFF) header: rate, channels, bits and where the samples start. */
bool wav_parse(const uint8_t *p, size_t n, uint32_t *rate, int *channels, int *bits, size_t *data_off);

#ifdef __cplusplus
}
#endif
