/*
 * Host tests of the DLNA helpers (main/dlna_util.c): a real SetAVTransportURI SOAP body with escaped DIDL-Lite,
 * XML lookup with and without prefixes, entities, UPnP times, format detection, ICY titles, M-SEARCH, SOAPACTION,
 * WAV headers.
 *
 * cc -O2 -Wall -I ../../main test_dlna.c ../../main/dlna_util.c -o test_dlna && ./test_dlna
 */
#include <stdio.h>
#include <string.h>

#include "dlna_util.h"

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

static const char k_soap[] =
    "<?xml version=\"1.0\" encoding=\"utf-8\"?>"
    "<s:Envelope xmlns:s=\"http://schemas.xmlsoap.org/soap/envelope/\" "
    "s:encodingStyle=\"http://schemas.xmlsoap.org/soap/encoding/\"><s:Body>"
    "<u:SetAVTransportURI xmlns:u=\"urn:schemas-upnp-org:service:AVTransport:1\">"
    "<InstanceID>0</InstanceID>"
    "<CurrentURI>http://192.168.1.20:57645/external/audio/media/31.mp3?a=1&amp;b=2</CurrentURI>"
    "<CurrentURIMetaData>&lt;DIDL-Lite xmlns=&quot;urn:schemas-upnp-org:metadata-1-0/DIDL-Lite/&quot; "
    "xmlns:dc=&quot;http://purl.org/dc/elements/1.1/&quot; xmlns:upnp=&quot;urn:schemas-upnp-org:metadata-1-0/upnp/&quot;&gt;"
    "&lt;item id=&quot;31&quot;&gt;&lt;dc:title&gt;Gülümse &amp;amp; Sev&lt;/dc:title&gt;"
    "&lt;upnp:artist&gt;Sezen Aksu&lt;/upnp:artist&gt;&lt;upnp:album&gt;Gülümse&lt;/upnp:album&gt;"
    "&lt;res duration=&quot;0:04:12.500&quot; protocolInfo=&quot;http-get:*:audio/mpeg:*&quot;&gt;http://x/31.mp3&lt;/res&gt;"
    "&lt;upnp:class&gt;object.item.audioItem.musicTrack&lt;/upnp:class&gt;&lt;/item&gt;&lt;/DIDL-Lite&gt;"
    "</CurrentURIMetaData></u:SetAVTransportURI></s:Body></s:Envelope>";

static void test_xml(void)
{
    char v[1600];
    CHECK(xml_get(k_soap, strlen(k_soap), "InstanceID", v, sizeof(v)) && !strcmp(v, "0"), "InstanceID");
    CHECK(xml_get(k_soap, strlen(k_soap), "CurrentURI", v, sizeof(v)), "CurrentURI found");
    xml_unescape(v);
    CHECK(!strcmp(v, "http://192.168.1.20:57645/external/audio/media/31.mp3?a=1&b=2"), "URI unescaped: %s", v);
    CHECK(xml_get(k_soap, strlen(k_soap), "SetAVTransportURI", v, sizeof(v)), "prefixed element (u:) by local name");
    CHECK(!xml_get(k_soap, strlen(k_soap), "Missing", v, sizeof(v)), "missing element");
    CHECK(xml_get(k_soap, strlen(k_soap), "CurrentURIMetaData", v, sizeof(v)), "metadata");
    xml_unescape(v);
    dlna_meta_t m;
    CHECK(dlna_didl_meta(v, strlen(v), &m), "DIDL parses");
    CHECK(!strcmp(m.title, "Gülümse & Sev") && !strcmp(m.artist, "Sezen Aksu") && !strcmp(m.album, "Gülümse"),
          "title '%s' artist '%s' album '%s'", m.title, m.artist, m.album);
    CHECK(m.duration_ms == 252500, "duration %u", (unsigned)m.duration_ms);
    const char *x = "<a><b/><c x='1' y=\"two\">t</c></a>";
    CHECK(xml_get(x, strlen(x), "b", v, sizeof(v)) && v[0] == '\0', "empty element");
    CHECK(xml_get_attr(x, strlen(x), "c", "y", v, sizeof(v)) && !strcmp(v, "two"), "attribute");
    CHECK(xml_get_attr(x, strlen(x), "c", "x", v, sizeof(v)) && !strcmp(v, "1"), "single-quoted attribute");
    CHECK(!xml_get_attr(x, strlen(x), "c", "z", v, sizeof(v)), "missing attribute");
    const char *pre = "<x:Titlex>no</x:Titlex><title>yes</title>";
    CHECK(xml_get(pre, strlen(pre), "title", v, sizeof(v)) && !strcmp(v, "yes"), "name must match exactly");
    char tiny[4];
    CHECK(xml_get(k_soap, strlen(k_soap), "CurrentURI", tiny, sizeof(tiny)) && !strcmp(tiny, "htt"), "cut to buffer");
    const char *dc = "<DIDL-Lite><item><dc:title>T</dc:title><dc:creator>C</dc:creator></item></DIDL-Lite>";
    CHECK(dlna_didl_meta(dc, strlen(dc), &m) && !strcmp(m.artist, "C") && m.duration_ms == 0, "creator as artist");

    char e[64];
    strcpy(e, "a&lt;b&gt;&amp;&quot;&apos;&#65;&#x15f;&#x1F600;&bogus;&#0;&");
    xml_unescape(e);
    CHECK(!strcmp(e, "a<b>&\"'A\xc5\x9f\xf0\x9f\x98\x80&bogus;&#0;&"), "entities: %s", e);
    CHECK(xml_escape(e, sizeof(e), "<a href=\"x\">&'</a>") > 0 &&
              !strcmp(e, "&lt;a href=&quot;x&quot;&gt;&amp;&apos;&lt;/a&gt;"),
          "escape: %s", e);
    char s5[6];
    xml_escape(s5, sizeof(s5), "ab&c");
    CHECK(!strcmp(s5, "ab"), "escape not cut inside an entity: %s", s5);
}

static void test_time(void)
{
    uint32_t ms;
    CHECK(dlna_parse_time("0:04:12", &ms) && ms == 252000, "H:MM:SS");
    CHECK(dlna_parse_time("1:00:00.250", &ms) && ms == 3600250, "fraction");
    CHECK(dlna_parse_time("04:12", &ms) && ms == 252000, "MM:SS");
    CHECK(dlna_parse_time("+0:00:05.5", &ms) && ms == 5500, "plus sign, 1 decimal");
    CHECK(!dlna_parse_time("NOT_IMPLEMENTED", &ms) && !dlna_parse_time("", &ms) && !dlna_parse_time(NULL, &ms),
          "invalid");
    CHECK(!dlna_parse_time("0:61:00", &ms), "minutes > 59");
    char b[16];
    dlna_fmt_time(3725, b, sizeof(b));
    CHECK(!strcmp(b, "1:02:05"), "format %s", b);
    dlna_fmt_time(0, b, sizeof(b));
    CHECK(!strcmp(b, "0:00:00"), "zero");
}

static void test_format(void)
{
    const uint8_t id3[] = {'I', 'D', '3', 4, 0}, mp3[] = {0xFF, 0xFB, 0x90, 0x64}, adts[] = {0xFF, 0xF1, 0x50, 0x80},
                  flac[] = {'f', 'L', 'a', 'C'}, wav[] = "RIFF\x24\0\0\0WAVEfmt ", m4a[] = "\0\0\0\x20" "ftypM4A ",
                  ogg[] = "OggS";
    CHECK(dlna_format(NULL, NULL, id3, sizeof(id3)) == DLNA_FMT_MP3, "ID3");
    CHECK(dlna_format(NULL, NULL, mp3, sizeof(mp3)) == DLNA_FMT_MP3, "MPEG sync");
    CHECK(dlna_format("audio/mpeg", NULL, adts, sizeof(adts)) == DLNA_FMT_AAC, "ADTS sync beats the MIME type");
    CHECK(dlna_format(NULL, NULL, flac, 4) == DLNA_FMT_FLAC, "fLaC");
    CHECK(dlna_format(NULL, NULL, wav, 16) == DLNA_FMT_WAV, "RIFF WAVE");
    CHECK(dlna_format(NULL, NULL, m4a, 12) == DLNA_FMT_MP4, "ftyp");
    CHECK(dlna_format(NULL, NULL, ogg, 4) == DLNA_FMT_OGG, "OggS");
    const uint8_t junk[] = {1, 2, 3, 4};
    CHECK(dlna_format("audio/aacp", NULL, junk, 4) == DLNA_FMT_AAC, "aacp MIME");
    CHECK(dlna_format("audio/L16;rate=48000;channels=2", NULL, junk, 4) == DLNA_FMT_L16, "L16 MIME");
    CHECK(dlna_format(NULL, "http://x/a/song.FLAC?x=1", NULL, 0) == DLNA_FMT_FLAC, "extension before the query");
    CHECK(dlna_format("application/octet-stream", "http://x/stream", junk, 4) == DLNA_FMT_UNKNOWN, "unknown");
    uint32_t r;
    int c;
    dlna_l16_params("audio/L16;rate=48000;channels=1", &r, &c);
    CHECK(r == 48000 && c == 1, "L16 params");
    dlna_l16_params("audio/L16", &r, &c);
    CHECK(r == 44100 && c == 2, "L16 defaults");
    CHECK(!strcmp(dlna_fmt_name(DLNA_FMT_AAC), "AAC"), "names");
}

static void test_misc(void)
{
    char t[64];
    const char icy[] = "StreamTitle='Barış Manço - Gülpembe';StreamUrl='';\0\0\0";
    CHECK(icy_title(icy, sizeof(icy) - 1, t, sizeof(t)) && !strcmp(t, "Barış Manço - Gülpembe"), "ICY: %s", t);
    const char icy2[] = "StreamTitle='Rock 'n' Roll';";
    CHECK(icy_title(icy2, strlen(icy2), t, sizeof(t)) && !strcmp(t, "Rock 'n' Roll"), "quote inside: %s", t);
    CHECK(!icy_title("StreamUrl='x';", 14, t, sizeof(t)), "no title");

    const char ms[] = "M-SEARCH * HTTP/1.1\r\nHOST: 239.255.255.250:1900\r\nMAN: \"ssdp:discover\"\r\nMX: 3\r\n"
                      "ST: urn:schemas-upnp-org:device:MediaRenderer:1\r\n\r\n";
    int mx;
    CHECK(ssdp_msearch(ms, strlen(ms), t, sizeof(t), &mx) && mx == 3 &&
              !strcmp(t, "urn:schemas-upnp-org:device:MediaRenderer:1"),
          "M-SEARCH: %s mx %d", t, mx);
    const char nt[] = "NOTIFY * HTTP/1.1\r\nNT: upnp:rootdevice\r\n\r\n";
    CHECK(!ssdp_msearch(nt, strlen(nt), t, sizeof(t), &mx), "NOTIFY is not a search");

    CHECK(soap_action("\"urn:schemas-upnp-org:service:AVTransport:1#Play\"", t, sizeof(t)) && !strcmp(t, "Play"),
          "SOAPACTION quoted");
    CHECK(soap_action("urn:schemas-upnp-org:service:RenderingControl:1#SetVolume", t, sizeof(t)) &&
              !strcmp(t, "SetVolume"),
          "SOAPACTION plain");
    CHECK(!soap_action("nohash", t, sizeof(t)) && !soap_action(NULL, t, sizeof(t)), "bad SOAPACTION");

    uint8_t w[64] = "RIFF\0\0\0\0WAVE";
    memcpy(w + 12, "LIST\x04\0\0\0abcd", 12);
    memcpy(w + 24, "fmt \x10\0\0\0\x01\0\x02\0\x80\xbb\0\0\0\xee\x02\0\x04\0\x10\0", 24);
    memcpy(w + 48, "data\x10\0\0\0", 8);
    uint32_t rate;
    int ch, bits;
    size_t off;
    CHECK(wav_parse(w, 56, &rate, &ch, &bits, &off) && rate == 48000 && ch == 2 && bits == 16 && off == 56,
          "WAV: %u Hz %d ch %d bit at %zu", (unsigned)rate, ch, bits, off);
    w[32] = 3; /* float */
    CHECK(!wav_parse(w, 56, &rate, &ch, &bits, &off), "float WAV refused");
}

int main(void)
{
    test_xml();
    test_time();
    test_format();
    test_misc();
    printf("%s: %d passed, %d failed\n", g_fail ? "FAIL" : "OK", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
