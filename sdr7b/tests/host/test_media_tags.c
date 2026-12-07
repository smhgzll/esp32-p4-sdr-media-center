/*
 * Host tests of the music metadata parsers (main/media_tags.c): ID3v2.2 / 2.3 / 2.4 (text encodings, APIC, front
 * cover preference, unsynchronisation, extended header, data length indicator), Vorbis comments, FLAC PICTURE,
 * file kinds, natural name order, names to title / artist.
 *
 * cc -O2 -Wall -I ../../main test_media_tags.c ../../main/media_tags.c -o test_media_tags && ./test_media_tags
 */
#include <stdio.h>
#include <string.h>

#include "media_tags.h"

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

static uint8_t g_buf[8192];
static size_t g_len;
static int g_ver;

static void tag_begin(int ver, uint8_t flags)
{
    g_ver = ver;
    memset(g_buf, 0, sizeof(g_buf));
    memcpy(g_buf, "ID3", 3);
    g_buf[3] = (uint8_t)ver;
    g_buf[5] = flags;
    g_len = 10;
}

static void put_size(uint8_t *p, size_t n, bool safe)
{
    if (safe) {
        p[0] = (uint8_t)((n >> 21) & 0x7F);
        p[1] = (uint8_t)((n >> 14) & 0x7F);
        p[2] = (uint8_t)((n >> 7) & 0x7F);
        p[3] = (uint8_t)(n & 0x7F);
    } else {
        p[0] = (uint8_t)(n >> 24);
        p[1] = (uint8_t)(n >> 16);
        p[2] = (uint8_t)(n >> 8);
        p[3] = (uint8_t)n;
    }
}

static void frame(const char *id, const void *data, size_t n, uint16_t flags)
{
    uint8_t *h = g_buf + g_len;
    if (g_ver == 2) {
        memcpy(h, id, 3);
        h[3] = (uint8_t)(n >> 16);
        h[4] = (uint8_t)(n >> 8);
        h[5] = (uint8_t)n;
        g_len += 6;
    } else {
        memcpy(h, id, 4);
        put_size(h + 4, n, g_ver == 4);
        h[8] = (uint8_t)(flags >> 8);
        h[9] = (uint8_t)flags;
        g_len += 10;
    }
    memcpy(g_buf + g_len, data, n);
    g_len += n;
}

static size_t tag_end(size_t padding)
{
    g_len += padding;
    put_size(g_buf + 6, g_len - 10, true);
    return g_len;
}

static void test_id3(void)
{
    /* 2.3: Latin-1 title with é, UTF-16 (BOM, LE) artist with Turkish letters, album, track "3/12", genre "(13)Pop",
     * two pictures: "other" first, then the front cover */
    tag_begin(3, 0);
    frame("TIT2", "\x00" "Caf\xe9", 5, 0);
    static const uint8_t art[] = {1, 0xFF, 0xFE, 0x5E, 0x01, 'e', 0, 'n', 0, 0x31, 0x01, 'k', 0}; /* Şenık */
    frame("TPE1", art, sizeof(art), 0);
    frame("TALB", "\x03" "Alb\xc3\xbcm", 7, 0);
    frame("TRCK", "\x00" "3/12", 5, 0);
    frame("TCON", "\x00" "(13)Pop", 8, 0);
    static const uint8_t other[] = {0, 'i', 'm', 'a', 'g', 'e', '/', 'p', 'n', 'g', 0, 0, 'x', 0, 0x89, 'P', 'N', 'G'};
    frame("APIC", other, sizeof(other), 0);
    static const uint8_t front[] = {0, 'i', 'm', 'a', 'g', 'e', '/', 'j', 'p', 'g', 0, 3, 0, 0xFF, 0xD8, 0xFF, 0xE0};
    frame("APIC", front, sizeof(front), 0);
    const size_t n = tag_end(100);
    CHECK(media_id3_size(g_buf, n) == n, "size %zu", media_id3_size(g_buf, n));
    media_tags_t t;
    memset(&t, 0, sizeof(t));
    CHECK(media_id3_parse(g_buf, n, &t), "parse 2.3");
    CHECK(!strcmp(t.title, "Caf\xc3\xa9"), "latin-1 title '%s'", t.title);
    CHECK(!strcmp(t.artist, "\xc5\x9e" "en\xc4\xb1k"), "utf-16 artist '%s'", t.artist);
    CHECK(!strcmp(t.album, "Alb\xc3\xbcm"), "utf-8 album '%s'", t.album);
    CHECK(t.track == 3, "track %d", t.track);
    CHECK(!strcmp(t.genre, "Pop"), "genre '%s'", t.genre);
    CHECK(t.pic_type == 3 && t.pic_len == 4 && g_buf[t.pic_off] == 0xFF && g_buf[t.pic_off + 1] == 0xD8,
          "front cover type %d len %zu", t.pic_type, t.pic_len);
    CHECK(!strcmp(t.pic_mime, "image/jpeg"), "mime '%s'", t.pic_mime);

    /* 2.4: syncsafe sizes, UTF-16BE title, frame with unsynchronisation + data length indicator */
    tag_begin(4, 0);
    static const uint8_t t16[] = {2, 0, 'H', 0, 'i'};
    frame("TIT2", t16, sizeof(t16), 0);
    static const uint8_t pic[] = {0, 0, 0, 6, /* data length */ 0, 'i', 'm', 'a', 'g', 'e', '/', 'j', 'p', 'e', 'g',
                                  0, 3, 0, 0xFF, 0x00, 0xD8, 0xFF, 0x00, 0xE1};
    frame("APIC", pic, sizeof(pic), 0x0003);
    frame("TDRC", "\x00" "1999-05-01", 11, 0);
    const size_t n4 = tag_end(0);
    memset(&t, 0, sizeof(t));
    CHECK(media_id3_parse(g_buf, n4, &t), "parse 2.4");
    CHECK(!strcmp(t.title, "Hi"), "utf-16be '%s'", t.title);
    CHECK(t.year == 1999, "year %d", t.year);
    CHECK(t.pic_len == 4 && g_buf[t.pic_off] == 0xFF && g_buf[t.pic_off + 1] == 0xD8 && g_buf[t.pic_off + 2] == 0xFF &&
              g_buf[t.pic_off + 3] == 0xE1,
          "unsynchronised picture len %zu", t.pic_len);

    /* 2.2: three-letter frames, PIC with an image format */
    tag_begin(2, 0);
    frame("TT2", "\x00" "Old", 4, 0);
    frame("TP1", "\x00" "Band", 5, 0); /* "\x00Ba..." would be one hex escape */
    static const uint8_t p22[] = {0, 'P', 'N', 'G', 3, 0, 0x89, 'P', 'N', 'G'};
    frame("PIC", p22, sizeof(p22), 0);
    const size_t n2 = tag_end(10);
    memset(&t, 0, sizeof(t));
    CHECK(media_id3_parse(g_buf, n2, &t), "parse 2.2");
    CHECK(!strcmp(t.title, "Old") && !strcmp(t.artist, "Band"), "2.2 text '%s' '%s'", t.title, t.artist);
    CHECK(!strcmp(t.pic_mime, "image/png") && t.pic_len == 4, "2.2 pic '%s' %zu", t.pic_mime, t.pic_len);

    /* broken: frame larger than the tag stops the walk without reading past it */
    tag_begin(3, 0);
    frame("TIT2", "\x00Ok", 3, 0);
    uint8_t *h = g_buf + g_len;
    memcpy(h, "TPE1", 4);
    put_size(h + 4, 5000, false);
    g_len += 10;
    const size_t nb = tag_end(0);
    memset(&t, 0, sizeof(t));
    CHECK(media_id3_parse(g_buf, nb, &t) && !strcmp(t.title, "Ok") && !t.artist[0], "broken frame");
    CHECK(media_id3_size((const uint8_t *)"ID3\x03\x00\x00\x80\x00\x00\x00", 10) == 0, "bad syncsafe");
    CHECK(media_id3_size((const uint8_t *)"RIFF", 4) == 0, "no tag");
}

static void test_vorbis_flac(void)
{
    media_tags_t t;
    memset(&t, 0, sizeof(t));
    const char *c[] = {"TITLE=Song", "artist=Who", "ALBUM=Disc", "TRACKNUMBER=07", "DATE=2003", "GENRE=Rock",
                       "COMMENT=x"};
    for (int i = 0; i < 7; i++) {
        media_vorbis_comment(c[i], strlen(c[i]), &t);
    }
    CHECK(!strcmp(t.title, "Song") && !strcmp(t.artist, "Who") && !strcmp(t.album, "Disc"), "vorbis text");
    CHECK(t.track == 7 && t.year == 2003 && !strcmp(t.genre, "Rock"), "vorbis numbers");
    media_vorbis_comment("ALBUMARTIST=Other", 17, &t);
    CHECK(!strcmp(t.artist, "Who"), "album artist does not replace the artist");

    /* FLAC PICTURE: type 3, "image/jpeg", empty description, 16 bytes of sizes, 4 bytes of data */
    uint8_t b[64] = {0, 0, 0, 3, 0, 0, 0, 10};
    size_t i = 8;
    memcpy(b + i, "image/jpeg", 10);
    i += 10;
    i += 4;  /* description length 0 */
    i += 16; /* width, height, depth, colours */
    b[i + 3] = 4;
    i += 4;
    memcpy(b + i, "\xFF\xD8\xFF\xE0", 4);
    i += 4;
    memset(&t, 0, sizeof(t));
    CHECK(media_flac_picture(b, i, &t), "flac picture");
    CHECK(t.pic_type == 3 && t.pic_len == 4 && b[t.pic_off] == 0xFF && !strcmp(t.pic_mime, "image/jpeg"),
          "flac picture fields");
    CHECK(!media_flac_picture(b, i - 2, &t) || t.pic_len == 4, "short block");
}

static void test_names(void)
{
    CHECK(media_kind("a/B.MP3") == MF_KIND_MP3 && media_kind("x.flac") == MF_KIND_FLAC, "kinds");
    CHECK(media_kind("x.m4a") == MF_KIND_UNSUPPORTED_AUDIO && media_kind("x.txt") == MF_KIND_NONE, "unsupported");
    CHECK(media_kind_playable(MF_KIND_AIFF) && !media_kind_playable(MF_KIND_M3U), "playable");
    CHECK(media_name_cmp("2 b.mp3", "10 a.mp3") < 0, "natural");
    CHECK(media_name_cmp("Track 02", "track 2") == 0, "leading zeros, case");
    CHECK(media_name_cmp("abc", "abd") < 0 && media_name_cmp("ab", "abc") < 0, "plain");
    media_tags_t t;
    memset(&t, 0, sizeof(t));
    media_tags_from_name("/sdcard/Music/03 - Artist Name - Song Title.flac", &t);
    CHECK(t.track == 3 && !strcmp(t.artist, "Artist Name") && !strcmp(t.title, "Song Title"), "name '%s' '%s' %d",
          t.artist, t.title, t.track);
    memset(&t, 0, sizeof(t));
    media_tags_from_name("1999.mp3", &t);
    CHECK(!strcmp(t.title, "1999"), "year-like name '%s'", t.title);
    memset(&t, 0, sizeof(t));
    strcpy(t.title, "Tagged");
    media_tags_from_name("07. Other.mp3", &t);
    CHECK(!strcmp(t.title, "Tagged") && t.track == 7, "tags win");
}

int main(void)
{
    test_id3();
    test_vorbis_flac();
    test_names();
    printf("media_tags: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
