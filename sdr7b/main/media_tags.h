/*
 * Music file metadata without I/O (host tested: tests/host/test_media_tags.c):
 *  - ID3v2.2 / 2.3 / 2.4 tags (MP3, AAC): title, artist, album, track, genre, year and the embedded picture (APIC /
 *    PIC); text in ISO-8859-1, UTF-16 (BOM), UTF-16BE or UTF-8, converted to UTF-8; unsynchronisation undone.
 *  - Vorbis comments (FLAC, Ogg): TITLE=, ARTIST=, ALBUM=, TRACKNUMBER=, GENRE=, DATE=.
 *  - FLAC PICTURE blocks (type 3 front cover preferred).
 *  - file kinds by extension, natural ordering of file names ("2 x" before "10 x").
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MT_TEXT 96

typedef struct {
    char title[MT_TEXT], artist[MT_TEXT], album[MT_TEXT], genre[48];
    int track, year;
    /* picture: offset and length inside the tag buffer given to the parser (0 = none) */
    size_t pic_off, pic_len;
    int pic_type;           /* 3 = front cover */
    char pic_mime[24];
} media_tags_t;

typedef enum {
    MF_KIND_NONE = 0,
    MF_KIND_WAV,
    MF_KIND_AIFF,
    MF_KIND_MP3,
    MF_KIND_FLAC,
    MF_KIND_AAC,   /* ADTS */
    MF_KIND_M3U,   /* playlist */
    MF_KIND_UNSUPPORTED_AUDIO, /* known audio, no decoder here (M4A, OGG, OPUS, WMA...) */
    MF_KIND_IMAGE, /* JPEG / PNG / BMP */
} mf_kind_t;

mf_kind_t media_kind(const char *name);
const char *media_kind_name(mf_kind_t k);
bool media_kind_playable(mf_kind_t k);

/** Size of the ID3v2 tag at the start of buf (header + body + footer), 0 if none; needs 10 bytes. */
size_t media_id3_size(const uint8_t *buf, size_t len);
/** Parse a whole ID3v2 tag (buf from its first byte). Unsynchronised frames are undone in place. */
bool media_id3_parse(uint8_t *buf, size_t len, media_tags_t *t);
/** One Vorbis comment ("KEY=value", not NUL-terminated). */
void media_vorbis_comment(const char *c, size_t len, media_tags_t *t);
/** FLAC PICTURE block body: picture offset (within buf) and length, type and MIME. */
bool media_flac_picture(const uint8_t *buf, size_t len, media_tags_t *t);

/** 8-bit text of unknown encoding (WAV INFO, M3U): kept if valid UTF-8, else read as Latin-1; to UTF-8. */
void media_text_8bit(const uint8_t *p, size_t len, char *out, size_t cap);

/** Natural, case-insensitive order of names (numbers by value). */
int media_name_cmp(const char *a, const char *b);
/** "Artist - Title.mp3" -> title / artist when the tags have none. */
void media_tags_from_name(const char *name, media_tags_t *t);

#ifdef __cplusplus
}
#endif
