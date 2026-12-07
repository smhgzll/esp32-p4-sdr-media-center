/*
 * PCM helpers of the music file player without I/O (host tested: tests/host/test_media_pcm.c):
 *  - WAV (RIFF / RF64-less, WAVE_FORMAT_PCM / IEEE_FLOAT / EXTENSIBLE) and AIFF / AIFC ("NONE", "sowt", "fl32")
 *    headers: rate, channels, sample format, where the samples start and how many bytes there are; LIST/INFO and
 *    the "id3 " chunk are located for the tags;
 *  - sample conversion of 8 / 16 / 24 / 32-bit integer and 32-bit float, little or big endian, any channel count,
 *    to interleaved stereo int16 (mono doubled, more than two channels: the first two);
 *  - a 2:1 half-band decimator (88.2 / 96 / 176.4 / 192 kHz files are brought to 44.1 / 48 kHz before the
 *    common resampler, which is built for ratios near 1 and up-sampling);
 *  - MP3 helpers: the Xing / Info / VBRI header (frames, bytes, seek table) for the length and for seeking.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    MP_FMT_INT = 0,
    MP_FMT_FLOAT,
} mp_sample_fmt_t;

typedef struct {
    uint32_t rate;
    int channels;
    int bits;            /* 8, 16, 24, 32 */
    mp_sample_fmt_t fmt;
    bool big_endian;
    bool unsigned8;      /* WAV 8-bit is unsigned, AIFF 8-bit is signed */
    int block_align;     /* bytes per frame */
    uint64_t data_off;   /* first sample byte in the file */
    uint64_t data_len;   /* bytes of samples (clipped to the file by the caller) */
    uint64_t info_off;   /* WAV LIST/INFO chunk body (0 = none) */
    uint32_t info_len;
    uint64_t id3_off;    /* "id3 " / "ID3 " chunk body (0 = none) */
    uint32_t id3_len;
} mp_pcm_info_t;

/** RIFF/WAVE header in the first n bytes of the file (the chunks up to "data" must be inside). */
bool mp_wav_parse(const uint8_t *p, size_t n, mp_pcm_info_t *out);
/** FORM/AIFF or FORM/AIFC header in the first n bytes (COMM and the SSND header must be inside). */
bool mp_aiff_parse(const uint8_t *p, size_t n, mp_pcm_info_t *out);
/** Chunks after the WAV "data" chunk (p = file bytes from base_off on): LIST/INFO and "id3 " are often there. */
void mp_wav_tail_parse(const uint8_t *p, size_t n, uint64_t base_off, mp_pcm_info_t *out);
/** WAV LIST/INFO body (after "LIST") -> INAM (title), IART (artist), IPRD (album), ICRD (year), ITRK / IPRT (track);
 *  text in UTF-8 or Latin-1, written as UTF-8; fields already set are kept. */
void mp_wav_info_tags(const uint8_t *p, size_t n, char *title, char *artist, char *album, size_t cap, int *track,
                      int *year);

/** frames of in (format of info) -> interleaved stereo int16 (out holds 2 * frames). */
void mp_to_s16_stereo(const mp_pcm_info_t *info, const uint8_t *in, uint32_t frames, int16_t *out);

/* 2:1 half-band low-pass decimator for stereo int16 (Kaiser, ~-80 dB stop band from ~0.28 fs_in, flat to ~0.22) */
#define MP_HB_TAPS 79
typedef struct {
    float hist[2][2 * MP_HB_TAPS];
    int w;
    int phase;           /* the next input frame is kept (0) or only filtered (1) */
} mp_decim2_t;
void mp_decim2_reset(mp_decim2_t *d);
/** Returns the output frames (about frames / 2); in place is allowed (out == in). */
uint32_t mp_decim2_run(mp_decim2_t *d, const int16_t *in, uint32_t frames, int16_t *out);

/* MP3 */
typedef struct {
    bool xing;           /* a Xing / Info / VBRI header was found */
    uint32_t frames;     /* MPEG frames in the file (0 = unknown) */
    uint32_t bytes;      /* bytes of audio (0 = unknown) */
    bool toc;            /* the 100-entry seek table is valid */
    uint8_t toc_v[100];
    uint32_t samples_per_frame;
    uint32_t rate;
    uint16_t enc_delay, enc_padding; /* LAME tag: decoder delay and padding in samples (gapless) */
} mp_mp3_info_t;
/** The first MPEG audio frame header at p[0..3]: rate, samples per frame, frame bytes, channels. */
bool mp_mp3_header(const uint8_t *p, uint32_t *rate, uint32_t *spf, uint32_t *frame_bytes, int *channels,
                   uint32_t *kbps);
/** Xing / Info / VBRI in the first frame (p = its header, n bytes available). */
bool mp_mp3_xing(const uint8_t *p, size_t n, mp_mp3_info_t *out);
/** Byte offset (from the first frame) for a position given as a fraction 0..1, with the seek table if any. */
uint64_t mp_mp3_seek_offset(const mp_mp3_info_t *x, uint64_t audio_bytes, double frac);

/** ADTS header: rate, channels, frame bytes. */
bool mp_adts_header(const uint8_t *p, uint32_t *rate, int *channels, uint32_t *frame_bytes);

#ifdef __cplusplus
}
#endif
