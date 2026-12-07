/*
 * Apple Lossless (ALAC) decoder for AirPlay audio: 16-bit, 1 or 2 channels (host-tested against ffmpeg's encoder,
 * tests/host/test_alac.c). Written from the format description (adaptive Golomb-Rice coding, adaptive FIR
 * prediction, stereo decorrelation). Plain C, no allocation.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ALAC_MAX_FRAME 4096 /* samples per channel */

typedef struct {
    uint32_t frame_length;  /* samples per frame (AirPlay: 352) */
    uint8_t bit_depth;      /* 16 */
    uint8_t pb;             /* rice history multiplier (40) */
    uint8_t mb;             /* rice initial history (10) */
    uint8_t kb;             /* rice parameter limit (14) */
    uint8_t channels;       /* 2 */
    uint16_t max_run;
    uint32_t sample_rate;
} alac_config_t;

typedef struct {
    alac_config_t cfg;
    int32_t err[2][ALAC_MAX_FRAME];
    int32_t out[2][ALAC_MAX_FRAME];
    uint16_t extra[2][ALAC_MAX_FRAME];
} alac_t;

/** From an AirPlay SDP "a=fmtp:96 352 0 16 40 10 14 2 255 0 0 44100" (the text after the payload type works too). */
bool alac_config_from_fmtp(alac_config_t *c, const char *fmtp);
/** From the 24-byte ALACSpecificConfig (the MP4 / CAF magic cookie without its atom header). */
bool alac_config_from_cookie(alac_config_t *c, const uint8_t *cookie, size_t len);
bool alac_init(alac_t *a, const alac_config_t *c);

/** Decode one frame into interleaved int16 (frame_length * channels). Returns the samples per channel, or -1 on a
 * damaged frame. */
int alac_decode(alac_t *a, const uint8_t *in, size_t len, int16_t *pcm, size_t pcm_cap_frames);

#ifdef __cplusplus
}
#endif
