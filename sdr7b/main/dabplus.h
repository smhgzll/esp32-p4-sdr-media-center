/*
 * DAB+ audio superframe decoder (ETSI TS 102 563) + PAD / Dynamic Label
 * (ETSI EN 300 401 section 7).
 *
 * Input: the logical frames of one DAB+ sub-channel, one call per CIF
 * (24 ms), len = sub-channel bitrate [kbit/s] * 3 bytes. Five consecutive
 * frames form one audio superframe (120 ms); the superframe start is found
 * with the firecode (sliding 5-frame window, kept with hysteresis).
 *
 * Per superframe: RS(120,110) virtual-interleaved outer FEC (up to 5 byte
 * errors per codeword corrected), header parsing (dac_rate, sbr, channel
 * mode, ps, AU addresses), per-AU CRC check. Good AUs (raw AAC
 * raw_data_block()s, CRC stripped, DSE/PAD still inside) are delivered via
 * the callback. info->asc holds the matching AudioSpecificConfig: AAC-LC
 * core with frameLengthFlag = 1 (960-sample frames, as DAB+ uses), followed
 * by explicit backward-compatible SBR (0x2B7) and PS (0x548) signalling.
 * A raw AAC decoder (e.g. fdk-aac TT_MP4_RAW) must be configured with it;
 * a decoder that ignores the SBR/PS extension falls back to implicit
 * signalling. Whenever the audio configuration changes, info->config_seq
 * is incremented.
 *
 * The PAD in the leading data_stream_element of each AU is parsed for the
 * Dynamic Label (X-PAD application types 2/3); the label is converted to
 * ASCII (EBU Latin / UTF-8 / UCS-2; Turkish letters mapped to their base
 * letter, other non-ASCII -> '?') and logged on change with
 * msglog_add(MSG_SYS, "DAB+ DLS: %s", ...).
 *
 * dabplus_process()/dabplus_reset() run in the DSP task (the callback is
 * invoked from there); dabplus_get_info() may be called from any task.
 * No allocation after create(); stack use < 1 KB.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DABPLUS_MAX_BITRATE 384 /* kbit/s; frames up to 1152 bytes */
#define DABPLUS_DLS_MAX 128

typedef struct {
    bool sync;                 /* superframe sync (firecode) locked */
    uint32_t superframes_ok;   /* superframes with a valid header */
    uint32_t firecode_fail;    /* expected superframe positions failing the firecode while locked */
    uint32_t rs_corrected;     /* byte errors corrected by RS */
    uint32_t rs_uncorrectable; /* RS codewords with > 5 errors (in accepted superframes) */
    uint32_t au_ok, au_crc_fail;
    uint32_t config_seq;       /* incremented when the audio config (asc) changes */
    uint16_t bitrate;          /* sub-channel bitrate from the frame length, kbit/s */
    uint8_t num_aus;           /* AUs per superframe: 2, 3, 4 or 6 */
    uint8_t dac_rate;          /* 0 = 32 kHz, 1 = 48 kHz output */
    bool sbr, ps, stereo;      /* stereo = aac_channel_mode (core) || ps */
    uint8_t mpeg_surround;     /* mpeg_surround_config (0 = none) */
    uint32_t core_sample_rate, output_sample_rate;
    uint8_t asc[8];            /* AudioSpecificConfig for a raw AAC decoder */
    size_t asc_len;            /* 0 until the first good superframe */
    char dls[DABPLUS_DLS_MAX + 1]; /* Dynamic Label text (ASCII), "" if none */
} dabplus_info_t;

typedef struct dabplus dabplus_t;

/** au: one AAC access unit (raw_data_block, CRC stripped), len bytes.
 *  info: current decoder state (valid only during the call). */
typedef void (*dabplus_au_cb)(void *ctx, const uint8_t *au, size_t len, const dabplus_info_t *info);

dabplus_t *dabplus_create(dabplus_au_cb cb, void *ctx);
void dabplus_destroy(dabplus_t *d);
/** Drops sync, counters, audio config and DLS (on service change). */
void dabplus_reset(dabplus_t *d);
/** One logical frame (24 ms). len must be a multiple of 24 bytes (<= 1152);
 *  a change of len resets the sync. */
void dabplus_process(dabplus_t *d, const uint8_t *frame, size_t len);
/** Thread-safe snapshot. */
void dabplus_get_info(dabplus_t *d, dabplus_info_t *out);

/** Optional hook for X-PAD subfields other than the Dynamic Label (app type
 *  1 = data group length indicator, 12/13 = MOT, ...). DSP task. */
typedef void (*dabplus_xpad_cb)(void *ctx, int app_type, const uint8_t *data, size_t len);
void dabplus_set_xpad_cb(dabplus_t *d, dabplus_xpad_cb cb, void *ctx);

#ifdef __cplusplus
}
#endif
