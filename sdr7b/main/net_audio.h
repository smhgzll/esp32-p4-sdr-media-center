/*
 * Network audio player: the common back end of the AirPlay receiver (raop.c) and the DLNA renderer (dlna.c).
 *
 * A receiver calls net_audio_begin() when a stream starts: the output switches from the radio to the network
 * (audio_out_set_source) until net_audio_end(). It writes stereo int16 PCM at the stream's rate; a player task
 * (core 0, PSRAM stack) converts it to 48 kHz with the adaptive resampler (bt_asrc.c) and paces itself on what
 * waits before the outputs, so speaker, PCM5102A and Bluetooth all work. The resampler also absorbs the drift
 * between the sender's clock and the I2S clock: it holds the buffer at the receiver's target latency.
 * One stream at a time: a new one takes over from the other receiver (which is told through its stop callback).
 *
 * This is the media source manager of the MEDIA tab as well: the Audio CD player (cd_player.c) and the music file
 * player (media_file.c) are sources here too, so exactly one producer writes to the outputs at any time, and every
 * source gets the same resampler, equaliser, volume, output routing and Bluetooth path. Local sources (CD, files)
 * may fill a larger read-ahead (CONFIG_SDR7B_MEDIA_READAHEAD_KB); the network sources keep the original ~3 s.
 * The player fades in after every (re)start and fades out before a pause or the end of a stream (no clicks).
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "dab_sls.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    NET_SRC_NONE = 0,
    NET_SRC_AIRPLAY,
    NET_SRC_DLNA,
    NET_SRC_CD,     /* Audio CD (cd_player.c) */
    NET_SRC_FILE,   /* music files from the microSD card / a USB stick (media_file.c) */
    NET_SRC_COUNT
} net_src_t;

typedef struct {
    net_src_t src;
    bool playing;           /* audio flows (prefill done) */
    bool paused;
    uint32_t rate;          /* stream rate */
    uint32_t buffered_ms;   /* in the network buffer */
    uint32_t target_ms;
    uint32_t underruns, overruns;
    float drift_ppm;
    float volume_db;        /* sender's volume (0 = full, -144 = mute) */
    char client[48];        /* "iPhone" / control point name */
    char title[96], artist[64], album[64];
    uint32_t duration_s, position_s; /* 0 = unknown */
    uint32_t art_gen;       /* cover art changes (0 = none yet) */
    uint32_t art_bytes;     /* encoded size, 0 = no cover art */
    char codec[12];         /* "FLAC", "CD-DA", "AAC" ... (empty = unknown) */
    uint8_t bits, channels; /* of the source material (0 = unknown) */
    uint32_t capacity_ms;   /* read-ahead this source may fill */
    uint32_t gen;           /* bumps on every change of the fields above (not the counters) */
} net_audio_status_t;

/** Called when another stream takes the output (or the user stops it on the device). */
typedef void (*net_audio_stop_cb_t)(void);

esp_err_t net_audio_init(void);
const char *net_src_name(net_src_t s);

/** Take the output for a stream at `rate` holding target_ms in the buffer. false = no memory. */
bool net_audio_begin(net_src_t src, uint32_t rate, uint32_t target_ms, const char *client, net_audio_stop_cb_t stop);
/** Give the output back to the radio (no-op if src does not own it). */
void net_audio_end(net_src_t src);
bool net_audio_active(net_src_t src);
/** Stereo int16 frames at the stream rate. Waits up to wait_ms for room (a pulling source - DLNA - paces itself
 * on this); returns the frames taken. */
uint32_t net_audio_write(net_src_t src, const int16_t *lr, uint32_t frames, uint32_t wait_ms);
/** The source has written its last frame (end of the disc / queue, or before a restart at another rate): the
 *  player plays out everything left, even less than its prefill or one block, without counting an underrun, so
 *  net_audio_played() reaches what was written. Cleared by the next write, flush or begin. */
void net_audio_end_of_stream(net_src_t src);
/** Drop what is buffered (seek / flush). */
void net_audio_flush(net_src_t src);
/** Drop what is buffered and wait (up to timeout_ms) until the player has done it: afterwards net_audio_played()
 *  counts from 0 and the next write is the next frame heard. false = timed out (or src does not own the output). */
bool net_audio_flush_sync(net_src_t src, uint32_t timeout_ms);
/** Frames taken out of the buffer by the player (heard, give or take ~150 ms of output latency) since
 *  net_audio_begin() or the last flush. */
uint64_t net_audio_played(net_src_t src);
/** Describe the material for the "now playing" line (codec "FLAC", bits 16, channels 2). */
void net_audio_set_format(net_src_t src, const char *codec, uint8_t bits, uint8_t channels);
void net_audio_pause(net_src_t src, bool pause);
void net_audio_set_volume_db(net_src_t src, float db);
void net_audio_set_meta(net_src_t src, const char *title, const char *artist, const char *album);
void net_audio_set_progress(net_src_t src, uint32_t position_s, uint32_t duration_s);
/** Cover art (JPEG / PNG, up to 1 MB), NULL / 0 = none. Copied; decoded on a helper task for the screen. */
void net_audio_set_art(net_src_t src, const uint8_t *data, size_t len);
/** The encoded cover art for the web page: locks it until net_audio_art_unlock(). false = none. */
bool net_audio_art_lock(const uint8_t **data, size_t *len, const char **mime);
void net_audio_art_unlock(void);
/** The decoded cover art (RGB565) if newer than *seq - the caller owns out->pixels (heap_caps_free). */
bool net_audio_take_art(dab_slide_t *out, uint32_t *seq);
/** Frames buffered now. */
uint32_t net_audio_buffered(net_src_t src);
/** Frames this source may still write now (its read-ahead limit minus what is buffered). */
uint32_t net_audio_room(net_src_t src);
/** Stop the stream from the device (UI / web): tells the receiver, gives the output back. */
void net_audio_stop_user(void);
void net_audio_get_status(net_audio_status_t *out);

#ifdef __cplusplus
}
#endif
