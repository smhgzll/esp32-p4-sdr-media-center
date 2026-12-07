/*
 * Music file player of the MEDIA tab: files on the microSD card (/sdcard), a USB stick (/usb) or a data CD (/cd).
 *
 * Formats: WAV and AIFF / AIFC (8 / 16 / 24 / 32-bit integer, 32-bit float), FLAC (dr_flac, up to 32 bits),
 * MP3 (minimp3, gapless with the LAME header), AAC in ADTS (.aac, FAAD2). Rates up to 384 kHz: 88.2 kHz and up are
 * halved (half-band filter) until <= 48 kHz, then the common resampler takes them to 48 kHz. Not decoded here
 * (shown as "not supported"): M4A / MP4 (AAC or ALAC), Ogg Vorbis, Opus, WMA, APE, DSD.
 * Tags: ID3v2.2-2.4 and ID3v1 (MP3, AAC, AIFF, WAV "id3 " chunk), Vorbis comments (FLAC), WAV LIST/INFO; cover art
 * from the file (APIC / FLAC PICTURE) or from cover.jpg / folder.jpg / front.jpg next to it; names otherwise.
 *
 * Queue: a folder (its playable files in natural order), one file (with the rest of its folder) or an M3U / M3U8
 * playlist. Shuffle, repeat (off / all / one), next / previous, seek. Gapless between files of the same rate (the
 * next file is decoded into the read-ahead while the current one plays); at a rate change the buffer plays out and
 * the output restarts at the new rate. The last position is kept on the card (media_file_resume).
 *
 * One task ("media_file", core 0, PSRAM stack) reads, decodes and writes to net_audio (NET_SRC_FILE); it never writes
 * flash. Commands are queued to it, so every function here may be called from any task.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "media_tags.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    MF_ST_IDLE = 0, /* nothing queued */
    MF_ST_PLAYING,
    MF_ST_PAUSED,
    MF_ST_STOPPED,  /* queue kept */
    MF_ST_ERROR,    /* nothing in the queue could be played (see error) */
    MF_ST_COUNT
} mf_state_t;
const char *media_file_state_name(mf_state_t s);

typedef enum {
    MF_CMD_PLAY_PAUSE = 0,
    MF_CMD_PLAY,
    MF_CMD_PAUSE,
    MF_CMD_STOP,
    MF_CMD_NEXT,
    MF_CMD_PREV,     /* restarts the file after its first 3 s, else the previous one */
    MF_CMD_INDEX,    /* arg = queue index */
    MF_CMD_SEEK,     /* arg = seconds */
    MF_CMD_SEEK_REL, /* arg = +- seconds */
} mf_cmd_t;

typedef enum { MF_REPEAT_OFF = 0, MF_REPEAT_ALL, MF_REPEAT_ONE } mf_repeat_t;

typedef struct {
    mf_state_t state;
    bool owner;               /* holds the audio output */
    char path[256];           /* file heard */
    char title[MT_TEXT], artist[MT_TEXT], album[MT_TEXT];
    int track, year;
    char codec[12];           /* "FLAC", "MP3", "WAV" ... */
    uint32_t rate;            /* of the file */
    uint32_t stream_rate;     /* after the 2:1 stages (what the resampler gets) */
    uint8_t bits, channels;
    uint32_t kbps;            /* average bit rate of the file */
    uint32_t pos_s, len_s;
    int index, count;         /* queue position of the file heard (-1 = none), queue length */
    char queue_name[64];      /* folder or playlist */
    bool shuffle;
    mf_repeat_t repeat;
    bool has_art;
    char error[96];
    uint32_t files_ok, files_failed, buffer_ms;
    uint32_t gen;             /* changes with the file heard, its text and the queue */
} media_file_status_t;

typedef struct {
    char name[256];
    bool dir;
    mf_kind_t kind;
} media_dirent_t;

void media_file_init(void);

/** Play a file (with the rest of its folder as the queue), a folder or an .m3u / .m3u8 playlist, from start_s. */
bool media_file_play(const char *path, uint32_t start_s);
void media_file_cmd(mf_cmd_t cmd, int arg);
void media_file_set_shuffle(bool on);
void media_file_set_repeat(mf_repeat_t r);
/** Play the file and position saved on the card when the player last stopped. false = nothing saved. */
bool media_file_resume(void);
void media_file_get_status(media_file_status_t *out);
/** Base name of queue entry i (in queue order, not shuffle order). false = no such entry. */
bool media_file_queue_name(int i, char *out, size_t cap);
/** Full path of queue entry i (queue order). false = no such entry. */
bool media_file_queue_path(int i, char *out, size_t cap);
/** The player is stopped but still holds the output: give it back (the radio plays again). */
void media_file_release_if_idle(void);

/** Directory listing for the browser: folders first, then playable files and playlists, natural order; other files
 *  are left out. Runs in the caller's task (file system reads). Returns the entries (-1 = cannot open). */
int media_file_list_dir(const char *dir, media_dirent_t *out, int max, bool *truncated);

/** Console: "status", "queue". */
void media_file_print(const char *what);

#ifdef __cplusplus
}
#endif
