/*
 * Audio CD player: a USB CD / DVD / Blu-ray drive (through any USB-SATA / USB-IDE bridge with Bulk-Only Transport)
 * on the USB-A port, directly or through a hub, next to the RTL-SDR.
 *
 * USB: the drive is driven by esp_usb_host_atapi (components/, SCSI MMC over BOT: INQUIRY, TEST UNIT READY,
 * GET EVENT STATUS NOTIFICATION, READ TOC (+ full TOC, CD-TEXT), READ CD, REQUEST SENSE, START STOP UNIT, SET CD SPEED,
 * SET STREAMING, PREVENT ALLOW MEDIUM REMOVAL; STALL / timeout / BOT reset recovery). It is one more client of the USB
 * Host Library that the RTL-SDR driver installed - the host is never installed twice.
 *
 * Playback: a reader task reads 16 sectors (37 KB) per READ CD into the shared media buffer (net_audio.c, up to
 * CONFIG_SDR7B_MEDIA_READAHEAD_KB ahead), across track boundaries (gapless); net_audio resamples 44.1 -> 48 kHz and
 * plays through the equaliser, the volume and the selected outputs (speaker, PCM5102A, Bluetooth). What is heard is
 * mapped back to track and time from the frames the output took (cd_plan.h segment map). The drive is limited to
 * 4x by default (quieter), stopped after CONFIG_SDR7B_CD_SPINDOWN_S idle, and spun up again on demand.
 *
 * Disc text: CD-TEXT, else MusicBrainz (disc ID lookup over Wi-Fi) with the Cover Art Archive front cover, cached on
 * the microSD card (cd_meta.c). Without network or card, CDs still play (track numbers only).
 *
 * Tasks: "cd_drive" (USB events, polling, commands, bookkeeping) and "cd_read" (sector reads), both on core 0 with
 * PSRAM stacks; neither writes flash (settings are saved by the caller of the setters).
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "cd_plan.h"
#include "dab_sls.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    CD_ST_NO_DRIVE = 0, /* no optical drive on USB */
    CD_ST_DRIVE_ERROR,  /* the drive does not answer (power-cycle it) */
    CD_ST_NO_DISC,
    CD_ST_TRAY_OPEN,
    CD_ST_LOADING,      /* spinning up, reading the TOC */
    CD_ST_NO_AUDIO,     /* a data disc (no audio tracks) */
    CD_ST_STOPPED,
    CD_ST_PLAYING,
    CD_ST_PAUSED,
    CD_ST_COUNT
} cd_state_t;
const char *cd_state_name(cd_state_t s);

typedef enum {
    CD_CMD_PLAY_PAUSE = 0,
    CD_CMD_PLAY,
    CD_CMD_PAUSE,
    CD_CMD_STOP,
    CD_CMD_NEXT,
    CD_CMD_PREV,       /* restarts the track after its first 3 s, else the previous track */
    CD_CMD_TRACK,      /* arg = track number */
    CD_CMD_SEEK,       /* arg = seconds from the start of the current track */
    CD_CMD_SEEK_REL,   /* arg = +- seconds */
    CD_CMD_EJECT,      /* open the tray (or close it when open) */
} cd_cmd_t;

#define CD_TEXT_LEN 96

typedef struct {
    cd_state_t state;
    char message[64];        /* drive / disc state for the screen */
    /* drive */
    bool drive;
    char drive_name[44];     /* "HL-DT-ST DVDRAM GP57EB40 (rev 1.00)" */
    uint16_t vid, pid;
    uint8_t usb_addr;
    uint8_t subclass;        /* bridge interface subclass: 2 ATAPI, 6 SCSI */
    bool gesn;               /* drive reports media events */
    bool tray_locked;
    bool spun_down;
    /* disc */
    int tracks;              /* audio tracks */
    int data_tracks;
    int sessions;
    uint32_t disc_s;         /* audio length */
    char discid[CD_DISCID_LEN + 1];
    bool cdtext;
    int meta_state;          /* cd_meta_state_t */
    char meta_error[64];
    /* playing */
    int track;               /* number of the track heard, 0 = none */
    uint32_t pos_s, len_s;   /* in the track */
    bool preemph;            /* the track is flagged with pre-emphasis */
    bool deemph;             /* the de-emphasis filter is applied to it */
    char album[CD_TEXT_LEN], artist[CD_TEXT_LEN], title[CD_TEXT_LEN], track_artist[CD_TEXT_LEN];
    /* settings */
    bool shuffle;
    cd_repeat_t repeat;
    bool autoplay;
    int speed_x;             /* 0 = drive maximum */
    int deemph_mode;         /* 0 off, 1 when flagged (default), 2 always (test) */
    /* buffer and reads */
    uint32_t buffer_ms, buffer_cap_ms;
    uint32_t sectors_read, read_errors, retries, slow_reads, transport_errors;
    uint32_t read_kbps;      /* last reads, kB/s (176 = 1x) */
    uint32_t underruns;
    uint32_t gen;            /* changes with the disc, its text and the track list */
} cd_status_t;

typedef struct {
    uint8_t number;
    bool audio;
    bool preemph;
    uint32_t len_s;
    char title[CD_TEXT_LEN];
    char artist[CD_TEXT_LEN]; /* when not the album artist */
} cd_track_info_t;

void cd_player_init(void);
void cd_player_cmd(cd_cmd_t cmd, int arg);
void cd_player_get_status(cd_status_t *out);
/** Copies up to max entries (all tracks of the disc, data tracks too); returns the count. */
int cd_player_get_tracks(cd_track_info_t *out, int max);

/* Settings (persisted in NVS by these calls: call them from the UI, console or web task, not from a PSRAM stack) */
void cd_player_set_shuffle(bool on);
void cd_player_set_repeat(cd_repeat_t r);
void cd_player_set_autoplay(bool on);
/** 0 = drive maximum, else 1x, 2x, 4x ... (176 kB/s per x). Applied now and after every spin-up. */
void cd_player_set_speed(int x);
void cd_player_set_deemph(int mode);

/** The decoded front cover if newer than *seq (the caller owns out->pixels: heap_caps_free). */
bool cd_player_take_cover(dab_slide_t *out, uint32_t *seq);
/** The CD is stopped or has no disc but still holds the output: give it back (the radio plays again). */
void cd_player_release_if_idle(void);

/** Console: drive, disc, TOC, statistics. */
void cd_player_print(const char *what);

/* cd_meta.c -> player */
typedef struct {
    char album[CD_TEXT_LEN], artist[CD_TEXT_LEN];
    struct {
        char title[CD_TEXT_LEN];
        char artist[CD_TEXT_LEN];
    } track[CD_MAX_TRACKS + 1]; /* by track number */
} cd_mb_text_t;
/** Online / cached text for the disc with this ID (ownership of text moves to the player; NULL = none). */
void cd_player_set_mb_text(const char *discid, cd_mb_text_t *text);
/** Cover art (JPEG / PNG) for the disc with this ID: copied, decoded for the screen, given to the web page. */
void cd_player_set_cover(const char *discid, const uint8_t *data, size_t len);

#ifdef __cplusplus
}
#endif
