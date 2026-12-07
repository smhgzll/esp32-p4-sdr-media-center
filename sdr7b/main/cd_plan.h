/*
 * Audio CD play logic without I/O, so it can be tested on a PC (tests/host/test_cd_plan.c):
 *  - the disc model (tracks from the TOC),
 *  - the play order: next / previous track with shuffle and repeat (off, all, one), data tracks skipped,
 *  - the segment map: which track and sector is heard, from the frames the output has taken (the reader runs up to
 *    ~12 s ahead, across track boundaries for gapless playback),
 *  - de-emphasis for discs mastered with pre-emphasis,
 *  - the MusicBrainz disc ID.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CD_MAX_TRACKS 99
#define CD_SECTOR_BYTES 2352       /* raw CD-DA sector */
#define CD_FRAMES_PER_SECTOR 588   /* stereo 16-bit frames per sector */
#define CD_SECTORS_PER_S 75
#define CD_RATE 44100
#define CD_SESSION_GAP 11400       /* sectors between the audio session and the data session of an Enhanced CD */

typedef struct {
    uint8_t number;   /* 1..99 */
    bool audio;       /* false: data track */
    bool preemph;     /* mastered with 50/15 us pre-emphasis */
    uint8_t session;
    uint32_t lba;     /* first sector */
    uint32_t end_lba; /* first sector after the readable part (next track, or the session's lead-out) */
} cd_track_t;

typedef struct {
    int count;
    uint32_t leadout;
    cd_track_t t[CD_MAX_TRACKS];
} cd_disc_t;

int cd_first_audio(const cd_disc_t *d);
int cd_audio_count(const cd_disc_t *d);
/** Index of the track holding lba, -1 if none. */
int cd_track_at(const cd_disc_t *d, uint32_t lba);
uint32_t cd_track_len(const cd_disc_t *d, int idx);
/** Total length of the audio tracks in sectors. */
uint32_t cd_audio_sectors(const cd_disc_t *d);
/** Index of the track with this number, -1 if none. */
int cd_track_by_number(const cd_disc_t *d, int number);

typedef enum {
    CD_REPEAT_OFF = 0,
    CD_REPEAT_ALL,
    CD_REPEAT_ONE,
    CD_REPEAT_COUNT
} cd_repeat_t;
const char *cd_repeat_name(cd_repeat_t r);

typedef struct {
    bool shuffle;
    cd_repeat_t repeat;
    int n;                        /* audio tracks in order[] */
    uint8_t order[CD_MAX_TRACKS]; /* track indexes in play order */
    uint32_t rng;
} cd_order_t;

/** Build the play order. With shuffle, `current` (a track index, or -1) is put first, so it keeps playing. */
void cd_order_init(cd_order_t *o, const cd_disc_t *d, bool shuffle, cd_repeat_t repeat, uint32_t seed, int current);
/**
 * The track after idx: at the end of a track (user = false) repeat one plays it again; the Next button (user = true)
 * always moves on. After the last track: the first one with repeat all (or with user = true), else -1 (stop).
 */
int cd_order_next(const cd_order_t *o, int idx, bool user);
/** The track before idx (the first one stays first). */
int cd_order_prev(const cd_order_t *o, int idx);

/* What the reader wrote, in stream order: track idx starts at sector lba at stream frame `at`. */
#define CD_SEGS 16
typedef struct {
    int idx;
    uint32_t lba;
    uint64_t at;
} cd_seg_t;
typedef struct {
    int n;
    cd_seg_t s[CD_SEGS];
} cd_segs_t;

void cd_segs_reset(cd_segs_t *q);
/** Append; when full, the oldest entry that has been played past is dropped. false = no room (nothing played yet). */
bool cd_segs_push(cd_segs_t *q, int idx, uint32_t lba, uint64_t at, uint64_t played);
/** Track index and sector heard after `played` frames. false = nothing written yet. */
bool cd_segs_locate(const cd_segs_t *q, uint64_t played, int *idx, uint32_t *lba);

/*
 * De-emphasis (TOC pre-emphasis flag; 50/15 us, a -10 dB shelf above ~10 kHz). First-order IIR at 44.1 kHz, a
 * minimax fit to the analogue curve (1 + s*15us) / (1 + s*50us), 0 dB at DC, max 0.07 dB error 20 Hz..20 kHz
 * (coefficients from esp32_usb_cd_player by Andre Bernet, CC0).
 */
typedef struct {
    float x1[2], y1[2];
} cd_deemph_t;
void cd_deemph_reset(cd_deemph_t *s);
void cd_deemph_run(cd_deemph_t *s, int16_t *lr, size_t frames);
/** Response of the filter in dB at f_hz (for the tests). */
float cd_deemph_gain_db(float f_hz);

/*
 * MusicBrainz disc ID (https://musicbrainz.org/doc/Disc_ID_Calculation): 28 characters, and the TOC string for
 * fuzzy lookups ("first+last+leadout+off1+...", offsets + 150). Trailing data tracks (Enhanced CD) are left out with
 * the lead-out moved to their start - 11400, as libdiscid does. Returns the audio tracks in the ID, 0 = none.
 */
#define CD_DISCID_LEN 28
#define CD_TOC_STR_MAX (4 * 4 + 100 * 7)
int cd_discid(const cd_disc_t *d, char id[CD_DISCID_LEN + 1], char *toc_str, size_t toc_cap);

/** "m:ss" */
void cd_fmt_time(char *b, size_t cap, uint32_t s);

#ifdef __cplusplus
}
#endif
