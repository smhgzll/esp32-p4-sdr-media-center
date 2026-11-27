/*
 * Analog TV standards and channel tables.
 *
 * Three independent pieces of information, kept apart on purpose:
 *  - atv_timing_t   scan timing of the video signal (lines, line period,
 *                   sync widths, active window, vertical interval layout)
 *  - atv_rf_t       how that video is put on the air (AM polarity, residual
 *                   carrier, sound carrier offset and modulation, VSB widths)
 *  - channel tables picture-carrier frequencies of a channel plan
 * An atv_standard_t names one timing + one RF set (e.g. PAL B/G = 625/50
 * timing + negative AM, FM sound at +5.5 MHz). Colour coding is not part of
 * this: the decoder is monochrome (see README, "Colour").
 *
 * Plain C, no FreeRTOS dependency (host-testable).
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    ATV_STD_PAL_BG = 0,
    ATV_STD_PAL_I,
    ATV_STD_PAL_DK,
    ATV_STD_SECAM_DK,   /* monochrome only: same RF/timing as D/K */
    ATV_STD_SECAM_L,    /* positive modulation, AM sound */
    ATV_STD_NTSC_M,
    ATV_STD_NBTV,       /* 32-line narrow-band TV, experimental */
    ATV_STD_CUSTOM,     /* user timing (console: atv custom ...) */
    ATV_STD_COUNT
} atv_std_id_t;

typedef struct {
    float line_us;          /* full line period */
    int lines;              /* lines per frame (625, 525, 32) */
    bool interlaced;        /* 2 fields per frame, half-line offset */
    float hsync_us;         /* normal line sync width */
    float eq_us;            /* equalising pulse width (0: none) */
    float broad_us;         /* broad (vertical) pulse width (0: none) */
    float active_start_us;  /* sync leading edge (0H) -> start of picture */
    float active_us;        /* picture width */
    /* first broad pulse of field 1 starts at the beginning of line
     * vsync_line_f1 (1-based, 625: line 1, 525: line 4); field 2's first
     * broad pulse starts half a line after the beginning of line
     * vsync_line_f1 + lines/2 (625: 313.5, 525: 266.5). */
    int vsync_line_f1;
    int first_active_f1;    /* first picture line of field 1 (625: 23, 525: 21) */
    int first_active_f2;    /* first picture line of field 2 (625: 336, 525: 284) */
    int active_lines;       /* picture lines per field (625: 288, 525: 242) */
} atv_timing_t;

typedef enum { ATV_SOUND_FM = 0, ATV_SOUND_AM, ATV_SOUND_NONE } atv_sound_t;

typedef struct {
    bool negative;          /* negative modulation: sync = peak carrier */
    float blank_level;      /* carrier amplitude at blanking, sync tip = 1.0
                               (negative) or sync tip = 0 (positive) */
    float white_level;      /* carrier amplitude at peak white (nominal) */
    float vs_ratio;         /* composite video / sync amplitude: 700/300 mV (625),
                               100/40 IRE (525). A linear modulator keeps it, so
                               white = blank - vs_ratio * (sync - blank). */
    float vsb_lower_mhz;    /* vestigial sideband width below the carrier */
    float video_mhz;        /* nominal luminance bandwidth */
    float sound_offset_mhz; /* sound carrier - picture carrier */
    atv_sound_t sound;
    int sound_dev_khz;      /* FM peak deviation */
} atv_rf_t;

typedef struct {
    atv_std_id_t id;
    const char *name;       /* "PAL B/G" */
    const char *key;        /* console name: "pal-bg" */
    atv_timing_t t;
    atv_rf_t rf;
    bool tested;            /* validated by the host tests */
} atv_standard_t;

const atv_standard_t *atv_standard(atv_std_id_t id);
/** Look up by console key ("pal-bg", "ntsc-m", ...); NULL if unknown. */
const atv_standard_t *atv_standard_by_key(const char *key);
/** Replace the CUSTOM standard's timing (and RF polarity). */
void atv_standard_set_custom(const atv_timing_t *t, bool negative);

/* ---- channel plans -------------------------------------------------------- */

typedef enum {
    ATV_PLAN_EU = 0,        /* CCIR / European: E2-E12, 21-69 */
    ATV_PLAN_OIRT,          /* Eastern Europe D/K: R1-R12, 21-69 */
    ATV_PLAN_US,            /* North America NTSC: 2-13, 14-69 */
    ATV_PLAN_COUNT
} atv_plan_t;

typedef enum { ATV_BAND_I = 0, ATV_BAND_III, ATV_BAND_UHF, ATV_BAND_COUNT } atv_band_t;

typedef struct {
    char name[6];           /* "E2", "R6", "21", "A-2" */
    uint32_t picture_hz;
    atv_band_t band;
} atv_channel_t;

/** Number of channels of a plan; fills *out (may be NULL) with channel i. */
int atv_plan_count(atv_plan_t plan);
bool atv_plan_channel(atv_plan_t plan, int i, atv_channel_t *out);
const char *atv_plan_name(atv_plan_t plan);
const char *atv_band_name(atv_band_t band);
/** Index of the channel with this name (case-insensitive), -1 if none. */
int atv_plan_find(atv_plan_t plan, const char *name);
/** Index of the channel whose picture carrier is within 1 MHz of hz, -1 if none. */
int atv_plan_find_hz(atv_plan_t plan, uint32_t hz);
/** Default standard for a plan / band (EU: B in VHF, G in UHF -> PAL B/G). */
atv_std_id_t atv_plan_default_std(atv_plan_t plan);

#ifdef __cplusplus
}
#endif
