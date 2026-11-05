/*
 * SSTV receiver (analogue slow-scan TV), platform independent.
 *
 * Input: mono audio at SSTV_FS (16 kHz), any block size. The tone frequency
 * is tracked with a complex mixer at 1900 Hz + low-pass + phase difference.
 * A VIS header selects the mode automatically (or a mode is started by
 * hand); line timing and sound-card clock error (slant) are taken from a
 * least-squares fit of the received sync pulses, refined while the image
 * comes in and once more at the end (final re-render).
 *
 * Modes: Martin M1/M2, Scottie S1/S2/DX, Robot 36/72, PD 50/90/120/160/
 * 180/240/290. Output: RGB565 image (up to 800 x 616) updated line by line.
 *
 * Single-threaded: all calls from one task; the image buffer may be read
 * from another task (tearing only).
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SSTV_FS 16000

typedef enum {
    SSTV_M1 = 0, SSTV_M2, SSTV_S1, SSTV_S2, SSTV_SDX, SSTV_R36, SSTV_R72,
    SSTV_PD50, SSTV_PD90, SSTV_PD120, SSTV_PD160, SSTV_PD180, SSTV_PD240, SSTV_PD290,
    SSTV_MODE_COUNT
} sstv_mode_t;

typedef enum {
    SSTV_IDLE = 0,      /* waiting for a VIS header */
    SSTV_RECEIVING,
} sstv_state_t;

typedef struct {
    sstv_state_t state;
    sstv_mode_t mode;          /* current / last image */
    bool have_image;           /* image buffer holds something */
    bool manual;               /* started by hand (no VIS) */
    int lines_done, lines_total;
    int width, height;
    uint32_t image_seq;        /* changes when a new image starts (size may change) */
    uint32_t update_seq;       /* changes whenever pixels change */
    uint32_t images_done;      /* completed images */
    float tone_hz;             /* current tone (1 ms average), 0 = none */
    float level_dbfs;          /* input RMS */
    float slant_ppm;           /* clock error measured from the sync pulses */
    int syncs;                 /* sync pulses used by the fit */
} sstv_status_t;

typedef struct sstv sstv_t;

/** Allocates ~7 MB (on the target: PSRAM through dsp_alloc). */
sstv_t *sstv_create(void);
void sstv_destroy(sstv_t *s);
void sstv_process(sstv_t *s, const float *x, size_t n);
/** Start decoding `mode` now without a VIS (phase from the first sync pulse). */
void sstv_start_manual(sstv_t *s, sstv_mode_t mode);
/** Finish the current image now (final re-render of what was received). */
void sstv_stop(sstv_t *s);
void sstv_get_status(const sstv_t *s, sstv_status_t *st);
/** RGB565 image, width x height (stride = width). */
const uint16_t *sstv_image(const sstv_t *s, int *width, int *height);

const char *sstv_mode_name(sstv_mode_t m);
/** VIS code of a mode (for tests / encoders). */
uint8_t sstv_mode_vis(sstv_mode_t m);

/* Mode geometry, exposed for the test encoder. Times in ms. */
typedef enum { SSTV_CH_R, SSTV_CH_G, SSTV_CH_B, SSTV_CH_Y0, SSTV_CH_Y1, SSTV_CH_CR, SSTV_CH_CB, SSTV_CH_CRCB } sstv_ch_t;
typedef struct {
    const char *name;
    uint8_t vis;
    int width, height;        /* image size */
    int periods;              /* sync periods per image (PD: height / 2) */
    double period_ms;
    double sync_ms;
    double sync_off_ms;       /* sync start within the period */
    double first_sync_ms;     /* extra lead-in after VIS (Scottie starting sync) */
    int nscans;
    struct { sstv_ch_t ch; double start_ms; double px_ms; } scan[4];
} sstv_mode_info_t;
const sstv_mode_info_t *sstv_mode_info(sstv_mode_t m);

#ifdef __cplusplus
}
#endif
