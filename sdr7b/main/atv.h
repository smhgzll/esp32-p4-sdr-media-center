/*
 * Analog terrestrial TV decoder (monochrome), portable C.
 *
 *   atv_config_t c;  atv_config_default(&c);  c.sample_rate = 2400000; ...
 *   atv_t *tv = atv_create(&c, field_cb, ctx);
 *   atv_process(tv, cu8, bytes);        // any block size, in stream order
 *   atv_reset(tv);                      // after a gap / retune
 *
 * Pipeline per sample (CU8 IQ from the RTL-SDR):
 *   IQ -> DC removal -> AM demodulation (envelope |z|, or coherent: carrier
 *   NCO steered by the phase of the sync tips) -> polarity -> optional noise
 *   reduction -> ring buffer
 *          \-> 3-tap smoothing -> sync slicer (adaptive level, hysteresis,
 *              fractional edge times) -> atv_sync (H-PLL, V sync, parity)
 * Each completed line is resampled (linear interpolation, clock-drift
 * corrected) into an 8-bit grey frame of out_width x (2 x active lines);
 * black/white levels come from the measured sync tip and back porch. At the
 * end of every field the callback receives the whole frame (latest field +
 * the previous one = woven frame) and the parity of the field just finished.
 *
 * Native detail is limited by the RTL-SDR bandwidth: about
 * sample_rate * active_us samples per line (125 at 2.4 MS/s for 625/50);
 * out_width beyond that is interpolation (see atv_stats_t.native_px).
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "atv_channels.h"
#include "atv_sync.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum { ATV_DEMOD_ENVELOPE = 0, ATV_DEMOD_COHERENT, ATV_DEMOD_COUNT } atv_demod_t;
typedef enum { ATV_POL_AUTO = 0, ATV_POL_NEGATIVE, ATV_POL_POSITIVE } atv_polarity_t;

#define ATV_OUT_W_MIN 64
#define ATV_OUT_W_MAX 720

typedef struct {
    uint32_t sample_rate;
    atv_std_id_t std;
    int32_t carrier_offset_hz;  /* expected picture carrier - tuner centre */
    atv_demod_t demod;
    atv_polarity_t polarity;    /* AUTO = from the standard */
    int noise_reduction;        /* 0 off, 1..3 (video low-pass) */
    int sharpness;              /* 0 off, 1..3: boosts fine detail (only one sideband
                                   reaches the receiver above ~0.75 MHz: -6 dB) */
    int sync_level_pct;         /* slicing level: % of the way from sync tip to blanking (20..80) */
    bool sync_auto;             /* adapt the slicer to measured levels (else fixed ratio of the peak) */
    atv_pll_t pll;              /* line PLL: fast (VCR-like) .. slow (noisy, stable) */
    float h_offset_us;          /* horizontal picture shift */
    int v_offset_lines;         /* vertical picture shift (frame rows) */
    int out_width;              /* pixels per line in the output frame */
    bool dc_block;              /* remove the IQ DC offset (off if the carrier sits at DC) */
} atv_config_t;

typedef struct {
    const uint8_t *frame;       /* out_w x out_h grey frame, or the field buffer (see field_buf) */
    int w, h;                   /* w x h = full frame */
    bool field_buf;             /* frame is the field buffer set with atv_set_field_buffer() */
    int parity;                 /* field just completed: 0 = even rows, 1 = odd rows */
    bool interlaced;
    bool real_vsync;            /* false: vertical flywheel */
    bool rendered;              /* the picture rows of this field were drawn (see atv_set_render) */
    uint32_t seq;               /* field counter */
} atv_field_t;

typedef void (*atv_field_cb_t)(void *ctx, const atv_field_t *f);

typedef struct {
    /* lock */
    bool h_lock, v_lock, field_lock;
    float h_match;              /* fraction of recent lines with a matching sync, 0..1 */
    float line_us;              /* measured line period */
    float line_ppm;             /* vs nominal: sample clock / transmitter error */
    float field_lines;          /* measured lines per field (312.5 for 625/50) */
    float sync_width_us;
    int parity;
    /* RF / levels */
    float carrier_hz;           /* measured picture carrier offset from the tuner centre */
    bool carrier_valid;
    float tip_dbfs;             /* sync-tip (peak carrier for negative modulation) level */
    float tip, blank, white;    /* demodulated levels (full scale = 1.0) */
    float snr_db;               /* video SNR: (blank - white) / rms noise on the back porch */
    float sync_threshold;
    /* counters */
    uint32_t samples, lines, lines_matched, fields, frames, vsyncs, vsync_flywheel;
    uint32_t h_resyncs, resets;
    uint32_t pulses_h, pulses_eq, pulses_broad, pulses_noise;
    /* interference cancellers (slot 0 and 1) */
    bool notch_on;
    float notch_hz;             /* tracked tone frequency vs. tuner centre */
    float notch_db;             /* tone level vs. the sync tip */
    bool notch2_on;
    float notch2_hz, notch2_db;
    /* profiling (only when atv_cycle_counter is set): CPU cycles spent */
    uint64_t cyc_lines, cyc_fields;
    uint32_t pulses_handled;    /* pulses passed to the sync state machine */
    /* geometry */
    float native_px;            /* samples per active line = native horizontal detail */
    int out_w, out_h;
    float spl;                  /* samples per line */
} atv_stats_t;

typedef struct atv atv_t;

/** Optional cycle counter for profiling the line / field work (NULL = off). */
extern uint32_t (*atv_cycle_counter)(void);

void atv_config_default(atv_config_t *c);
atv_t *atv_create(const atv_config_t *cfg, atv_field_cb_t cb, void *ctx);
void atv_destroy(atv_t *a);
/** Apply a new configuration (reallocates if the geometry changed). Same task as atv_process. */
bool atv_configure(atv_t *a, const atv_config_t *cfg);
const atv_config_t *atv_get_config(const atv_t *a);
/** Discontinuity (retune, dropped samples): timing and levels re-acquire. */
void atv_reset(atv_t *a);
/** CU8 interleaved IQ, any length (bytes even). */
void atv_process(atv_t *a, const uint8_t *iq, size_t bytes);
void atv_get_stats(const atv_t *a, atv_stats_t *out);
/**
 * Zero-copy output: write the lines of the current field into buf instead of
 * the internal frame (interlaced: out_w x out_h/2, field row = frame row / 2;
 * progressive: out_w x out_h). Call from the field callback to switch to a
 * fresh buffer for the next field; NULL returns to the internal frame.
 */
void atv_set_field_buffer(atv_t *a, uint8_t *buf);
/** Skip the pixel work (sync, levels and statistics continue). Saves most of
 *  the CPU while nobody looks at the picture. Takes effect at the start of the
 *  next field, so a field is drawn completely or not at all (atv_field_t.rendered);
 *  call it from the field callback to decide about the field that follows. */
void atv_set_render(atv_t *a, bool on);
/** Zero-copy mode, noise reduction 3 (temporal): the newest field of the
 *  parity that comes next, i.e. what the next field is averaged with (NULL:
 *  the field buffer's own previous content). Read only. */
void atv_set_prev_field(atv_t *a, const uint8_t *buf);
/**
 * Interference canceller for a steady narrowband tone (e.g. a wireless
 * microphone inside the TV channel): tracks the tone near freq_hz (relative
 * to the tuner centre, pull-in about +-4.7 kHz) and subtracts it from the IQ
 * before demodulation. ATV_NOTCH_MAX tones (slots), each tracked on its own.
 * Envelope demodulation of negative modulation only (the common case).
 */
#define ATV_NOTCH_MAX 2
void atv_set_notch_slot(atv_t *a, int slot, bool on, float freq_hz);
/** Slot 0. */
void atv_set_notch(atv_t *a, bool on, float freq_hz);
/** Current frame (out_w x out_h grey) - the buffer the decoder writes into. */
const uint8_t *atv_frame(const atv_t *a, int *w, int *h);
/** 0..100: how much the input looks like a TV signal of the configured standard. */
int atv_confidence(const atv_stats_t *s);

const char *atv_demod_name(atv_demod_t d);

#ifdef __cplusplus
}
#endif
