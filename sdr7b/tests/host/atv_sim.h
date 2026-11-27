/*
 * Host-side analog TV signal simulation for the ATV decoder tests.
 *
 *  atv_gen_*   synthetic transmitter: composite video (625/525 timing from
 *              atv_channels.c, equalising + broad pulses, interlace), test
 *              patterns, negative or positive AM, VSB filter, FM sound
 *              carrier. Output: complex baseband, vision carrier at 0 Hz.
 *  atv_rtl_*   RTL-SDR front end model: LO offset / frequency error, RTL2832
 *              decimation filter (polyphase rational resampler), multipath,
 *              gain variation, AWGN, DC offset, IQ imbalance, 8-bit CU8.
 *
 * The generator is written from the standard (BT.470 / BT.1700), not from
 * the decoder, but both share atv_channels.c; HackTV files (independent
 * transmitter implementation) go through the same atv_rtl_* model.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "atv_channels.h"

typedef struct {
    float re, im;
} sim_cf_t;

typedef enum {
    PAT_BARS = 0,   /* 8 grey bars, white -> black */
    PAT_CHECKER,    /* 8 x 6 checkerboard */
    PAT_HGRAD,      /* black -> white left to right */
    PAT_VGRAD,      /* black -> white top to bottom */
    PAT_MOVING,     /* bar moving right, 1/40 picture width per frame */
    PAT_LINEID,     /* every frame row its own level: checks parity / line order */
    PAT_MULTIBURST, /* 0.5 / 1.0 / 1.5 / 2.0 / 2.5 MHz sine bursts */
    PAT_COUNT
} sim_pattern_t;

/** Expected luminance (0..1) of frame row r, position x (0..1) of frame f. */
float sim_pattern(sim_pattern_t p, int frame, int row, int rows, float x, float active_us);

typedef struct {
    const atv_standard_t *std;
    double fh;              /* generation rate (complex samples/s) */
    sim_pattern_t pattern;
    double clock_ppm;       /* transmitter timing error */
    bool vsb;               /* VSB filter (else double sideband) */
    bool sound;
    double sound_db;        /* sound carrier level vs peak vision */
    double tone_hz;
    double start_us;        /* time of the first sample within the frame sequence */
} sim_gen_cfg_t;

typedef struct sim_gen sim_gen_t;

void sim_gen_default(sim_gen_cfg_t *c, const atv_standard_t *std, double fh);
sim_gen_t *sim_gen_create(const sim_gen_cfg_t *c);
void sim_gen_destroy(sim_gen_t *g);
/** Generate n complex samples (continuous across calls). */
void sim_gen_run(sim_gen_t *g, sim_cf_t *out, size_t n);

typedef struct {
    double fin, fout;       /* input / output sample rates */
    double offset_hz;       /* where the vision carrier lands relative to the LO */
    double cutoff_frac;     /* RTL filter -6 dB point, fraction of fout/2 (0.92) */
    double snr_db;          /* peak carrier power / noise power in fout (200 = none) */
    double level;           /* peak carrier amplitude, fraction of 8-bit full scale */
    double dc_i, dc_q;      /* DC offset (fraction of full scale) */
    double iq_gain_db, iq_phase_deg;
    double fade_db, fade_hz;    /* sinusoidal gain variation */
    double echo_db, echo_us;    /* one multipath echo */
    double cw_db, cw_hz;        /* steady interfering tone (vs. peak carrier), Hz vs. LO */
    double cw2_db, cw2_hz;      /* a second one */
    uint32_t seed;
} sim_rtl_cfg_t;

typedef struct sim_rtl sim_rtl_t;

void sim_rtl_default(sim_rtl_cfg_t *c, double fin, double fout);
sim_rtl_t *sim_rtl_create(const sim_rtl_cfg_t *c);
void sim_rtl_destroy(sim_rtl_t *r);
/** Push n input samples; writes CU8 output (2 bytes per sample) and returns output samples. */
size_t sim_rtl_run(sim_rtl_t *r, const sim_cf_t *in, size_t n, uint8_t *out, size_t out_max);
/** Change the input amplitude scale (e.g. to simulate a signal drop: 0). */
void sim_rtl_set_gain(sim_rtl_t *r, double g);

/* Convenience: whole capture in one go. Returns malloc'd CU8 (2 * *n_out bytes). */
uint8_t *sim_capture(const sim_gen_cfg_t *g, const sim_rtl_cfg_t *r, double seconds, size_t *n_out);
