/*
 * Analog TV synchronisation: line timing (horizontal PLL with flywheel) and
 * field timing (broad-pulse vertical sync, field parity, vertical flywheel).
 *
 * The caller (atv.c) runs the sync slicer on every sample and reports each
 * sync-level pulse here with its fractional leading-edge time and width. This
 * module turns the pulses into a stream of line events (one per scan line, in
 * time order) and field events:
 *
 *   pulse  --classify (width)--> H-PLL match (leading edge near the predicted
 *                                0H) -> line established
 *                            \-> broad pulses at half-line spacing -> V sync
 *   deadline passed with no matching pulse -> line established at the
 *   predicted time (flywheel)
 *
 * Each line carries a half-line index `hl` counted from the start of the
 * current field's broad pulses; for interlaced systems the frame row is
 * hl - row_offset, so the field parity falls out of the timing.
 *
 * Times are absolute sample positions: integer part (wraps, compare with
 * signed differences) + fraction. Plain C, no FreeRTOS (host-testable).
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "atv_channels.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t n;   /* sample index */
    float f;      /* fraction 0..1 */
} atv_time_t;

static inline float atv_tdiff(atv_time_t a, atv_time_t b)
{
    return (float)(int32_t)(a.n - b.n) + (a.f - b.f);
}

/* Hot code goes to internal RAM on the ESP32-P4 (the firmware runs from PSRAM). */
#ifdef ESP_PLATFORM
#include "esp_attr.h"
#define ATV_HOT IRAM_ATTR
#else
#define ATV_HOT
#endif

/** floor() without a libm call (|x| < 2^31). */
static inline float atv_floorf(float x)
{
    const float t = (float)(int32_t)x;
    return t > x ? t - 1.0f : t;
}

static inline int atv_roundi(float x)
{
    return (int)atv_floorf(x + 0.5f);
}

static inline atv_time_t atv_tadd(atv_time_t a, float d)
{
    float f = a.f + d;
    const float fl = atv_floorf(f);
    a.n += (uint32_t)(int32_t)fl;
    a.f = f - fl;
    return a;
}

typedef enum {
    ATV_PULSE_NOISE = 0,
    ATV_PULSE_EQ,       /* equalising pulse (~half sync width) */
    ATV_PULSE_HSYNC,    /* normal line sync */
    ATV_PULSE_BROAD,    /* vertical sync (broad) pulse */
} atv_pulse_t;

typedef struct {
    atv_time_t t0;      /* 0H: half-amplitude point of the sync leading edge */
    float spl;          /* line period estimate, samples */
    int hl;             /* half-line index since the field's vertical sync */
    bool matched;       /* a sync pulse was found for this line */
    bool hsync;         /* ...and it was a normal line sync (levels valid) */
} atv_line_t;

typedef void (*atv_line_fn)(void *ctx, const atv_line_t *line);
/** A field has ended. parity: 0 = field 1 (even frame rows), 1 = field 2. */
typedef void (*atv_field_fn)(void *ctx, int parity, bool real_vsync);

typedef enum { ATV_PLL_FAST = 0, ATV_PLL_NORMAL, ATV_PLL_SLOW } atv_pll_t;

typedef struct {
    /* config (samples) */
    float fs_us;
    float spl_nom;
    float hs_min, hs_max, eq_min, broad_min, broad_max;
    float win_locked, win_acq;
    float late;             /* deadline slack after the prediction */
    float alpha, beta;
    int field_hl;           /* half lines per field (625 / 525 / 2*lines) */
    bool interlaced;
    int broads_needed;
    atv_line_fn line_fn;
    atv_field_fn field_fn;
    void *ctx;

    /* horizontal */
    bool locked;
    bool have_last;
    atv_time_t t_last;      /* 0H of the last established line */
    atv_time_t pred;        /* predicted 0H of the next line */
    uint32_t deadline;      /* flywheel: establish at pred when pos passes this */
    float spl;
    int acq_count;
    bool have_last_h;
    atv_time_t last_h_lead;
    uint64_t hist;          /* 1 = line matched, newest in bit 0 */
    atv_line_t prev;        /* last established line, emitted at the next one */
    bool have_prev;
    bool prev_hsync_pending;

    /* vertical */
    int hl;                 /* half-line index of the last established line */
    bool have_broad;
    atv_time_t last_broad, first_broad;
    int broad_run;
    bool vsync_pending;
    atv_time_t vsync_t;
    int parity;             /* parity of the current field */
    int v_good;             /* consecutive vsyncs at the expected spacing */
    bool field_alt_ok;
    int last_real_parity;
    int hl_at_vsync;        /* expected-vs-measured check */
    uint32_t lines_at_vsync;
    bool have_hb;           /* half-line integrator (noisy signals) */
    atv_time_t last_hb, first_hb;
    int hb_run;

    /* statistics */
    uint32_t lines, lines_matched, h_resyncs, vsyncs, vsync_flywheel;
    uint32_t pulses_h, pulses_eq, pulses_broad, pulses_noise;
    float hs_width_avg;     /* samples */
    float field_hl_meas;    /* half lines between the last two real vsyncs */
    uint32_t vs_line_count; /* lines since the last real vsync */
} atv_sync_t;

void atv_sync_init(atv_sync_t *s, float sample_rate, const atv_timing_t *t, atv_pll_t pll,
                   atv_line_fn line_fn, atv_field_fn field_fn, void *ctx);
/** Lose all timing (after a discontinuity); pos = current sample. */
void atv_sync_reset(atv_sync_t *s, uint32_t pos);
/** A sync-level pulse ended at sample pos. lead: leading-edge time; width in samples. */
void atv_sync_pulse(atv_sync_t *s, atv_time_t lead, float width, uint32_t pos);
/** Half-line classification from the sync-level integrator (line locked
 *  only): broad = most of the half line was at sync level. In time order. */
void atv_sync_halfline(atv_sync_t *s, atv_time_t start, bool broad);
/** Call when (int32_t)(pos - s->deadline) >= 0. */
void atv_sync_tick(atv_sync_t *s, uint32_t pos);
/** Fraction of the last 64 lines that had a matching sync pulse. */
float atv_sync_match_ratio(const atv_sync_t *s);
bool atv_sync_v_locked(const atv_sync_t *s);

#ifdef __cplusplus
}
#endif
