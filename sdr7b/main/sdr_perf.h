/*
 * RTL-SDR sample-rate performance: benchmark, per-device profiles, rate modes
 * and adaptive fallback.
 *
 * Sample rates are set in software only (RTL2832U resampler); no clock or
 * crystal settings are touched.
 *
 * Benchmark (runs as RADIO_APP_BENCH, i.e. it owns the tuner, then returns
 * the tuner to the app that ran before):
 *   phase RAW   every rate, ascending: start the stream, settle, measure
 *               (block sequence gaps, delivered vs programmed samples, driver
 *               overruns / transfer errors / short transfers / ring drops)
 *   phase DSP   rates that passed RAW, with the analog TV decoder running at
 *               the stream's pace (sample continuity under load). The decoder
 *               gets a generated, locked PAL picture with drawing and the
 *               interference canceller on instead of the antenna signal, so
 *               the load is the worst case of real reception whatever the TV
 *               channel carries (no signal decodes much cheaper).
 *   extended    the best DSP-stable rate for 90 s; on failure the next lower
 *   Classes: STABLE (no loss of any kind, DSP < 85 %), MARGINAL (rare loss or
 *   DSP 85-95 %), UNSTABLE, UNSUPPORTED (driver refuses the rate).
 *   The driver exposes no RTL2832U test-pattern mode, so continuity is
 *   checked with sequence numbers and sample counts instead.
 *
 * Modes (analog TV, the only app whose rate is free): STANDARD = the TV
 * panel's rate (2.4 MS/s), PERFORMANCE = the highest verified stable rate if
 * it is above that (never below), MANUAL = user rate. DAB+,
 * ADS-B and the radio keep the rates their decoders need.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SDRP_NRATES 11
#define SDRP_STANDARD_RATE 2400000u

typedef enum { SDRP_STANDARD = 0, SDRP_PERFORMANCE, SDRP_MANUAL, SDRP_MODE_COUNT } sdrp_mode_t;
typedef enum { SDRP_UNTESTED = 0, SDRP_STABLE, SDRP_MARGINAL, SDRP_UNSTABLE, SDRP_UNSUPPORTED } sdrp_class_t;

typedef struct {
    uint32_t requested, programmed;
    uint8_t raw, dsp;              /* sdrp_class_t per workload */
    bool extended_ok;              /* passed the long validation */
    float delivered_pct;           /* delivered / programmed samples */
    float dsp_load;                /* 0..1, decoder workload */
    uint32_t gaps, app_drops, overruns, xfer_errors, short_xfers, ring_drops;
    uint16_t seconds;
} sdrp_result_t;

typedef struct {
    sdrp_mode_t mode;
    uint32_t manual_rate;
    bool fallback;
    uint32_t verified_rate;        /* highest verified stable (0 = none) */
    uint32_t fallback_rate;        /* active fallback ceiling (0 = none) */
    float live_delivered_pct;      /* analog TV: delivered / programmed samples, last 5 s (0 = n/a) */
    uint32_t live_rate;            /* the rate it was measured at */
    bool running, extended;
    int phase;                     /* 0 raw, 1 dsp, 2 extended */
    uint32_t cur_rate;
    int progress_pct;
    char state[48];                /* human-readable status */
    sdrp_result_t res[SDRP_NRATES];
    char device[40];
} sdrp_status_t;

const uint32_t *sdrp_rates(void);
const char *sdrp_class_name(sdrp_class_t c);
const char *sdrp_mode_name(sdrp_mode_t m);

void sdrp_init(void);
void sdrp_get_status(sdrp_status_t *out);
void sdrp_set_mode(sdrp_mode_t m);
void sdrp_set_manual_rate(uint32_t rate);
void sdrp_set_fallback(bool on);
void sdrp_reset_profile(void);
/** Start the benchmark (takes the tuner). false if already running / no device. */
bool sdrp_benchmark_start(bool extended);
void sdrp_benchmark_stop(void);

/** Rate the analog TV receiver should use (standard / verified / manual, under any fallback ceiling). */
uint32_t sdrp_atv_rate(uint32_t settings_rate);

/* ---- radio.c hooks ---- */
bool sdrp_bench_active(void);
uint32_t sdrp_bench_rate(void);
bool sdrp_bench_with_decoder(void);
/** DSP task, every block of the benchmark stream. */
void sdrp_bench_block(size_t bytes, bool gap);
typedef struct {
    bool restart;                  /* restart the stream (new rate) */
    bool done;                     /* give the tuner back */
} sdrp_action_t;
/** Control task, ~10 Hz while the benchmark runs. Arguments: radio status. */
void sdrp_bench_tick(uint32_t now_ms, bool streaming, uint32_t programmed, float dsp_load, uint32_t app_drops,
                     sdrp_action_t *act);
/** The benchmark stream failed to start at its rate. */
void sdrp_bench_start_failed(void);
/** Control task, ~1 Hz while analog TV runs: adaptive fallback. true = restart at a lower rate. */
bool sdrp_atv_watch(uint32_t now_ms, uint32_t rate, uint32_t rx_bytes, uint32_t app_drops, uint32_t usb_overruns,
                    float decoder_cpu);
/** Benchmark class of a listed rate (raw / with decoder); SDRP_UNTESTED if not listed or not run. */
void sdrp_rate_class(uint32_t rate, sdrp_class_t *raw, sdrp_class_t *dsp);
/** CPU load of core 0 / core 1 (0..1), from idle-hook accounting. */
void sdrp_core_load(float *c0, float *c1);
/** Device identity for the per-device profile (radio.c, after enumeration). */
void sdrp_set_device(const char *ident);

#ifdef __cplusplus
}
#endif
