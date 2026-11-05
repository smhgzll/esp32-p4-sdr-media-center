/*
 * DAB Main Service Channel sub-channel decoder (Mode I, stream mode).
 *
 * Per CIF (24 ms, 4 per frame = symbols 5..76, 18 symbols each) the selected
 * sub-channel's capacity units are collected from the OFDM soft bits, time
 * de-interleaved (16 CIFs, bit-reversed delay pattern), depunctured (EEP-A/B
 * or UEP profile), Viterbi decoded and energy-dispersal descrambled. Each
 * resulting logical frame (bitrate * 3 bytes) is passed to the callback.
 * The first 15 CIFs after selection or a sync break only fill the
 * de-interleaver and produce no output.
 *
 * Single task (the DSP task). ~0.9 MB PSRAM for the largest sub-channel.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "dab_fic.h"
#include "dab_ofdm.h"

#ifdef __cplusplus
extern "C" {
#endif

#define DAB_MSC_MAX_CU 576    /* largest supported sub-channel (384 kbit/s EEP-1A) */
#define DAB_MSC_MAX_KBPS 384

typedef void (*dab_frame_cb_t)(void *ctx, const uint8_t *frame, size_t len);

typedef struct {
    uint32_t cifs;        /* CIFs collected */
    uint32_t frames_out;  /* logical frames delivered */
    uint32_t breaks;      /* de-interleaver restarts (selection, sync loss) */
} dab_msc_stats_t;

typedef struct dab_msc dab_msc_t;

dab_msc_t *dab_msc_create(void);
void dab_msc_destroy(dab_msc_t *m);
/** sc = NULL deselects. Returns false if the parameters are unsupported. */
bool dab_msc_select(dab_msc_t *m, const dab_subch_t *sc, dab_frame_cb_t cb, void *ctx);
/** ORs the OFDM symbols carrying the selected sub-channel into need[]. */
void dab_msc_symbols_needed(const dab_msc_t *m, uint8_t need[DAB_SYMS + 1]);
/** Feed OFDM symbols (dab_ofdm callback; l = 1 with soft = NULL marks a frame start). */
void dab_msc_symbol(dab_msc_t *m, int l, const int8_t *soft, uint32_t frame);
void dab_msc_get_stats(const dab_msc_t *m, dab_msc_stats_t *st);

#ifdef __cplusplus
}
#endif
