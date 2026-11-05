/*
 * DAB receiver top level: OFDM demodulator + FIC decoder + one MSC
 * sub-channel decoder.
 *
 *   dab_rx_t *rx = dab_rx_create();
 *   dab_rx_process(rx, iq, bytes);            // DSP task, CU8 @ 2.048 MS/s
 *   dab_rx_get_ensemble(rx, &ens);            // any task
 *   dab_rx_select_service(rx, sid, cb, ctx);  // any task; cb runs on the DSP task
 *
 * The callback receives each logical frame (bitrate * 3 bytes per 24 ms) of
 * the selected sub-channel - for DAB+ the input of the superframe layer.
 * Only the PRS, the FIC symbols and the symbols of the selected sub-channel
 * (plus their differential references) are demodulated; while a sub-channel
 * is decoded the FIC runs in economy mode (one CIF's FIBs per frame).
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "dab_fic.h"
#include "dab_msc.h"
#include "dab_ofdm.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    dab_ofdm_status_t ofdm;
    dab_fic_stats_t fic;
    dab_msc_stats_t msc;
    int subch;        /* selected sub-channel id, -1 = none */
    bool subch_ok;    /* selection applied (parameters known and supported) */
} dab_rx_status_t;

typedef struct dab_rx dab_rx_t;

/** Allocates everything (~2 MB PSRAM). NULL on failure. */
dab_rx_t *dab_rx_create(void);
void dab_rx_destroy(dab_rx_t *rx);
/** After retuning: clears the ensemble database and the selection, re-acquires.
 *  Any task (applied by the next dab_rx_process call). */
void dab_rx_reset(dab_rx_t *rx);
/** DSP task. iq: CU8 interleaved, bytes = 2 * samples, any length. */
void dab_rx_process(dab_rx_t *rx, const uint8_t *iq, size_t bytes);
void dab_rx_get_ensemble(dab_rx_t *rx, dab_ensemble_t *out);
/** Selects a sub-channel by id (-1 = none). Any task; applied on the DSP task
 *  as soon as FIG 0/1 for it has been received. */
void dab_rx_select_subch(dab_rx_t *rx, int subch_id, dab_frame_cb_t cb, void *ctx);
/** Selects the primary audio sub-channel of a service; false if unknown yet. */
bool dab_rx_select_service(dab_rx_t *rx, uint32_t sid, dab_frame_cb_t cb, void *ctx);
/** FIC economy (default on): while a sub-channel is being decoded, only the
 *  FIBs of one CIF per frame are decoded (see dab_fic_set_economy). Any task. */
void dab_rx_set_fic_economy(dab_rx_t *rx, bool on);
void dab_rx_get_status(dab_rx_t *rx, dab_rx_status_t *st);

#ifdef __cplusplus
}
#endif
