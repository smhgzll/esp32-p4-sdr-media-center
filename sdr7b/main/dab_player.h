/*
 * DAB+ audio playback: AAC access units (from dabplus) -> FAAD2 (HE-AAC v2,
 * 960-sample frames) -> mono -> 48 kHz -> audio_out.
 *
 * dab_player_push_au() is called from the DSP task and only copies the AU
 * into a queue; decoding runs in its own task on core 0 so it does not
 * compete with the OFDM demodulator on core 1.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "dabplus.h"

#ifdef __cplusplus
extern "C" {
#endif

void dab_player_start(void);
/** Safe to use as (or from) a dabplus_au_cb. */
void dab_player_push_au(const uint8_t *au, size_t len, const dabplus_info_t *info);
/** Drop queued audio and force decoder re-init (service change). */
void dab_player_reset(void);
/** Decoded / failed AU counters for diagnostics. */
void dab_player_get_stats(uint32_t *decoded, uint32_t *errors, uint32_t *dropped);

#ifdef __cplusplus
}
#endif
