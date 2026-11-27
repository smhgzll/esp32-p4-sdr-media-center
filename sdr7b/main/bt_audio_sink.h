/*
 * Bluetooth audio sink: the Bluetooth output of the audio router.
 *
 *   radio decoder -> audio_out (router) -> bt_audio_sink_push (own queue, never blocks)
 *                 -> bt_sink worker -> drift-corrected PCM -> LE Audio (LC3) or Classic (SBC) host -> SDIO -> C6
 *
 * One sink for every audio source (FM, DAB+, AM, NFM, SSB, ...): the decoders do not know about Bluetooth. The
 * worker task runs on core 0 and is paced by the Bluetooth host's own queue; while no transport is set it sleeps
 * and the queue is not filled.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    BT_SINK_NONE = 0,
    BT_SINK_LE_AUDIO,
    BT_SINK_CLASSIC,
} bt_sink_transport_t;

typedef struct {
    bt_sink_transport_t transport;
    bool playing;              /* prefill done, real audio flows */
    uint32_t queue_ms;         /* audio waiting in the sink queue */
    uint32_t queue_cap_ms;
    uint32_t queue_peak_ms;
    float drift_ppm;           /* resampler correction */
    uint32_t underruns;        /* queue ran dry while streaming */
    uint32_t overruns;         /* producer blocks dropped: queue full (slow / stalled link) */
    uint32_t stale_drops;      /* latency cuts (old audio dropped) */
    uint32_t frames_sent;
    uint32_t write_fail;       /* the host did not take a block (stream not ready / timeout) */
    uint32_t est_latency_ms;   /* queue + host queue + codec / presentation delay (estimate) */
} bt_sink_stats_t;

esp_err_t bt_audio_sink_start(void);
/** Set by the Bluetooth manager: where the audio goes (NONE = stop, queue flushed). */
void bt_audio_sink_set_transport(bt_sink_transport_t t);
bt_sink_transport_t bt_audio_sink_transport(void);
/** Producer side (audio router): interleaved stereo int16 at 48 kHz. Never blocks; drops when full. */
void bt_audio_sink_push(const int16_t *lr, uint32_t frames);
void bt_audio_sink_get_stats(bt_sink_stats_t *out);

#ifdef __cplusplus
}
#endif
