/*
 * The Bluetooth sink's buffering core: its own queue (bt_pcm_ring), drift control (bt_asrc), prefill, underrun and
 * stale-audio handling. Pure C: bt_audio_sink.c runs it in its worker task, the host tests run it against
 * simulated clocks.
 *
 *  producer (audio router)  --push-->  ring  --pull(n)-->  ASRC  -->  Bluetooth host (LC3 / SBC)
 *
 *  - pull() always returns n frames: real audio, or silence while the queue fills up (prefill to the target) and
 *    after an underrun - the Bluetooth stream keeps its pace and the device does not see a gap in the packets.
 *  - More than max_fill waiting (a stalled link, a burst): the oldest audio is dropped down to the target, so the
 *    radio stays live instead of lagging further and further behind.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "bt_asrc.h"
#include "bt_pcm_ring.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    bt_pcm_ring_t ring;
    bt_asrc_t asrc;
    uint32_t target;   /* frames held in the queue */
    uint32_t max_fill; /* above this, stale audio is dropped */
    bool playing;      /* prefill done */
    int16_t *scratch;  /* input block, scratch_cap frames */
    uint32_t scratch_cap;
    /* counters */
    uint32_t underruns;
    uint32_t stale_events;
    uint32_t silence_frames;
    uint32_t audio_frames;
} bt_sink_core_t;

/** ring_storage: 2 * ring_frames int16 (power of two); scratch: 2 * scratch_frames int16 (>= the largest pull + 16). */
bool bt_sink_core_init(bt_sink_core_t *s, int16_t *ring_storage, uint32_t ring_frames, int16_t *scratch,
                       uint32_t scratch_frames, uint32_t in_rate, uint32_t out_rate, uint32_t target_frames,
                       uint32_t max_fill_frames);
/** Producer: never blocks; false = the block was dropped (queue full). */
bool bt_sink_core_push(bt_sink_core_t *s, const int16_t *lr, uint32_t frames);
/** Consumer: fills out with n frames; returns how many of them are real audio (the rest is silence). */
uint32_t bt_sink_core_pull(bt_sink_core_t *s, int16_t *out, uint32_t n, float dt_s);
/** Consumer: drop everything and wait for a new prefill (stream stopped, device changed). */
void bt_sink_core_restart(bt_sink_core_t *s);
/** Queue fill in frames (consumer's view). */
uint32_t bt_sink_core_fill(const bt_sink_core_t *s);

#ifdef __cplusplus
}
#endif
