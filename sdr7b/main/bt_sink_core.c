#include "bt_sink_core.h"

#include <string.h>

bool bt_sink_core_init(bt_sink_core_t *s, int16_t *ring_storage, uint32_t ring_frames, int16_t *scratch,
                       uint32_t scratch_frames, uint32_t in_rate, uint32_t out_rate, uint32_t target_frames,
                       uint32_t max_fill_frames)
{
    memset(s, 0, sizeof(*s));
    if (!bt_pcm_ring_init(&s->ring, ring_storage, ring_frames) || !scratch || target_frames == 0 ||
        max_fill_frames <= target_frames || max_fill_frames > ring_frames) {
        return false;
    }
    s->scratch = scratch;
    s->scratch_cap = scratch_frames;
    s->target = target_frames;
    s->max_fill = max_fill_frames;
    bt_asrc_init(&s->asrc, in_rate, out_rate, (float)target_frames);
    return true;
}

bool bt_sink_core_push(bt_sink_core_t *s, const int16_t *lr, uint32_t frames)
{
    return bt_pcm_ring_write(&s->ring, lr, frames);
}

uint32_t bt_sink_core_fill(const bt_sink_core_t *s)
{
    return bt_pcm_ring_fill(&s->ring);
}

void bt_sink_core_restart(bt_sink_core_t *s)
{
    bt_pcm_ring_flush(&s->ring);
    bt_asrc_reset(&s->asrc);
    s->playing = false;
}

uint32_t bt_sink_core_pull(bt_sink_core_t *s, int16_t *out, uint32_t n, float dt_s)
{
    uint32_t fill = bt_pcm_ring_fill(&s->ring);
    if (!s->playing) {
        if (fill < s->target) {
            memset(out, 0, (size_t)n * 2 * sizeof(int16_t));
            s->silence_frames += n;
            return 0;
        }
        s->playing = true;
        bt_asrc_reset(&s->asrc);
    }
    if (fill > s->max_fill) {
        bt_pcm_ring_skip(&s->ring, fill - s->target);
        s->stale_events++;
        fill = s->target;
        bt_asrc_reset(&s->asrc); /* the filtered fill would remember the backlog */
    }
    bt_asrc_update(&s->asrc, (float)fill, dt_s);
    uint32_t need = bt_asrc_needed(&s->asrc, n);
    if (need > s->scratch_cap) {
        need = s->scratch_cap;
    }
    const uint32_t got = bt_pcm_ring_read(&s->ring, s->scratch, need);
    uint32_t used = 0;
    const uint32_t made = bt_asrc_process(&s->asrc, s->scratch, got, out, n, &used);
    if (made < n) {
        /* ran dry: pad with silence and fill up again before playing on */
        memset(&out[2 * made], 0, (size_t)(n - made) * 2 * sizeof(int16_t));
        s->silence_frames += n - made;
        s->underruns++;
        s->playing = false;
    }
    s->audio_frames += made;
    return made;
}
