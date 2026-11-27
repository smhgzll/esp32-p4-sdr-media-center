#include "bt_pcm_ring.h"

#include <string.h>

static inline uint32_t load_acq(const uint32_t *p)
{
    return __atomic_load_n(p, __ATOMIC_ACQUIRE);
}

static inline void store_rel(uint32_t *p, uint32_t v)
{
    __atomic_store_n(p, v, __ATOMIC_RELEASE);
}

bool bt_pcm_ring_init(bt_pcm_ring_t *r, int16_t *storage, uint32_t cap_frames)
{
    if (!r || !storage || cap_frames < 64 || (cap_frames & (cap_frames - 1)) != 0) {
        return false;
    }
    memset(r, 0, sizeof(*r));
    r->buf = storage;
    r->cap = cap_frames;
    r->mask = cap_frames - 1;
    return true;
}

uint32_t bt_pcm_ring_space(const bt_pcm_ring_t *r)
{
    const uint32_t rd = load_acq(&r->rd);
    return r->cap - (r->wr - rd);
}

uint32_t bt_pcm_ring_fill(const bt_pcm_ring_t *r)
{
    const uint32_t wr = load_acq(&r->wr);
    return wr - r->rd;
}

bool bt_pcm_ring_write(bt_pcm_ring_t *r, const int16_t *lr, uint32_t frames)
{
    if (frames == 0) {
        return true;
    }
    if (frames > bt_pcm_ring_space(r)) {
        r->overrun_blocks++;
        r->overrun_frames += frames;
        return false;
    }
    const uint32_t w = r->wr;
    const uint32_t off = w & r->mask;
    const uint32_t first = frames < r->cap - off ? frames : r->cap - off;
    memcpy(&r->buf[2 * off], lr, (size_t)first * 2 * sizeof(int16_t));
    if (frames > first) {
        memcpy(r->buf, &lr[2 * first], (size_t)(frames - first) * 2 * sizeof(int16_t));
    }
    store_rel(&r->wr, w + frames);
    return true;
}

uint32_t bt_pcm_ring_read(bt_pcm_ring_t *r, int16_t *lr, uint32_t max)
{
    uint32_t n = bt_pcm_ring_fill(r);
    if (n > r->peak_fill) {
        r->peak_fill = n;
    }
    if (n > max) {
        n = max;
    }
    if (n == 0) {
        return 0;
    }
    const uint32_t rd = r->rd;
    const uint32_t off = rd & r->mask;
    const uint32_t first = n < r->cap - off ? n : r->cap - off;
    memcpy(lr, &r->buf[2 * off], (size_t)first * 2 * sizeof(int16_t));
    if (n > first) {
        memcpy(&lr[2 * first], r->buf, (size_t)(n - first) * 2 * sizeof(int16_t));
    }
    store_rel(&r->rd, rd + n);
    return n;
}

uint32_t bt_pcm_ring_skip(bt_pcm_ring_t *r, uint32_t n)
{
    const uint32_t f = bt_pcm_ring_fill(r);
    if (n > f) {
        n = f;
    }
    store_rel(&r->rd, r->rd + n);
    r->stale_frames += n;
    return n;
}

void bt_pcm_ring_flush(bt_pcm_ring_t *r)
{
    store_rel(&r->rd, load_acq(&r->wr));
}
