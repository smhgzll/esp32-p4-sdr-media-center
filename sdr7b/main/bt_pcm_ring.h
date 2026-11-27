/*
 * Bounded single-producer / single-consumer ring of interleaved stereo int16 frames.
 *
 * The Bluetooth output has its own queue so that a slow or stalled Bluetooth link can never hold up the speaker,
 * the PCM5102A or the radio DSP: the producer (audio router, called from the DSP or DAB task) never waits - a
 * block that does not fit is dropped whole and counted; the consumer (Bluetooth sink worker) reads at the pace of
 * the Bluetooth link and may drop stale frames to keep the latency bounded.
 *
 * Indices are free-running frame counters (wrap at 2^32); the capacity is a power of two. Plain C, no RTOS: the
 * acquire/release atomics are the only synchronisation (one producer and one consumer at a time).
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    int16_t *buf;  /* 2 * cap int16 (L, R) */
    uint32_t cap;  /* frames, power of two */
    uint32_t mask;
    uint32_t wr;   /* producer: frames written (free running) */
    uint32_t rd;   /* consumer: frames read (free running) */
    /* counters (written by one side each) */
    uint32_t overrun_blocks;  /* producer: blocks dropped because the ring was full */
    uint32_t overrun_frames;
    uint32_t stale_frames;    /* consumer: frames dropped to cut the latency */
    uint32_t peak_fill;       /* consumer: highest fill seen */
} bt_pcm_ring_t;

/** storage: 2 * cap_frames int16; cap_frames must be a power of two >= 64. */
bool bt_pcm_ring_init(bt_pcm_ring_t *r, int16_t *storage, uint32_t cap_frames);

/* ---- producer side ---- */
/** Copies all frames or none (returns false and counts an overrun when they do not fit). Never blocks. */
bool bt_pcm_ring_write(bt_pcm_ring_t *r, const int16_t *lr, uint32_t frames);
/** Room for this many frames now (a lower bound: the consumer may free more meanwhile). */
uint32_t bt_pcm_ring_space(const bt_pcm_ring_t *r);

/* ---- consumer side ---- */
/** Frames waiting now (a lower bound). */
uint32_t bt_pcm_ring_fill(const bt_pcm_ring_t *r);
/** Copies up to max frames, returns the number copied. */
uint32_t bt_pcm_ring_read(bt_pcm_ring_t *r, int16_t *lr, uint32_t max);
/** Drops up to n of the oldest frames (stale audio), returns the number dropped. */
uint32_t bt_pcm_ring_skip(bt_pcm_ring_t *r, uint32_t n);
/** Drops everything waiting (consumer side: after a disconnect, before a new stream). */
void bt_pcm_ring_flush(bt_pcm_ring_t *r);

#ifdef __cplusplus
}
#endif
