/*
 * Bluetooth audio sink - see bt_audio_sink.h. Buffering logic in bt_sink_core.c (host-tested).
 */
#include "bt_audio_sink.h"

#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "bt_classic.h"
#include "bt_sink_core.h"
#include "le_audio.h"

static const char *TAG = "bt_sink";

#define RATE 48000
#define BLOCK 480                    /* 10 ms per write */
#define RING_FRAMES 16384            /* 341 ms, 64 KB in PSRAM */
#define TARGET_FRAMES (RATE / 10)    /* 100 ms: absorbs DAB+ superframe bursts (120 ms of audio at once) */
#define MAX_FILL_FRAMES (RATE / 4)   /* 250 ms: above this, stale audio is dropped */
#define SCRATCH_FRAMES (BLOCK + 32)

static bt_sink_core_t s_core;
static int16_t *s_ring_mem, *s_scratch, *s_out;
static volatile bt_sink_transport_t s_transport, s_active;
static volatile uint32_t s_frames_sent, s_write_fail;
static volatile int s_push_busy;
static TaskHandle_t s_task;

static void worker(void *arg)
{
    (void)arg;
    int64_t last = esp_timer_get_time();
    for (;;) {
        const bt_sink_transport_t t = s_transport;
        if (t != s_active) {
            bt_sink_core_restart(&s_core);
            s_active = t;
            ESP_LOGI(TAG, "transport: %s", t == BT_SINK_LE_AUDIO ? "LE Audio" : t == BT_SINK_CLASSIC ? "Classic" : "none");
        }
        if (t == BT_SINK_NONE) {
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100));
            last = esp_timer_get_time();
            continue;
        }
        const int64_t now = esp_timer_get_time();
        const float dt = (float)(now - last) * 1e-6f;
        last = now;
        bt_sink_core_pull(&s_core, s_out, BLOCK, dt);
        size_t taken;
        if (t == BT_SINK_LE_AUDIO) {
            taken = le_audio_write_pcm(s_out, BLOCK, 100);
        } else {
            taken = bt_classic_write_pcm(s_out, BLOCK, RATE, 2, 100);
        }
        if (taken == 0) {
            s_write_fail++;
            vTaskDelay(pdMS_TO_TICKS(10)); /* stream not up (yet): do not spin */
        } else {
            s_frames_sent += (uint32_t)taken;
        }
    }
}

esp_err_t bt_audio_sink_start(void)
{
    if (s_task) {
        return ESP_OK;
    }
    s_ring_mem = heap_caps_calloc(2 * RING_FRAMES, sizeof(int16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_scratch = heap_caps_calloc(2 * SCRATCH_FRAMES, sizeof(int16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_out = heap_caps_calloc(2 * BLOCK, sizeof(int16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_ring_mem || !s_scratch || !s_out ||
        !bt_sink_core_init(&s_core, s_ring_mem, RING_FRAMES, s_scratch, SCRATCH_FRAMES, RATE, RATE, TARGET_FRAMES,
                           MAX_FILL_FRAMES)) {
        return ESP_ERR_NO_MEM;
    }
    /* core 0 (core 1 = SDR DSP); priority 16: below the RTL-SDR USB tasks (18..20), above the speaker task (15)
     * and LVGL. The stack stays in PSRAM: nothing here touches flash. */
    if (xTaskCreatePinnedToCoreWithCaps(worker, "bt_sink", 4096, NULL, 16, &s_task, 0,
                                        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

void bt_audio_sink_set_transport(bt_sink_transport_t t)
{
    s_transport = t;
    if (s_task) {
        xTaskNotifyGive(s_task);
    }
}

bt_sink_transport_t bt_audio_sink_transport(void)
{
    return s_transport;
}

void bt_audio_sink_push(const int16_t *lr, uint32_t frames)
{
    if (s_active == BT_SINK_NONE || s_transport == BT_SINK_NONE || !s_task) {
        return;
    }
    /* single producer at a time: the DSP and the DAB+ player can overlap for a moment while the mode changes -
     * the loser drops its block instead of waiting */
    if (__atomic_exchange_n(&s_push_busy, 1, __ATOMIC_ACQUIRE)) {
        return;
    }
    bt_sink_core_push(&s_core, lr, frames);
    __atomic_store_n(&s_push_busy, 0, __ATOMIC_RELEASE);
}

void bt_audio_sink_get_stats(bt_sink_stats_t *o)
{
    memset(o, 0, sizeof(*o));
    o->transport = s_active;
    o->playing = s_core.playing;
    o->queue_ms = bt_sink_core_fill(&s_core) * 1000u / RATE;
    o->queue_cap_ms = RING_FRAMES * 1000u / RATE;
    o->queue_peak_ms = s_core.ring.peak_fill * 1000u / RATE;
    o->drift_ppm = bt_asrc_ppm(&s_core.asrc);
    o->underruns = s_core.underruns;
    o->overruns = s_core.ring.overrun_blocks;
    o->stale_drops = s_core.stale_events;
    o->frames_sent = s_frames_sent;
    o->write_fail = s_write_fail;
    uint32_t host_ms = 0;
    if (s_active == BT_SINK_LE_AUDIO) {
        le_audio_status_t st;
        le_audio_get_status(&st);
        host_ms = 40 + 10 + st.presentation_delay_us / 1000; /* LC3 queue ~40 ms + one frame + presentation delay */
    } else if (s_active == BT_SINK_CLASSIC) {
        host_ms = 50 + 40; /* PCM ring working level ~50 ms + SBC packets in flight (estimate) */
    }
    o->est_latency_ms = o->queue_ms + host_ms;
}
