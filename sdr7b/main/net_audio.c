#include "esp_attr.h"
#include "net_audio.h"

#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "audio_out.h"
#include "bt_asrc.h"
#include "bt_pcm_ring.h"
#include "dsp.h"
#include "msglog.h"
#include "radio.h"

static const char *TAG = "net_audio";

#define NET_RING_FRAMES 131072u /* what AirPlay / DLNA may fill: ~2.7 s at 48 kHz, ~3 s at 44.1 kHz (DLNA waits at
                                 * most 5 s for the end of a song to play out) */
/* What the player keeps waiting before the outputs. Above audio_out's start threshold (100 ms of its 250 ms ring):
 * with less, the speaker / DAC never start (found on the board: 80 ms left them waiting for ever). */
#define OUT_TARGET_MS 150
#define BLOCK_OUT 240         /* output frames per step (5 ms) */
#define PREFILL_FRACTION 0.75f
#define FADE_IN_FRAMES 480    /* 10 ms ramp after every (re)start */

static bt_pcm_ring_t s_ring;
static int16_t *s_store;
static uint32_t s_ring_frames;          /* allocated (power of two) */
static volatile uint32_t s_cap_frames;  /* what the current source may fill */
static volatile uint64_t s_played;      /* frames read by the player since begin / flush */
static volatile bool s_fadeout_req, s_fadeout_done;
static volatile bool s_eos;               /* the source wrote its last frame: play out what is left */
static bt_asrc_t s_asrc;
static TaskHandle_t s_task;
static SemaphoreHandle_t s_mtx; /* state below */
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static net_audio_status_t s_st;
static net_audio_stop_cb_t s_stop_cb;
static volatile bool s_flush_req, s_reset_req;
static volatile float s_gain = 1.0f;
static int64_t s_prog_at; /* when the position was set (us) */

/* cover art: encoded copy (s_art_mtx) and the decoded picture for the screen (s_mux) */
#define ART_MAX (1024 * 1024)
static SemaphoreHandle_t s_art_mtx;
static uint8_t *s_art;          /* PSRAM, ART_MAX */
static size_t s_art_len;
static volatile bool s_art_dirty;
static TaskHandle_t s_art_task;
static dab_slide_t s_art_img;   /* decoded, waiting for the UI */
static uint32_t s_art_seq;
static bool s_radio_idled;  /* we stopped the RTL-SDR stream for this network stream */

/* While a network stream plays, an audio app of the radio (FM/AM, DAB+, TV) has nothing to do - it is muted - so its
 * USB stream and DSP stop too (frees both cores for the decoders). Decoders (ADS-B, AIS, 433 MHz) keep running. */
static void radio_pause_for_stream(bool on)
{
    if (on) {
        radio_snapshot_t rs;
        radio_get_snapshot(&rs);
        if (!s_radio_idled && (rs.app == RADIO_APP_LISTEN || rs.app == RADIO_APP_DAB || rs.app == RADIO_APP_ATV)) {
            radio_set_idle(true);
            s_radio_idled = true;
        }
    } else if (s_radio_idled) {
        radio_set_idle(false);
        s_radio_idled = false;
    }
}

const char *net_src_name(net_src_t s)
{
    static const char *n[NET_SRC_COUNT] = {"none", "AirPlay", "DLNA", "Audio CD", "Music"};
    return (unsigned)s < NET_SRC_COUNT ? n[s] : "?";
}

static void bump(void)
{
    s_st.gen++;
}

/* ------------------------------------------------------------------ player task */

static void player(void *arg)
{
    (void)arg;
    static EXT_RAM_BSS_ATTR int16_t in[2 * (BLOCK_OUT * 2 + 64)];
    static EXT_RAM_BSS_ATTR int16_t out[2 * BLOCK_OUT];
    static EXT_RAM_BSS_ATTR float f[2 * BLOCK_OUT];
    int64_t last = esp_timer_get_time();
    bool primed = false;
    bool quiet = false;      /* faded out for a pause (or the end of the stream) */
    uint32_t fade_in = 0;    /* frames of the fade-in done */
    for (;;) {
        const net_src_t src = s_st.src;
        if (src == NET_SRC_NONE) {
            primed = false;
            if (s_fadeout_req) {
                s_fadeout_req = false;
                s_fadeout_done = true;
            }
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(200));
            last = esp_timer_get_time();
            continue;
        }
        if (s_flush_req) {
            bt_pcm_ring_flush(&s_ring);
            s_played = 0;
            s_eos = false;
            s_flush_req = false; /* after the counter: net_audio_flush_sync() waits for this */
            primed = false;
        }
        if (s_reset_req) {
            s_reset_req = false;
            bt_asrc_reset(&s_asrc);
            primed = false;
        }
        /* pace on the outputs */
        if (audio_out_backlog_ms() >= OUT_TARGET_MS) {
            vTaskDelay(pdMS_TO_TICKS(4));
            continue;
        }
        /* pause / end: one block fading to silence first, so the output does not stop on a click */
        const bool silence = s_st.paused || s_fadeout_req;
        if (silence && (quiet || !primed)) {
            quiet = true;
            if (s_fadeout_req) {
                s_fadeout_req = false;
                s_fadeout_done = true;
            }
            vTaskDelay(pdMS_TO_TICKS(4));
            continue;
        }
        if (!silence && quiet) {
            quiet = false;
            fade_in = 0;
        }
        const uint32_t fill = bt_pcm_ring_fill(&s_ring);
        const uint32_t target = (uint32_t)((uint64_t)s_st.target_ms * s_st.rate / 1000u);
        const bool eos = s_eos; /* a short file, or the tail of the last one: no prefill, no underrun */
        if (!primed) {
            if (fill < (uint32_t)(target * PREFILL_FRACTION) && !(eos && fill > 0)) {
                vTaskDelay(pdMS_TO_TICKS(10));
                last = esp_timer_get_time();
                continue;
            }
            primed = true;
            fade_in = 0;
            bt_asrc_reset(&s_asrc);
            portENTER_CRITICAL(&s_mux);
            s_st.playing = true;
            bump();
            portEXIT_CRITICAL(&s_mux);
        }
        const int64_t now = esp_timer_get_time();
        /* drift correction only for a pushed stream (AirPlay: the sender's clock). DLNA is pulled at our pace and
         * keeps the buffer full - correcting would only bend the pitch */
        if (src == NET_SRC_AIRPLAY) {
            bt_asrc_update(&s_asrc, (float)fill, (float)(now - last) / 1e6f);
        }
        last = now;
        const uint32_t need = bt_asrc_needed(&s_asrc, BLOCK_OUT);
        if (fill < need && !(eos && fill > 0)) {
            /* ran dry: wait for the prefill again (at the end of a stream: it is over) */
            primed = false;
            portENTER_CRITICAL(&s_mux);
            if (!eos) {
                s_st.underruns++;
            }
            s_st.playing = false;
            bump();
            portEXIT_CRITICAL(&s_mux);
            continue;
        }
        const uint32_t got = bt_pcm_ring_read(&s_ring, in, need);
        if (got < need) {
            memset(in + 2 * got, 0, (size_t)(need - got) * 2 * sizeof(int16_t)); /* the last block, padded */
        }
        s_played += got;
        uint32_t used = 0;
        const uint32_t n = bt_asrc_process(&s_asrc, in, need, out, BLOCK_OUT, &used);
        const float g = s_gain * (1.0f / 32768.0f);
        if (silence) {
            /* last block before the pause / end: 1 -> 0 */
            for (uint32_t i = 0; i < n; i++) {
                const float r = g * (float)(n - 1 - i) / (float)n;
                f[2 * i] = out[2 * i] * r;
                f[2 * i + 1] = out[2 * i + 1] * r;
            }
            quiet = true;
        } else if (fade_in < FADE_IN_FRAMES) {
            for (uint32_t i = 0; i < n; i++) {
                const float r = fade_in < FADE_IN_FRAMES ? g * (float)fade_in / FADE_IN_FRAMES : g;
                fade_in++;
                f[2 * i] = out[2 * i] * r;
                f[2 * i + 1] = out[2 * i + 1] * r;
            }
        } else {
            for (uint32_t i = 0; i < 2 * n; i++) {
                f[i] = out[i] * g;
            }
        }
        audio_out_push_stereo_from(AUDIO_SRC_NET, f, n);
        if (silence && s_fadeout_req) {
            s_fadeout_req = false;
            s_fadeout_done = true;
        }
    }
}

/* ------------------------------------------------------------------ API */

static void art_task(void *arg)
{
    (void)arg;
    static uint8_t *copy; /* decoded outside the lock */
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (!s_art_dirty) {
            continue;
        }
        s_art_dirty = false;
        if (!copy) {
            copy = heap_caps_malloc(ART_MAX, MALLOC_CAP_SPIRAM);
            if (!copy) {
                continue;
            }
        }
        xSemaphoreTake(s_art_mtx, portMAX_DELAY);
        const size_t n = s_art_len;
        memcpy(copy, s_art, n);
        xSemaphoreGive(s_art_mtx);
        dab_slide_t img;
        memset(&img, 0, sizeof(img));
        if (n && !dab_sls_decode_image(copy, n, &img)) {
            ESP_LOGW(TAG, "cover art (%u bytes) not decoded", (unsigned)n);
            memset(&img, 0, sizeof(img));
        }
        uint16_t *old;
        portENTER_CRITICAL(&s_mux);
        old = s_art_img.pixels; /* not taken by the UI: drop it */
        s_art_img = img;
        s_art_seq++;
        portEXIT_CRITICAL(&s_mux);
        if (old) {
            heap_caps_free(old);
        }
    }
}

void net_audio_set_art(net_src_t src, const uint8_t *data, size_t len)
{
    if (s_st.src != src || !s_art_mtx) {
        return;
    }
    if (len > ART_MAX) {
        len = 0;
    }
    if (!s_art && len) {
        s_art = heap_caps_malloc(ART_MAX, MALLOC_CAP_SPIRAM);
        if (!s_art) {
            return;
        }
    }
    xSemaphoreTake(s_art_mtx, portMAX_DELAY);
    if (len) {
        memcpy(s_art, data, len);
    }
    s_art_len = len;
    xSemaphoreGive(s_art_mtx);
    portENTER_CRITICAL(&s_mux);
    s_st.art_gen++;
    s_st.art_bytes = (uint32_t)len;
    bump();
    portEXIT_CRITICAL(&s_mux);
    if (!s_art_task && xTaskCreatePinnedToCoreWithCaps(art_task, "net_art", 32 * 1024, NULL, 3, &s_art_task, 0,
                                                       MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS) {
        s_art_task = NULL;
        return;
    }
    s_art_dirty = true;
    xTaskNotifyGive(s_art_task);
}

bool net_audio_art_lock(const uint8_t **data, size_t *len, const char **mime)
{
    if (!s_art_mtx) {
        return false;
    }
    xSemaphoreTake(s_art_mtx, portMAX_DELAY);
    if (!s_art || s_art_len < 4 || s_st.src == NET_SRC_NONE) {
        xSemaphoreGive(s_art_mtx);
        return false;
    }
    *data = s_art;
    *len = s_art_len;
    *mime = s_art[0] == 0x89 ? "image/png" : "image/jpeg";
    return true;
}

void net_audio_art_unlock(void)
{
    xSemaphoreGive(s_art_mtx);
}

bool net_audio_take_art(dab_slide_t *out, uint32_t *seq)
{
    bool fresh = false;
    portENTER_CRITICAL(&s_mux);
    if (s_art_seq != *seq) {
        *seq = s_art_seq;
        *out = s_art_img;
        s_art_img.pixels = NULL; /* ownership moves to the caller */
        fresh = true;
    }
    portEXIT_CRITICAL(&s_mux);
    return fresh;
}

esp_err_t net_audio_init(void)
{
    if (s_task) {
        return ESP_OK;
    }
    s_mtx = xSemaphoreCreateMutex();
    s_art_mtx = xSemaphoreCreateMutex();
    if (!s_mtx || !s_art_mtx) {
        return ESP_ERR_NO_MEM;
    }
    if (xTaskCreatePinnedToCoreWithCaps(player, "net_play", 6 * 1024, NULL, 15, &s_task, 0,
                                        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS) {
        s_task = NULL;
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

bool net_audio_begin(net_src_t src, uint32_t rate, uint32_t target_ms, const char *client, net_audio_stop_cb_t stop)
{
    if (!s_task || src == NET_SRC_NONE || rate < 8000 || rate > 96000) {
        return false;
    }
    if (!s_store) {
        /* the largest power of two within the read-ahead setting, at least the network sources' size */
        uint32_t frames = NET_RING_FRAMES;
        while (frames * 2u <= (uint32_t)CONFIG_SDR7B_MEDIA_READAHEAD_KB * 256u) {
            frames *= 2u;
        }
        s_store = heap_caps_malloc(2 * frames * sizeof(int16_t), MALLOC_CAP_SPIRAM);
        if (!s_store && frames > NET_RING_FRAMES) {
            ESP_LOGW(TAG, "no PSRAM for a %u KB read-ahead, using %u KB", (unsigned)(frames / 256u),
                     (unsigned)(NET_RING_FRAMES / 256u));
            frames = NET_RING_FRAMES;
            s_store = heap_caps_malloc(2 * frames * sizeof(int16_t), MALLOC_CAP_SPIRAM);
        }
        if (!s_store) {
            ESP_LOGE(TAG, "no PSRAM for the stream buffer");
            return false;
        }
        bt_pcm_ring_init(&s_ring, s_store, frames);
        s_ring_frames = frames;
    }
    const bool local = src == NET_SRC_CD || src == NET_SRC_FILE;
    const uint32_t cap = local ? s_ring_frames : (NET_RING_FRAMES < s_ring_frames ? NET_RING_FRAMES : s_ring_frames);
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    net_audio_stop_cb_t old_cb = NULL;
    if (s_st.src != NET_SRC_NONE && s_st.src != src) {
        old_cb = s_stop_cb; /* the other receiver loses the output */
        msglog_add(MSG_SYS, "%s takes over from %s", net_src_name(src), net_src_name(s_st.src));
    }
    const uint32_t max_ms = (uint32_t)((uint64_t)(cap - 4096) * 1000u / rate);
    portENTER_CRITICAL(&s_mux);
    const bool was = s_st.src != NET_SRC_NONE;
    const uint32_t art_gen = s_st.art_gen;
    memset(&s_st, 0, offsetof(net_audio_status_t, gen));
    s_st.art_gen = art_gen + 1; /* no art for the new stream yet */
    s_st.src = src;
    s_st.rate = rate;
    s_st.target_ms = target_ms > max_ms ? max_ms : target_ms;
    s_st.capacity_ms = (uint32_t)((uint64_t)cap * 1000u / rate);
    s_st.volume_db = 0.0f;
    snprintf(s_st.client, sizeof(s_st.client), "%s", client ? client : "");
    bump();
    portEXIT_CRITICAL(&s_mux);
    s_stop_cb = stop;
    s_cap_frames = cap;
    s_gain = 1.0f;
    float target_frames = (float)s_st.target_ms * rate / 1000.0f;
    if (!was) {
        bt_asrc_init(&s_asrc, rate, DSP_AUDIO_RATE, target_frames);
    } else {
        bt_asrc_set_rates(&s_asrc, rate, DSP_AUDIO_RATE);
        s_asrc.target = target_frames;
    }
    s_flush_req = true;
    s_reset_req = true;
    audio_out_set_source(AUDIO_SRC_NET);
    radio_pause_for_stream(true);
    /* no cover art from the previous stream */
    xSemaphoreTake(s_art_mtx, portMAX_DELAY);
    s_art_len = 0;
    xSemaphoreGive(s_art_mtx);
    uint16_t *old_px;
    portENTER_CRITICAL(&s_mux);
    old_px = s_art_img.pixels;
    memset(&s_art_img, 0, sizeof(s_art_img));
    s_art_seq++;
    portEXIT_CRITICAL(&s_mux);
    if (old_px) {
        heap_caps_free(old_px);
    }
    xSemaphoreGive(s_mtx);
    xTaskNotifyGive(s_task);
    if (old_cb) {
        old_cb();
    }
    ESP_LOGI(TAG, "%s stream from %s, %u Hz, %u ms buffer", net_src_name(src), client ? client : "?", (unsigned)rate,
             (unsigned)s_st.target_ms);
    return true;
}

void net_audio_end(net_src_t src)
{
    if (!s_mtx) {
        return;
    }
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    if (s_st.src == src && src != NET_SRC_NONE && s_st.playing && !s_st.paused) {
        /* let the player fade out (one 5 ms block) before the output goes back to the radio */
        s_fadeout_done = false;
        s_fadeout_req = true;
        for (int i = 0; i < 10 && !s_fadeout_done; i++) {
            vTaskDelay(pdMS_TO_TICKS(5));
        }
        s_fadeout_req = false;
    }
    if (s_st.src == src && src != NET_SRC_NONE) {
        portENTER_CRITICAL(&s_mux);
        s_st.src = NET_SRC_NONE;
        s_st.playing = false;
        bump();
        portEXIT_CRITICAL(&s_mux);
        s_stop_cb = NULL;
        s_flush_req = true;
        audio_out_set_source(AUDIO_SRC_RADIO);
        radio_pause_for_stream(false);
        s_st.art_bytes = 0;
        ESP_LOGI(TAG, "%s stream ended - radio again", net_src_name(src));
    }
    xSemaphoreGive(s_mtx);
}

bool net_audio_active(net_src_t src)
{
    return src != NET_SRC_NONE && s_st.src == src;
}

uint32_t net_audio_write(net_src_t src, const int16_t *lr, uint32_t frames, uint32_t wait_ms)
{
    if (s_st.src != src || !s_store) {
        return 0;
    }
    uint32_t done = 0;
    uint32_t waited = 0;
    while (done < frames) {
        if (s_flush_req) {
            /* the player flushes from its side first; writing now would race the flush */
            if (waited >= wait_ms) {
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(5));
            waited += 5;
            continue;
        }
        uint32_t room = bt_pcm_ring_space(&s_ring);
        const uint32_t fill = bt_pcm_ring_fill(&s_ring);
        const uint32_t cap_room = s_cap_frames > fill ? s_cap_frames - fill : 0;
        if (room > cap_room) {
            room = cap_room;
        }
        if (room == 0) {
            if (waited >= wait_ms) {
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(10));
            waited += 10;
            if (s_st.src != src) {
                break;
            }
            continue;
        }
        const uint32_t k = frames - done < room ? frames - done : room;
        bt_pcm_ring_write(&s_ring, lr + 2 * done, k);
        done += k;
        s_eos = false;
    }
    /* local sources (CD, files) fill the room they are given and come back: not an overrun */
    if (done < frames && src != NET_SRC_CD && src != NET_SRC_FILE) {
        portENTER_CRITICAL(&s_mux);
        s_st.overruns++;
        portEXIT_CRITICAL(&s_mux);
    }
    return done;
}

void net_audio_end_of_stream(net_src_t src)
{
    if (s_st.src == src && src != NET_SRC_NONE) {
        s_eos = true;
        xTaskNotifyGive(s_task);
    }
}

void net_audio_flush(net_src_t src)
{
    if (s_st.src == src) {
        s_flush_req = true;
        portENTER_CRITICAL(&s_mux);
        s_st.playing = false;
        bump();
        portEXIT_CRITICAL(&s_mux);
    }
}

bool net_audio_flush_sync(net_src_t src, uint32_t timeout_ms)
{
    if (s_st.src != src || src == NET_SRC_NONE) {
        return false;
    }
    net_audio_flush(src);
    xTaskNotifyGive(s_task);
    for (uint32_t t = 0; s_flush_req; t += 2) {
        if (t >= timeout_ms || s_st.src != src) {
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(2));
    }
    return true;
}

uint64_t net_audio_played(net_src_t src)
{
    return s_st.src == src ? s_played : 0;
}

void net_audio_set_format(net_src_t src, const char *codec, uint8_t bits, uint8_t channels)
{
    if (s_st.src != src) {
        return;
    }
    portENTER_CRITICAL(&s_mux);
    snprintf(s_st.codec, sizeof(s_st.codec), "%s", codec ? codec : "");
    s_st.bits = bits;
    s_st.channels = channels;
    bump();
    portEXIT_CRITICAL(&s_mux);
}

void net_audio_pause(net_src_t src, bool pause)
{
    if (s_st.src == src && s_st.paused != pause) {
        portENTER_CRITICAL(&s_mux);
        s_st.paused = pause;
        bump();
        portEXIT_CRITICAL(&s_mux);
    }
}

void net_audio_set_volume_db(net_src_t src, float db)
{
    if (s_st.src != src) {
        return;
    }
    s_gain = db <= -100.0f ? 0.0f : powf(10.0f, db / 20.0f);
    portENTER_CRITICAL(&s_mux);
    s_st.volume_db = db;
    bump();
    portEXIT_CRITICAL(&s_mux);
}

void net_audio_set_meta(net_src_t src, const char *title, const char *artist, const char *album)
{
    if (s_st.src != src) {
        return;
    }
    portENTER_CRITICAL(&s_mux);
    if (title) {
        snprintf(s_st.title, sizeof(s_st.title), "%s", title);
    }
    if (artist) {
        snprintf(s_st.artist, sizeof(s_st.artist), "%s", artist);
    }
    if (album) {
        snprintf(s_st.album, sizeof(s_st.album), "%s", album);
    }
    bump();
    portEXIT_CRITICAL(&s_mux);
}

void net_audio_set_progress(net_src_t src, uint32_t position_s, uint32_t duration_s)
{
    if (s_st.src != src) {
        return;
    }
    portENTER_CRITICAL(&s_mux);
    s_st.position_s = position_s;
    s_st.duration_s = duration_s;
    s_prog_at = esp_timer_get_time();
    bump();
    portEXIT_CRITICAL(&s_mux);
}

uint32_t net_audio_buffered(net_src_t src)
{
    return s_st.src == src && s_store ? bt_pcm_ring_fill(&s_ring) : 0;
}

uint32_t net_audio_room(net_src_t src)
{
    if (s_st.src != src || !s_store || s_flush_req) {
        return 0;
    }
    const uint32_t fill = bt_pcm_ring_fill(&s_ring);
    const uint32_t cap = s_cap_frames > fill ? s_cap_frames - fill : 0;
    const uint32_t space = bt_pcm_ring_space(&s_ring);
    return cap < space ? cap : space;
}

void net_audio_stop_user(void)
{
    if (!s_mtx) {
        return;
    }
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    const net_src_t src = s_st.src;
    net_audio_stop_cb_t cb = s_stop_cb;
    xSemaphoreGive(s_mtx);
    if (src == NET_SRC_NONE) {
        return;
    }
    if (cb) {
        cb(); /* the receiver closes its session and calls net_audio_end() */
    }
    net_audio_end(src);
}

void net_audio_get_status(net_audio_status_t *out)
{
    portENTER_CRITICAL(&s_mux);
    *out = s_st;
    portEXIT_CRITICAL(&s_mux);
    if (out->src != NET_SRC_NONE && out->rate) {
        out->buffered_ms = (uint32_t)((uint64_t)bt_pcm_ring_fill(&s_ring) * 1000u / out->rate);
        out->drift_ppm = bt_asrc_ppm(&s_asrc);
        if (out->duration_s && out->playing && !out->paused && s_prog_at) {
            /* the sender reports the position at track changes only: count on */
            uint32_t p = out->position_s + (uint32_t)((esp_timer_get_time() - s_prog_at) / 1000000);
            out->position_s = p > out->duration_s ? out->duration_s : p;
        }
    }
}
