/*
 * Speaker output for the Waveshare ESP32-P4-WIFI6-Touch-LCD-7B.
 *
 * The BSP owns I2S + ES8311 + NS4150B power amplifier (PA_CTRL GPIO53).
 * The SDR produces audio on the dongle's crystal clock, the codec consumes on
 * the P4's I2S clock; a ~250 ms ring absorbs the drift. On overflow we drop,
 * on underrun we play silence.
 *
 * Optional second output: a PCM5102A on its own I2S controller (48 kHz,
 * 16-bit stereo Philips, no MCLK - the DAC's PLL runs from BCK). Both I2S
 * clocks come from the same source with the same dividers, so the audio task
 * can feed one, the other or both with the same frames; whichever is written
 * paces the loop.
 */
#include "audio_out.h"

#include <string.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/stream_buffer.h"
#include "esp_log.h"
#include "esp_codec_dev.h"
#include "esp_heap_caps.h"
#include "driver/i2s_std.h"
#include "driver/gpio.h"
#include "nvs.h"
#include "bsp/esp-bsp.h"
#include "dsp.h"
#include "msglog.h"

static const char *TAG = "audio";

#define FRAME_SAMPLES   480                   /* 10 ms @ 48 kHz */
#define RING_FRAMES     (DSP_AUDIO_RATE / 4)  /* 250 ms */
#define PREFILL_FRAMES  (DSP_AUDIO_RATE / 10) /* start playback at 100 ms */
#define FRAME_BYTES     (2 * sizeof(int16_t)) /* the ring holds L, R int16 */

static esp_codec_dev_handle_t s_spk;
static StreamBufferHandle_t s_ring;
static volatile int s_volume = 60;
static volatile bool s_mute;
static volatile unsigned s_underruns, s_overflows;
static volatile audio_out_tap_t s_tap;

/* external DAC */
static i2s_chan_handle_t s_ext;
static volatile audio_route_t s_route = AUDIO_ROUTE_ONBOARD;
static volatile bool s_ext_detected, s_ext_force;
static audio_route_t s_active = AUDIO_ROUTE_ONBOARD;  /* audio task only */

const char *audio_route_name(audio_route_t r)
{
    static const char *n[] = {"on-board speaker", "PCM5102A", "both"};
    return (unsigned)r < 3 ? n[r] : "?";
}

static void prefs_load(void)
{
    nvs_handle_t h;
    if (nvs_open("audio", NVS_READONLY, &h) == ESP_OK) {
        uint8_t v;
        if (nvs_get_u8(h, "route", &v) == ESP_OK && v <= AUDIO_ROUTE_BOTH) {
            s_route = (audio_route_t)v;
        }
        if (nvs_get_u8(h, "force", &v) == ESP_OK) {
            s_ext_force = v != 0;
        }
        nvs_close(h);
    }
}

static void prefs_save(void)
{
    nvs_handle_t h;
    if (nvs_open("audio", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, "route", (uint8_t)s_route);
        nvs_set_u8(h, "force", s_ext_force ? 1 : 0);
        nvs_commit(h);
        nvs_close(h);
    }
}

static bool ext_open(void)
{
    if (s_ext) {
        return true;
    }
    i2s_chan_config_t cc = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_AUTO, I2S_ROLE_MASTER);
    cc.dma_desc_num = 4;
    cc.dma_frame_num = FRAME_SAMPLES;
    cc.auto_clear = true; /* silence when not fed */
    if (i2s_new_channel(&cc, &s_ext, NULL) != ESP_OK) {
        s_ext = NULL;
        return false;
    }
    i2s_std_config_t sc = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(DSP_AUDIO_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = AUDIO_EXT_BCK_IO,
            .ws = AUDIO_EXT_WS_IO,
            .dout = AUDIO_EXT_DOUT_IO,
            .din = I2S_GPIO_UNUSED,
        },
    };
    if (i2s_channel_init_std_mode(s_ext, &sc) != ESP_OK || i2s_channel_enable(s_ext) != ESP_OK) {
        i2s_del_channel(s_ext);
        s_ext = NULL;
        ESP_LOGE(TAG, "PCM5102A I2S init failed");
        return false;
    }
    ESP_LOGI(TAG, "PCM5102A I2S running (BCK IO%d, LRCK IO%d, DIN IO%d)", AUDIO_EXT_BCK_IO, AUDIO_EXT_WS_IO,
             AUDIO_EXT_DOUT_IO);
    return true;
}

/* sense pin, debounced: called every frame (10 ms) */
static void ext_sense_poll(void)
{
    static int tick, same;
    static bool last;
    if (++tick < 25) {
        return;
    }
    tick = 0;
    const bool lvl = gpio_get_level(AUDIO_EXT_SENSE_IO) != 0;
    same = (lvl == last) ? same + 1 : 0;
    last = lvl;
    if (same == 2 && lvl != s_ext_detected) { /* stable for ~0.75 s */
        s_ext_detected = lvl;
        ESP_LOGI(TAG, "PCM5102A %s", lvl ? "connected" : "removed");
        msglog_add(MSG_SYS, "PCM5102A DAC %s", lvl ? "connected" : "removed");
    }
}

static audio_route_t effective_route(void)
{
    const bool ext = s_ext_detected || s_ext_force;
    return ext ? s_route : AUDIO_ROUTE_ONBOARD;
}

static void apply_route(audio_route_t r)
{
    if (r != AUDIO_ROUTE_ONBOARD && !ext_open()) {
        r = AUDIO_ROUTE_ONBOARD;
    }
    if (r == s_active) {
        return;
    }
    /* the speaker amplifier is muted while only the PCM5102A plays */
    esp_codec_dev_set_out_mute(s_spk, r == AUDIO_ROUTE_EXT);
    ESP_LOGI(TAG, "audio output: %s", audio_route_name(r));
    s_active = r;
}

/* speaker: mono mix; PCM5102A: true stereo */
static void out_write(const int16_t *speaker, const int16_t *stereo, size_t bytes)
{
    if (s_active != AUDIO_ROUTE_EXT) {
        esp_codec_dev_write(s_spk, (void *)speaker, (int)bytes);
    }
    if (s_active != AUDIO_ROUTE_ONBOARD && s_ext) {
        size_t w = 0;
        i2s_channel_write(s_ext, stereo, bytes, &w, pdMS_TO_TICKS(100));
    }
}

static void audio_task(void *arg)
{
    (void)arg;
    static int16_t lr[FRAME_SAMPLES * 2];    /* stereo from the ring */
    static int16_t mixed[FRAME_SAMPLES * 2]; /* (L+R)/2 on both channels for the speaker */
    bool playing = false;

    while (true) {
        ext_sense_poll();
        apply_route(effective_route());
        size_t avail = xStreamBufferBytesAvailable(s_ring) / FRAME_BYTES;
        if (!playing && avail < PREFILL_FRAMES) {
            memset(lr, 0, sizeof(lr));
            out_write(lr, lr, sizeof(lr));
            continue;
        }
        playing = true;
        size_t got = xStreamBufferReceive(s_ring, lr, sizeof(lr), pdMS_TO_TICKS(5)) / FRAME_BYTES;
        if (got < FRAME_SAMPLES) {
            memset(&lr[2 * got], 0, (FRAME_SAMPLES - got) * FRAME_BYTES);
            s_underruns++;
            playing = false; /* re-prefill to avoid stutter */
        }
        if (s_mute) {
            memset(lr, 0, sizeof(lr));
        }
        for (int i = 0; i < FRAME_SAMPLES; i++) {
            const int16_t m = (int16_t)(((int32_t)lr[2 * i] + lr[2 * i + 1]) / 2);
            mixed[2 * i] = m;
            mixed[2 * i + 1] = m;
        }
        out_write(mixed, lr, sizeof(lr));
    }
}

esp_err_t audio_out_start(void)
{
    prefs_load();
    const gpio_config_t sense = {
        .pin_bit_mask = 1ULL << AUDIO_EXT_SENSE_IO,
        .mode = GPIO_MODE_INPUT,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
    };
    gpio_config(&sense);
    vTaskDelay(pdMS_TO_TICKS(5));
    s_ext_detected = gpio_get_level(AUDIO_EXT_SENSE_IO) != 0;
    ESP_LOGI(TAG, "PCM5102A %s, output choice: %s", s_ext_detected ? "detected" : (s_ext_force ? "forced" : "not found"),
             audio_route_name(s_route));
    s_spk = bsp_audio_codec_speaker_init();
    if (!s_spk) {
        ESP_LOGE(TAG, "speaker codec init failed");
        return ESP_FAIL;
    }
    esp_codec_dev_sample_info_t fs = {
        .sample_rate = DSP_AUDIO_RATE,
        .channel = 2,
        .bits_per_sample = 16,
    };
    esp_err_t err = esp_codec_dev_open(s_spk, &fs);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "codec open: %s", esp_err_to_name(err));
        return err;
    }
    /* Codec output volume stays fixed; software volume does the rest so the
     * slider has a usable range on the small speaker. */
    esp_codec_dev_set_out_vol(s_spk, 85);

    /* 48 KB: PSRAM, internal RAM is needed for DMA */
    s_ring = xStreamBufferCreateWithCaps(RING_FRAMES * FRAME_BYTES, FRAME_SAMPLES * FRAME_BYTES,
                                         MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_ring) {
        return ESP_ERR_NO_MEM;
    }
    if (xTaskCreatePinnedToCore(audio_task, "audio_out", 4096, NULL, 15, NULL, 0) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    ESP_LOGI(TAG, "speaker running at %d Hz", DSP_AUDIO_RATE);
    return ESP_OK;
}


void audio_out_set_tap(audio_out_tap_t tap)
{
    s_tap = tap;
}

static void push_frames(const float *src, size_t frames, bool stereo)
{
    if (!s_ring || frames == 0) {
        return;
    }
    /* perceptual volume curve */
    const float v = (float)s_volume / 100.0f;
    const float g = v * v * 32767.0f;
    int16_t tmp[512];
    while (frames > 0) {
        const size_t k = frames > 256 ? 256 : frames;
        for (size_t i = 0; i < k; i++) {
            const float l = (stereo ? src[2 * i] : src[i]) * g;
            const float r = (stereo ? src[2 * i + 1] : src[i]) * g;
            tmp[2 * i] = (int16_t)(l > 32767.0f ? 32767.0f : l < -32768.0f ? -32768.0f : l);
            tmp[2 * i + 1] = (int16_t)(r > 32767.0f ? 32767.0f : r < -32768.0f ? -32768.0f : r);
        }
        const size_t bytes = k * FRAME_BYTES;
        if (xStreamBufferSpacesAvailable(s_ring) < bytes) {
            s_overflows++;
            return; /* drop the rest of this block */
        }
        xStreamBufferSend(s_ring, tmp, bytes, 0);
        src += stereo ? 2 * k : k;
        frames -= k;
    }
}

void audio_out_push(const float *mono, size_t n)
{
    const audio_out_tap_t tap = s_tap;
    if (tap && n) {
        tap(mono, n);
    }
    push_frames(mono, n, false);
}

void audio_out_push_stereo(const float *lr, size_t frames)
{
    const audio_out_tap_t tap = s_tap;
    if (tap && frames) {
        float m[256];
        for (size_t off = 0; off < frames; off += 256) {
            const size_t k = frames - off > 256 ? 256 : frames - off;
            for (size_t i = 0; i < k; i++) {
                m[i] = 0.5f * (lr[2 * (off + i)] + lr[2 * (off + i) + 1]);
            }
            tap(m, k);
        }
    }
    push_frames(lr, frames, true);
}

void audio_out_set_volume(int percent)
{
    if (percent < 0) {
        percent = 0;
    }
    if (percent > 100) {
        percent = 100;
    }
    s_volume = percent;
}

int audio_out_get_volume(void)
{
    return s_volume;
}

void audio_out_set_mute(bool mute)
{
    s_mute = mute;
}

void audio_out_set_route(audio_route_t r)
{
    if ((unsigned)r <= AUDIO_ROUTE_BOTH && r != s_route) {
        s_route = r;
        prefs_save();
    }
}

audio_route_t audio_out_get_route(void)
{
    return s_route;
}

audio_route_t audio_out_get_active_route(void)
{
    return effective_route();
}

bool audio_out_ext_detected(void)
{
    return s_ext_detected;
}

void audio_out_set_ext_force(bool on)
{
    if (on != s_ext_force) {
        s_ext_force = on;
        prefs_save();
    }
}

bool audio_out_get_ext_force(void)
{
    return s_ext_force;
}

void audio_out_get_stats(unsigned *underruns, unsigned *overflows)
{
    if (underruns) {
        *underruns = s_underruns;
    }
    if (overflows) {
        *overflows = s_overflows;
    }
}
