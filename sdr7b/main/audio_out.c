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
 *
 * Bluetooth (bt_audio_sink): its own queue, filled from the same converted
 * frames in audio_out_push*, drained by the Bluetooth link's clock. The
 * selection of outputs and the fallback while a Bluetooth device is away are
 * decided by audio_route.c, every 10 ms in the audio task.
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
#include "bt_audio_sink.h"
#include "bt_manager.h"
#include "audio_eq.h"
#include "freertos/semphr.h"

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
static volatile bool s_ext_detected, s_ext_force;

/* output set */
static volatile uint8_t s_outputs = AUDIO_OUT_SPEAKER;      /* the user's choice */
static volatile audio_fallback_t s_fallback = AUDIO_FB_WAIT;
static volatile uint8_t s_act = AUDIO_OUT_SPEAKER;         /* what plays (audio task writes) */
static volatile bool s_fb_active;
static uint8_t s_hw_act = AUDIO_OUT_SPEAKER;               /* speaker/DAC state applied to the codec (audio task) */

/* audio DSP: one instance for every source, run in the pushing task before the volume */
static aeq_t s_eq;
static aeq_settings_t s_eq_set;
static SemaphoreHandle_t s_eq_mtx;
static volatile bool s_eq_on;

const char *audio_route_name(audio_route_t r)
{
    static const char *n[] = {"on-board speaker", "PCM5102A", "both"};
    return (unsigned)r < 3 ? n[r] : "?";
}

static uint8_t route_to_mask(audio_route_t r)
{
    return r == AUDIO_ROUTE_EXT ? AUDIO_OUT_DAC : r == AUDIO_ROUTE_BOTH ? (AUDIO_OUT_SPEAKER | AUDIO_OUT_DAC)
                                                                         : AUDIO_OUT_SPEAKER;
}

static audio_route_t mask_to_route(uint8_t m)
{
    const bool spk = m & AUDIO_OUT_SPEAKER, dac = m & AUDIO_OUT_DAC;
    return spk && dac ? AUDIO_ROUTE_BOTH : dac ? AUDIO_ROUTE_EXT : AUDIO_ROUTE_ONBOARD;
}

static void prefs_load(void)
{
    nvs_handle_t h;
    if (nvs_open("audio", NVS_READONLY, &h) == ESP_OK) {
        uint8_t v;
        if (nvs_get_u8(h, "outs", &v) == ESP_OK && v && v <= AUDIO_OUT_ALL) {
            s_outputs = v;
        } else if (nvs_get_u8(h, "route", &v) == ESP_OK && v <= AUDIO_ROUTE_BOTH) {
            s_outputs = route_to_mask((audio_route_t)v); /* settings from before Bluetooth */
        }
        if (nvs_get_u8(h, "fb", &v) == ESP_OK && v < AUDIO_FB_COUNT) {
            s_fallback = (audio_fallback_t)v;
        }
        if (nvs_get_u8(h, "force", &v) == ESP_OK) {
            s_ext_force = v != 0;
        }
        aeq_settings_t eq;
        size_t len = sizeof(eq);
        if (nvs_get_blob(h, "eq", &eq, &len) == ESP_OK && len == sizeof(eq)) {
            s_eq_set = eq;
        }
        nvs_close(h);
    }
}

static void prefs_save(void)
{
    nvs_handle_t h;
    if (nvs_open("audio", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, "route", (uint8_t)mask_to_route(s_outputs)); /* older firmware reads this one */
        nvs_set_u8(h, "outs", s_outputs);
        nvs_set_u8(h, "fb", (uint8_t)s_fallback);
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

static audio_route_out_t resolve(void)
{
    const audio_route_in_t in = {
        .selected = s_outputs,
        .dac_present = s_ext_detected || s_ext_force,
        .bt_enabled = bt_manager_enabled(),
        .bt_streaming = bt_manager_streaming(),
        .fallback = s_fallback,
    };
    return audio_route_resolve(&in);
}

static void apply_outputs(void)
{
    const audio_route_out_t r = resolve();
    uint8_t act = r.active;
    if ((act & AUDIO_OUT_DAC) && !ext_open()) {
        act &= (uint8_t)~AUDIO_OUT_DAC;
        if (!act && !r.fallback) {
            act = AUDIO_OUT_SPEAKER;
        }
    }
    if (act != s_act || r.fallback != s_fb_active) {
        char b[48];
        audio_outputs_text(act, b, sizeof(b));
        ESP_LOGI(TAG, "audio output: %s%s", b, r.fallback ? " (Bluetooth fallback)" : "");
        if (r.fallback && !s_fb_active) {
            msglog_add(MSG_SYS, "Bluetooth device away - audio: %s (%s)", b, audio_fallback_name(s_fallback));
        }
        s_fb_active = r.fallback;
        s_act = act;
    }
    const uint8_t hw = act & (AUDIO_OUT_SPEAKER | AUDIO_OUT_DAC);
    if (hw != s_hw_act) {
        /* the speaker amplifier is muted whenever the speaker is not an active output (DAC or Bluetooth only,
         * or silence while a Bluetooth device is away) */
        esp_codec_dev_set_out_mute(s_spk, !(hw & AUDIO_OUT_SPEAKER));
        s_hw_act = hw;
    }
}

/* speaker: mono mix; PCM5102A: true stereo */
static void out_write(const int16_t *speaker, const int16_t *stereo, size_t bytes)
{
    /* the speaker codec is always written (its I2S clock paces this task); muted when not active */
    esp_codec_dev_write(s_spk, (void *)speaker, (int)bytes);
    if ((s_hw_act & AUDIO_OUT_DAC) && s_ext) {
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
        apply_outputs();
        if (!(s_hw_act & (AUDIO_OUT_SPEAKER | AUDIO_OUT_DAC))) {
            /* only Bluetooth (or silence): keep the I2S clock running, drop what the local ring still holds */
            xStreamBufferReceive(s_ring, lr, sizeof(lr), 0);
            memset(lr, 0, sizeof(lr));
            out_write(lr, lr, sizeof(lr));
            playing = false;
            continue;
        }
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
    aeq_default(&s_eq_set);
    aeq_init(&s_eq, DSP_AUDIO_RATE);
    s_eq_mtx = xSemaphoreCreateMutex();
    prefs_load();
    aeq_set(&s_eq, &s_eq_set);
    s_eq_on = s_eq_set.enabled;
    const gpio_config_t sense = {
        .pin_bit_mask = 1ULL << AUDIO_EXT_SENSE_IO,
        .mode = GPIO_MODE_INPUT,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
    };
    gpio_config(&sense);
    vTaskDelay(pdMS_TO_TICKS(5));
    s_ext_detected = gpio_get_level(AUDIO_EXT_SENSE_IO) != 0;
    char outs[48];
    audio_outputs_text(s_outputs, outs, sizeof(outs));
    ESP_LOGI(TAG, "PCM5102A %s, output choice: %s", s_ext_detected ? "detected" : (s_ext_force ? "forced" : "not found"),
             outs);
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

/* Visualiser tap (VU meters, spectrum): the newest VIZ_FRAMES stereo frames sent to the outputs, after the EQ and
 * before the volume. Allocated by the first reader; until then it costs one test per block. The reader may see a
 * block half written - harmless for a picture. */
#define VIZ_FRAMES 4096u
static float *s_viz;              /* 2 * VIZ_FRAMES, PSRAM */
static volatile uint32_t s_viz_w; /* frames written (free running) */

static void viz_put(const float *in, size_t k, bool stereo)
{
    float *v = s_viz;
    if (!v) {
        return;
    }
    uint32_t w = s_viz_w;
    for (size_t i = 0; i < k; i++) {
        const uint32_t j = (w + (uint32_t)i) & (VIZ_FRAMES - 1u);
        v[2 * j] = stereo ? in[2 * i] : in[i];
        v[2 * j + 1] = stereo ? in[2 * i + 1] : in[i];
    }
    s_viz_w = w + (uint32_t)k;
}

uint32_t audio_out_viz_read(float *lr, uint32_t frames)
{
    if (!s_viz) {
        float *v = heap_caps_calloc(2 * VIZ_FRAMES, sizeof(float), MALLOC_CAP_SPIRAM);
        if (!v) {
            return 0;
        }
        s_viz = v;
    }
    if (frames > VIZ_FRAMES) {
        frames = VIZ_FRAMES;
    }
    const uint32_t w = s_viz_w;
    for (uint32_t i = 0; i < frames; i++) {
        const uint32_t j = (w - frames + i) & (VIZ_FRAMES - 1u);
        lr[2 * i] = s_viz[2 * j];
        lr[2 * i + 1] = s_viz[2 * j + 1];
    }
    return w;
}

static void push_frames(const float *src, size_t frames, bool stereo)
{
    if (!s_ring || frames == 0) {
        return;
    }
    /* perceptual volume curve */
    const float v = (float)s_volume / 100.0f;
    const float g = v * v * 32767.0f;
    const uint8_t act = s_act;
    const bool local = (act & (AUDIO_OUT_SPEAKER | AUDIO_OUT_DAC)) != 0;
    const bool bt = (act & AUDIO_OUT_BT) != 0;
    if (!local && !bt) {
        return;
    }
    bool local_drop = !local;
    const bool eq = s_eq_on;
    int16_t tmp[512];
    float f[256]; /* EQ block: 128 stereo frames or 128 mono samples */
    while (frames > 0) {
        const size_t k = frames > (eq ? 128 : 256) ? (eq ? 128 : 256) : frames;
        const float *in = src;
        bool in_stereo = stereo;
        if (eq) {
            memcpy(f, src, (stereo ? 2 : 1) * k * sizeof(float));
            if (stereo) {
                aeq_process(&s_eq, f, (uint32_t)k);
            } else {
                aeq_process_mono(&s_eq, f, (uint32_t)k); /* one channel of filtering for mono sources */
            }
            in = f;
        }
        viz_put(in, k, in_stereo);
        for (size_t i = 0; i < k; i++) {
            const float l = (in_stereo ? in[2 * i] : in[i]) * g;
            const float r = (in_stereo ? in[2 * i + 1] : in[i]) * g;
            tmp[2 * i] = (int16_t)(l > 32767.0f ? 32767.0f : l < -32768.0f ? -32768.0f : l);
            tmp[2 * i + 1] = (int16_t)(r > 32767.0f ? 32767.0f : r < -32768.0f ? -32768.0f : r);
        }
        const size_t bytes = k * FRAME_BYTES;
        if (bt) {
            if (s_mute) {
                memset(tmp, 0, bytes); /* muted, but the Bluetooth stream keeps its pace */
            }
            bt_audio_sink_push(tmp, (uint32_t)k); /* own queue, never waits */
        }
        if (!local_drop) {
            if (xStreamBufferSpacesAvailable(s_ring) < bytes) {
                s_overflows++;
                local_drop = true; /* drop the rest of this block for the speaker / DAC */
            } else {
                xStreamBufferSend(s_ring, tmp, bytes, 0);
            }
        }
        src += stereo ? 2 * k : k;
        frames -= k;
    }
}

void audio_out_eq_get(aeq_settings_t *out)
{
    if (s_eq_mtx) {
        xSemaphoreTake(s_eq_mtx, portMAX_DELAY);
    }
    *out = s_eq_set;
    if (s_eq_mtx) {
        xSemaphoreGive(s_eq_mtx);
    }
}

void audio_out_eq_set(const aeq_settings_t *s, bool save)
{
    if (!s_eq_mtx) {
        return;
    }
    xSemaphoreTake(s_eq_mtx, portMAX_DELAY);
    s_eq_set = *s;
    aeq_set(&s_eq, &s_eq_set); /* the pushing task takes it over at its next block */
    s_eq_on = s_eq_set.enabled;
    xSemaphoreGive(s_eq_mtx);
    if (save) {
        nvs_handle_t h;
        if (nvs_open("audio", NVS_READWRITE, &h) == ESP_OK) {
            nvs_set_blob(h, "eq", &s_eq_set, sizeof(s_eq_set));
            nvs_commit(h);
            nvs_close(h);
        }
    }
}

uint32_t audio_out_eq_limiter_events(void)
{
    return s_eq.lim_events;
}

static volatile audio_src_t s_source = AUDIO_SRC_RADIO;

void audio_out_set_source(audio_src_t src)
{
    s_source = src;
}

audio_src_t audio_out_get_source(void)
{
    return s_source;
}

uint32_t audio_out_backlog_ms(void)
{
    const uint8_t act = s_act;
    uint32_t ms = 0;
    if ((act & (AUDIO_OUT_SPEAKER | AUDIO_OUT_DAC)) && s_ring) {
        ms = (uint32_t)(xStreamBufferBytesAvailable(s_ring) / FRAME_BYTES) * 1000u / DSP_AUDIO_RATE;
    } else if (act & AUDIO_OUT_BT) {
        bt_sink_stats_t st;
        bt_audio_sink_get_stats(&st);
        ms = st.queue_ms;
    }
    return ms;
}

void audio_out_push_stereo_from(audio_src_t src, const float *lr, size_t frames)
{
    if (src != s_source) {
        return;
    }
    push_frames(lr, frames, true);
}

void audio_out_push(const float *mono, size_t n)
{
    if (s_source != AUDIO_SRC_RADIO) {
        return; /* a network stream plays */
    }
    const audio_out_tap_t tap = s_tap;
    if (tap && n) {
        tap(mono, n);
    }
    push_frames(mono, n, false);
}

void audio_out_push_stereo(const float *lr, size_t frames)
{
    if (s_source != AUDIO_SRC_RADIO) {
        return; /* a network stream plays */
    }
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

bool audio_out_get_mute(void)
{
    return s_mute;
}

void audio_out_set_route(audio_route_t r)
{
    if ((unsigned)r <= AUDIO_ROUTE_BOTH) {
        audio_out_set_outputs((uint8_t)((s_outputs & AUDIO_OUT_BT) | route_to_mask(r)));
    }
}

audio_route_t audio_out_get_route(void)
{
    return mask_to_route(s_outputs);
}

audio_route_t audio_out_get_active_route(void)
{
    return mask_to_route(s_act);
}

void audio_out_set_outputs(uint8_t mask)
{
    mask &= AUDIO_OUT_ALL;
    if (!mask) {
        mask = AUDIO_OUT_SPEAKER;
    }
    if (mask != s_outputs) {
        s_outputs = mask;
        prefs_save();
    }
}

uint8_t audio_out_get_outputs(void)
{
    return s_outputs;
}

uint8_t audio_out_get_active_outputs(void)
{
    return s_act;
}

bool audio_out_fallback_active(void)
{
    return s_fb_active;
}

void audio_out_set_fallback(audio_fallback_t f)
{
    if ((unsigned)f < AUDIO_FB_COUNT && f != s_fallback) {
        s_fallback = f;
        prefs_save();
    }
}

audio_fallback_t audio_out_get_fallback(void)
{
    return s_fallback;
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
