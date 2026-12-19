/*
 * Radio controller: owns the esp_rtl_sdr handle and all decoders.
 *
 *   USB task (driver, core 0)
 *        | EVT_IQ_BLOCK (borrowed buffer)
 *        v
 *   on_event(): copy into a PSRAM slot  --filled queue-->  dsp_task (core 1)
 *                                                            |  spectrum FFT (all apps)
 *                                                            |  LISTEN: demod -> audio, RDS/APRS/POCSAG/ACARS taps
 *                                                            |  ADSB / AIS / ISM: decoder on raw IQ
 *   control_task: start/stop/retune/gain/app switch (never from the callback)
 */
#include "radio.h"

#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "nvs.h"
#include "sdkconfig.h"
#include "bsp/display.h"

#include "esp_rtl_sdr.h"
#include "audio_out.h"
#include "msglog.h"
#include "aprs.h"
#include "pocsag.h"
#include "acars.h"
#include "ism.h"
#include "dab_player.h"
#include "dab_mot.h"
#include "dab_sls.h"
#include "usb_info.h"
#include "atv_rx.h"
#include "sdr_perf.h"

static const char *TAG = "radio";

#define LISTEN_RATE     DSP_IQ_RATE
#define ADSB_RATE       2000000
#define XFER_BYTES      16384
#define XFER_COUNT      8   /* 8 x 16 KiB in flight: ~20 ms at 3.2 MS/s */
#define POOL_SLOTS      32  /* 512 KiB PSRAM: ~80 ms of IQ at 3.2 MS/s */
#define SPECTRUM_FPS    25
#define BOOT_VOLUME     5

#define AIS_CENTER_HZ   161800000u
#define AIS_A_HZ        161975000u
#define AIS_B_HZ        162025000u
#define ADSB_CENTER_HZ  1090000000u
#define ISM_CENTER_HZ   433920000u
#define DAB_RATE        2048000
#define DAB_SCAN_DWELL_MS 2500

/* ------------------------------------------------------------------------ */

typedef enum {
    CMD_DEVICE_CHANGED,
    CMD_RETUNE,
    CMD_GAIN,
    CMD_PPM,
    CMD_BIAS,
    CMD_APP,
    CMD_DAB_TUNE,
    CMD_DAB_SCAN,
    CMD_ATV,
    CMD_IDLE,
} cmd_type_t;

typedef struct {
    cmd_type_t type;
} cmd_t;

typedef struct {
    uint8_t *data;
    size_t bytes;
    uint32_t freq;
    uint32_t seq;
} slot_t;

static esp_rtl_sdr_handle_t s_sdr;
static QueueHandle_t s_cmd_q;
static QueueHandle_t s_free_q;
static QueueHandle_t s_fill_q;
static slot_t s_slots[POOL_SLOTS];

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static radio_snapshot_t s_state;        /* guarded by s_lock */
static TaskHandle_t s_dsp_task;
static volatile bool s_mode_dirty;
static volatile bool s_app_dirty;
static volatile bool s_deemph_dirty;
static volatile bool s_loc_dirty;
static volatile uint32_t s_app_drops;
static volatile uint32_t s_rx_bytes;     /* delivered by the driver, incl. dropped blocks */
static volatile radio_app_t s_running_app = RADIO_APP_COUNT; /* app the stream was started for */

static spectrum_t *s_spec;
static volatile uint32_t s_spec_seq;
static volatile uint32_t s_spec_center;
static volatile uint32_t s_spec_rate;
static volatile uint32_t s_spec_wanted_ms; /* last radio_get_spectrum(): the zoomed view does not need this one */
static spectrum_zoom_t *s_zoom;          /* created by the DSP task at the first zoom */
static bool s_zoom_ready;                /* DSP task only, like the next two */
static uint32_t s_zoom_center, s_zoom_span;
static struct {
    bool zoomed;
    uint32_t center, span, seq;
} s_view;                                /* guarded by s_lock */

/* decoders (created by the DSP task) */
static adsb_t *s_adsb;
static ais_t *s_ais;
static ism_t *s_ism;
static rds_t *s_rds;
static aprs_t *s_aprs;
static pocsag_t *s_pocsag;
static acars_t *s_acars;

/* DAB+ */
static const struct { const char *name; uint32_t khz; } k_dab_ch[DAB_NUM_CHANNELS] = {
    {"5A", 174928}, {"5B", 176640}, {"5C", 178352}, {"5D", 180064}, {"6A", 181936}, {"6B", 183648},
    {"6C", 185360}, {"6D", 187072}, {"7A", 188928}, {"7B", 190640}, {"7C", 192352}, {"7D", 194064},
    {"8A", 195936}, {"8B", 197648}, {"8C", 199360}, {"8D", 201072}, {"9A", 202928}, {"9B", 204640},
    {"9C", 206352}, {"9D", 208064}, {"10A", 209936}, {"10B", 211648}, {"10C", 213360}, {"10D", 215072},
    {"11A", 216928}, {"11B", 218640}, {"11C", 220352}, {"11D", 222064}, {"12A", 223936}, {"12B", 225648},
    {"12C", 227360}, {"12D", 229072}, {"13A", 230784}, {"13B", 232496}, {"13C", 234208}, {"13D", 235776},
    {"13E", 237488}, {"13F", 239200},
};
#define DAB_DEFAULT_CH 30 /* 12C */
static radio_dab_state_t s_dab;          /* guarded by s_lock */
static dab_rx_t *s_dab_rx;
static dabplus_t *s_dabplus;
static volatile uint32_t s_dab_pending_sid;
static dab_mot_t *s_mot;
static volatile bool s_mot_reset;

/* analog TV: AUDIO mode runs the listen chain on the sound carrier */
static volatile bool s_atv_audio;
static volatile uint32_t s_atv_sound_hz;

static int64_t s_save_due_us;
static volatile bool s_idle;
static int64_t s_next_start_us;   /* backoff after a failed start */

const char *radio_app_name(radio_app_t app)
{
    static const char *n[RADIO_APP_COUNT] = {"Listen", "ADS-B", "AIS", "ISM 433", "DAB+", "TV", "Bench"};
    return app < RADIO_APP_COUNT ? n[app] : "?";
}

/* ------------------------------------------------------------------------ */
/* Settings                                                                 */
/* ------------------------------------------------------------------------ */

static void settings_load(void)
{
    s_state.vfo_hz = CONFIG_SDR7B_DEFAULT_FREQ_HZ;
    s_state.mode = DEMOD_WFM;
    s_state.step_hz = 100000;
    s_state.gain_auto = true;
    s_state.gain_tenth_db = 300;
    s_state.squelch_db = RADIO_SQUELCH_OFF;
    s_state.ppm = 0;
    s_state.deemph_us = CONFIG_SDR7B_WFM_DEEMPH_US;
    s_state.brightness = 80;
    s_state.app = RADIO_APP_LISTEN;
    s_state.zoom = 1;
    s_dab.channel = DAB_DEFAULT_CH;

    nvs_handle_t h;
    if (nvs_open("sdr7b", NVS_READONLY, &h) == ESP_OK) {
        uint32_t u;
        int32_t i, la, lo;
        uint8_t b;
        if (nvs_get_u32(h, "vfo", &u) == ESP_OK) s_state.vfo_hz = u;
        if (nvs_get_u8(h, "mode", &b) == ESP_OK && b < DEMOD_COUNT) s_state.mode = (demod_mode_t)b;
        if (nvs_get_u32(h, "step", &u) == ESP_OK && u > 0) s_state.step_hz = u;
        if (nvs_get_u8(h, "gauto", &b) == ESP_OK) s_state.gain_auto = b;
        if (nvs_get_i32(h, "gain", &i) == ESP_OK) s_state.gain_tenth_db = i;
        if (nvs_get_i32(h, "sql", &i) == ESP_OK) s_state.squelch_db = i;
        if (nvs_get_i32(h, "ppm", &i) == ESP_OK) s_state.ppm = i;
        if (nvs_get_i32(h, "deemph", &i) == ESP_OK && (i == 50 || i == 75)) s_state.deemph_us = i;
        if (nvs_get_i32(h, "bri", &i) == ESP_OK && i >= 5 && i <= 100) s_state.brightness = i;
        if (nvs_get_u8(h, "zoom", &b) == ESP_OK && b >= 1 && b <= DSP_ZOOM_MAX && !(b & (b - 1))) s_state.zoom = b;
        if (nvs_get_u8(h, "mono", &b) == ESP_OK) s_state.mono = b;
        if (nvs_get_u8(h, "wfall", &b) == ESP_OK && b < RADIO_WF_COUNT) s_state.waterfall = b;
        if (nvs_get_i32(h, "dabch", &i) == ESP_OK && i >= 0 && i < DAB_NUM_CHANNELS) s_dab.channel = i;
        if (nvs_get_u32(h, "dabsid", &u) == ESP_OK) s_dab.playing_sid = u;
        if (nvs_get_u8(h, "locv", &b) == ESP_OK && b && nvs_get_i32(h, "lat", &la) == ESP_OK &&
            nvs_get_i32(h, "lon", &lo) == ESP_OK) {
            s_state.loc_valid = true;
            s_state.loc_lat = la / 1e6;
            s_state.loc_lon = lo / 1e6;
        }
        nvs_close(h);
    }
    /* The board speaker is loud: always start quiet, whatever was used last. */
    audio_out_set_volume(BOOT_VOLUME);
}

static void settings_save(void)
{
    radio_snapshot_t st;
    radio_get_snapshot(&st);
    nvs_handle_t h;
    if (nvs_open("sdr7b", NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    nvs_set_u32(h, "vfo", st.vfo_hz);
    nvs_set_u8(h, "mode", (uint8_t)st.mode);
    nvs_set_u32(h, "step", st.step_hz);
    nvs_set_u8(h, "gauto", st.gain_auto);
    nvs_set_i32(h, "gain", st.gain_tenth_db);
    nvs_set_i32(h, "sql", st.squelch_db);
    nvs_set_i32(h, "ppm", st.ppm);
    nvs_set_i32(h, "deemph", st.deemph_us);
    nvs_set_i32(h, "bri", st.brightness);
    nvs_set_u8(h, "zoom", st.zoom);
    nvs_set_u8(h, "wfall", st.waterfall);
    nvs_set_u8(h, "mono", st.mono);
    portENTER_CRITICAL(&s_lock);
    const int32_t dabch = s_dab.channel;
    const uint32_t dabsid = s_dab.playing_sid;
    portEXIT_CRITICAL(&s_lock);
    nvs_set_i32(h, "dabch", dabch);
    nvs_set_u32(h, "dabsid", dabsid);
    nvs_set_u8(h, "locv", st.loc_valid);
    nvs_set_i32(h, "lat", (int32_t)lround(st.loc_lat * 1e6));
    nvs_set_i32(h, "lon", (int32_t)lround(st.loc_lon * 1e6));
    nvs_commit(h);
    nvs_close(h);
    ESP_LOGI(TAG, "settings saved");
}

static void schedule_save(void)
{
    s_save_due_us = esp_timer_get_time() + 3000000;
}

/* ------------------------------------------------------------------------ */
/* Helpers                                                                  */
/* ------------------------------------------------------------------------ */

static void post(cmd_type_t t)
{
    cmd_t c = {.type = t};
    if (s_cmd_q) {
        xQueueSend(s_cmd_q, &c, 0);
    }
}

static void set_message(const char *fmt, esp_err_t err)
{
    portENTER_CRITICAL(&s_lock);
    snprintf(s_state.message, sizeof(s_state.message), fmt, esp_rtl_sdr_err_to_name(err));
    portEXIT_CRITICAL(&s_lock);
}

static void set_status(radio_status_t st)
{
    portENTER_CRITICAL(&s_lock);
    s_state.status = st;
    portEXIT_CRITICAL(&s_lock);
}

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

/* Margin the channel needs from the band edge so it is not filtered away. */
static int32_t max_offset(demod_mode_t m)
{
    return LISTEN_RATE / 2 - (int32_t)demod_mode_bandwidth(m) / 2 - 30000;
}

/* Choose a tuner centre for vfo; keeps the current centre if the channel fits. */
static uint32_t pick_center(uint32_t vfo, uint32_t current, demod_mode_t m)
{
    if (current) {
        const int64_t off = (int64_t)vfo - (int64_t)current;
        if (llabs(off) <= max_offset(m)) {
            return current;
        }
    }
    /* Put the channel a quarter band above the centre: keeps the DC spike /
     * LO leakage out of the demodulated channel. */
    const uint32_t quarter = LISTEN_RATE / 4;
    return (vfo > quarter + 100000) ? vfo - quarter : vfo + quarter;
}

static void app_tuning(radio_app_t app, const radio_snapshot_t *st, uint32_t *center, uint32_t *rate)
{
    switch (app) {
    case RADIO_APP_ADSB:
        *center = ADSB_CENTER_HZ;
        if (!esp_rtl_sdr_quantize_sample_rate(ADSB_RATE, rate)) {
            *rate = ESP_RTL_SDR_RATE_2048K;
        }
        break;
    case RADIO_APP_AIS:
        *center = AIS_CENTER_HZ;
        *rate = LISTEN_RATE;
        break;
    case RADIO_APP_ISM:
        *center = ISM_CENTER_HZ;
        *rate = LISTEN_RATE;
        break;
    case RADIO_APP_DAB: {
        portENTER_CRITICAL(&s_lock);
        const int ch = s_dab.channel;
        portEXIT_CRITICAL(&s_lock);
        *center = k_dab_ch[ch].khz * 1000u;
        *rate = DAB_RATE;
        break;
    }
    case RADIO_APP_ATV: {
        uint32_t r, snd;
        bool aud;
        atv_rx_get_tuning(center, &r, &aud, &snd);
        if (!esp_rtl_sdr_quantize_sample_rate(r, rate)) {
            *rate = ESP_RTL_SDR_RATE_2400K;
        }
        s_atv_sound_hz = snd;
        s_atv_audio = aud;
        break;
    }
    case RADIO_APP_BENCH: {
        /* on the TV channel: the decoder workload phase gets a real signal if there is one */
        uint32_t r, snd;
        bool aud;
        atv_rx_get_tuning(center, &r, &aud, &snd);
        if (aud) {
            *center = snd; /* keep it simple: same LO as the picture would use */
        }
        if (!esp_rtl_sdr_quantize_sample_rate(sdrp_bench_rate(), rate)) {
            *rate = 0;
        }
        s_atv_audio = false;
        break;
    }
    default:
        *center = pick_center(st->vfo_hz, 0, st->mode);
        *rate = LISTEN_RATE;
        break;
    }
}

/* ------------------------------------------------------------------------ */
/* Driver callback (USB delivery task - keep it short)                       */
/* ------------------------------------------------------------------------ */

static void on_event(esp_rtl_sdr_event_t ev, const void *payload, void *ctx)
{
    (void)ctx;
    switch (ev) {
    case ESP_RTL_SDR_EVT_IQ_BLOCK: {
        const esp_rtl_sdr_iq_block_t *blk = payload;
        uint8_t idx;
        if (blk) {
            s_rx_bytes += (uint32_t)blk->bytes;
        }
        if (!blk || xQueueReceive(s_free_q, &idx, 0) != pdTRUE) {
            s_app_drops++;
            return;
        }
        slot_t *s = &s_slots[idx];
        const size_t n = blk->bytes > XFER_BYTES ? XFER_BYTES : blk->bytes;
        memcpy(s->data, blk->data, n);
        s->bytes = n;
        s->freq = blk->frequency_hz ? blk->frequency_hz : s_state.center_hz;
        s->seq = blk->sequence;
        xQueueSend(s_fill_q, &idx, 0);
        break;
    }
    case ESP_RTL_SDR_EVT_ENUMERATED:
    case ESP_RTL_SDR_EVT_READY:
    case ESP_RTL_SDR_EVT_DISCONNECTED:
    case ESP_RTL_SDR_EVT_STOPPED:
        post(CMD_DEVICE_CHANGED);
        break;
    case ESP_RTL_SDR_EVT_ERROR: {
        const esp_rtl_sdr_error_info_t *e = payload;
        if (e) {
            ESP_LOGW(TAG, "driver error %s: %s", esp_rtl_sdr_err_to_name(e->code), e->message);
            portENTER_CRITICAL(&s_lock);
            snprintf(s_state.message, sizeof(s_state.message), "%s", e->message);
            portEXIT_CRITICAL(&s_lock);
        }
        post(CMD_DEVICE_CHANGED);
        break;
    }
    case ESP_RTL_SDR_EVT_RETUNED:
        if (payload) {
            portENTER_CRITICAL(&s_lock);
            s_state.center_hz = *(const uint32_t *)payload;
            portEXIT_CRITICAL(&s_lock);
        }
        break;
    default:
        break;
    }
}

/* ------------------------------------------------------------------------ */
/* DSP task                                                                 */
/* ------------------------------------------------------------------------ */

static void mpx_tap(void *ctx, const float *x, size_t n)
{
    (void)ctx;
    rds_process(s_rds, x, n);
}

static void raw_tap(void *ctx, const float *x, size_t n)
{
    const demod_mode_t mode = *(const demod_mode_t *)ctx;
    if (mode == DEMOD_NFM) {
        aprs_process(s_aprs, x, n);
        pocsag_process(s_pocsag, x, n);
    } else if (mode == DEMOD_AM) {
        acars_process(s_acars, x, n);
    }
}

static void dab_frame_cb(void *ctx, const uint8_t *frame, size_t len)
{
    (void)ctx;
    dabplus_process(s_dabplus, frame, len);
}

static void dab_au_cb(void *ctx, const uint8_t *au, size_t len, const dabplus_info_t *info)
{
    (void)ctx;
    dab_player_push_au(au, len, info);
}

static void dab_xpad_cb(void *ctx, int app_type, const uint8_t *data, size_t len)
{
    (void)ctx;
    if (s_mot && !s_mot_reset) {
        dab_mot_xpad(s_mot, app_type, data, len);
    }
}

/* New service / ensemble: audio, PAD and slideshow start over. */
static void dab_audio_reset(void)
{
    dabplus_reset(s_dabplus);
    dab_player_reset();
    s_mot_reset = true;
    dab_sls_clear();
}

static void zoom_tap(void *ctx, const cf32_t *x, uint32_t n)
{
    (void)ctx;
    spectrum_zoom_push(s_zoom, x, n);
}

/*
 * Zoomed view of the radio tab, called before the receive chain runs on a block. The view follows the VFO, but only
 * when that gets near the edge of the view, so that a tap on a signal moves the marker there and not the whole
 * picture. Narrow views take the 240 kHz signal of the chain (tap set here); doing that work twice overloaded the core.
 */
static void zoom_prepare(dsp_chain_t *chain, const slot_t *s, uint32_t vfo, demod_mode_t mode, int zoom, bool gap)
{
    static struct {
        int zoom;
        bool mid;
        uint32_t view, freq, vfo;
    } c;
    dsp_chain_set_mid_tap(chain, NULL, NULL);
    s_zoom_ready = false;
    if (zoom <= 1) {
        c.zoom = 0;
        return;
    }
    if (!s_zoom) {
        s_zoom = spectrum_zoom_create();
        if (!s_zoom) {
            radio_set_zoom(1); /* out of memory */
            return;
        }
    }
    const bool mid = zoom >= 16 || (zoom == 8 && mode == DEMOD_WFM); /* as wide as the chain's first filter allows */
    const int32_t span = LISTEN_RATE / zoom;
    const int32_t keep = zoom == 8 ? span / 5 : span * 2 / 5;
    const int32_t room = (LISTEN_RATE - span) / 2; /* how far the view may be from the tuner centre */
    int64_t v = c.view;
    if (zoom != c.zoom || llabs((int64_t)vfo - v) > keep) {
        v = vfo;
    }
    if (v > (int64_t)s->freq + room) {
        v = (int64_t)s->freq + room;
    }
    if (v < (int64_t)s->freq - room) {
        v = (int64_t)s->freq - room;
    }
    const int32_t off = (int32_t)(v - (int64_t)(mid ? vfo : s->freq));
    if (zoom != c.zoom || mid != c.mid || (uint32_t)v != c.view || s->freq != c.freq) {
        spectrum_zoom_set(s_zoom, zoom, mid ? DSP_MID_RATE : LISTEN_RATE, off);
    } else if (gap) {
        spectrum_zoom_gap(s_zoom);
    }
    if (mid && vfo != c.vfo) {
        spectrum_zoom_shift(s_zoom, off);
    }
    c.zoom = zoom;
    c.mid = mid;
    c.view = (uint32_t)v;
    c.freq = s->freq;
    c.vfo = vfo;

    const uint32_t div = mid ? LISTEN_RATE / DSP_MID_RATE : 1;
    if (spectrum_zoom_begin(s_zoom, s->bytes / 2 / div, LISTEN_RATE / SPECTRUM_FPS / div)) {
        if (mid) {
            dsp_chain_set_mid_tap(chain, zoom_tap, NULL);
        } else {
            spectrum_zoom_push_iq(s_zoom, s->data, s->bytes / 2);
        }
    }
    s_zoom_ready = true;
    s_zoom_center = c.view;
    s_zoom_span = span;
}

/* After the receive chain: the transform, when it is time for a frame. */
static void zoom_finish(void)
{
    if (s_zoom_ready && spectrum_zoom_finish(s_zoom)) {
        portENTER_CRITICAL(&s_lock);
        s_view.zoomed = true;
        s_view.center = s_zoom_center;
        s_view.span = s_zoom_span;
        s_view.seq++;
        portEXIT_CRITICAL(&s_lock);
    }
}

static void dsp_task(void *arg)
{
    (void)arg;
    dsp_chain_t *chain = dsp_chain_create();
    s_spec = spectrum_create();
    rds_t *rds = rds_create();
    aprs_t *aprs = aprs_create();
    pocsag_t *pocsag = pocsag_create();
    acars_t *acars = acars_create();
    adsb_t *adsb = adsb_create();
    ais_t *ais = ais_create();
    ism_t *ism = ism_create();
    if (!chain || !s_spec || !rds || !aprs || !pocsag || !acars || !adsb || !ais || !ism) {
        ESP_LOGE(TAG, "DSP init failed (out of memory)");
        msglog_add(MSG_SYS, "DSP init failed - out of memory");
        vTaskDelete(NULL);
        return;
    }
    s_rds = rds;
    s_aprs = aprs;
    s_pocsag = pocsag;
    s_acars = acars;
    s_ais = ais;
    s_ism = ism;
    s_adsb = adsb; /* published last: UI getters check s_adsb/s_ais for NULL */

    static demod_mode_t tap_mode;
    dsp_chain_set_taps(chain, mpx_tap, NULL, raw_tap, &tap_mode);
    s_deemph_dirty = true;
    s_loc_dirty = true;

    static float audio[4096]; /* 2048 stereo frames */
    bool sql_open = true;
    uint32_t last_seq = 0;
    radio_app_t chain_app = RADIO_APP_COUNT;
    uint32_t last_vfo = 0;
    int64_t busy_us = 0, window_start = esp_timer_get_time();

    while (true) {
        uint8_t idx;
        if (xQueueReceive(s_fill_q, &idx, pdMS_TO_TICKS(200)) != pdTRUE) {
            continue;
        }
        const int64_t t0 = esp_timer_get_time();
        slot_t *s = &s_slots[idx];

        portENTER_CRITICAL(&s_lock);
        const uint32_t vfo = s_state.vfo_hz;
        const demod_mode_t mode = s_state.mode;
        const int sql = s_state.squelch_db;
        /* the pipeline must match the stream that produced this block, not
         * the app the user just asked for (the restart may still be pending) */
        const radio_app_t app = s_running_app;
        const uint32_t rate = s_state.sample_rate ? s_state.sample_rate : LISTEN_RATE;
        const int zoom = s_state.zoom;
        const bool mono = s_state.mono;
        const int deemph = s_state.deemph_us;
        const bool locv = s_state.loc_valid;
        const double lat = s_state.loc_lat, lon = s_state.loc_lon;
        portEXIT_CRITICAL(&s_lock);

        if (app != chain_app) {
            /* TV sound uses its own de-emphasis and the FM (or AM) demodulator */
            chain_app = app;
            s_deemph_dirty = true;
            s_mode_dirty = true;
        }
        if (s_deemph_dirty) {
            s_deemph_dirty = false;
            dsp_chain_set_deemph(chain, app == RADIO_APP_ATV ? atv_rx_deemph() : deemph);
        }
        const bool gap = s->seq != last_seq + 1;
        last_seq = s->seq;
        if (s_loc_dirty) {
            s_loc_dirty = false;
            adsb_set_receiver(adsb, lat, lon, locv);
        }
        if (s_app_dirty) {
            /* reset only the decoder being (re)started, so the aircraft /
             * vessel tables stay visible after going back to the radio */
            s_app_dirty = false;
            spectrum_reset(s_spec);
            if (app == RADIO_APP_ADSB) {
                adsb_reset(adsb);
            } else if (app == RADIO_APP_AIS) {
                ais_reset(ais);
            } else if (app == RADIO_APP_ISM) {
                ism_reset(ism);
            }
            if (app != RADIO_APP_ATV) {
                atv_rx_release();
            }
            if (app == RADIO_APP_DAB) {
                if (!s_dab_rx) {
                    s_dabplus = dabplus_create(dab_au_cb, NULL);
                    s_dab_rx = dab_rx_create();
                    s_mot = dab_mot_create(dab_sls_mot_cb, NULL);
                    if (s_dabplus) {
                        dabplus_set_xpad_cb(s_dabplus, dab_xpad_cb, NULL);
                    }
                    if (!s_dab_rx || !s_dabplus) {
                        msglog_add(MSG_SYS, "DAB+: out of memory");
                    }
                }
                if (s_dab_rx) {
                    dab_rx_reset(s_dab_rx);
                    dab_audio_reset();
                    portENTER_CRITICAL(&s_lock);
                    s_dab_pending_sid = s_dab.playing_sid;
                    portEXIT_CRITICAL(&s_lock);
                }
            }
            s_mode_dirty = true;
        }
        if (s_mode_dirty) {
            s_mode_dirty = false;
            dsp_chain_set_mode(chain, app != RADIO_APP_ATV ? mode : atv_rx_sound_is_am() ? DEMOD_AM : DEMOD_WFM);
            aprs_reset(aprs);
            pocsag_reset(pocsag);
            acars_reset(acars);
            rds_reset(rds);
            last_vfo = vfo;
        }
        if (vfo != last_vfo) {
            last_vfo = vfo;
            rds_reset(rds); /* new station */
        }

        const bool zoomed = app == RADIO_APP_LISTEN && zoom > 1;
        if ((!zoomed || now_ms() - s_spec_wanted_ms < 3000) &&
            spectrum_feed(s_spec, s->data, s->bytes, rate / SPECTRUM_FPS)) {
            s_spec_center = s->freq;
            s_spec_rate = rate;
            s_spec_seq++;
            if (!zoomed) {
                portENTER_CRITICAL(&s_lock);
                s_view.zoomed = false;
                s_view.center = s->freq;
                s_view.span = rate;
                s_view.seq++;
                portEXIT_CRITICAL(&s_lock);
            }
        }

        float dbfs = -120.0f;
        bool stereo = false;
        switch (app) {
        case RADIO_APP_LISTEN: {
            tap_mode = mode;
            dsp_chain_set_offset(chain, (int32_t)((int64_t)vfo - (int64_t)s->freq));
            dsp_chain_set_mono(chain, mono);
            zoom_prepare(chain, s, vfo, mode, zoom, gap);
            size_t n = dsp_chain_process(chain, s->data, s->bytes, audio, sizeof(audio) / sizeof(audio[0]) / 2);
            zoom_finish();
            stereo = dsp_chain_stereo(chain);
            dbfs = dsp_chain_channel_dbfs(chain);
            if (sql <= RADIO_SQUELCH_OFF) {
                sql_open = true;
            } else if (sql_open && dbfs < (float)sql - 2.0f) {
                sql_open = false;
            } else if (!sql_open && dbfs > (float)sql) {
                sql_open = true;
            }
            if (!sql_open) {
                memset(audio, 0, 2 * n * sizeof(float));
            }
            audio_out_push_stereo(audio, n);
            break;
        }
        case RADIO_APP_ADSB:
            adsb_process(adsb, s->data, s->bytes, now_ms());
            break;
        case RADIO_APP_AIS:
            ais_process(ais, s->data, s->bytes, (int32_t)((int64_t)AIS_A_HZ - s->freq),
                        (int32_t)((int64_t)AIS_B_HZ - s->freq), now_ms());
            break;
        case RADIO_APP_ISM:
            ism_process(ism, s->data, s->bytes, s->freq, now_ms());
            break;
        case RADIO_APP_ATV:
            if (s_atv_audio) {
                dsp_chain_set_mid_tap(chain, NULL, NULL);
                dsp_chain_set_offset(chain, (int32_t)((int64_t)s_atv_sound_hz - (int64_t)s->freq));
                const size_t n = dsp_chain_process(chain, s->data, s->bytes, audio, sizeof(audio) / sizeof(audio[0]) / 2);
                dbfs = dsp_chain_channel_dbfs(chain);
                audio_out_push_stereo(audio, n);
            } else {
                atv_rx_set_bench_load(false); /* this task owns the flag: no race with the benchmark's end */
                atv_rx_process(s->data, s->bytes, s->freq, rate, gap);
            }
            break;
        case RADIO_APP_BENCH:
            sdrp_bench_block(s->bytes, gap);
            if (sdrp_bench_with_decoder()) {
                /* worst case of real reception, whatever is on the TV channel:
                 * a locked test picture, drawn, interference canceller on */
                atv_rx_set_bench_load(true);
                atv_rx_viewing();
                atv_rx_process(s->data, s->bytes, s->freq, rate, gap);
            }
            break;
        case RADIO_APP_DAB:
            if (s_dab_rx) {
                const uint32_t want = s_dab_pending_sid;
                if (want && dab_rx_select_service(s_dab_rx, want, dab_frame_cb, NULL)) {
                    s_dab_pending_sid = 0;
                    dab_audio_reset();
                }
                if (s_mot_reset) {
                    if (s_mot) {
                        dab_mot_reset(s_mot);
                    }
                    s_mot_reset = false;
                }
                dab_rx_process(s_dab_rx, s->data, s->bytes);
            }
            break;
        default:
            break;
        }
        xQueueSend(s_free_q, &idx, 0);

        const int64_t t1 = esp_timer_get_time();
        busy_us += t1 - t0;
        float load = -1.0f;
        if (t1 - window_start >= 1000000) {
            load = (float)busy_us / (float)(t1 - window_start);
            busy_us = 0;
            window_start = t1;
        }

        portENTER_CRITICAL(&s_lock);
        s_state.channel_dbfs = dbfs;
        s_state.stereo = stereo;
        s_state.squelch_open = sql_open;
        if (load >= 0.0f) {
            s_state.dsp_load = load;
        }
        portEXIT_CRITICAL(&s_lock);
    }
}

/* ------------------------------------------------------------------------ */
/* Control task                                                             */
/* ------------------------------------------------------------------------ */

/* Below 24 MHz a direct-sampling stick (Blog V3, Nooelec) feeds the antenna straight to the RTL2832's ADC (Q branch):
 * the tuner and its gain are bypassed. The 28.8 MS/s ADC output is decimated to the IQ rate and cut back to 8 bits,
 * so without digital gain a medium-wave signal uses only a few of those bits - the RTL2832's own AGC scales it first. */
#define DIRECT_Q_MAX_HZ 24000000u
static bool s_has_direct_q, s_has_rtl_agc;
static int s_rtl_agc_applied = -1; /* -1: unknown (new stream) */
static int s_rtl_agc_mode = -1;    /* radio_set_rtl_agc() */

static bool hf_direct(uint32_t center_hz)
{
    return s_has_direct_q && center_hz < DIRECT_Q_MAX_HZ;
}

static void apply_rtl_agc(bool hf)
{
    const int want = s_rtl_agc_mode >= 0 ? s_rtl_agc_mode : hf;
    portENTER_CRITICAL(&s_lock);
    s_state.hf_direct = hf;
    portEXIT_CRITICAL(&s_lock);
    if (!s_has_rtl_agc || want == s_rtl_agc_applied) {
        return;
    }
    const esp_err_t err = esp_rtl_sdr_set_rtl_agc(s_sdr, want != 0);
    ESP_LOGI(TAG, "RTL AGC %s%s: %s", want ? "on" : "off", hf ? " (HF direct sampling)" : "", esp_rtl_sdr_err_to_name(err));
    s_rtl_agc_applied = err == ESP_OK ? want : -1;
}

static void apply_gain(void)
{
    radio_snapshot_t st;
    radio_get_snapshot(&st);
    const bool hf = s_running_app == RADIO_APP_LISTEN && hf_direct(st.center_hz);
    apply_rtl_agc(hf);
    if (!st.has_gain || hf) {
        return; /* HF direct sampling: no tuner gain to set */
    }
    esp_err_t err;
    if (s_running_app == RADIO_APP_ATV) {
        return; /* atv_rx_control_tick() decides */
    }
    if ((s_running_app == RADIO_APP_ADSB || s_running_app == RADIO_APP_DAB) && st.gain_count > 0) {
        /* ADS-B and DAB want a fixed high gain: tuner AGC hurts pulse detection
         * (ADS-B) and the weak, wide OFDM block (DAB). */
        err = esp_rtl_sdr_set_tuner_gain_mode(s_sdr, ESP_RTL_SDR_GAIN_MODE_MANUAL);
        if (err == ESP_OK) {
            err = esp_rtl_sdr_set_tuner_gain(s_sdr, st.gains[st.gain_count - 1]);
        }
    } else if (st.gain_auto && st.has_auto_gain) {
        err = esp_rtl_sdr_set_tuner_gain_mode(s_sdr, ESP_RTL_SDR_GAIN_MODE_AUTO);
    } else {
        err = esp_rtl_sdr_set_tuner_gain_mode(s_sdr, ESP_RTL_SDR_GAIN_MODE_MANUAL);
        if (err == ESP_OK) {
            err = esp_rtl_sdr_set_tuner_gain(s_sdr, st.gain_tenth_db);
        }
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "gain: %s", esp_rtl_sdr_err_to_name(err));
    }
}

static void read_device_caps(void)
{
    esp_rtl_sdr_device_info_t info = {0};
    esp_rtl_sdr_get_device_info(s_sdr, &info);
    const esp_rtl_sdr_profile_t prof = esp_rtl_sdr_get_profile(s_sdr);
    const uint32_t caps = esp_rtl_sdr_get_device_capabilities(s_sdr);

    int gains[RADIO_MAX_GAINS];
    size_t count = 0;
    if (caps & ESP_RTL_SDR_CAP_GAIN) {
        if (esp_rtl_sdr_get_tuner_gains(s_sdr, gains, RADIO_MAX_GAINS, &count) != ESP_OK) {
            count = 0;
        }
        if (count > RADIO_MAX_GAINS) {
            count = RADIO_MAX_GAINS;
        }
    }

    portENTER_CRITICAL(&s_lock);
    snprintf(s_state.device, sizeof(s_state.device), "%s %s [%s]",
             info.manufacturer, info.product, esp_rtl_sdr_profile_to_name(prof));
    s_state.has_gain = count > 0;
    s_state.has_auto_gain = (caps & ESP_RTL_SDR_CAP_GAIN_AUTO) != 0;
    s_state.has_bias_tee = (caps & ESP_RTL_SDR_CAP_BIAS_TEE) != 0;
    s_has_direct_q = (caps & ESP_RTL_SDR_CAP_DIRECT_SAMPLING) != 0;
    s_has_rtl_agc = (caps & ESP_RTL_SDR_CAP_RTL_AGC) != 0;
    s_rtl_agc_applied = -1; /* the driver starts each stream with it off */
    s_state.gain_count = (int)count;
    memcpy(s_state.gains, gains, sizeof(int) * count);
    portEXIT_CRITICAL(&s_lock);
    ESP_LOGI(TAG, "device: %s caps=0x%08x gains=%u", s_state.device, (unsigned)caps, (unsigned)count);
    {
        char ident[sizeof(s_state.device)];
        portENTER_CRITICAL(&s_lock);
        memcpy(ident, s_state.device, sizeof(ident));
        portEXIT_CRITICAL(&s_lock);
        sdrp_set_device(ident);
    }
}

static void apply_bias_tee(bool on)
{
    const esp_err_t err = esp_rtl_sdr_set_bias_tee(s_sdr, on);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "bias-T %s: %s", on ? "on" : "off", esp_rtl_sdr_err_to_name(err));
        set_message("bias-T: %s", err);
    } else {
        ESP_LOGI(TAG, "bias-T %s", on ? "on" : "off");
    }
}

/* Every change of the receiver mode (DAB+, TV, ADS-B, ...) stops and starts the stream, and the driver drops the
 * antenna supply when it stops: without this an LNA lost its power although the switch still said "on". */
static void restore_bias_tee(void)
{
    portENTER_CRITICAL(&s_lock);
    const bool on = s_state.has_bias_tee && s_state.bias_tee;
    portEXIT_CRITICAL(&s_lock);
    if (on) {
        apply_bias_tee(true);
    }
}

static void try_start(void)
{
    if (s_idle || esp_rtl_sdr_get_state(s_sdr) != ESP_RTL_SDR_STATE_IDLE ||
        esp_timer_get_time() < s_next_start_us) {
        return;
    }
    esp_rtl_sdr_device_info_t info = {0};
    if (esp_rtl_sdr_get_device_info(s_sdr, &info) != ESP_OK || !info.present) {
        set_status(RADIO_NO_DEVICE);
        /* unplugged: whatever is plugged in next may have another antenna, so it starts without supply */
        portENTER_CRITICAL(&s_lock);
        s_state.bias_tee = false;
        portEXIT_CRITICAL(&s_lock);
        return;
    }
    radio_snapshot_t st;
    radio_get_snapshot(&st);
    uint32_t center, rate;
    app_tuning(st.app, &st, &center, &rate);
    if (rate == 0) {
        if (st.app == RADIO_APP_BENCH) {
            sdrp_bench_start_failed();
        }
        s_next_start_us = esp_timer_get_time() + 500000;
        return;
    }

    set_status(RADIO_STARTING);
    ESP_LOGI(TAG, "starting %s: free internal %u (largest %u), psram %u", radio_app_name(st.app),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
    esp_rtl_sdr_set_freq_correction(s_sdr, st.ppm);
    esp_err_t err = esp_rtl_sdr_start_hz(s_sdr, center, rate);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "start %s @%u/%u: %s", radio_app_name(st.app), (unsigned)center,
                 (unsigned)rate, esp_rtl_sdr_err_to_name(err));
        set_message("start failed: %s", err);
        if (st.app == RADIO_APP_BENCH) {
            sdrp_bench_start_failed();
        }
        set_status(err == ESP_RTL_SDR_ERR_NO_DEVICE ? RADIO_NO_DEVICE : RADIO_FAULT);
        s_next_start_us = esp_timer_get_time() + 2000000;
        if (esp_rtl_sdr_get_state(s_sdr) == ESP_RTL_SDR_STATE_FAULT) {
            esp_rtl_sdr_stop(s_sdr, 0);
            esp_rtl_sdr_reset(s_sdr);
        }
        return;
    }
    s_running_app = st.app;
    s_app_dirty = true;
    if (st.app == RADIO_APP_ATV) {
        atv_rx_stream_started(center, rate);
    } else {
        atv_rx_stream_stopped();
    }
    portENTER_CRITICAL(&s_lock);
    s_state.center_hz = center;
    s_state.sample_rate = rate;
    s_state.message[0] = 0;
    s_state.status = RADIO_STREAMING;
    portEXIT_CRITICAL(&s_lock);
    read_device_caps();
    apply_gain();
    restore_bias_tee();
    ESP_LOGI(TAG, "streaming %s: centre %u Hz @ %u S/s", radio_app_name(st.app),
             (unsigned)center, (unsigned)rate);
    msglog_add(MSG_SYS, "%s: tuner %.3f MHz, %u kS/s", radio_app_name(st.app), center / 1e6,
               (unsigned)(rate / 1000));
}

static void do_retune(void)
{
    radio_snapshot_t st;
    radio_get_snapshot(&st);
    if (st.app != RADIO_APP_LISTEN || s_running_app != RADIO_APP_LISTEN ||
        esp_rtl_sdr_get_state(s_sdr) != ESP_RTL_SDR_STATE_STREAMING) {
        return;
    }
    const uint32_t want = pick_center(st.vfo_hz, st.center_hz, st.mode);
    if (want == st.center_hz) {
        return; /* channel still inside the captured band: DSP-only tune */
    }
    esp_err_t err = esp_rtl_sdr_retune_hz(s_sdr, want);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "retune %u: %s", (unsigned)want, esp_rtl_sdr_err_to_name(err));
        set_message("retune failed: %s", err);
        return;
    }
    portENTER_CRITICAL(&s_lock);
    s_state.center_hz = want;
    portEXIT_CRITICAL(&s_lock);
    if (hf_direct(want) != hf_direct(st.center_hz)) {
        apply_gain(); /* crossed 24 MHz: tuner gain <-> RTL AGC */
    }
}

static radio_usb_stats_t s_usb;   /* guarded by s_lock */

static void poll_usb_stats(bool streaming)
{
    static int64_t next_us;
    const int64_t now = esp_timer_get_time();
    if (now < next_us) {
        return;
    }
    next_us = now + 1000000;
    radio_usb_stats_t u;
    memset(&u, 0, sizeof(u));
    u.streaming = streaming;
    snprintf(u.profile, sizeof(u.profile), "%s", esp_rtl_sdr_profile_to_name(esp_rtl_sdr_get_profile(s_sdr)));
    if (streaming) {
        esp_rtl_sdr_stream_stats_t ss;
        esp_rtl_sdr_stream_stats_default(&ss);
        if (esp_rtl_sdr_get_stream_stats(s_sdr, &ss) == ESP_OK) {
            u.bytes = ss.bytes_received;
            u.transfers = ss.usb_transfer_count;
            u.transfer_errors = ss.usb_transfer_errors;
            u.short_transfers = ss.short_transfers;
            u.overruns = ss.buffer_overruns;
            u.ring_drops = ss.slot_starve_blocks + ss.ring_overrun_blocks + ss.pull_lock_miss_blocks;
            u.uptime_ms = ss.stream_uptime_ms;
        }
        esp_rtl_sdr_health_info_t hi;
        memset(&hi, 0, sizeof(hi));
        hi.struct_size = sizeof(hi);
        if (esp_rtl_sdr_get_health(s_sdr, &hi) == ESP_OK) {
            u.health = (uint8_t)hi.overall;
            u.efficiency = hi.efficiency;
            u.effective_sps = hi.effective_sps;
            u.programmed_sps = hi.programmed_sps;
            u.sample_min = hi.sample_min;
            u.sample_max = hi.sample_max;
            snprintf(u.advice, sizeof(u.advice), "%s", hi.advice);
        }
    }
    portENTER_CRITICAL(&s_lock);
    s_usb = u;
    portEXIT_CRITICAL(&s_lock);
}

uint32_t radio_dsp_stack_free(void)
{
    return s_dsp_task ? uxTaskGetStackHighWaterMark(s_dsp_task) : 0;
}

uint32_t radio_rx_bytes(void)
{
    return s_rx_bytes;
}

void radio_get_usb_stats(radio_usb_stats_t *out)
{
    portENTER_CRITICAL(&s_lock);
    *out = s_usb;
    portEXIT_CRITICAL(&s_lock);
}

const char *radio_health_name(uint8_t h)
{
    static const char *n[] = {"unknown", "OK", "USB starving", "app too slow", "RF clipping", "RF weak"};
    return h < sizeof(n) / sizeof(n[0]) ? n[h] : "?";
}

static void poll_metrics(void)
{
    const esp_rtl_sdr_state_t ds = esp_rtl_sdr_get_state(s_sdr);
    poll_usb_stats(ds == ESP_RTL_SDR_STATE_STREAMING);
    if (ds == ESP_RTL_SDR_STATE_STREAMING) {
        esp_rtl_sdr_metrics_t m;
        if (esp_rtl_sdr_get_metrics(s_sdr, &m) == ESP_OK) {
            portENTER_CRITICAL(&s_lock);
            s_state.effective_sps = m.effective_sps;
            s_state.usb_overruns = m.overruns;
            s_state.app_drops = s_app_drops;
            portEXIT_CRITICAL(&s_lock);
        }
    } else if (ds == ESP_RTL_SDR_STATE_FAULT) {
        ESP_LOGW(TAG, "driver FAULT (%s) - recovering",
                 esp_rtl_sdr_err_to_name(esp_rtl_sdr_get_last_error(s_sdr)));
        set_status(RADIO_FAULT);
        esp_rtl_sdr_stop(s_sdr, 0);
        esp_rtl_sdr_reset(s_sdr);
    } else if (ds == ESP_RTL_SDR_STATE_IDLE) {
        portENTER_CRITICAL(&s_lock);
        const bool was_streaming = s_state.status == RADIO_STREAMING;
        s_state.effective_sps = 0;
        portEXIT_CRITICAL(&s_lock);
        if (was_streaming) {
            set_status(RADIO_NO_DEVICE);
        }
        try_start();
    }
}

/* One DAB scan step per dwell period, driven from the control loop so other
 * commands (e.g. going back to the radio) are never blocked. */
static int s_scan_prev_ch;
static int64_t s_scan_due_us;

static void dab_scan_finish(bool aborted)
{
    portENTER_CRITICAL(&s_lock);
    const int best = s_dab.found_count ? s_dab.found[0] : s_scan_prev_ch;
    s_dab.channel = best;
    s_dab.scanning = false;
    const int nfound = s_dab.found_count;
    portEXIT_CRITICAL(&s_lock);
    s_scan_due_us = 0;
    if (!aborted) {
        esp_rtl_sdr_retune_hz(s_sdr, k_dab_ch[best].khz * 1000u);
        dab_rx_reset(s_dab_rx);
    }
    msglog_add(MSG_SYS, "DAB+ scan %s: %d ensemble(s)", aborted ? "stopped" : "done", nfound);
    schedule_save();
}

static void dab_scan_step(void)
{
    if (!s_scan_due_us || esp_timer_get_time() < s_scan_due_us) {
        return;
    }
    radio_snapshot_t st;
    radio_get_snapshot(&st);
    if (st.app != RADIO_APP_DAB || s_running_app != RADIO_APP_DAB || !s_dab_rx ||
        esp_rtl_sdr_get_state(s_sdr) != ESP_RTL_SDR_STATE_STREAMING) {
        dab_scan_finish(true);
        return;
    }
    portENTER_CRITICAL(&s_lock);
    const int ch = s_dab.scan_pos;
    portEXIT_CRITICAL(&s_lock);
    if (ch >= 0) {
        static dab_ensemble_t ens; /* 2.5 KB - keep off the stack */
        dab_rx_get_ensemble(s_dab_rx, &ens);
        if (ens.valid) {
            portENTER_CRITICAL(&s_lock);
            const int k = s_dab.found_count++;
            s_dab.found[k] = ch;
            snprintf(s_dab.found_label[k], sizeof(s_dab.found_label[k]), "%s", ens.label);
            portEXIT_CRITICAL(&s_lock);
            msglog_add(MSG_SYS, "DAB+ %s: '%s' (%d services)", k_dab_ch[ch].name, ens.label, ens.num_services);
        }
    }
    const int next = ch + 1;
    if (next >= DAB_NUM_CHANNELS) {
        dab_scan_finish(false);
        return;
    }
    portENTER_CRITICAL(&s_lock);
    s_dab.scan_pos = next;
    s_dab.channel = next;
    portEXIT_CRITICAL(&s_lock);
    esp_rtl_sdr_retune_hz(s_sdr, k_dab_ch[next].khz * 1000u);
    dab_rx_reset(s_dab_rx);
    s_scan_due_us = esp_timer_get_time() + DAB_SCAN_DWELL_MS * 1000LL;
}

static void atv_control(void)
{
    if (s_running_app != RADIO_APP_ATV || esp_rtl_sdr_get_state(s_sdr) != ESP_RTL_SDR_STATE_STREAMING) {
        return;
    }
    radio_snapshot_t st;
    radio_get_snapshot(&st);
    if (st.app != RADIO_APP_ATV) {
        return;
    }
    if (sdrp_atv_watch(now_ms(), st.sample_rate, s_rx_bytes, s_app_drops, st.usb_overruns, atv_rx_cpu_pct())) {
        /* lower rate: restart the stream (the TV channel is kept) */
        esp_rtl_sdr_stop(s_sdr, 0);
        atv_rx_stream_stopped();
        s_next_start_us = 0;
        try_start();
        return;
    }
    atv_action_t act;
    atv_rx_control_tick(now_ms(), st.gains, st.gain_count, &act);
    if (act.restart) {
        esp_rtl_sdr_stop(s_sdr, 0);
        atv_rx_stream_stopped();
        s_next_start_us = 0;
        try_start();
        return;
    }
    if (act.retune && act.center_hz != st.center_hz) {
        const esp_err_t err = esp_rtl_sdr_retune_hz(s_sdr, act.center_hz);
        if (err == ESP_OK) {
            uint32_t c, r, snd;
            bool aud;
            atv_rx_get_tuning(&c, &r, &aud, &snd);
            s_atv_sound_hz = snd;
            portENTER_CRITICAL(&s_lock);
            s_state.center_hz = act.center_hz;
            portEXIT_CRITICAL(&s_lock);
            atv_rx_stream_started(act.center_hz, st.sample_rate);
        } else {
            set_message("retune failed: %s", err);
        }
    }
    if (act.gain && st.has_gain) {
        esp_err_t err;
        if (act.gain_hw_auto && st.has_auto_gain) {
            err = esp_rtl_sdr_set_tuner_gain_mode(s_sdr, ESP_RTL_SDR_GAIN_MODE_AUTO);
        } else {
            err = esp_rtl_sdr_set_tuner_gain_mode(s_sdr, ESP_RTL_SDR_GAIN_MODE_MANUAL);
            if (err == ESP_OK) {
                err = esp_rtl_sdr_set_tuner_gain(s_sdr, act.gain_tenth_db);
            }
        }
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "ATV gain: %s", esp_rtl_sdr_err_to_name(err));
        }
    }
}

static void bench_control(void)
{
    radio_snapshot_t st;
    radio_get_snapshot(&st);
    if (st.app != RADIO_APP_BENCH) {
        return;
    }
    const bool streaming = esp_rtl_sdr_get_state(s_sdr) == ESP_RTL_SDR_STATE_STREAMING &&
                           s_running_app == RADIO_APP_BENCH;
    sdrp_action_t act;
    sdrp_bench_tick(now_ms(), streaming, streaming ? st.sample_rate : 0, st.dsp_load, s_app_drops, &act);
    if (act.restart) {
        if (esp_rtl_sdr_get_state(s_sdr) == ESP_RTL_SDR_STATE_STREAMING) {
            esp_rtl_sdr_stop(s_sdr, 0);
        }
        s_next_start_us = 0;
        try_start();
    }
}

static void atv_wake(void)
{
    post(CMD_ATV);
}

static void control_task(void *arg)
{
    (void)arg;
    esp_rtl_sdr_config_t cfg;
    esp_rtl_sdr_config_default(&cfg);
    cfg.event_cb = on_event;
    cfg.transfer_bytes = XFER_BYTES;
    cfg.transfer_count = XFER_COUNT;
    cfg.delivery_mode = ESP_RTL_SDR_DELIVERY_CALLBACK;
    /* USB owner task (and our on_event copy) on core 0: core 1 belongs to the DSP */
    cfg.usb_task_core_id = 0;

    esp_err_t err = esp_rtl_sdr_install(&cfg, &s_sdr);
    if (err == ESP_RTL_SDR_ERR_USB_SAFE_MODE) {
        ESP_LOGE(TAG, "USB safe mode: driver refused USB host after repeated crashes");
        set_status(RADIO_USB_SAFE_MODE);
        set_message("USB safe mode (%s) - Settings > reset USB guard", err);
        vTaskDelete(NULL);
        return;
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "install: %s (free internal %u)", esp_rtl_sdr_err_to_name(err),
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
        set_status(RADIO_FAULT);
        set_message("install failed: %s", err);
        vTaskDelete(NULL);
        return;
    }
    ESP_LOGI(TAG, "esp_rtl_sdr %s installed, waiting for dongle on USB-A port (free internal %u)",
             esp_rtl_sdr_get_version_string(),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
    /* DSP buffers are allocated only after the driver has what it needs. */
    xTaskCreatePinnedToCore(dsp_task, "dsp", 12288, NULL, 12, &s_dsp_task, 1);
    if (s_dsp_task) {
        ESP_LOGI(TAG, "DSP task stack at %p", (void *)pxTaskGetStackStart(s_dsp_task));
    }

    while (true) {
        cmd_t c;
        const bool fast = s_scan_due_us || s_running_app == RADIO_APP_ATV || s_state.app == RADIO_APP_BENCH;
        if (xQueueReceive(s_cmd_q, &c, pdMS_TO_TICKS(fast ? 50 : 500)) == pdTRUE) {
            const bool streaming = esp_rtl_sdr_get_state(s_sdr) == ESP_RTL_SDR_STATE_STREAMING;
            switch (c.type) {
            case CMD_DEVICE_CHANGED:
                vTaskDelay(pdMS_TO_TICKS(100));
                if (!streaming) {
                    try_start();
                }
                break;
            case CMD_APP: {
                radio_snapshot_t st;
                radio_get_snapshot(&st);
                if (streaming && st.app != s_running_app) {
                    /* sample rate / centre change: full restart of the stream */
                    esp_rtl_sdr_stop(s_sdr, 0);
                    if (s_running_app == RADIO_APP_ATV) {
                        atv_rx_stream_stopped();
                    }
                    s_next_start_us = 0;
                }
                try_start();
                break;
            }
            case CMD_DAB_TUNE: {
                radio_snapshot_t st;
                radio_get_snapshot(&st);
                if (st.app != RADIO_APP_DAB) {
                    radio_set_app(RADIO_APP_DAB);
                } else if (streaming && s_running_app == RADIO_APP_DAB) {
                    uint32_t c, r;
                    app_tuning(RADIO_APP_DAB, &st, &c, &r);
                    if (esp_rtl_sdr_retune_hz(s_sdr, c) == ESP_OK) {
                        portENTER_CRITICAL(&s_lock);
                        s_state.center_hz = c;
                        portEXIT_CRITICAL(&s_lock);
                        if (s_dab_rx) {
                            dab_rx_reset(s_dab_rx);
                            dab_audio_reset();
                        }
                    }
                }
                break;
            }
            case CMD_ATV:
                break; /* handled by atv_control() below */
            case CMD_IDLE:
                if (s_idle && streaming) {
                    esp_rtl_sdr_stop(s_sdr, 1000);
                    atv_rx_stream_stopped();
                    msglog_add(MSG_SYS, "RTL-SDR idle (stream stopped)");
                } else if (!s_idle) {
                    s_next_start_us = 0;
                    try_start();
                }
                break;
            case CMD_DAB_SCAN:
                if (!(streaming && s_running_app == RADIO_APP_DAB && s_dab_rx)) {
                    msglog_add(MSG_SYS, "DAB+ scan: start the DAB+ receiver first");
                    portENTER_CRITICAL(&s_lock);
                    s_dab.scanning = false;
                    portEXIT_CRITICAL(&s_lock);
                    break;
                }
                portENTER_CRITICAL(&s_lock);
                s_scan_prev_ch = s_dab.channel;
                s_dab.found_count = 0;
                s_dab.scan_pos = -1;
                portEXIT_CRITICAL(&s_lock);
                s_scan_due_us = esp_timer_get_time(); /* step immediately */
                break;
            case CMD_RETUNE:
                /* coalesce bursts (e.g. finger drag) into one retune */
                while (xQueuePeek(s_cmd_q, &c, 0) == pdTRUE && c.type == CMD_RETUNE) {
                    xQueueReceive(s_cmd_q, &c, 0);
                }
                do_retune();
                break;
            case CMD_GAIN:
                if (streaming) {
                    apply_gain();
                }
                break;
            case CMD_PPM: {
                radio_snapshot_t st;
                radio_get_snapshot(&st);
                esp_rtl_sdr_set_freq_correction(s_sdr, st.ppm);
                if (streaming) {
                    esp_rtl_sdr_retune_hz(s_sdr, st.center_hz);
                }
                break;
            }
            case CMD_BIAS: {
                radio_snapshot_t st;
                radio_get_snapshot(&st);
                if (streaming && st.has_bias_tee) {
                    apply_bias_tee(st.bias_tee);
                }
                break;
            }
            }
        }
        poll_metrics();
        dab_scan_step();
        atv_control();
        bench_control();
        if (s_save_due_us && esp_timer_get_time() > s_save_due_us) {
            s_save_due_us = 0;
            settings_save();
        }
    }
}

/* ------------------------------------------------------------------------ */
/* Public API                                                               */
/* ------------------------------------------------------------------------ */

void radio_start(void)
{
    msglog_init();
    settings_load();

    s_cmd_q = xQueueCreate(32, sizeof(cmd_t));
    s_free_q = xQueueCreate(POOL_SLOTS, sizeof(uint8_t));
    s_fill_q = xQueueCreate(POOL_SLOTS, sizeof(uint8_t));
    for (uint8_t i = 0; i < POOL_SLOTS; i++) {
        s_slots[i].data = heap_caps_malloc(XFER_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!s_slots[i].data) {
            s_slots[i].data = heap_caps_malloc(XFER_BYTES, MALLOC_CAP_8BIT);
        }
        assert(s_slots[i].data);
        xQueueSend(s_free_q, &i, 0);
    }
    s_mode_dirty = true;
    dab_player_start();
    dab_sls_start();
    atv_rx_init();
    atv_rx_set_notify(atv_wake);
    sdrp_init();

    xTaskCreatePinnedToCore(control_task, "radio_ctl", 8192, NULL, 8, NULL, 0);
    usb_info_start();
}

void radio_get_snapshot(radio_snapshot_t *out)
{
    portENTER_CRITICAL(&s_lock);
    *out = s_state;
    portEXIT_CRITICAL(&s_lock);
}

void radio_set_app(radio_app_t app)
{
    if (app >= RADIO_APP_COUNT) {
        return;
    }
    portENTER_CRITICAL(&s_lock);
    const bool changed = s_state.app != app;
    s_state.app = app;
    portEXIT_CRITICAL(&s_lock);
    if (changed) {
        post(CMD_APP);
    }
}

void radio_set_vfo(uint32_t hz)
{
    if (hz < ESP_RTL_SDR_FREQ_MIN_HZ) {
        hz = ESP_RTL_SDR_FREQ_MIN_HZ;
    }
    if (hz > ESP_RTL_SDR_FREQ_MAX_HZ) {
        hz = ESP_RTL_SDR_FREQ_MAX_HZ;
    }
    portENTER_CRITICAL(&s_lock);
    s_state.vfo_hz = hz;
    portEXIT_CRITICAL(&s_lock);
    post(CMD_RETUNE);
    schedule_save();
}

void radio_nudge_vfo(int32_t delta_hz)
{
    portENTER_CRITICAL(&s_lock);
    const int64_t v = (int64_t)s_state.vfo_hz + delta_hz;
    portEXIT_CRITICAL(&s_lock);
    radio_set_vfo(v < 0 ? 0 : (uint32_t)v);
}

void radio_step(int direction)
{
    portENTER_CRITICAL(&s_lock);
    const uint32_t step = s_state.step_hz;
    const uint32_t vfo = s_state.vfo_hz;
    portEXIT_CRITICAL(&s_lock);
    /* snap to the step grid, then move */
    int64_t base = ((int64_t)vfo + (int64_t)step / 2) / step * step;
    if (base == vfo || (direction > 0 && base < vfo) || (direction < 0 && base > vfo)) {
        base += (direction > 0) ? (int64_t)step : -(int64_t)step;
    }
    radio_set_vfo(base < 0 ? 0 : (uint32_t)base);
}

void radio_set_step(uint32_t hz)
{
    portENTER_CRITICAL(&s_lock);
    s_state.step_hz = hz ? hz : 1000;
    portEXIT_CRITICAL(&s_lock);
    schedule_save();
}

void radio_set_mode(demod_mode_t mode)
{
    if (mode >= DEMOD_COUNT) {
        return;
    }
    portENTER_CRITICAL(&s_lock);
    s_state.mode = mode;
    portEXIT_CRITICAL(&s_lock);
    s_mode_dirty = true;
    post(CMD_RETUNE); /* the channel width changed - it may no longer fit */
    schedule_save();
}

void radio_set_gain(bool automatic, int tenth_db)
{
    portENTER_CRITICAL(&s_lock);
    s_state.gain_auto = automatic;
    s_state.gain_tenth_db = tenth_db;
    portEXIT_CRITICAL(&s_lock);
    post(CMD_GAIN);
    schedule_save();
}

void radio_set_squelch(int dbfs)
{
    portENTER_CRITICAL(&s_lock);
    s_state.squelch_db = dbfs;
    portEXIT_CRITICAL(&s_lock);
    schedule_save();
}

void radio_set_ppm(int ppm)
{
    if (ppm < ESP_RTL_SDR_PPM_MIN) {
        ppm = ESP_RTL_SDR_PPM_MIN;
    }
    if (ppm > ESP_RTL_SDR_PPM_MAX) {
        ppm = ESP_RTL_SDR_PPM_MAX;
    }
    portENTER_CRITICAL(&s_lock);
    s_state.ppm = ppm;
    portEXIT_CRITICAL(&s_lock);
    post(CMD_PPM);
    schedule_save();
}

void radio_set_deemph(int tau_us)
{
    portENTER_CRITICAL(&s_lock);
    s_state.deemph_us = tau_us;
    portEXIT_CRITICAL(&s_lock);
    s_deemph_dirty = true;
    schedule_save();
}

void radio_set_mono(bool mono)
{
    portENTER_CRITICAL(&s_lock);
    s_state.mono = mono;
    portEXIT_CRITICAL(&s_lock);
    schedule_save();
}

void radio_set_rtl_agc(int mode)
{
    s_rtl_agc_mode = mode < 0 ? -1 : mode != 0;
    post(CMD_GAIN);
}

void radio_set_bias_tee(bool on)
{
    portENTER_CRITICAL(&s_lock);
    s_state.bias_tee = on;
    portEXIT_CRITICAL(&s_lock);
    post(CMD_BIAS);
}

void radio_set_brightness(int percent)
{
    if (percent < 5) {
        percent = 5;
    }
    if (percent > 100) {
        percent = 100;
    }
    portENTER_CRITICAL(&s_lock);
    s_state.brightness = percent;
    portEXIT_CRITICAL(&s_lock);
    bsp_display_brightness_set(percent);
    schedule_save();
}

void radio_set_location(double lat, double lon, bool valid)
{
    portENTER_CRITICAL(&s_lock);
    s_state.loc_lat = lat;
    s_state.loc_lon = lon;
    s_state.loc_valid = valid;
    portEXIT_CRITICAL(&s_lock);
    s_loc_dirty = true;
    schedule_save();
}

void radio_set_idle(bool idle)
{
    s_idle = idle;
    post(CMD_IDLE);
}

bool radio_is_idle(void)
{
    return s_idle;
}

void radio_reset_usb_guard(void)
{
    esp_rtl_sdr_usb_fault_guard_reset();
}

bool radio_get_spectrum(float *out_db, uint32_t *center_hz, uint32_t *rate_sps, uint32_t *seq)
{
    s_spec_wanted_ms = now_ms();
    if (!s_spec || *seq == s_spec_seq) {
        return false;
    }
    *seq = s_spec_seq;
    *center_hz = s_spec_center;
    *rate_sps = s_spec_rate ? s_spec_rate : LISTEN_RATE;
    spectrum_get_db(s_spec, out_db);
    return true;
}

bool radio_get_view(float *out_db, uint32_t *center_hz, uint32_t *span_hz, uint32_t *seq)
{
    portENTER_CRITICAL(&s_lock);
    const bool fresh = s_view.seq != *seq, zoomed = s_view.zoomed;
    if (fresh) {
        *seq = s_view.seq;
        *center_hz = s_view.center;
        *span_hz = s_view.span;
    }
    portEXIT_CRITICAL(&s_lock);
    if (!fresh) {
        return false;
    }
    if (zoomed) {
        spectrum_zoom_get_db(s_zoom, out_db);
    } else {
        spectrum_get_db(s_spec, out_db);
    }
    return true;
}

void radio_set_zoom(int zoom)
{
    int z = 1;
    while (z < DSP_ZOOM_MAX && 2 * z <= zoom) {
        z *= 2;
    }
    portENTER_CRITICAL(&s_lock);
    s_state.zoom = (uint8_t)z;
    portEXIT_CRITICAL(&s_lock);
    schedule_save();
}

void radio_set_waterfall(radio_waterfall_t size)
{
    if (size >= RADIO_WF_COUNT) {
        return;
    }
    portENTER_CRITICAL(&s_lock);
    s_state.waterfall = (uint8_t)size;
    portEXIT_CRITICAL(&s_lock);
    schedule_save();
}

size_t radio_get_aircraft(adsb_aircraft_t *out, size_t max)
{
    return s_adsb ? adsb_get_aircraft(s_adsb, out, max, now_ms()) : 0;
}

size_t radio_get_vessels(ais_vessel_t *out, size_t max)
{
    return s_ais ? ais_get_vessels(s_ais, out, max, now_ms()) : 0;
}

void radio_get_rds(rds_info_t *out)
{
    if (s_rds) {
        rds_get(s_rds, out);
    } else {
        memset(out, 0, sizeof(*out));
    }
}

void radio_get_decoder_stats(uint32_t *adsb_frames, uint32_t *ais_frames, uint32_t *ism_bursts)
{
    uint32_t a = 0, b = 0, c = 0, x = 0, y = 0;
    if (s_adsb) {
        adsb_get_stats(s_adsb, &x, &a, &y);
    }
    if (s_ais) {
        ais_get_stats(s_ais, &b, &x);
    }
    if (s_ism) {
        ism_get_stats(s_ism, &c, &x);
    }
    if (adsb_frames) *adsb_frames = a;
    if (ais_frames) *ais_frames = b;
    if (ism_bursts) *ism_bursts = c;
}

/* ------------------------------------------------------------------------ */
/* DAB+                                                                     */
/* ------------------------------------------------------------------------ */

const char *radio_dab_channel_name(int idx)
{
    return (idx >= 0 && idx < DAB_NUM_CHANNELS) ? k_dab_ch[idx].name : "?";
}

uint32_t radio_dab_channel_hz(int idx)
{
    return (idx >= 0 && idx < DAB_NUM_CHANNELS) ? k_dab_ch[idx].khz * 1000u : 0;
}

void radio_dab_set_channel(int idx)
{
    if (idx < 0 || idx >= DAB_NUM_CHANNELS) {
        return;
    }
    portENTER_CRITICAL(&s_lock);
    s_dab.channel = idx;
    portEXIT_CRITICAL(&s_lock);
    post(CMD_DAB_TUNE);
    schedule_save();
}

void radio_dab_scan(void)
{
    portENTER_CRITICAL(&s_lock);
    const bool busy = s_dab.scanning;
    s_dab.scanning = true;
    portEXIT_CRITICAL(&s_lock);
    if (!busy) {
        post(CMD_DAB_SCAN);
    }
}

void radio_dab_play(uint32_t sid)
{
    portENTER_CRITICAL(&s_lock);
    s_dab.playing_sid = sid;
    portEXIT_CRITICAL(&s_lock);
    s_dab_pending_sid = sid;
    schedule_save();
}

void radio_dab_get(radio_dab_state_t *st, dab_ensemble_t *ens, dab_rx_status_t *rx, dabplus_info_t *audio)
{
    if (st) {
        portENTER_CRITICAL(&s_lock);
        *st = s_dab;
        portEXIT_CRITICAL(&s_lock);
        dab_player_get_stats(&st->aac_decoded, &st->aac_errors, &st->aac_dropped);
        dab_mot_stats_t ms = {0};
        if (s_mot) {
            dab_mot_get_stats(s_mot, &ms);
        }
        dab_sls_stats_t ss;
        dab_sls_get_stats(&ss);
        st->mot_groups = ms.data_groups;
        st->slides_rx = ss.received;
        st->slides_ok = ss.decoded;
    }
    if (ens) {
        if (s_dab_rx) {
            dab_rx_get_ensemble(s_dab_rx, ens);
        } else {
            memset(ens, 0, sizeof(*ens));
        }
    }
    if (rx) {
        if (s_dab_rx) {
            dab_rx_get_status(s_dab_rx, rx);
        } else {
            memset(rx, 0, sizeof(*rx));
        }
    }
    if (audio) {
        if (s_dabplus) {
            dabplus_get_info(s_dabplus, audio);
        } else {
            memset(audio, 0, sizeof(*audio));
        }
    }
}
