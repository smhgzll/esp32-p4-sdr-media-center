/*
 * RTL-SDR sample-rate benchmark, profiles, modes and fallback (see sdr_perf.h).
 */
#include "sdr_perf.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_cpu.h"
#include "esp_freertos_hooks.h"
#include "esp_heap_caps.h"
#include "esp_rom_crc.h"
#include "esp_timer.h"
#include "nvs.h"

#include "esp_rtl_sdr.h"
#include "msglog.h"
#include "radio.h"
#include "atv_rx.h"

#define PROFILE_VER     3   /* 3: decoder workload = generated picture (2 depended on the channel) */
#define SETTLE_MS       1500
#define RAW_MS          5000
#define DSP_MS          6000
#define EXT_MS          90000
#define START_TIMEOUT   6000
#define BLOCK_SAMPLES   8192u

static const uint32_t k_rates[SDRP_NRATES] = {960000,  1024000, 1536000, 1920000, 2048000, 2400000,
                                               2560000, 2800000, 2880000, 3000000, 3200000};

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static sdrp_status_t s_st;                 /* guarded */
static char s_key[16];

/* benchmark runtime (control task, counters from the DSP task) */
static volatile bool s_running;
static int s_idx, s_phase;
static int s_step;                         /* 0 wait for stream, 1 settle, 2 measure */
static uint32_t s_t_step;
static volatile uint32_t s_blocks, s_gaps;
static uint32_t s_blocks0, s_gaps0, s_drops0;
static radio_usb_stats_t s_u0;
static float s_load_sum;
static int s_load_n;
static radio_app_t s_prev_app;
static int s_ext_try;

/* adaptive fallback */
static uint32_t s_fb_last_ms, s_fb_t0, s_fb_drops0, s_fb_ovr0, s_fb_bytes0, s_fb_rate, s_fb_seen;
static int s_fb_bad;
static uint32_t s_fb_switch_ms;

/* CPU load per core from idle-hook cycle accounting */
static volatile uint32_t s_idle_cyc[2], s_last_cyc[2];
static float s_core_load[2];
static uint32_t s_load_t0, s_idle0[2];

const uint32_t *sdrp_rates(void)
{
    return k_rates;
}

const char *sdrp_class_name(sdrp_class_t c)
{
    static const char *n[] = {"-", "stable", "marginal", "unstable", "unsupported"};
    return c <= SDRP_UNSUPPORTED ? n[c] : "?";
}

const char *sdrp_mode_name(sdrp_mode_t m)
{
    static const char *n[SDRP_MODE_COUNT] = {"standard", "performance", "manual"};
    return m < SDRP_MODE_COUNT ? n[m] : "?";
}

/* ------------------------------------------------------------------ CPU load */

static bool idle_hook(int core)
{
    /* consecutive idle-hook calls a short time apart = the core was idle */
    const uint32_t now = (uint32_t)esp_cpu_get_cycle_count();
    const uint32_t d = now - s_last_cyc[core];
    s_last_cyc[core] = now;
    if (d < 400000u) { /* < 1 ms: no other task ran in between */
        s_idle_cyc[core] += d;
    }
    return false;
}

static bool idle_hook0(void)
{
    return idle_hook(0);
}

static bool idle_hook1(void)
{
    return idle_hook(1);
}

static void update_core_load(void)
{
    const uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
    if (now - s_load_t0 < 1000) {
        return;
    }
    const float total = (float)(now - s_load_t0) * 400000.0f;
    for (int c = 0; c < 2; c++) {
        const uint32_t idle = s_idle_cyc[c];
        float l = 1.0f - (float)(idle - s_idle0[c]) / total;
        s_core_load[c] = l < 0.0f ? 0.0f : l > 1.0f ? 1.0f : l;
        s_idle0[c] = idle;
    }
    s_load_t0 = now;
}

void sdrp_core_load(float *c0, float *c1)
{
    update_core_load();
    *c0 = s_core_load[0];
    *c1 = s_core_load[1];
}

/* ------------------------------------------------------------------ persistence */

static void save_cfg(void)
{
    nvs_handle_t h;
    if (nvs_open("sdrperf", NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    portENTER_CRITICAL(&s_lock);
    const uint8_t mode = (uint8_t)s_st.mode, fb = s_st.fallback;
    const uint32_t man = s_st.manual_rate;
    portEXIT_CRITICAL(&s_lock);
    nvs_set_u8(h, "mode", mode);
    nvs_set_u8(h, "fb", fb);
    nvs_set_u32(h, "man", man);
    nvs_commit(h);
    nvs_close(h);
}

typedef struct {
    uint32_t ver;
    uint32_t verified;
    sdrp_result_t res[SDRP_NRATES];
} profile_t;

static void save_profile(void)
{
    if (!s_key[0]) {
        return;
    }
    static profile_t p;
    portENTER_CRITICAL(&s_lock);
    p.ver = PROFILE_VER;
    p.verified = s_st.verified_rate;
    memcpy(p.res, s_st.res, sizeof(p.res));
    portEXIT_CRITICAL(&s_lock);
    nvs_handle_t h;
    if (nvs_open("sdrperf", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_blob(h, s_key, &p, sizeof(p));
        nvs_commit(h);
        nvs_close(h);
    }
}

static void load_profile(void)
{
    static profile_t p;
    size_t len = sizeof(p);
    nvs_handle_t h;
    bool ok = false;
    if (s_key[0] && nvs_open("sdrperf", NVS_READONLY, &h) == ESP_OK) {
        ok = nvs_get_blob(h, s_key, &p, &len) == ESP_OK && len == sizeof(p) && p.ver == PROFILE_VER;
        nvs_close(h);
    }
    portENTER_CRITICAL(&s_lock);
    memset(s_st.res, 0, sizeof(s_st.res));
    s_st.verified_rate = 0;
    if (ok) {
        memcpy(s_st.res, p.res, sizeof(p.res));
        s_st.verified_rate = p.verified;
    }
    for (int i = 0; i < SDRP_NRATES; i++) {
        s_st.res[i].requested = k_rates[i];
    }
    portEXIT_CRITICAL(&s_lock);
}

void sdrp_set_device(const char *ident)
{
    char key[16];
    snprintf(key, sizeof(key), "p%08x", (unsigned)esp_rom_crc32_le(0, (const uint8_t *)ident, strlen(ident)));
    if (strcmp(key, s_key) != 0) {
        snprintf(s_key, sizeof(s_key), "%s", key);
        portENTER_CRITICAL(&s_lock);
        snprintf(s_st.device, sizeof(s_st.device), "%s", ident);
        portEXIT_CRITICAL(&s_lock);
        load_profile();
    }
}

void sdrp_init(void)
{
    memset(&s_st, 0, sizeof(s_st));
    s_st.mode = SDRP_STANDARD;
    s_st.fallback = true;
    nvs_handle_t h;
    if (nvs_open("sdrperf", NVS_READONLY, &h) == ESP_OK) {
        uint8_t b;
        uint32_t u;
        if (nvs_get_u8(h, "mode", &b) == ESP_OK && b < SDRP_MODE_COUNT) {
            s_st.mode = (sdrp_mode_t)b;
        }
        if (nvs_get_u8(h, "fb", &b) == ESP_OK) {
            s_st.fallback = b != 0;
        }
        if (nvs_get_u32(h, "man", &u) == ESP_OK) {
            s_st.manual_rate = u;
        }
        nvs_close(h);
    }
    for (int i = 0; i < SDRP_NRATES; i++) {
        s_st.res[i].requested = k_rates[i];
    }
    snprintf(s_st.state, sizeof(s_st.state), "idle");
    esp_register_freertos_idle_hook_for_cpu(idle_hook0, 0);
    esp_register_freertos_idle_hook_for_cpu(idle_hook1, 1);
}

void sdrp_get_status(sdrp_status_t *out)
{
    portENTER_CRITICAL(&s_lock);
    *out = s_st;
    portEXIT_CRITICAL(&s_lock);
}

static void rate_changed(void)
{
    s_st.fallback_rate = 0;
    s_fb_bad = 0;
}

void sdrp_set_mode(sdrp_mode_t m)
{
    portENTER_CRITICAL(&s_lock);
    s_st.mode = m < SDRP_MODE_COUNT ? m : SDRP_STANDARD;
    rate_changed();
    portEXIT_CRITICAL(&s_lock);
    save_cfg();
    atv_rx_request_restart();
}

void sdrp_set_manual_rate(uint32_t rate)
{
    uint32_t exact;
    if (!esp_rtl_sdr_quantize_sample_rate(rate, &exact)) {
        msglog_add(MSG_SYS, "SDR: %u S/s is not a valid RTL-SDR rate", (unsigned)rate);
        return;
    }
    portENTER_CRITICAL(&s_lock);
    s_st.manual_rate = rate;
    s_st.mode = SDRP_MANUAL;
    rate_changed();
    const bool fb = s_st.fallback;
    portEXIT_CRITICAL(&s_lock);
    save_cfg();
    sdrp_class_t raw, dsp;
    sdrp_rate_class(rate, &raw, &dsp);
    if (raw >= SDRP_UNSTABLE || dsp >= SDRP_UNSTABLE) {
        msglog_add(MSG_SYS, "SDR: warning - %.3f MS/s was %s in the benchmark%s", rate / 1e6,
                   sdrp_class_name(raw >= SDRP_UNSTABLE ? raw : dsp),
                   fb ? "; the fallback lowers it if samples are lost" : "; samples will be lost (fallback is off)");
    }
    atv_rx_request_restart();
}

void sdrp_rate_class(uint32_t rate, sdrp_class_t *raw, sdrp_class_t *dsp)
{
    *raw = *dsp = SDRP_UNTESTED;
    portENTER_CRITICAL(&s_lock);
    for (int i = 0; i < SDRP_NRATES; i++) {
        if (k_rates[i] == rate) {
            *raw = (sdrp_class_t)s_st.res[i].raw;
            *dsp = (sdrp_class_t)s_st.res[i].dsp;
        }
    }
    portEXIT_CRITICAL(&s_lock);
}

void sdrp_set_fallback(bool on)
{
    portENTER_CRITICAL(&s_lock);
    s_st.fallback = on;
    rate_changed();
    portEXIT_CRITICAL(&s_lock);
    save_cfg();
}

void sdrp_reset_profile(void)
{
    portENTER_CRITICAL(&s_lock);
    memset(s_st.res, 0, sizeof(s_st.res));
    for (int i = 0; i < SDRP_NRATES; i++) {
        s_st.res[i].requested = k_rates[i];
    }
    s_st.verified_rate = 0;
    rate_changed();
    portEXIT_CRITICAL(&s_lock);
    save_profile();
}

uint32_t sdrp_atv_rate(uint32_t settings_rate)
{
    portENTER_CRITICAL(&s_lock);
    uint32_t r = settings_rate;
    if (s_st.mode == SDRP_PERFORMANCE) {
        /* raise the TV panel's rate when a higher one was verified; never
         * lower it (that would only cost picture detail - the fallback
         * handles real overload) */
        r = s_st.verified_rate > settings_rate ? s_st.verified_rate : settings_rate;
    } else if (s_st.mode == SDRP_MANUAL && s_st.manual_rate) {
        r = s_st.manual_rate;
    }
    if (s_st.fallback_rate && r > s_st.fallback_rate) {
        r = s_st.fallback_rate;
    }
    portEXIT_CRITICAL(&s_lock);
    return r;
}

/* ------------------------------------------------------------------ benchmark */

bool sdrp_bench_active(void)
{
    return s_running;
}

uint32_t sdrp_bench_rate(void)
{
    return (s_idx >= 0 && s_idx < SDRP_NRATES) ? k_rates[s_idx] : SDRP_STANDARD_RATE;
}

bool sdrp_bench_with_decoder(void)
{
    return s_running && s_phase >= 1;
}

void sdrp_bench_block(size_t bytes, bool gap)
{
    (void)bytes;
    s_blocks++;
    if (gap) {
        s_gaps++;
    }
}

/* next rate to test in the current phase; false when the phase is done */
static bool next_candidate(void)
{
    for (int i = s_idx + 1; i < SDRP_NRATES; i++) {
        const sdrp_result_t *r = &s_st.res[i];
        if (s_phase == 0) {
            s_idx = i;
            return true;
        }
        if (s_phase == 1 && k_rates[i] >= 1536000 && (r->raw == SDRP_STABLE || r->raw == SDRP_MARGINAL)) {
            s_idx = i;
            return true;
        }
    }
    return false;
}

static void set_state(const char *fmt, uint32_t rate)
{
    portENTER_CRITICAL(&s_lock);
    snprintf(s_st.state, sizeof(s_st.state), fmt, rate / 1e6);
    s_st.cur_rate = rate;
    s_st.phase = s_phase;
    portEXIT_CRITICAL(&s_lock);
}

static void finish(bool aborted)
{
    uint32_t best = 0;
    portENTER_CRITICAL(&s_lock);
    for (int i = 0; i < SDRP_NRATES; i++) {
        const sdrp_result_t *r = &s_st.res[i];
        const bool ok = s_st.extended ? r->extended_ok : r->dsp == SDRP_STABLE;
        if (ok && k_rates[i] > best) {
            best = k_rates[i];
        }
    }
    if (!aborted) {
        s_st.verified_rate = best;
    }
    s_st.running = false;
    s_st.progress_pct = aborted ? s_st.progress_pct : 100;
    snprintf(s_st.state, sizeof(s_st.state), aborted ? "stopped" : best ? "done: %.3f MS/s verified" : "done: none verified",
             best / 1e6);
    rate_changed();
    portEXIT_CRITICAL(&s_lock);
    s_running = false;
    if (!aborted) {
        save_profile();
        msglog_add(MSG_SYS, "SDR benchmark done: highest verified stable rate %.3f MS/s (raw IQ and worst-case TV decoding)%s",
                   best / 1e6, best && best <= SDRP_STANDARD_RATE ? "; PERFORMANCE keeps the TV panel rate" : "");
    } else {
        msglog_add(MSG_SYS, "SDR benchmark stopped");
    }
    radio_set_app(s_prev_app);
}

bool sdrp_benchmark_start(bool extended)
{
    if (s_running) {
        return false;
    }
    radio_snapshot_t st;
    radio_get_snapshot(&st);
    if (st.status == RADIO_NO_DEVICE || st.status == RADIO_USB_SAFE_MODE) {
        msglog_add(MSG_SYS, "SDR benchmark: no RTL-SDR");
        return false;
    }
    s_prev_app = st.app == RADIO_APP_BENCH ? RADIO_APP_LISTEN : st.app;
    portENTER_CRITICAL(&s_lock);
    for (int i = 0; i < SDRP_NRATES; i++) {
        memset(&s_st.res[i], 0, sizeof(s_st.res[i]));
        s_st.res[i].requested = k_rates[i];
    }
    s_st.running = true;
    s_st.extended = extended;
    s_st.progress_pct = 0;
    portEXIT_CRITICAL(&s_lock);
    s_phase = 0;
    s_idx = -1;
    s_ext_try = SDRP_NRATES;
    next_candidate();
    s_step = 0;
    s_t_step = (uint32_t)(esp_timer_get_time() / 1000);
    s_running = true;
    set_state("raw IQ %.3f MS/s", k_rates[s_idx]);
    msglog_add(MSG_SYS, "SDR benchmark started (%s): %d rates, raw IQ then decoder workload", extended ? "extended" : "quick",
               SDRP_NRATES);
    if (st.app == RADIO_APP_BENCH) {
        return true;
    }
    radio_set_app(RADIO_APP_BENCH);
    return true;
}

void sdrp_benchmark_stop(void)
{
    if (s_running) {
        finish(true);
    }
}

void sdrp_bench_start_failed(void)
{
    if (!s_running || s_idx < 0) {
        return;
    }
    portENTER_CRITICAL(&s_lock);
    if (s_phase == 0) {
        s_st.res[s_idx].raw = SDRP_UNSUPPORTED;
    } else {
        s_st.res[s_idx].dsp = SDRP_UNSUPPORTED;
    }
    portEXIT_CRITICAL(&s_lock);
    s_step = 3; /* move on at the next tick */
}

static sdrp_class_t classify(const sdrp_result_t *r, bool dsp)
{
    /* transport: anything lost between the dongle and the application */
    const uint32_t transport = r->overruns + r->xfer_errors + r->ring_drops + (r->gaps > r->app_drops ? r->gaps - r->app_drops : 0);
    if (r->programmed == 0) {
        return SDRP_UNSUPPORTED;
    }
    if (!dsp) {
        if (transport == 0 && r->delivered_pct >= 99.5f) {
            return SDRP_STABLE;
        }
        return (transport <= 2 && r->delivered_pct >= 98.0f) ? SDRP_MARGINAL : SDRP_UNSTABLE;
    }
    const uint32_t loss = transport + r->app_drops;
    if (loss == 0 && r->delivered_pct >= 99.5f && r->dsp_load < 0.85f) {
        return SDRP_STABLE;
    }
    if (loss <= 2 && r->delivered_pct >= 98.0f && r->dsp_load < 0.95f) {
        return SDRP_MARGINAL;
    }
    return SDRP_UNSTABLE;
}

static void measure_done(uint32_t now, uint32_t programmed, uint32_t app_drops)
{
    radio_usb_stats_t u;
    radio_get_usb_stats(&u);
    const float secs = (float)(now - s_t_step) / 1000.0f;
    sdrp_result_t r;
    portENTER_CRITICAL(&s_lock);
    r = s_st.res[s_idx];
    portEXIT_CRITICAL(&s_lock);
    r.programmed = programmed;
    r.gaps = s_gaps - s_gaps0;
    r.app_drops = app_drops - s_drops0;
    r.overruns = u.overruns - s_u0.overruns;
    r.xfer_errors = u.transfer_errors - s_u0.transfer_errors;
    r.short_xfers = u.short_transfers - s_u0.short_transfers;
    r.ring_drops = u.ring_drops - s_u0.ring_drops;
    /* samples that reached the app plus the ones it had to drop = what USB delivered */
    const float got = (float)(s_blocks - s_blocks0 + r.app_drops) * (float)BLOCK_SAMPLES;
    r.delivered_pct = programmed ? 100.0f * got / ((float)programmed * secs) : 0.0f;
    if (r.delivered_pct > 100.0f && r.delivered_pct < 101.0f) {
        r.delivered_pct = 100.0f; /* block granularity */
    }
    r.dsp_load = s_load_n ? s_load_sum / (float)s_load_n : 0.0f;
    r.seconds = (uint16_t)lroundf(secs);
    if (s_phase == 0) {
        r.raw = (uint8_t)classify(&r, false);
    } else {
        const sdrp_class_t c = classify(&r, true);
        if (s_phase == 1) {
            r.dsp = (uint8_t)c;
        } else {
            r.extended_ok = c == SDRP_STABLE;
            if (!r.extended_ok && r.dsp == SDRP_STABLE) {
                r.dsp = SDRP_MARGINAL;
            }
        }
    }
    portENTER_CRITICAL(&s_lock);
    s_st.res[s_idx] = r;
    portEXIT_CRITICAL(&s_lock);
    msglog_add(MSG_SYS, "SDR bench %s %.3f MS/s: %s, delivered %.2f%%, gaps %u, drops %u, overruns %u, DSP %.0f%%",
               s_phase == 0 ? "raw" : s_phase == 1 ? "dsp" : "ext", programmed / 1e6,
               sdrp_class_name(s_phase == 0 ? (sdrp_class_t)r.raw : s_phase == 1 ? (sdrp_class_t)r.dsp
                                                                                  : (r.extended_ok ? SDRP_STABLE : SDRP_UNSTABLE)),
               r.delivered_pct, (unsigned)r.gaps, (unsigned)r.app_drops, (unsigned)r.overruns, r.dsp_load * 100.0f);
}

/* pick the next rate (or phase); false = all done */
static bool advance(void)
{
    if (s_phase < 2 && next_candidate()) {
        return true;
    }
    if (s_phase == 0) {
        s_phase = 1;
        s_idx = -1;
        if (next_candidate()) {
            return true;
        }
    }
    if (!s_st.extended) {
        return false;
    }
    if (s_phase == 1) {
        s_phase = 2;
        s_ext_try = SDRP_NRATES;
    } else if (s_idx >= 0 && s_st.res[s_idx].extended_ok) {
        return false; /* the best one passed */
    }
    /* extended: highest remaining DSP-stable rate below the last try */
    for (int i = s_ext_try - 1; i >= 0; i--) {
        if (s_st.res[i].dsp == SDRP_STABLE) {
            s_ext_try = i;
            s_idx = i;
            return true;
        }
    }
    return false;
}

void sdrp_bench_tick(uint32_t now, bool streaming, uint32_t programmed, float dsp_load, uint32_t app_drops,
                     sdrp_action_t *act)
{
    memset(act, 0, sizeof(*act));
    if (!s_running) {
        act->done = true;
        return;
    }
    const uint32_t want = sdrp_bench_rate();
    uint32_t exact = want;
    esp_rtl_sdr_quantize_sample_rate(want, &exact);
    switch (s_step) {
    case 0: /* wait until the stream runs at this rate */
        if (streaming && programmed == exact) {
            s_step = 1;
            s_t_step = now;
        } else if (now - s_t_step > START_TIMEOUT) {
            sdrp_bench_start_failed();
        }
        break;
    case 1: /* settle */
        if (now - s_t_step >= SETTLE_MS) {
            s_blocks0 = s_blocks;
            s_gaps0 = s_gaps;
            s_drops0 = app_drops;
            radio_get_usb_stats(&s_u0);
            s_load_sum = 0.0f;
            s_load_n = 0;
            s_step = 2;
            s_t_step = now;
        }
        break;
    case 2: { /* measure */
        static uint32_t last_load_ms;
        if (now - last_load_ms >= 500) {
            last_load_ms = now;
            s_load_sum += dsp_load;
            s_load_n++;
        }
        const uint32_t dur = s_phase == 0 ? RAW_MS : s_phase == 1 ? DSP_MS : EXT_MS;
        portENTER_CRITICAL(&s_lock);
        s_st.progress_pct = (int)(100 * (s_phase * SDRP_NRATES + s_idx) / (3 * SDRP_NRATES));
        portEXIT_CRITICAL(&s_lock);
        if (!streaming) {
            sdrp_bench_start_failed(); /* the stream died: unstable */
            portENTER_CRITICAL(&s_lock);
            if (s_phase == 0) {
                s_st.res[s_idx].raw = SDRP_UNSTABLE;
            } else {
                s_st.res[s_idx].dsp = SDRP_UNSTABLE;
            }
            portEXIT_CRITICAL(&s_lock);
            break;
        }
        if (now - s_t_step >= dur) {
            measure_done(now, programmed, app_drops);
            s_step = 3;
        }
        break;
    }
    default:
        break;
    }
    if (s_step == 3) {
        if (!advance()) {
            finish(false);
            act->done = true;
            return;
        }
        set_state(s_phase == 0 ? "raw IQ %.3f MS/s" : s_phase == 1 ? "decoder load %.3f MS/s" : "extended %.3f MS/s",
                  k_rates[s_idx]);
        s_step = 0;
        s_t_step = now;
        act->restart = true;
    }
}

/* ------------------------------------------------------------------ fallback */

bool sdrp_atv_watch(uint32_t now, uint32_t rate, uint32_t rx_bytes, uint32_t app_drops, uint32_t usb_overruns,
                    float decoder_cpu)
{
    update_core_load();
    /* called about once a second while TV streams: a longer pause is a
     * stream restart, which is no sample loss */
    const bool resumed = s_fb_seen && now - s_fb_seen > 2500;
    s_fb_seen = now;
    if (rate != s_fb_rate || resumed) {
        /* new stream (rate): measure from scratch */
        s_fb_rate = rate;
        s_fb_t0 = 0;
        s_fb_bad = 0;
        portENTER_CRITICAL(&s_lock);
        s_st.live_delivered_pct = 0.0f;
        portEXIT_CRITICAL(&s_lock);
    }
    if (s_fb_t0 == 0) {
        s_fb_t0 = s_fb_last_ms = now;
        s_fb_drops0 = app_drops;
        s_fb_ovr0 = usb_overruns;
        s_fb_bytes0 = rx_bytes;
        return false;
    }
    if (now - s_fb_last_ms < 5000) {
        return false;
    }
    const float secs = (float)(now - s_fb_last_ms) / 1000.0f;
    s_fb_last_ms = now;
    const uint32_t ovr = usb_overruns - s_fb_ovr0;
    const uint32_t lost = (app_drops - s_fb_drops0) + ovr;
    /* the RTL2832U drops samples silently when its FIFO overflows: compare
     * what arrived with what the programmed rate should have delivered */
    const float delivered = rate ? 100.0f * (float)(rx_bytes - s_fb_bytes0) / 2.0f / ((float)rate * secs) : 100.0f;
    s_fb_drops0 = app_drops;
    s_fb_ovr0 = usb_overruns;
    s_fb_bytes0 = rx_bytes;
    const bool short_delivery = delivered < 97.0f;
    /* sustained real-time overload; the picture is drawn every other frame above 88 % */
    const bool overload = decoder_cpu > 100.0f;
    const bool bad = lost > 3 || short_delivery || overload;
    s_fb_bad = bad ? s_fb_bad + 1 : 0;
    portENTER_CRITICAL(&s_lock);
    s_st.live_delivered_pct = delivered > 100.0f ? 100.0f : delivered;
    s_st.live_rate = rate;
    const bool fb = s_st.fallback;
    portEXIT_CRITICAL(&s_lock);
    if (!fb || s_fb_bad < 2 || now - s_fb_switch_ms < 30000) {
        return false;
    }
    /* step down to the next lower listed rate (not below 1.92 MS/s) */
    uint32_t lower = 0;
    for (int i = 0; i < SDRP_NRATES; i++) {
        if (k_rates[i] < rate && k_rates[i] >= 1920000) {
            lower = k_rates[i];
        }
    }
    if (!lower) {
        return false;
    }
    portENTER_CRITICAL(&s_lock);
    s_st.fallback_rate = lower;
    portEXIT_CRITICAL(&s_lock);
    s_fb_bad = 0;
    s_fb_switch_ms = now;
    const char *why = short_delivery ? "USB: samples lost in the dongle" : ovr ? "USB overload" : "DSP overload";
    msglog_add(MSG_SYS, "SDR: %s at %.3f MS/s (%.1f%% delivered, %u blocks lost, DSP %.0f%%) - falling back to %.3f MS/s",
               why, rate / 1e6, delivered, (unsigned)lost, decoder_cpu, lower / 1e6);
    return true;
}
