/*
 * Analog TV receiver glue (see atv_rx.h).
 */
#include "atv_rx.h"

#include <dirent.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_cpu.h"
#include "esp_attr.h"
#include "nvs.h"

#include "dsp.h"
#include "dsp_util.h"
#include "msglog.h"
#include "sdcard.h"
#include "radio.h"
#include "sdr_perf.h"

static const char *TAG = "atv";

#define NFB           5
#define FIELD_MAX     (ATV_OUT_W_MAX * 288)
#define FRAME_MAX     (ATV_OUT_W_MAX * 576)
#define AUDIO_RATE    DSP_IQ_RATE
#define SETTINGS_VER  4
#define CAPTURE_MAX   (12u * 1024u * 1024u)
#define SCAN_MAX      128
#define SCAN_SETTLE_MS 150
#define SCAN_EARLY_MS  220
#define SCAN_DWELL_MS  520
#define SCAN_MIN_CONF  40

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static atv_settings_t s_set;                 /* guarded */
static atv_preset_t *s_pre;                  /* guarded, ATV_MAX_PRESETS */
static int s_npre;
static void (*s_notify)(void);
static esp_timer_handle_t s_save_timer;
static volatile bool s_save_presets;

/* requests */
static volatile bool s_need_retune, s_need_restart, s_need_gain, s_cfg_dirty, s_reset_req;

/* stream */
static volatile bool s_active;
static uint32_t s_center, s_rate;
static volatile int32_t s_afc_hz;
static int s_applied_gain;
static int s_gain_idx = -1;
static uint32_t s_last_agc_ms, s_last_afc_ms, s_last_dbg_ms;
static float s_afc_prev_err;              /* previous AFC measurement (0 = none) */
static volatile bool s_debug;

/* decoder: DSP task only */
static atv_t *s_dec;
static uint32_t s_dec_rate, s_last_center;
static atv_stats_t s_stats;                  /* guarded */
static bool s_stats_valid;

/* field buffers: s_cur = being written, s_lat[p] = newest field of parity p,
 * s_hold[] = held by the UI */
static uint8_t *s_fb[NFB];
static int s_cur = -1, s_lat[2] = {-1, -1}, s_hold[2] = {-1, -1};
static bool s_lat_read[2] = {true, true};
static int s_lat_parity;
static int s_fw, s_fh;
static bool s_inter;
static uint32_t s_seq, s_dropped, s_pub_ms;
static uint32_t s_win_fields, s_win_frames;
static int64_t s_win_t0;
static float s_fps, s_frate;

/* scan */
typedef struct {
    bool active;
    atv_scan_band_t band;
    int phase; /* 0 next, 1 settle, 2 measure */
    int pos, total;
    uint32_t freq[SCAN_MAX];
    char ch[SCAN_MAX][6];
    uint32_t t_due, t_early;
    atv_preset_t res[ATV_MAX_PRESETS];
    int nres;
    uint32_t prev_picture;
    int prev_channel;
    bool aborted;
} scan_t;
static scan_t *s_scan;

/* storage */
typedef enum { JOB_SNAPSHOT, JOB_CAPTURE, JOB_EXPORT } job_t;
static QueueHandle_t s_jobq;
static volatile bool s_snap_req;
static uint8_t *s_snap;
static int s_snap_w, s_snap_h;
static int s_file_no = -1;
static int s_snapshots;
static char s_last_file[40];
static bool s_sd_ok;

/* profiling */
static uint64_t s_cyc_proc;
static uint32_t s_prof_samples;
static uint64_t s_prof_lines0, s_prof_fields0, s_prof_cyc0;
static uint32_t s_prof_pulses0, s_prof_samples0;
static int64_t s_prof_t0;
static float s_cpu_total, s_cpu_lines, s_cpu_fields, s_pulse_rate;

/* interference notch: detection (control task) -> request -> DSP task */
static bool s_notch_auto = true;
static int s_sharp = 2;                 /* saved separately (NVS "sharp") */
/* interference cancellers: one slot per tone (ATV_NOTCH_MAX), frequencies vs. the tuner centre */
static volatile int s_notch_req[ATV_NOTCH_MAX];      /* 1 = on at s_notch_req_hz, 2 = off */
static volatile float s_notch_req_hz[ATV_NOTCH_MAX];
static bool s_notch_active[ATV_NOTCH_MAX];
static float s_notch_hz[ATV_NOTCH_MAX];
static int s_notch_miss[ATV_NOTCH_MAX];
static float s_notch_lvl[ATV_NOTCH_MAX];            /* dB vs. the picture carrier (spectrum) */
static uint32_t s_notch2_hold_ms;                   /* no second canceller before this (CPU) */
static uint32_t s_spec_seq, s_last_notch_ms;
static float s_cand_hz[ATV_NOTCH_MAX]; /* candidates seen once, confirmed by the next check */
static int s_ncand;
/* overload protection: render every other frame while the decoder is near the limit */
static bool s_skip_mode, s_frame_tog;
static volatile int s_next_parity;   /* parity of the field being decoded */
/* render decision inputs, set per block; applied per field in field_cb */
static volatile bool s_render_ok;    /* someone looks at the picture and H is locked */
static volatile int s_render_deint;
static float *s_spec;

/* self-test signal */
static volatile bool s_selftest;
static bool s_bench_load;        /* DSP task only */
static volatile uint32_t s_view_ms;
static uint8_t *s_test;
static uint32_t s_test_len, s_test_pos, s_test_rate;

static uint8_t *s_cap;
static volatile uint32_t s_cap_size, s_cap_len;
static volatile int s_cap_state; /* 0 idle, 1 capturing, 2 done */
static bool s_cap_to_sd;
static uint32_t s_cap_rate, s_cap_center;

/* ------------------------------------------------------------------ names */

const char *atv_scan_band_name(atv_scan_band_t b)
{
    static const char *n[ATV_SCAN_BAND_COUNT] = {"all", "VHF I", "VHF III", "VHF", "UHF", "range"};
    return b < ATV_SCAN_BAND_COUNT ? n[b] : "?";
}

const char *atv_deint_name(atv_deint_t d)
{
    static const char *n[ATV_DEINT_COUNT] = {"weave", "bob", "field"};
    return d < ATV_DEINT_COUNT ? n[d] : "?";
}

const char *atv_aspect_name(atv_aspect_t a)
{
    static const char *n[ATV_ASPECT_COUNT] = {"4:3", "fit", "stretch"};
    return a < ATV_ASPECT_COUNT ? n[a] : "?";
}

/* ------------------------------------------------------------------ settings */

static void defaults(atv_settings_t *s)
{
    memset(s, 0, sizeof(*s));
    s->plan = ATV_PLAN_EU;
    s->channel = atv_plan_find(ATV_PLAN_EU, "32"); /* 559.25 MHz test preset */
    s->manual_hz = 559250000;
    s->std = ATV_STD_PAL_BG;
    s->rate = 2400000;
    s->lo_offset_hz = -300000;
    s->demod = ATV_DEMOD_ENVELOPE;
    s->polarity = ATV_POL_AUTO;
    s->sync_level = 50;
    s->sync_auto = true;
    s->pll = ATV_PLL_NORMAL;
    s->width = 192;
    s->deint = ATV_DEINT_FIELD;
    s->nr = 0;
    s->aspect = ATV_ASPECT_FIT;
    s->contrast = 100;
    s->gain_auto = true;
    s->gain_tenth_db = 400;
    s->av = ATV_AV_VIDEO;
    s->afc = true;
    s->deemph_us = 50;
}

static void sanitize(atv_settings_t *s)
{
    if (s->plan >= ATV_PLAN_COUNT) {
        s->plan = ATV_PLAN_EU;
    }
    if (s->channel >= atv_plan_count(s->plan)) {
        s->channel = -1;
    }
    if (s->manual_hz < 24000000 || s->manual_hz > 1766000000) {
        s->manual_hz = 559250000;
    }
    if (s->std >= ATV_STD_COUNT) {
        s->std = ATV_STD_PAL_BG;
    }
    if (s->rate < 900001 || s->rate > 3200000) {
        s->rate = 2400000;
    }
    if (s->lo_offset_hz < -1000000 || s->lo_offset_hz > 1000000) {
        s->lo_offset_hz = -300000;
    }
    s->fine_hz = s->fine_hz < -2000000 ? -2000000 : s->fine_hz > 2000000 ? 2000000 : s->fine_hz;
    s->demod = s->demod >= ATV_DEMOD_COUNT ? ATV_DEMOD_ENVELOPE : s->demod;
    s->polarity = s->polarity > ATV_POL_POSITIVE ? ATV_POL_AUTO : s->polarity;
    s->nr = s->nr < 0 ? 0 : s->nr > 3 ? 3 : s->nr;
    s->sync_level = s->sync_level < 20 ? 20 : s->sync_level > 80 ? 80 : s->sync_level;
    s->pll = s->pll > ATV_PLL_SLOW ? ATV_PLL_NORMAL : s->pll;
    s->h_align_us = s->h_align_us < -5.0f ? -5.0f : s->h_align_us > 5.0f ? 5.0f : s->h_align_us;
    s->v_align = s->v_align < -20 ? -20 : s->v_align > 20 ? 20 : s->v_align;
    s->width = s->width < 128 ? 128 : s->width > ATV_OUT_W_MAX ? ATV_OUT_W_MAX : s->width;
    s->deint = s->deint >= ATV_DEINT_COUNT ? ATV_DEINT_WEAVE : s->deint;
    s->aspect = s->aspect >= ATV_ASPECT_COUNT ? ATV_ASPECT_FIT : s->aspect;
    s->brightness = s->brightness < -100 ? -100 : s->brightness > 100 ? 100 : s->brightness;
    s->contrast = s->contrast < 25 ? 25 : s->contrast > 300 ? 300 : s->contrast;
    s->av = s->av > ATV_AV_AUDIO ? ATV_AV_VIDEO : s->av;
    if (s->deemph_us != 50 && s->deemph_us != 75) {
        s->deemph_us = 50;
    }
}

static void save_now(void)
{
    nvs_handle_t h;
    if (nvs_open("atv", NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    struct {
        int32_t ver;
        atv_settings_t s;
    } blob;
    portENTER_CRITICAL(&s_lock);
    blob.s = s_set;
    portEXIT_CRITICAL(&s_lock);
    blob.ver = SETTINGS_VER;
    nvs_set_blob(h, "set", &blob, sizeof(blob));
    if (s_save_presets) {
        s_save_presets = false;
        static atv_preset_t tmp[ATV_MAX_PRESETS];
        int n;
        portENTER_CRITICAL(&s_lock);
        n = s_npre;
        memcpy(tmp, s_pre, sizeof(atv_preset_t) * (size_t)n);
        portEXIT_CRITICAL(&s_lock);
        if (n > 0) {
            nvs_set_blob(h, "pre", tmp, sizeof(atv_preset_t) * (size_t)n);
        } else {
            nvs_erase_key(h, "pre");
        }
    }
    nvs_commit(h);
    nvs_close(h);
}

static void save_timer_cb(void *arg)
{
    (void)arg;
    save_now();
}

static void schedule_save(bool presets)
{
    if (presets) {
        s_save_presets = true;
    }
    if (s_save_timer) {
        esp_timer_stop(s_save_timer);
        esp_timer_start_once(s_save_timer, 2000000);
    }
}

static void load(void)
{
    defaults(&s_set);
    nvs_handle_t h;
    if (nvs_open("atv", NVS_READONLY, &h) != ESP_OK) {
        return;
    }
    struct {
        int32_t ver;
        atv_settings_t s;
    } blob;
    size_t len = sizeof(blob);
    if (nvs_get_blob(h, "set", &blob, &len) == ESP_OK && len == sizeof(blob) && blob.ver == SETTINGS_VER) {
        s_set = blob.s;
        sanitize(&s_set);
    }
    len = sizeof(atv_preset_t) * ATV_MAX_PRESETS;
    if (nvs_get_blob(h, "pre", s_pre, &len) == ESP_OK) {
        s_npre = (int)(len / sizeof(atv_preset_t));
        for (int i = 0; i < s_npre; i++) {
            s_pre[i].ch[sizeof(s_pre[i].ch) - 1] = 0;
            s_pre[i].name[sizeof(s_pre[i].name) - 1] = 0;
        }
    }
    nvs_close(h);
}

static void notify(void)
{
    if (s_notify) {
        s_notify();
    }
}

void atv_rx_set_notify(void (*fn)(void))
{
    s_notify = fn;
}

uint32_t atv_rx_picture_hz(const atv_settings_t *s)
{
    atv_channel_t c;
    uint32_t base = s->manual_hz;
    if (s->channel >= 0 && atv_plan_channel(s->plan, s->channel, &c)) {
        base = c.picture_hz;
    }
    return (uint32_t)((int64_t)base + s->fine_hz);
}

void atv_rx_get_settings(atv_settings_t *out)
{
    portENTER_CRITICAL(&s_lock);
    *out = s_set;
    portEXIT_CRITICAL(&s_lock);
}

void atv_rx_apply_settings(const atv_settings_t *in)
{
    atv_settings_t n = *in;
    sanitize(&n);
    portENTER_CRITICAL(&s_lock);
    const atv_settings_t o = s_set;
    s_set = n;
    portEXIT_CRITICAL(&s_lock);

    const bool chan = o.plan != n.plan || o.channel != n.channel || o.manual_hz != n.manual_hz;
    const bool tune = chan || o.fine_hz != n.fine_hz || o.lo_offset_hz != n.lo_offset_hz || o.std != n.std;
    const bool restart = o.rate != n.rate || o.av != n.av || (n.av == ATV_AV_AUDIO && o.std != n.std);
    const bool cfg = o.std != n.std || o.rate != n.rate || o.lo_offset_hz != n.lo_offset_hz || o.demod != n.demod ||
                     o.polarity != n.polarity || o.nr != n.nr || o.sync_level != n.sync_level ||
                     o.sync_auto != n.sync_auto || o.pll != n.pll || o.h_align_us != n.h_align_us ||
                     o.v_align != n.v_align || o.width != n.width;
    if (chan) {
        s_afc_hz = 0;
        s_afc_prev_err = 0.0f;
    }
    if (restart) {
        s_need_restart = true;
    } else if (tune) {
        s_need_retune = true;
    }
    if (cfg) {
        s_cfg_dirty = true;
    }
    if (o.gain_auto != n.gain_auto || o.gain_tenth_db != n.gain_tenth_db) {
        s_need_gain = true;
        s_gain_idx = -1;
    }
    schedule_save(false);
    notify();
}

/* ------------------------------------------------------------------ presets */

static int preset_find_hz(uint32_t hz)
{
    for (int i = 0; i < s_npre; i++) {
        const int64_t d = (int64_t)s_pre[i].picture_hz - hz;
        if (d > -1000000 && d < 1000000) {
            return i;
        }
    }
    return -1;
}

static void preset_sort(void)
{
    for (int i = 1; i < s_npre; i++) {
        for (int j = i; j > 0 && s_pre[j].picture_hz < s_pre[j - 1].picture_hz; j--) {
            const atv_preset_t t = s_pre[j];
            s_pre[j] = s_pre[j - 1];
            s_pre[j - 1] = t;
        }
    }
}

size_t atv_rx_get_presets(atv_preset_t *out, size_t max)
{
    portENTER_CRITICAL(&s_lock);
    const size_t n = (size_t)s_npre < max ? (size_t)s_npre : max;
    memcpy(out, s_pre, sizeof(atv_preset_t) * n);
    portEXIT_CRITICAL(&s_lock);
    return n;
}

static void tune_to_hz(atv_settings_t *s, uint32_t hz, const char *ch)
{
    int idx = ch && ch[0] ? atv_plan_find(s->plan, ch) : -1;
    atv_channel_t c;
    if (idx >= 0 && atv_plan_channel(s->plan, idx, &c) && c.picture_hz == hz) {
        s->channel = idx;
        s->fine_hz = 0;
    } else {
        s->channel = -1;
        s->manual_hz = hz;
        s->fine_hz = 0;
    }
}

void atv_rx_tune_preset(int i)
{
    atv_settings_t s;
    atv_rx_get_settings(&s);
    portENTER_CRITICAL(&s_lock);
    const bool ok = i >= 0 && i < s_npre;
    atv_preset_t p;
    if (ok) {
        p = s_pre[i];
    }
    portEXIT_CRITICAL(&s_lock);
    if (!ok) {
        return;
    }
    tune_to_hz(&s, p.picture_hz, p.ch);
    if (p.std < ATV_STD_COUNT) {
        s.std = (atv_std_id_t)p.std;
    }
    atv_rx_apply_settings(&s);
}

void atv_rx_set_channel(int idx)
{
    atv_settings_t s;
    atv_rx_get_settings(&s);
    if (idx < 0 || idx >= atv_plan_count(s.plan)) {
        return;
    }
    s.channel = idx;
    s.fine_hz = 0;
    atv_rx_apply_settings(&s);
}

void atv_rx_set_freq(uint32_t hz)
{
    atv_settings_t s;
    atv_rx_get_settings(&s);
    s.channel = -1;
    s.manual_hz = hz;
    s.fine_hz = 0;
    atv_rx_apply_settings(&s);
}

void atv_rx_fine(int32_t d)
{
    atv_settings_t s;
    atv_rx_get_settings(&s);
    s.fine_hz += d;
    atv_rx_apply_settings(&s);
}

void atv_rx_step(int dir)
{
    atv_settings_t s;
    atv_rx_get_settings(&s);
    const uint32_t cur = atv_rx_picture_hz(&s);
    portENTER_CRITICAL(&s_lock);
    const int n = s_npre;
    int target = -1;
    if (n > 0) {
        int at = preset_find_hz(cur);
        if (at < 0) {
            /* first preset above / below the current frequency */
            at = dir > 0 ? -1 : n;
            for (int i = 0; i < n; i++) {
                if (s_pre[i].picture_hz < cur) {
                    at = dir > 0 ? i : i + 1;
                }
            }
        }
        target = ((at + (dir > 0 ? 1 : -1)) % n + n) % n;
    }
    portEXIT_CRITICAL(&s_lock);
    if (target >= 0) {
        atv_rx_tune_preset(target);
        return;
    }
    const int cnt = atv_plan_count(s.plan);
    int idx = s.channel;
    if (idx < 0) {
        idx = atv_plan_find_hz(s.plan, cur);
    }
    idx = idx < 0 ? 0 : ((idx + (dir > 0 ? 1 : -1)) % cnt + cnt) % cnt;
    atv_rx_set_channel(idx);
}

void atv_rx_name_current(const char *name)
{
    atv_settings_t s;
    atv_rx_get_settings(&s);
    const uint32_t hz = atv_rx_picture_hz(&s);
    atv_channel_t c = {0};
    const bool on_plan = s.channel >= 0 && atv_plan_channel(s.plan, s.channel, &c);
    portENTER_CRITICAL(&s_lock);
    int i = preset_find_hz(hz);
    if (i < 0 && s_npre < ATV_MAX_PRESETS) {
        i = s_npre++;
        memset(&s_pre[i], 0, sizeof(s_pre[i]));
        s_pre[i].picture_hz = hz;
        s_pre[i].std = (uint8_t)s.std;
        if (on_plan && s.fine_hz == 0) {
            snprintf(s_pre[i].ch, sizeof(s_pre[i].ch), "%s", c.name);
        }
    }
    if (i >= 0) {
        s_pre[i].flags |= ATV_PRESET_USER;
        /* ASCII only (UI font) */
        size_t k = 0;
        for (const char *p = name; *p && k < sizeof(s_pre[i].name) - 1; p++) {
            s_pre[i].name[k++] = (*p >= 32 && *p < 127) ? *p : '?';
        }
        s_pre[i].name[k] = 0;
        preset_sort();
    }
    portEXIT_CRITICAL(&s_lock);
    schedule_save(true);
}

void atv_rx_clear_presets(void)
{
    portENTER_CRITICAL(&s_lock);
    s_npre = 0;
    portEXIT_CRITICAL(&s_lock);
    schedule_save(true);
}

/* ------------------------------------------------------------------ tuning */

void atv_rx_get_tuning(uint32_t *center, uint32_t *rate, bool *audio, uint32_t *sound_hz)
{
    atv_settings_t s;
    atv_rx_get_settings(&s);
    const atv_standard_t *sd = atv_standard(s.std);
    const uint32_t pic = (uint32_t)((int64_t)atv_rx_picture_hz(&s) + s_afc_hz);
    const bool aud = s.av == ATV_AV_AUDIO && sd->rf.sound != ATV_SOUND_NONE;
    if (aud) {
        const uint32_t snd = pic + (uint32_t)lroundf(sd->rf.sound_offset_mhz * 1e6f);
        *center = snd - AUDIO_RATE / 4;
        *rate = AUDIO_RATE;
        if (sound_hz) {
            *sound_hz = snd;
        }
    } else {
        *center = (uint32_t)((int64_t)pic - s.lo_offset_hz);
        *rate = sdrp_atv_rate(s.rate); /* standard / verified / manual, under any fallback */
        if (sound_hz) {
            *sound_hz = 0;
        }
    }
    if (audio) {
        *audio = aud;
    }
}

void atv_rx_request_restart(void)
{
    if (s_active) {
        s_need_restart = true;
        notify();
    }
}

float atv_rx_cpu_pct(void)
{
    return s_cpu_total;
}

int atv_rx_deemph(void)
{
    atv_settings_t s;
    atv_rx_get_settings(&s);
    return s.deemph_us;
}

bool atv_rx_sound_is_am(void)
{
    atv_settings_t s;
    atv_rx_get_settings(&s);
    return atv_standard(s.std)->rf.sound == ATV_SOUND_AM;
}

void atv_rx_stream_started(uint32_t center, uint32_t rate)
{
    if (!s_active || rate != s_rate) {
        /* a (re)start already uses the current settings */
        s_need_restart = false;
        s_need_retune = false;
    }
    s_center = center;
    s_rate = rate;
    s_active = true;
    s_need_gain = true;
}

void atv_rx_stream_stopped(void)
{
    s_active = false;
    if (s_scan && s_scan->active) {
        s_scan->active = false;
        msglog_add(MSG_SYS, "ATV scan stopped (receiver stopped)");
    }
}

/* ------------------------------------------------------------------ DSP side */

/* Whether the field that starts now is drawn. FIELD shows only the even
 * field: the odd one is not drawn at all; under the CPU limit every other
 * frame (both of its fields) is skipped. */
static bool render_next_field(void)
{
    const bool want_field = s_render_deint != ATV_DEINT_FIELD || s_next_parity == 0;
    return s_snap_req || (s_render_ok && want_field && (!s_skip_mode || s_frame_tog));
}

/* temporal noise reduction averages with the newest field of the next parity */
static void set_prev_field(void)
{
    const int lp = s_lat[s_next_parity];
    atv_set_prev_field(s_dec, lp >= 0 && s_fb[0] ? s_fb[lp] : NULL);
}

static void field_cb(void *ctx, const atv_field_t *f)
{
    (void)ctx;
    const int64_t now = esp_timer_get_time();
    s_win_fields++;
    if (!f->interlaced || f->parity == 1) {
        s_win_frames++;
        s_frame_tog = !s_frame_tog;
    }
    s_next_parity = f->interlaced ? (f->parity ^ 1) : 0;
    atv_set_render(s_dec, render_next_field());
    if (now - s_win_t0 >= 1000000) {
        const float dt = (float)(now - s_win_t0) / 1e6f;
        s_fps = (float)s_win_frames / dt;
        s_frate = (float)s_win_fields / dt;
        s_win_fields = s_win_frames = 0;
        s_win_t0 = now;
    }
    if (!f->field_buf || s_cur < 0) {
        /* no free buffer last time: try again */
        int b = -1;
        portENTER_CRITICAL(&s_lock);
        for (int i = 0; i < NFB && b < 0; i++) {
            if (i != s_lat[0] && i != s_lat[1] && i != s_hold[0] && i != s_hold[1]) {
                b = i;
            }
        }
        s_cur = b;
        portEXIT_CRITICAL(&s_lock);
        if (b >= 0 && s_fb[0]) {
            atv_set_field_buffer(s_dec, s_fb[b]);
        }
        set_prev_field();
        return;
    }
    if (!f->rendered) {
        /* nothing new in the buffer: publishing it would show an older
         * picture again. The next field is written into the same buffer. */
        set_prev_field();
        return;
    }
    const int p = f->interlaced ? (f->parity & 1) : 0;
    int next = -1;
    portENTER_CRITICAL(&s_lock);
    if (!s_lat_read[p] && s_lat[p] >= 0) {
        s_dropped++;
    }
    s_lat[p] = s_cur;
    s_lat_read[p] = false;
    s_lat_parity = p;
    s_fw = f->w;
    s_fh = f->h;
    s_inter = f->interlaced;
    s_seq++;
    s_pub_ms = (uint32_t)(now / 1000);
    for (int i = 0; i < NFB; i++) {
        if (i != s_lat[0] && i != s_lat[1] && i != s_hold[0] && i != s_hold[1]) {
            next = i;
            break;
        }
    }
    s_cur = next;
    portEXIT_CRITICAL(&s_lock);
    atv_set_field_buffer(s_dec, next >= 0 ? s_fb[next] : NULL);
    set_prev_field();

    /* snapshot: weave the two newest fields once a frame is complete */
    if (s_snap_req && s_snap && (!f->interlaced || p == 1) && s_lat[0] >= 0) {
        const int w = f->w, fh = f->interlaced ? f->h / 2 : f->h;
        for (int r = 0; r < f->h; r++) {
            const int par = f->interlaced ? (r & 1) : 0;
            const uint8_t *src = s_fb[s_lat[par] >= 0 ? s_lat[par] : s_lat[0]] + (size_t)(f->interlaced ? r >> 1 : r) * w;
            memcpy(s_snap + (size_t)r * w, src, (size_t)w);
            (void)fh;
        }
        s_snap_w = f->w;
        s_snap_h = f->h;
        s_snap_req = false;
        const job_t j = JOB_SNAPSHOT;
        xQueueSend(s_jobq, &j, 0);
    }
}

static uint32_t cycles(void)
{
    return (uint32_t)esp_cpu_get_cycle_count();
}

/* One PAL/NTSC frame of composite video, negative AM on a carrier at the
 * configured offset, CU8. Frame-periodic and phase-continuous, so it can be
 * looped. Picture: 8 grey bars (top), checkerboard (bottom). */
static void make_test_frame(uint32_t rate)
{
    atv_settings_t st;
    atv_rx_get_settings(&st);
    const atv_standard_t *sd = atv_standard(st.std);
    const atv_timing_t *t = &sd->t;
    const uint32_t n = (uint32_t)lroundf((float)t->lines * t->line_us * (float)rate / 1e6f);
    free(s_test);
    s_test = heap_caps_malloc((size_t)n * 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_test) {
        return;
    }
    const int cyc = (int)lroundf((float)st.lo_offset_hz * (float)n / (float)rate);
    const float w = 6.2831853f * (float)cyc / (float)n;
    const float half = 0.5f * t->line_us, sa = 1.0f / (1.0f + sd->rf.vs_ratio);
    const int np = t->lines == 525 ? 6 : 5, n2 = 2 * t->lines;
    const int hb[2] = {2 * (t->vsync_line_f1 - 1), 2 * (t->vsync_line_f1 - 1) + t->lines};
    const int rows = t->interlaced ? 2 * t->active_lines : t->active_lines;
    uint32_t rng = 1;
    for (uint32_t k = 0; k < n; k++) {
        const float tu = (float)k * 1e6f / (float)rate;
        const int l0 = (int)(tu / t->line_us);
        const float tau = tu - (float)l0 * t->line_us;
        const int line = l0 + 1, h = tau >= half;
        const float th = tau - (float)h * half;
        const int hp = 2 * l0 + h;
        int kind = 0;
        for (int f = 0; f < 2 && t->interlaced; f++) {
            int d = ((hp - hb[f]) % n2 + n2) % n2;
            if (d >= n2 - np) {
                d -= n2;
            }
            kind = (d >= -np && d < 0) || (d >= np && d < 2 * np) ? 1 : (d >= 0 && d < np) ? 2 : kind;
        }
        bool sync;
        if (kind == 1) {
            sync = th < t->eq_us;
        } else if (kind == 2) {
            sync = th < t->broad_us;
        } else {
            sync = h == 0 && tau < t->hsync_us;
        }
        float v = 0.0f;
        int row = -1;
        if (kind == 0 && line >= t->first_active_f1 && line < t->first_active_f1 + t->active_lines) {
            row = t->interlaced ? 2 * (line - t->first_active_f1) : line - t->first_active_f1;
        } else if (kind == 0 && t->interlaced && line >= t->first_active_f2 &&
                   line < t->first_active_f2 + t->active_lines) {
            row = 2 * (line - t->first_active_f2) + 1;
        }
        const float x = (tau - t->active_start_us) / t->active_us;
        if (row >= 0 && x >= 0.0f && x < 1.0f) {
            if (row < rows * 6 / 10) {
                v = 1.0f - (float)(int)(x * 8.0f) / 7.0f;
            } else {
                v = (((int)(x * 8.0f) + (row - rows * 6 / 10) * 6 / rows) & 1) ? 0.9f : 0.1f;
            }
        }
        const float c = sync ? -sa : (1.0f - sa) * v;
        const float a = 1.0f - (c + sa) * (1.0f - sd->rf.white_level);
        rng = rng * 1664525u + 1013904223u;
        const float nz = (float)((int)(rng >> 29) - 4) * 0.5f;
        const float ph = w * (float)k;
        int vi = (int)lroundf(127.5f + 70.0f * a * cosf(ph) + nz), vq = (int)lroundf(127.5f + 70.0f * a * sinf(ph) - nz);
        s_test[2 * k] = (uint8_t)(vi < 0 ? 0 : vi > 255 ? 255 : vi);
        s_test[2 * k + 1] = (uint8_t)(vq < 0 ? 0 : vq > 255 ? 255 : vq);
    }
    s_test_len = n * 2;
    s_test_pos = 0;
    s_test_rate = rate;
    ESP_LOGI(TAG, "self-test frame: %u samples at %u S/s", (unsigned)n, (unsigned)rate);
}

static void build_config(atv_config_t *c, uint32_t rate);

/* the same magnitude loop, placed in IRAM and in cached (PSRAM/flash) code */
#define BENCH_LOOP                                                                   \
    uint32_t acc = 0;                                                                \
    for (int j = 0; j < n; j++) {                                                    \
        const uint32_t m2 = (uint32_t)(sq[iq[2 * j]] + sq[iq[2 * j + 1]]);          \
        const uint32_t v = m2 < 1024u ? isq[m2] : (uint32_t)isq[m2 >> 6] << 3;      \
        ring[j & 1023] = (uint16_t)v;                                                \
        acc += v;                                                                    \
    }                                                                                \
    return acc;
static IRAM_ATTR __attribute__((noinline)) uint32_t bench_loop_iram(const uint8_t *iq, int n, const int32_t *sq,
                                                                     const uint16_t *isq, uint16_t *ring)
{
    BENCH_LOOP
}
static __attribute__((noinline)) uint32_t bench_loop_xip(const uint8_t *iq, int n, const int32_t *sq,
                                                          const uint16_t *isq, uint16_t *ring)
{
    BENCH_LOOP
}

static void bench_field_cb(void *ctx, const atv_field_t *f)
{
    (void)ctx;
    (void)f;
}

void atv_rx_bench(void)
{
    const uint32_t rate = 2400000;
    atv_cycle_counter = cycles;
    /* calibration */
    int64_t t0 = esp_timer_get_time();
    uint32_t c0 = cycles();
    vTaskDelay(pdMS_TO_TICKS(100));
    const double mhz = (double)(cycles() - c0) / (double)(esp_timer_get_time() - t0);
    printf("bench on core %d: cycle counter %.1f MHz\n", xPortGetCoreID(), mhz);

    /* plain integer loop on an internal table */
    static uint16_t tab[256];
    for (int i = 0; i < 256; i++) {
        tab[i] = (uint16_t)(i * 7);
    }
    volatile uint32_t sink = 0;
    uint32_t acc = 0;
    portDISABLE_INTERRUPTS();
    c0 = cycles();
    for (uint32_t i = 0; i < 200000; i++) {
        acc += tab[(i * 13u) & 255u];
    }
    uint32_t c1 = cycles();
    portENABLE_INTERRUPTS();
    sink = acc;
    printf("  integer table loop: %.2f cycles/iteration\n", (double)(c1 - c0) / 200000.0);

    /* code placement: identical loops */
    {
        int32_t *sq = dsp_alloc_fast(256 * 4);
        uint16_t *isq = dsp_alloc_fast(1024 * 2);
        uint16_t *rg = dsp_alloc_fast(1024 * 2);
        uint8_t *in = heap_caps_malloc(16384, MALLOC_CAP_SPIRAM); /* like the IQ blocks */
        printf("  heap INTERNAL addresses: %p %p %p %p, static tab %p, stack %p\n", (void *)sq, (void *)isq,
               (void *)rg, (void *)in, (void *)tab, (void *)&acc);
        void *d1 = heap_caps_malloc(1024, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
        void *d2 = heap_caps_malloc(1024, MALLOC_CAP_SPIRAM);
        printf("  INTERNAL|DMA %p, SPIRAM %p\n", d1, d2);
        free(d1);
        free(d2);
        if (sq && isq && rg && in) {
            for (int i = 0; i < 256; i++) {
                sq[i] = (2 * i - 255) * (2 * i - 255);
            }
            for (int i = 0; i < 1024; i++) {
                isq[i] = (uint16_t)i;
            }
            for (int i = 0; i < 16384; i++) {
                in[i] = (uint8_t)(128 + (i * 37) % 90);
            }
            for (int pass = 0; pass < 2; pass++) {
                portDISABLE_INTERRUPTS();
                c0 = cycles();
                sink += bench_loop_iram(in, 8192, sq, isq, rg);
                c1 = cycles();
                const uint32_t ci = c1 - c0;
                c0 = cycles();
                sink += bench_loop_xip(in, 8192, sq, isq, rg);
                c1 = cycles();
                portENABLE_INTERRUPTS();
                printf("  magnitude loop: IRAM %.1f, cached code %.1f cycles/sample\n", ci / 8192.0, (c1 - c0) / 8192.0);
            }
        }
        free(sq);
        free(isq);
        free(rg);
        free(in);
    }

    /* decoder on the self-test frame */
    const bool had = s_test != NULL;
    if (!s_test || s_test_rate != rate) {
        make_test_frame(rate);
    }
    if (!s_test) {
        printf("  no memory for the test frame\n");
        return;
    }
    atv_config_t c;
    build_config(&c, rate);
    atv_t *d = atv_create(&c, bench_field_cb, NULL);
    uint8_t *in_int = heap_caps_malloc(16384, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT); /* like the IQ blocks */
    if (!d || !in_int) {
        printf("  no memory for the bench decoder\n");
        atv_destroy(d);
        free(in_int);
        return;
    }
    uint64_t cyc = 0;
    uint32_t done = 0;
    /* warm up: one frame (locks), then measure four frames block by block */
    for (uint32_t o = 0; o + 16384 <= s_test_len; o += 16384) {
        atv_process(d, s_test + o, 16384);
    }
    atv_stats_t st;
    atv_get_stats(d, &st);
    const uint64_t lines0 = st.cyc_lines;
    extern uint64_t atv_prof_p1, atv_prof_p2, atv_prof_ticks, atv_prof_pulses;
    atv_prof_p1 = atv_prof_p2 = atv_prof_ticks = atv_prof_pulses = 0;
    for (int rep = 0; rep < 4; rep++) {
        for (uint32_t o = 0; o + 16384 <= s_test_len; o += 16384) {
            memcpy(in_int, s_test + o, 16384);
            portDISABLE_INTERRUPTS();
            c0 = cycles();
            atv_process(d, in_int, 16384);
            c1 = cycles();
            portENABLE_INTERRUPTS();
            cyc += c1 - c0;
            done += 8192;
        }
    }
    atv_get_stats(d, &st);
    extern uint64_t atv_prof_p1, atv_prof_p2, atv_prof_ticks, atv_prof_pulses;
    printf("  pass1 %.1f pass2 %.1f cycles/sample (incl. callbacks); ticks %llu pulses %llu over %u samples\n",
           (double)atv_prof_p1 / done, (double)atv_prof_p2 / done, (unsigned long long)atv_prof_ticks,
           (unsigned long long)atv_prof_pulses, (unsigned)done);
    const double cps = (double)cyc / done;
    printf("  decoder (H %s V %s, %d px/line): %.1f cycles/sample = %.0f%% of a core at 2.4 MS/s; lines %.0f%% of that\n",
           st.h_lock ? "lock" : "-", st.v_lock ? "lock" : "-", st.out_w, cps, cps * rate / (mhz * 1e6) * 100.0,
           (double)(st.cyc_lines - lines0) / (double)cyc * 100.0);
    atv_set_render(d, false);
    cyc = 0;
    done = 0;
    for (uint32_t o = 0; o + 16384 <= s_test_len; o += 16384) {
        memcpy(in_int, s_test + o, 16384);
        portDISABLE_INTERRUPTS();
        c0 = cycles();
        atv_process(d, in_int, 16384);
        c1 = cycles();
        portENABLE_INTERRUPTS();
        cyc += c1 - c0;
        done += 8192;
    }
    printf("  without rendering: %.1f cycles/sample = %.0f%%\n", (double)cyc / done,
           (double)cyc / done * rate / (mhz * 1e6) * 100.0);
    for (int pass = 0; pass < 2; pass++) {
        atv_set_notch(d, pass == 1, 100000.0f);
        extern uint64_t atv_prof_p1;
        atv_prof_p1 = 0;
        cyc = 0;
        done = 0;
        for (uint32_t o = 0; o + 16384 <= s_test_len; o += 16384) {
            memcpy(in_int, s_test + o, 16384);
            portDISABLE_INTERRUPTS();
            c0 = cycles();
            atv_process(d, in_int, 16384);
            c1 = cycles();
            portENABLE_INTERRUPTS();
            cyc += c1 - c0;
            done += 8192;
        }
        printf("  notch %s: %.1f cycles/sample total, pass1 %.1f\n", pass ? "on " : "off", (double)cyc / done,
               (double)atv_prof_p1 / done);
    }
    atv_destroy(d);
    free(in_int);
    if (!had && !s_selftest) {
        free(s_test);
        s_test = NULL;
    }
    (void)sink;
}

void atv_rx_set_selftest(bool on)
{
    s_selftest = on;
    s_reset_req = true;
    msglog_add(MSG_SYS, "ATV self-test %s", on ? "on: generated PAL picture replaces the antenna signal" : "off");
}

void atv_rx_set_bench_load(bool on)
{
    if (on == s_bench_load) {
        return;
    }
    s_bench_load = on;
    s_reset_req = true;
    for (int i = 0; i < ATV_NOTCH_MAX; i++) {
        if (on) {
            /* one canceller inside the picture band: the second one only runs
             * with CPU to spare, so it is not part of the guaranteed load */
            s_notch_req_hz[i] = 500000.0f;
            s_notch_req[i] = i == 0 ? 1 : 2;
        } else {
            s_notch_req_hz[i] = s_notch_hz[i];
            s_notch_req[i] = s_notch_active[i] ? 1 : 2;
        }
    }
}

static void decode(const uint8_t *iq, size_t bytes)
{
    const uint32_t c0 = cycles();
    if ((s_selftest || s_bench_load) && s_test) {
        size_t left = bytes & ~(size_t)1;
        while (left) {
            size_t n = s_test_len - s_test_pos;
            n = n < left ? n : left;
            atv_process(s_dec, s_test + s_test_pos, n);
            s_test_pos = (s_test_pos + (uint32_t)n) % s_test_len;
            left -= n;
        }
    } else {
        atv_process(s_dec, iq, bytes);
    }
    s_cyc_proc += cycles() - c0;
    s_prof_samples += (uint32_t)(bytes / 2);
}

static void build_config(atv_config_t *c, uint32_t rate)
{
    atv_settings_t s;
    atv_rx_get_settings(&s);
    atv_config_default(c);
    c->sample_rate = rate;
    c->std = s.std;
    c->carrier_offset_hz = s.lo_offset_hz;
    c->demod = s.demod;
    c->polarity = s.polarity;
    c->noise_reduction = s.nr;
    c->sharpness = s_sharp;
    c->sync_level_pct = s.sync_level;
    c->sync_auto = s.sync_auto;
    c->pll = s.pll;
    c->h_offset_us = s.h_align_us;
    c->v_offset_lines = s.v_align;
    c->out_width = s.width;
    c->dc_block = s.lo_offset_hz > 20000 || s.lo_offset_hz < -20000;
}

void atv_rx_process(const uint8_t *iq, size_t bytes, uint32_t center, uint32_t rate, bool gap)
{
    if (!s_fb[0]) {
        bool ok = true;
        for (int i = 0; i < NFB; i++) {
            s_fb[i] = heap_caps_calloc(1, FIELD_MAX, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
            ok = ok && s_fb[i];
        }
        s_snap = heap_caps_malloc(FRAME_MAX, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!ok || !s_snap) {
            msglog_add(MSG_SYS, "ATV: out of memory (frame buffers)");
            for (int i = 0; i < NFB; i++) {
                free(s_fb[i]);
                s_fb[i] = NULL;
            }
            free(s_snap);
            s_snap = NULL;
            return;
        }
    }
    if (!s_dec || s_cfg_dirty || rate != s_dec_rate) {
        s_cfg_dirty = false;
        atv_cycle_counter = cycles;
        s_prof_lines0 = s_prof_fields0 = 0;
        s_prof_pulses0 = 0;
        if (s_selftest) {
            free(s_test);
            s_test = NULL; /* settings (standard / offset) may have changed */
        }
        atv_config_t c;
        build_config(&c, rate);
        if (!s_dec) {
            s_dec = atv_create(&c, field_cb, NULL);
            ESP_LOGI(TAG, "decoder created (%s), free psram %u", s_dec ? "ok" : "FAILED",
                     (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
        } else if (!atv_configure(s_dec, &c)) {
            atv_destroy(s_dec);
            s_dec = NULL;
        }
        if (!s_dec) {
            msglog_add(MSG_SYS, "ATV: decoder allocation failed");
            return;
        }
        /* new geometry: start the field buffers over */
        portENTER_CRITICAL(&s_lock);
        s_lat[0] = s_lat[1] = -1;
        s_cur = -1;
        for (int i = 0; i < NFB && s_cur < 0; i++) {
            if (i != s_hold[0] && i != s_hold[1]) {
                s_cur = i;
            }
        }
        portEXIT_CRITICAL(&s_lock);
        atv_set_field_buffer(s_dec, s_cur >= 0 ? s_fb[s_cur] : NULL);
        for (int i = 0; i < ATV_NOTCH_MAX; i++) {
            if (s_bench_load) {
                atv_set_notch_slot(s_dec, i, i == 0, 500000.0f); /* every benchmark rate */
            } else if (s_notch_active[i]) {
                atv_set_notch_slot(s_dec, i, true, s_notch_hz[i]);
            }
        }
        s_dec_rate = rate;
        s_last_center = center;
    }
    /* An AFC step (a few kHz) keeps the lock: the line flywheel bridges the
     * retune, and the interferer stays where it is in RF, so the canceller
     * just moves with the tuner. Resetting on every step made the picture
     * jump, and the canceller's on/off alternation biased the carrier
     * measurement so that the AFC kept stepping back and forth. */
    const int64_t dc = (int64_t)center - (int64_t)s_last_center;
    const bool moved = center != s_last_center;
    const bool jump = moved && (dc > 200000 || dc < -200000);
    if (moved && !s_bench_load) {
        for (int i = 0; i < ATV_NOTCH_MAX; i++) {
            if (!jump && s_notch_active[i]) {
                s_notch_hz[i] -= (float)dc;
                atv_set_notch_slot(s_dec, i, true, s_notch_hz[i]);
            } else if (jump) {
                atv_set_notch_slot(s_dec, i, false, 0.0f); /* new channel: detect again */
                s_notch_active[i] = false;
                s_notch_miss[i] = 0;
            }
        }
        if (jump) {
            s_ncand = 0;
        }
    }
    /* a short gap (dropped block) is bridged by the line flywheel; a full
     * reset would throw away a good lock */
    atv_stats_t pre;
    atv_get_stats(s_dec, &pre);
    s_last_center = center;
    if (jump || (gap && !pre.h_lock) || s_reset_req) {
        s_reset_req = false;
        atv_reset(s_dec);
    }
    for (int i = 0; i < ATV_NOTCH_MAX; i++) {
        if (s_notch_req[i]) {
            atv_set_notch_slot(s_dec, i, s_notch_req[i] == 1, s_notch_req_hz[i]);
            s_notch_req[i] = 0;
        }
    }
    const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
    if (s_cpu_total > 88.0f && !s_bench_load) {
        s_skip_mode = true;
    } else if (s_cpu_total < 70.0f || s_bench_load) {
        s_skip_mode = false; /* the benchmark measures every frame drawn */
    }
    /* the decision itself is made per field (field_cb) */
    atv_settings_t cur;
    atv_rx_get_settings(&cur);
    s_render_deint = cur.deint;
    s_render_ok = now_ms - s_view_ms < 500 && pre.h_lock;
    if (s_cap_state == 1 && s_cap) {
        const uint32_t room = s_cap_size - s_cap_len;
        const uint32_t n = bytes < room ? (uint32_t)bytes : room;
        memcpy(s_cap + s_cap_len, iq, n);
        s_cap_len += n;
        if (s_cap_len >= s_cap_size) {
            s_cap_rate = rate;
            s_cap_center = center;
            s_cap_state = 2;
            if (s_cap_to_sd) {
                const job_t j = JOB_CAPTURE;
                xQueueSend(s_jobq, &j, 0);
            }
        }
    }
    if ((s_selftest || s_bench_load) && (!s_test || s_test_rate != rate)) {
        make_test_frame(rate);
    }
    decode(iq, bytes);
    atv_stats_t st;
    atv_get_stats(s_dec, &st);
    /* CPU use per second of signal, refreshed every second */
    const int64_t now = esp_timer_get_time();
    if (now - s_prof_t0 >= 1000000 && s_prof_samples > s_prof_samples0) {
        const float secs = (float)(s_prof_samples - s_prof_samples0) / (float)rate;
        const float cps = 400e6f * secs;
        s_cpu_total = (float)(s_cyc_proc - s_prof_cyc0) / cps * 100.0f;
        s_cpu_lines = (float)(st.cyc_lines - s_prof_lines0) / cps * 100.0f;
        s_cpu_fields = (float)(st.cyc_fields - s_prof_fields0) / cps * 100.0f;
        s_pulse_rate = (float)(st.pulses_handled - s_prof_pulses0) / secs;
        s_prof_cyc0 = s_cyc_proc;
        s_prof_lines0 = st.cyc_lines;
        s_prof_fields0 = st.cyc_fields;
        s_prof_pulses0 = st.pulses_handled;
        s_prof_samples0 = s_prof_samples;
        s_prof_t0 = now;
    }
    portENTER_CRITICAL(&s_lock);
    s_stats = st;
    s_stats_valid = true;
    portEXIT_CRITICAL(&s_lock);
}

/* Free the decoder when another app takes the tuner (DSP task). */
void atv_rx_release(void)
{
    if (s_dec) {
        atv_destroy(s_dec);
        s_dec = NULL;
    }
    portENTER_CRITICAL(&s_lock);
    s_stats_valid = false;
    portEXIT_CRITICAL(&s_lock);
}

bool atv_rx_frame_acquire(uint32_t last_seq, atv_frame_t *f)
{
    bool ok = false;
    portENTER_CRITICAL(&s_lock);
    const int p = s_lat_parity;
    if (s_lat[p] >= 0 && s_seq != last_seq) {
        const int other = s_inter ? s_lat[p ^ 1] : -1;
        s_hold[0] = s_lat[p];
        s_hold[1] = other;
        s_lat_read[0] = s_lat_read[1] = true;
        f->fld[p] = s_fb[s_lat[p]];
        f->fld[p ^ 1] = other >= 0 ? s_fb[other] : (s_inter ? s_fb[s_lat[p]] : NULL);
        f->w = s_fw;
        f->h = s_fh;
        f->parity = p;
        f->interlaced = s_inter;
        f->seq = s_seq;
        f->t_ms = s_pub_ms;
        ok = true;
    }
    portEXIT_CRITICAL(&s_lock);
    return ok;
}

void atv_rx_viewing(void)
{
    s_view_ms = (uint32_t)(esp_timer_get_time() / 1000);
}

void atv_rx_frame_release(void)
{
    portENTER_CRITICAL(&s_lock);
    s_hold[0] = s_hold[1] = -1;
    portEXIT_CRITICAL(&s_lock);
}

/* ------------------------------------------------------------------ scan */

void atv_rx_scan(atv_scan_band_t band, uint32_t from, uint32_t to, uint32_t step)
{
    if (!s_scan || s_scan->active) {
        return;
    }
    atv_settings_t s;
    atv_rx_get_settings(&s);
    scan_t *sc = s_scan;
    sc->total = 0;
    if (band == ATV_SCAN_RANGE) {
        if (step < 250000) {
            step = 1000000;
        }
        for (uint32_t f = from; f <= to && sc->total < SCAN_MAX; f += step) {
            sc->freq[sc->total] = f;
            sc->ch[sc->total][0] = 0;
            sc->total++;
        }
    } else {
        const int n = atv_plan_count(s.plan);
        for (int i = 0; i < n && sc->total < SCAN_MAX; i++) {
            atv_channel_t c;
            atv_plan_channel(s.plan, i, &c);
            const bool want = band == ATV_SCAN_ALL || (band == ATV_SCAN_VHF1 && c.band == ATV_BAND_I) ||
                              (band == ATV_SCAN_VHF3 && c.band == ATV_BAND_III) ||
                              (band == ATV_SCAN_VHF && c.band != ATV_BAND_UHF) ||
                              (band == ATV_SCAN_UHF && c.band == ATV_BAND_UHF);
            if (want) {
                sc->freq[sc->total] = c.picture_hz;
                snprintf(sc->ch[sc->total], sizeof(sc->ch[0]), "%s", c.name);
                sc->total++;
            }
        }
    }
    if (sc->total == 0) {
        return;
    }
    sc->band = band;
    sc->pos = -1;
    sc->phase = 0;
    sc->nres = 0;
    sc->aborted = false;
    sc->prev_picture = atv_rx_picture_hz(&s);
    sc->prev_channel = s.channel;
    s_need_gain = true;
    sc->active = true;
    msglog_add(MSG_SYS, "ATV scan (%s, %s): %d frequencies", atv_scan_band_name(band), atv_plan_name(s.plan),
               sc->total);
    notify();
}

void atv_rx_scan_cancel(void)
{
    if (s_scan && s_scan->active) {
        s_scan->aborted = true;
        notify();
    }
}

static void scan_finish(atv_action_t *act)
{
    scan_t *sc = s_scan;
    sc->active = false;
    atv_settings_t s;
    atv_rx_get_settings(&s);
    portENTER_CRITICAL(&s_lock);
    for (int i = 0; i < sc->nres; i++) {
        const int k = preset_find_hz(sc->res[i].picture_hz);
        if (k >= 0) {
            /* keep the user's name, refresh the measurement */
            s_pre[k].score = sc->res[i].score;
            s_pre[k].level_db = sc->res[i].level_db;
            s_pre[k].flags |= ATV_PRESET_FOUND;
        } else if (s_npre < ATV_MAX_PRESETS) {
            s_pre[s_npre++] = sc->res[i];
        }
    }
    preset_sort();
    portEXIT_CRITICAL(&s_lock);
    msglog_add(MSG_SYS, "ATV scan %s: %d TV signal(s) found", sc->aborted ? "stopped" : "done", sc->nres);
    if (sc->nres > 0 && !sc->aborted) {
        int best = 0;
        for (int i = 1; i < sc->nres; i++) {
            if (sc->res[i].score > sc->res[best].score) {
                best = i;
            }
        }
        tune_to_hz(&s, sc->res[best].picture_hz, sc->res[best].ch);
    } else if (sc->prev_channel >= 0) {
        s.channel = sc->prev_channel;
    } else {
        s.channel = -1;
        s.manual_hz = sc->prev_picture;
    }
    portENTER_CRITICAL(&s_lock);
    s_set = s;
    portEXIT_CRITICAL(&s_lock);
    s_afc_hz = 0;
    s_afc_prev_err = 0.0f;
    uint32_t c, r;
    bool aud;
    atv_rx_get_tuning(&c, &r, &aud, NULL);
    act->retune = true;
    act->center_hz = c;
    s_need_gain = true;
    schedule_save(true);
}

static void scan_tick(uint32_t now, atv_action_t *act)
{
    scan_t *sc = s_scan;
    atv_settings_t s;
    atv_rx_get_settings(&s);
    if (sc->aborted) {
        scan_finish(act);
        return;
    }
    if (sc->phase == 0) {
        if (++sc->pos >= sc->total) {
            scan_finish(act);
            return;
        }
        act->retune = true;
        act->center_hz = (uint32_t)((int64_t)sc->freq[sc->pos] - s.lo_offset_hz);
        sc->phase = 1;
        sc->t_due = now + SCAN_SETTLE_MS;
        return;
    }
    if ((int32_t)(now - sc->t_due) < 0 && !(sc->phase == 2 && (int32_t)(now - sc->t_early) >= 0)) {
        return;
    }
    if (sc->phase == 1) {
        s_reset_req = true;
        sc->phase = 2;
        sc->t_due = now + SCAN_DWELL_MS;
        sc->t_early = now + SCAN_EARLY_MS;
        return;
    }
    atv_stats_t st;
    portENTER_CRITICAL(&s_lock);
    st = s_stats;
    portEXIT_CRITICAL(&s_lock);
    const bool timeout = (int32_t)(now - sc->t_due) >= 0;
    if (!timeout && (st.h_lock || st.h_match >= 0.3f)) {
        return; /* looks promising: use the full dwell */
    }
    const int conf = atv_confidence(&st);
    if (conf >= SCAN_MIN_CONF && st.h_lock && sc->nres < ATV_MAX_PRESETS) {
        atv_preset_t *p = &sc->res[sc->nres++];
        memset(p, 0, sizeof(*p));
        uint32_t hz = sc->freq[sc->pos];
        if (sc->band == ATV_SCAN_RANGE && st.carrier_valid) {
            /* off-plan: report the measured carrier, 10 kHz grid */
            const int64_t m = (int64_t)hz + (int64_t)lroundf(st.carrier_hz) - s.lo_offset_hz;
            hz = (uint32_t)((m + 5000) / 10000 * 10000);
            /* the next steps would find the same carrier again */
            if (sc->nres > 1 && llabs((int64_t)sc->res[sc->nres - 2].picture_hz - hz) < 1000000) {
                if (sc->res[sc->nres - 2].score >= conf) {
                    sc->nres--;
                    sc->phase = 0;
                    return;
                }
                sc->res[sc->nres - 2] = *p;
                sc->nres--;
                p = &sc->res[sc->nres - 1];
            }
        }
        p->picture_hz = hz;
        snprintf(p->ch, sizeof(p->ch), "%s", sc->ch[sc->pos]);
        p->std = (uint8_t)s.std;
        p->score = (int8_t)conf;
        p->level_db = (int8_t)lroundf(st.tip_dbfs < -99 ? -99 : st.tip_dbfs);
        p->flags = ATV_PRESET_FOUND;
        msglog_add(MSG_SYS, "ATV %s %.2f MHz: TV signal, %s, confidence %d, %.0f dBFS, SNR %.0f dB",
                   p->ch[0] ? p->ch : "-", hz / 1e6, st.v_lock ? "V-lock" : "no V-lock", conf, st.tip_dbfs,
                   st.snr_db);
    }
    sc->phase = 0;
}

/* ------------------------------------------------------------------ control */

static int nearest_gain(const int *g, int n, int tenth)
{
    int best = 0;
    for (int i = 1; i < n; i++) {
        if (abs(g[i] - tenth) < abs(g[best] - tenth)) {
            best = i;
        }
    }
    return best;
}

void atv_rx_control_tick(uint32_t now, const int *gains, int ngains, atv_action_t *act)
{
    memset(act, 0, sizeof(*act));
    atv_settings_t s;
    atv_rx_get_settings(&s);
    const bool scanning = s_scan && s_scan->active;

    if (s_need_restart) {
        s_need_restart = false;
        s_need_retune = false;
        act->restart = true;
        return;
    }
    if (scanning) {
        if (s_need_gain && ngains > 0) {
            s_need_gain = false;
            act->gain = true;
            act->gain_tenth_db = s.gain_auto ? gains[ngains * 3 / 4] : s.gain_tenth_db;
            s_applied_gain = act->gain_tenth_db;
        }
        s_need_retune = false;
        scan_tick(now, act);
        return;
    }
    if (s_need_retune) {
        s_need_retune = false;
        bool aud;
        atv_rx_get_tuning(&act->center_hz, &(uint32_t){0}, &aud, NULL);
        act->retune = true;
    }

    atv_stats_t st;
    bool valid;
    portENTER_CRITICAL(&s_lock);
    st = s_stats;
    valid = s_stats_valid;
    portEXIT_CRITICAL(&s_lock);

    /* gain */
    if (ngains > 0) {
        if (s.av == ATV_AV_AUDIO && s.gain_auto) {
            if (s_need_gain) {
                act->gain = true;
                act->gain_hw_auto = true;
            }
        } else if (!s.gain_auto) {
            if (s_need_gain) {
                act->gain = true;
                act->gain_tenth_db = s.gain_tenth_db;
            }
        } else {
            if (s_gain_idx < 0 || s_gain_idx >= ngains) {
                s_gain_idx = nearest_gain(gains, ngains, 400);
                act->gain = true;
            } else if (valid && now - s_last_agc_ms >= 300) {
                s_last_agc_ms = now;
                /* sync tip = carrier peak: keep it at -3..-12 dBFS */
                if (st.tip_dbfs > -2.5f && s_gain_idx > 0) {
                    s_gain_idx--;
                    act->gain = true;
                } else if (st.tip_dbfs < -12.0f && s_gain_idx < ngains - 1) {
                    s_gain_idx++;
                    act->gain = true;
                }
            }
            if (s_need_gain) {
                act->gain = true;
            }
            act->gain_tenth_db = gains[s_gain_idx];
        }
        s_need_gain = false;
        if (act->gain) {
            s_applied_gain = act->gain_hw_auto ? 0 : act->gain_tenth_db;
        }
    }

    /* AFC: keep the picture carrier where the decoder expects it */
    if (s.afc && s.av == ATV_AV_VIDEO && valid && st.h_lock && st.v_lock && st.carrier_valid && !act->retune &&
        (int32_t)(now - s_last_afc_ms) >= 1000) {
        s_last_afc_ms = now;
        const float err = st.carrier_hz - (float)s.lo_offset_hz;
        /* two measurements a second apart must agree: one field's carrier
         * estimate can be off by ~10 kHz (strong in-band interference,
         * canceller re-converging after a step) and the AFC used to step
         * back and forth on them */
        const bool agree = s_afc_prev_err != 0.0f && fabsf(err - s_afc_prev_err) < 3000.0f;
        s_afc_prev_err = fabsf(err) > 8000.0f ? err : 0.0f;
        if (fabsf(err) > 8000.0f && agree) {
            s_afc_prev_err = 0.0f;
            s_last_afc_ms = now + 1500; /* let the retune settle before measuring again */
            /* transmitter + dongle offsets are tens of kHz: more is a false measurement */
            int32_t a = s_afc_hz + (int32_t)lroundf(err);
            a = a < -100000 ? -100000 : a > 100000 ? 100000 : a;
            s_afc_hz = a;
            atv_rx_get_tuning(&act->center_hz, &(uint32_t){0}, NULL, NULL);
            act->retune = true;
        }
    }

    /* interference: up to ATV_NOTCH_MAX steady tones well above their
     * surroundings, away from the picture carrier and its line-rate
     * sidebands, and from the DC spike. One canceller slot per tone. */
    if (s_spec && s.av == ATV_AV_VIDEO && now - s_last_notch_ms >= 1000) {
        s_last_notch_ms = now;
        uint32_t c, r;
        if (!s_notch_auto) {
            for (int i = 0; i < ATV_NOTCH_MAX; i++) {
                if (s_notch_active[i]) {
                    s_notch_active[i] = false;
                    s_notch_req[i] = 2;
                }
            }
            s_ncand = 0;
        } else if (radio_get_spectrum(s_spec, &c, &r, &s_spec_seq) && r > 0 && c == s_center && r == s_rate) {
            const int N = DSP_FFT_SIZE;
            const float bin = (float)r / (float)N;
            float pc = -200.0f;
            for (int k = 0; k < N; k++) {
                const float f = (float)(k - N / 2) * bin;
                if (fabsf(f - (float)s.lo_offset_hz) < 10000.0f && s_spec[k] > pc) {
                    pc = s_spec[k];
                }
            }
            /* the most prominent peaks, at least 20 kHz apart */
            float bp[ATV_NOTCH_MAX] = {0};
            int bk[ATV_NOTCH_MAX];
            for (int i = 0; i < ATV_NOTCH_MAX; i++) {
                bk[i] = -1;
            }
            const int apart = (int)(20000.0f / bin) + 1;
            for (int k = 24; k < N - 24; k++) {
                const float f = (float)(k - N / 2) * bin;
                /* not the picture carrier and its line-rate sidebands, not the
                 * DC spike at the tuner centre (+-1 bin), not the band edges.
                 * A real interferer may sit close to the centre: on ch48 a
                 * tone at 687.601 MHz stayed put over four tuner settings,
                 * once only 20 kHz from the centre after an AFC step. */
                if (fabsf(f - (float)s.lo_offset_hz) < 60000.0f || fabsf(f) < 3500.0f || fabsf(f) > 0.42f * (float)r) {
                    continue;
                }
                if (s_spec[k] < s_spec[k - 1] || s_spec[k] < s_spec[k + 1]) {
                    continue;
                }
                float bg = 0.0f;
                for (int d = 8; d <= 20; d++) {
                    bg += s_spec[k - d] + s_spec[k + d];
                }
                bg /= 26.0f;
                const float prom = s_spec[k] - bg;
                if (prom < 20.0f || s_spec[k] <= pc - 30.0f) {
                    continue;
                }
                /* insert into the short list: replace a close neighbour or the weakest */
                int slot = -1;
                for (int i = 0; i < ATV_NOTCH_MAX; i++) {
                    if (bk[i] >= 0 && abs(k - bk[i]) < apart) {
                        slot = prom > bp[i] ? i : -2;
                        break;
                    }
                }
                if (slot == -1) {
                    int w = 0;
                    for (int i = 1; i < ATV_NOTCH_MAX; i++) {
                        if (bk[i] < 0 || (bk[w] >= 0 && bp[i] < bp[w])) {
                            w = i;
                        }
                    }
                    if (bk[w] < 0 || prom > bp[w]) {
                        slot = w;
                    }
                }
                if (slot >= 0) {
                    bp[slot] = prom;
                    bk[slot] = k;
                }
            }
            /* found tones, strongest (vs. the picture carrier) first */
            float found[ATV_NOTCH_MAX], fprom[ATV_NOTCH_MAX], flvl[ATV_NOTCH_MAX];
            int nf = 0;
            for (int i = 0; i < ATV_NOTCH_MAX; i++) {
                if (bk[i] < 0) {
                    continue;
                }
                const int k = bk[i];
                const float a0 = s_spec[k - 1], b0 = s_spec[k], c0 = s_spec[k + 1];
                const float den = a0 - 2.0f * b0 + c0;
                const float dl = den < -1e-3f ? 0.5f * (a0 - c0) / den : 0.0f;
                int at = nf++;
                while (at > 0 && flvl[at - 1] < s_spec[k] - pc) {
                    found[at] = found[at - 1];
                    fprom[at] = fprom[at - 1];
                    flvl[at] = flvl[at - 1];
                    at--;
                }
                found[at] = ((float)(k - N / 2) + dl) * bin;
                fprom[at] = bp[i];
                flvl[at] = s_spec[k] - pc;
            }
            const float tr_hz[2] = {st.notch_hz, st.notch2_hz}, tr_db[2] = {st.notch_db, st.notch2_db};
            bool seen[ATV_NOTCH_MAX] = {false};
            int nact = 0;
            for (int i = 0; i < ATV_NOTCH_MAX; i++) {
                nact += s_notch_active[i];
                /* the canceller's own estimate says the tone is still there
                 * (also when it sits too close to the centre for the spectrum) */
                if (s_notch_active[i] && valid && i < 2 && tr_db[i] > -32.0f &&
                    fabsf(tr_hz[i] - s_notch_hz[i]) < 15000.0f) {
                    seen[i] = true;
                }
            }
            /* a second canceller costs CPU: only with room to spare */
            const bool room = s_cpu_total < 72.0f && (int32_t)(now - s_notch2_hold_ms) >= 0;
            const int allowed = room || nact >= 2 ? ATV_NOTCH_MAX : 1;
            for (int u = 0; u < nf; u++) {
                const float f = found[u];
                int m = -1;
                for (int i = 0; i < ATV_NOTCH_MAX; i++) {
                    if (s_notch_active[i] && fabsf(f - s_notch_hz[i]) < 15000.0f) {
                        m = i;
                    }
                }
                if (m >= 0) {
                    /* known tone: follow its drift (the canceller pulls in +-4.7 kHz) */
                    seen[m] = true;
                    s_notch_lvl[m] = flvl[u];
                    s_notch_hz[m] = f;
                    if (valid && m < 2 && fabsf(tr_hz[m] - f) > 4000.0f) {
                        s_notch_req_hz[m] = f;
                        s_notch_req[m] = 1;
                    }
                    continue;
                }
                bool confirmed = false;
                for (int q = 0; q < s_ncand; q++) {
                    confirmed = confirmed || fabsf(f - s_cand_hz[q]) < 3000.0f;
                }
                if (!confirmed) {
                    continue;
                }
                /* a free slot, or the weakest tone if this one is clearly stronger */
                int slot = -1, nused = 0, weakest = -1;
                for (int i = 0; i < ATV_NOTCH_MAX; i++) {
                    if (s_notch_active[i]) {
                        nused++;
                        if (weakest < 0 || s_notch_lvl[i] < s_notch_lvl[weakest]) {
                            weakest = i;
                        }
                    }
                }
                if (nused < allowed) {
                    for (int i = 0; i < ATV_NOTCH_MAX && slot < 0; i++) {
                        if (!s_notch_active[i]) {
                            slot = i;
                        }
                    }
                } else if (weakest >= 0 && flvl[u] > s_notch_lvl[weakest] + 3.0f) {
                    slot = weakest;
                }
                if (slot < 0) {
                    continue;
                }
                s_notch_active[slot] = true;
                s_notch_hz[slot] = f;
                s_notch_lvl[slot] = flvl[u];
                s_notch_miss[slot] = 0;
                seen[slot] = true;
                s_notch_req_hz[slot] = f;
                s_notch_req[slot] = 1;
                msglog_add(MSG_SYS, "ATV: interference at %.3f MHz (%.0f dB below the picture carrier) - canceller %d on",
                           ((double)c + f) / 1e6, -flvl[u], slot + 1);
            }
            s_ncand = nf;
            for (int u = 0; u < nf; u++) {
                s_cand_hz[u] = found[u];
            }
            int nnow = 0, weakest = -1;
            for (int i = 0; i < ATV_NOTCH_MAX; i++) {
                if (s_notch_active[i] && !seen[i] && ++s_notch_miss[i] >= 5) {
                    s_notch_active[i] = false;
                    s_notch_req[i] = 2;
                    msglog_add(MSG_SYS, "ATV: interference at %.3f MHz gone - canceller %d off",
                               ((double)c + s_notch_hz[i]) / 1e6, i + 1);
                }
                if (s_notch_active[i]) {
                    nnow++;
                    if (weakest < 0 || s_notch_lvl[i] < s_notch_lvl[weakest]) {
                        weakest = i;
                    }
                }
            }
            if (nnow >= 2 && s_cpu_total > 92.0f) {
                /* out of CPU: keep the stronger tone's canceller only */
                s_notch_active[weakest] = false;
                s_notch_req[weakest] = 2;
                s_notch2_hold_ms = now + 60000;
                msglog_add(MSG_SYS, "ATV: CPU limit - canceller %d off (%.3f MHz)", weakest + 1,
                           ((double)c + s_notch_hz[weakest]) / 1e6);
            }
        }
    }

    if (s_debug && now - s_last_dbg_ms >= 1000 && valid) {
        s_last_dbg_ms = now;
        printf("ATV H %s %3.0f%% V %s F %s line %.3f us (%+.0f ppm) field %.1f carrier %+.1f kHz%s tip %.1f dBFS "
               "SNR %.1f dB fps %.1f thr %.3f pulses h%u e%u b%u n%u resync %u flywheel %u\n",
               st.h_lock ? "LOCK" : "----", st.h_match * 100, st.v_lock ? "LOCK" : "----", st.field_lock ? "OK" : "--",
               st.line_us, st.line_ppm, st.field_lines, st.carrier_hz / 1e3, st.carrier_valid ? "" : "?", st.tip_dbfs,
               st.snr_db, s_fps, st.sync_threshold, (unsigned)st.pulses_h, (unsigned)st.pulses_eq,
               (unsigned)st.pulses_broad, (unsigned)st.pulses_noise, (unsigned)st.h_resyncs,
               (unsigned)st.vsync_flywheel);
    }
}

/* ------------------------------------------------------------------ status */

void atv_rx_get_status(atv_rx_status_t *o)
{
    memset(o, 0, sizeof(*o));
    atv_rx_get_settings(&o->set);
    o->active = s_active;
    o->afc_hz = s_afc_hz;
    o->picture_hz = (uint32_t)((int64_t)atv_rx_picture_hz(&o->set) + o->afc_hz);
    atv_channel_t c;
    if (o->set.channel >= 0 && atv_plan_channel(o->set.plan, o->set.channel, &c)) {
        snprintf(o->ch_name, sizeof(o->ch_name), "%s", c.name);
    }
    portENTER_CRITICAL(&s_lock);
    o->st = s_stats;
    o->st_valid = s_stats_valid && s_active;
    o->frames_dropped = s_dropped;
    const int k = preset_find_hz(atv_rx_picture_hz(&o->set));
    if (k >= 0) {
        snprintf(o->preset_name, sizeof(o->preset_name), "%s", s_pre[k].name);
    }
    portEXIT_CRITICAL(&s_lock);
    o->fps = s_fps;
    o->field_rate = s_frate;
    o->carrier_err_khz = o->st.carrier_valid ? (o->afc_hz + o->st.carrier_hz - (float)o->set.lo_offset_hz) / 1e3f : 0.0f;
    o->gain_tenth_db = s_applied_gain;
    if (s_scan && s_scan->active) {
        o->scanning = true;
        o->scan_pos = s_scan->pos;
        o->scan_total = s_scan->total;
        o->scan_hz = s_scan->pos >= 0 && s_scan->pos < s_scan->total ? s_scan->freq[s_scan->pos] : 0;
        o->scan_found = s_scan->nres;
    }
    o->sd_ok = s_sd_ok;
    o->snapshots = s_snapshots;
    snprintf(o->last_file, sizeof(o->last_file), "%s", s_last_file);
    o->capturing = s_cap_state == 1;
    o->capture_bytes = s_cap_len;
    o->capture_size = s_cap_size;
    o->debug = s_debug;
    o->selftest = s_selftest;
    o->cpu_total_pct = s_cpu_total;
    o->cpu_lines_pct = s_cpu_lines;
    o->cpu_fields_pct = s_cpu_fields;
    o->pulses_per_s = s_pulse_rate;
    o->notch_auto = s_notch_auto;
    o->notch_on = o->st.notch_on && o->st_valid;
    o->notch_abs_hz = (uint32_t)((int64_t)o->picture_hz - o->set.lo_offset_hz + (int64_t)lroundf(o->st.notch_hz));
    o->notch_db = o->st.notch_db;
    o->notch2_on = o->st.notch2_on && o->st_valid;
    o->notch2_abs_hz = (uint32_t)((int64_t)o->picture_hz - o->set.lo_offset_hz + (int64_t)lroundf(o->st.notch2_hz));
    o->notch2_db = o->st.notch2_db;
    o->render_skip = s_skip_mode;
}

void atv_rx_set_sharpness(int level)
{
    s_sharp = level < 0 ? 0 : level > 3 ? 3 : level;
    s_cfg_dirty = true;
    nvs_handle_t h;
    if (nvs_open("atv", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, "sharp", (uint8_t)s_sharp);
        nvs_commit(h);
        nvs_close(h);
    }
}

int atv_rx_get_sharpness(void)
{
    return s_sharp;
}

void atv_rx_set_notch_auto(bool on)
{
    s_notch_auto = on;
    nvs_handle_t h;
    if (nvs_open("atv", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, "notch", on);
        nvs_commit(h);
        nvs_close(h);
    }
}

void atv_rx_set_debug(bool on)
{
    s_debug = on;
}

/* ------------------------------------------------------------------ storage */

static bool sd_dir(void)
{
    s_sd_ok = sdcard_mount();
    if (!s_sd_ok) {
        return false;
    }
    char dir[48];
    snprintf(dir, sizeof(dir), "%s/ATV", sdcard_root());
    mkdir(dir, 0777);
    if (s_file_no < 0) {
        s_file_no = 0;
        DIR *d = opendir(dir);
        if (d) {
            struct dirent *e;
            while ((e = readdir(d)) != NULL) {
                int k;
                if (sscanf(e->d_name + 1, "%d", &k) == 1 && k > s_file_no) {
                    s_file_no = k;
                }
            }
            closedir(d);
        }
    }
    return true;
}

static void put_le(uint8_t *p, uint32_t v, int n)
{
    for (int i = 0; i < n; i++) {
        p[i] = (uint8_t)(v >> (8 * i));
    }
}

/* 8-bit grey BMP, resized to 4:3 (width = 4/3 height), brightness/contrast applied */
static void save_snapshot(void)
{
    if (!sd_dir()) {
        msglog_add(MSG_SYS, "ATV snapshot: no microSD card");
        return;
    }
    atv_settings_t s;
    atv_rx_get_settings(&s);
    const int sw = s_snap_w, sh = s_snap_h, w = (sh * 4 / 3 + 3) & ~3, h = sh;
    uint8_t lut[256];
    for (int i = 0; i < 256; i++) {
        const float v = ((float)i - 128.0f) * (float)s.contrast / 100.0f + 128.0f + (float)s.brightness * 1.28f;
        lut[i] = v < 0 ? 0 : v > 255 ? 255 : (uint8_t)v;
    }
    char path[64];
    snprintf(path, sizeof(path), "%s/ATV/A%04d.BMP", sdcard_root(), ++s_file_no);
    FILE *f = fopen(path, "wb");
    if (!f) {
        msglog_add(MSG_SYS, "ATV snapshot: cannot write %s", path);
        return;
    }
    const uint32_t data = (uint32_t)w * h, off = 54 + 1024;
    uint8_t hdr[54] = {'B', 'M'};
    put_le(hdr + 2, off + data, 4);
    put_le(hdr + 10, off, 4);
    put_le(hdr + 14, 40, 4);
    put_le(hdr + 18, (uint32_t)w, 4);
    put_le(hdr + 22, (uint32_t)h, 4);
    put_le(hdr + 26, 1, 2);
    put_le(hdr + 28, 8, 2);
    put_le(hdr + 34, data, 4);
    put_le(hdr + 46, 256, 4);
    fwrite(hdr, 1, sizeof(hdr), f);
    uint8_t pal[1024];
    for (int i = 0; i < 256; i++) {
        pal[4 * i] = pal[4 * i + 1] = pal[4 * i + 2] = (uint8_t)i;
        pal[4 * i + 3] = 0;
    }
    fwrite(pal, 1, sizeof(pal), f);
    uint8_t *line = heap_caps_malloc((size_t)w, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    bool ok = line != NULL;
    for (int y = h - 1; ok && y >= 0; y--) {
        const uint8_t *src = s_snap + (size_t)y * sw;
        for (int x = 0; x < w; x++) {
            line[x] = lut[src[x * sw / w]];
        }
        ok = fwrite(line, 1, (size_t)w, f) == (size_t)w;
    }
    free(line);
    fclose(f);
    if (ok) {
        s_snapshots++;
        snprintf(s_last_file, sizeof(s_last_file), "A%04d.BMP", s_file_no);
        msglog_add(MSG_SYS, "ATV snapshot saved: ATV/%s (%dx%d)", s_last_file, w, h);
    }
}

static void save_capture(void)
{
    if (!sd_dir()) {
        msglog_add(MSG_SYS, "ATV IQ capture: no microSD card - kept in RAM for 'atv dump'");
        return;
    }
    char path[64];
    const int no = ++s_file_no;
    snprintf(path, sizeof(path), "%s/ATV/I%04d.CU8", sdcard_root(), no);
    FILE *f = fopen(path, "wb");
    bool ok = f != NULL;
    for (uint32_t o = 0; ok && o < s_cap_len; o += 65536) {
        const uint32_t n = s_cap_len - o < 65536 ? s_cap_len - o : 65536;
        ok = fwrite(s_cap + o, 1, n, f) == n;
        vTaskDelay(1); /* stay polite to lower-priority work */
    }
    if (f) {
        fclose(f);
    }
    snprintf(path, sizeof(path), "%s/ATV/I%04d.TXT", sdcard_root(), no);
    FILE *t = fopen(path, "w");
    if (t) {
        fprintf(t, "format cu8\nsample_rate %u\ncenter_hz %u\nbytes %u\n", (unsigned)s_cap_rate,
                (unsigned)s_cap_center, (unsigned)s_cap_len);
        fclose(t);
    }
    if (ok) {
        snprintf(s_last_file, sizeof(s_last_file), "I%04d.CU8", no);
        msglog_add(MSG_SYS, "ATV IQ capture saved: ATV/%s (%u bytes)", s_last_file, (unsigned)s_cap_len);
        atv_rx_capture_free();
    } else {
        msglog_add(MSG_SYS, "ATV IQ capture: write failed");
    }
}

static void save_export(void)
{
    if (!sd_dir()) {
        msglog_add(MSG_SYS, "ATV export: no microSD card");
        return;
    }
    char path[64];
    snprintf(path, sizeof(path), "%s/ATV/SCAN.CSV", sdcard_root());
    FILE *f = fopen(path, "w");
    if (f) {
        static atv_preset_t p[ATV_MAX_PRESETS];
        const size_t n = atv_rx_get_presets(p, ATV_MAX_PRESETS);
        fprintf(f, "picture_mhz,channel,name,standard,score,level_dbfs,found,user\n");
        for (size_t i = 0; i < n; i++) {
            fprintf(f, "%.4f,%s,%s,%s,%d,%d,%d,%d\n", p[i].picture_hz / 1e6, p[i].ch, p[i].name,
                    atv_standard((atv_std_id_t)p[i].std)->name, p[i].score, p[i].level_db,
                    (p[i].flags & ATV_PRESET_FOUND) != 0, (p[i].flags & ATV_PRESET_USER) != 0);
        }
        fclose(f);
    }
    snprintf(path, sizeof(path), "%s/ATV/STATS.TXT", sdcard_root());
    f = fopen(path, "w");
    if (f) {
        atv_rx_status_t st;
        atv_rx_get_status(&st);
        const atv_stats_t *s = &st.st;
        fprintf(f, "picture %.4f MHz (%s) standard %s rate %u offset %d Hz afc %d Hz\n", st.picture_hz / 1e6,
                st.ch_name, atv_standard(st.set.std)->name, (unsigned)st.set.rate, (int)st.set.lo_offset_hz,
                (int)st.afc_hz);
        fprintf(f, "h_lock %d v_lock %d field_lock %d match %.2f line %.4f us (%+.1f ppm) field %.1f lines\n",
                s->h_lock, s->v_lock, s->field_lock, s->h_match, s->line_us, s->line_ppm, s->field_lines);
        fprintf(f, "sync width %.2f us threshold %.4f carrier %+.1f Hz (%s) tip %.1f dBFS SNR %.1f dB\n",
                s->sync_width_us, s->sync_threshold, s->carrier_hz, s->carrier_valid ? "valid" : "invalid",
                s->tip_dbfs, s->snr_db);
        fprintf(f, "levels tip %.4f blank %.4f white %.4f fps %.2f fields/s %.2f dropped %u\n", s->tip, s->blank,
                s->white, st.fps, st.field_rate, (unsigned)st.frames_dropped);
        fprintf(f, "lines %u matched %u fields %u frames %u vsyncs %u flywheel %u resyncs %u resets %u\n",
                (unsigned)s->lines, (unsigned)s->lines_matched, (unsigned)s->fields, (unsigned)s->frames,
                (unsigned)s->vsyncs, (unsigned)s->vsync_flywheel, (unsigned)s->h_resyncs, (unsigned)s->resets);
        fprintf(f, "free heap internal %u psram %u\n", (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
        fclose(f);
    }
    msglog_add(MSG_SYS, "ATV: SCAN.CSV and STATS.TXT written to microSD (ATV/)");
}

static void writer_task(void *arg)
{
    (void)arg;
    while (true) {
        job_t j;
        if (xQueueReceive(s_jobq, &j, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        if (j == JOB_SNAPSHOT) {
            save_snapshot();
        } else if (j == JOB_CAPTURE) {
            save_capture();
        } else if (j == JOB_EXPORT) {
            save_export();
        }
    }
}

void atv_rx_snapshot(void)
{
    if (!s_active) {
        msglog_add(MSG_SYS, "ATV snapshot: start the TV receiver first");
        return;
    }
    s_snap_req = true;
}

bool atv_rx_capture(uint32_t ms, bool to_sd)
{
    if (!s_active || s_cap_state != 0) {
        return false;
    }
    uint64_t bytes = (uint64_t)s_rate * 2u * ms / 1000u;
    bytes &= ~(uint64_t)1;
    if (bytes == 0) {
        return false;
    }
    if (bytes > CAPTURE_MAX) {
        bytes = CAPTURE_MAX;
    }
    if (heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM) < bytes + 512 * 1024) {
        return false;
    }
    s_cap = heap_caps_malloc((size_t)bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_cap) {
        return false;
    }
    s_cap_size = (uint32_t)bytes;
    s_cap_len = 0;
    s_cap_to_sd = to_sd;
    s_cap_state = 1;
    return true;
}

const uint8_t *atv_rx_capture_data(size_t *bytes, uint32_t *rate, uint32_t *center)
{
    if (s_cap_state != 2) {
        return NULL;
    }
    *bytes = s_cap_len;
    *rate = s_cap_rate;
    *center = s_cap_center;
    return s_cap;
}

void atv_rx_capture_free(void)
{
    if (s_cap_state == 1) {
        s_cap_state = 0; /* abort: DSP stops copying on the next block */
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    free(s_cap);
    s_cap = NULL;
    s_cap_len = s_cap_size = 0;
    s_cap_state = 0;
}

void atv_rx_export(void)
{
    const job_t j = JOB_EXPORT;
    xQueueSend(s_jobq, &j, 0);
}

/* ------------------------------------------------------------------ init */

void atv_rx_init(void)
{
    s_pre = heap_caps_calloc(ATV_MAX_PRESETS, sizeof(atv_preset_t), MALLOC_CAP_SPIRAM);
    s_spec = heap_caps_calloc(DSP_FFT_SIZE, sizeof(float), MALLOC_CAP_SPIRAM);
    {
        nvs_handle_t h;
        uint8_t b;
        if (nvs_open("atv", NVS_READONLY, &h) == ESP_OK) {
            if (nvs_get_u8(h, "notch", &b) == ESP_OK) {
                s_notch_auto = b != 0;
            }
            if (nvs_get_u8(h, "sharp", &b) == ESP_OK && b <= 3) {
                s_sharp = b;
            }
            nvs_close(h);
        }
    }
    s_scan = heap_caps_calloc(1, sizeof(scan_t), MALLOC_CAP_SPIRAM);
    assert(s_pre && s_scan);
    load();
    if (s_npre == 0) {
        /* editable test preset: UHF 32 */
        atv_preset_t *p = &s_pre[s_npre++];
        memset(p, 0, sizeof(*p));
        p->picture_hz = 559250000;
        snprintf(p->ch, sizeof(p->ch), "32");
        p->std = ATV_STD_PAL_BG;
        p->flags = ATV_PRESET_USER;
    }
    const esp_timer_create_args_t ta = {.callback = save_timer_cb, .name = "atv_save"};
    esp_timer_create(&ta, &s_save_timer);
    s_jobq = xQueueCreate(4, sizeof(job_t));
    xTaskCreatePinnedToCoreWithCaps(writer_task, "atv_wr", 6144, NULL, 2, NULL, 0,
                                    MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
}
