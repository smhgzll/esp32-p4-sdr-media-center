/*
 * Analog TV on the board: glue between the decoder (atv.c), the radio
 * controller (tuner ownership, radio.c), the UI and the console.
 *
 *   radio.c dsp_task      -> atv_rx_process()        CU8 blocks of RADIO_APP_ATV
 *   radio.c control_task  -> atv_rx_get_tuning()     centre / rate for (re)starts
 *                         -> atv_rx_control_tick()   scan, AFC, gain, retune requests
 *   UI / console          -> atv_rx_get/apply_settings(), scan, snapshot ...
 *   UI                    -> atv_rx_frame_acquire/release()  newest decoded frame
 *
 * Frames: the decoder writes every field straight into one of five PSRAM
 * field buffers (no copy); at the end of a field the buffers rotate. The UI
 * takes the newest even + odd field (weave) or the newest field (bob); the
 * DSP task never waits for it. Settings and found channels persist in NVS namespace "atv".
 *
 * VIDEO and AUDIO are exclusive: one RTL-SDR cannot capture the picture and
 * sound carriers (5.5-6.5 MHz apart) at the same time. AUDIO retunes to the
 * sound carrier and runs the FM (or AM, SECAM L) receiver.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "atv.h"
#include "atv_channels.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum { ATV_DEINT_WEAVE = 0, ATV_DEINT_BOB, ATV_DEINT_FIELD, ATV_DEINT_COUNT } atv_deint_t;
typedef enum { ATV_AV_VIDEO = 0, ATV_AV_AUDIO } atv_av_t;
typedef enum { ATV_ASPECT_43 = 0, ATV_ASPECT_FIT, ATV_ASPECT_STRETCH, ATV_ASPECT_COUNT } atv_aspect_t;
typedef enum {
    ATV_SCAN_ALL = 0,
    ATV_SCAN_VHF1,
    ATV_SCAN_VHF3,
    ATV_SCAN_VHF,
    ATV_SCAN_UHF,
    ATV_SCAN_RANGE,     /* custom start / stop / step */
    ATV_SCAN_BAND_COUNT
} atv_scan_band_t;

typedef struct {
    atv_plan_t plan;
    int channel;                /* index in the plan, -1 = manual frequency */
    uint32_t manual_hz;         /* picture carrier when channel < 0 */
    int32_t fine_hz;            /* fine tuning on top of the channel */
    atv_std_id_t std;
    uint32_t rate;              /* requested sample rate */
    int32_t lo_offset_hz;       /* picture carrier position vs. tuner centre */
    atv_demod_t demod;
    atv_polarity_t polarity;
    int nr;                     /* 0..3 */
    int sync_level;             /* 20..80 % */
    bool sync_auto;
    atv_pll_t pll;
    float h_align_us;
    int v_align;
    int width;                  /* decoded pixels per line */
    atv_deint_t deint;
    atv_aspect_t aspect;        /* fullscreen */
    int brightness;             /* -100..100 */
    int contrast;               /* 25..300 % */
    bool gain_auto;             /* software AGC on the sync-tip level */
    int gain_tenth_db;          /* manual gain */
    atv_av_t av;
    bool afc;
    int deemph_us;              /* TV sound de-emphasis: 50 (Europe) / 75 (NTSC) */
} atv_settings_t;

#define ATV_MAX_PRESETS 48
#define ATV_PRESET_FOUND 0x01   /* found by a scan */
#define ATV_PRESET_USER  0x02   /* stored / named by the user */

typedef struct {
    uint32_t picture_hz;
    char ch[6];                 /* plan channel name, "" for off-plan frequencies */
    char name[18];              /* user name ("" = none; never invented) */
    uint8_t std;
    int8_t score;               /* scan confidence 0..100 */
    int8_t level_db;            /* sync-tip level, dBFS */
    uint8_t flags;
} atv_preset_t;

typedef struct {
    atv_settings_t set;
    bool active;                /* the ATV app owns the tuner */
    uint32_t picture_hz;        /* tuned picture carrier (channel + fine + AFC) */
    char ch_name[8];
    char preset_name[18];
    atv_stats_t st;
    bool st_valid;
    float fps;                  /* decoded frames per second */
    float field_rate;
    uint32_t frames_dropped;    /* published frames the display never showed */
    int32_t afc_hz;             /* AFC correction applied to the tuner */
    float carrier_err_khz;      /* measured picture carrier vs. nominal channel */
    int gain_tenth_db;          /* applied tuner gain */
    /* scan */
    bool scanning;
    int scan_pos, scan_total;
    uint32_t scan_hz;
    int scan_found;
    /* storage */
    bool sd_ok;
    int snapshots;
    char last_file[40];
    bool capturing;             /* IQ capture in progress */
    uint32_t capture_bytes, capture_size;
    bool debug;
    bool selftest;              /* synthetic PAL frame replaces the dongle's samples */
    /* CPU (cycles per second of decoded signal; 400 MHz core) */
    float cpu_total_pct, cpu_lines_pct, cpu_fields_pct;
    float pulses_per_s;
    bool notch_auto;
    bool notch_on;
    uint32_t notch_abs_hz;      /* interfering tone being removed (absolute) */
    float notch_db;             /* its level vs. the sync tip */
    bool notch2_on;             /* a second one */
    uint32_t notch2_abs_hz;
    float notch2_db;
    bool render_skip;           /* CPU limit: every other frame is drawn */
} atv_rx_status_t;

/* ---- setup / settings (any task) ---- */
void atv_rx_init(void);
void atv_rx_get_settings(atv_settings_t *out);
/** Apply new settings: retunes / restarts / reconfigures as needed, saves to NVS. */
void atv_rx_apply_settings(const atv_settings_t *s);
void atv_rx_get_status(atv_rx_status_t *out);
/** Picture carrier of the current channel / manual frequency (without AFC). */
uint32_t atv_rx_picture_hz(const atv_settings_t *s);

/* channel helpers */
void atv_rx_set_channel(int plan_index);
void atv_rx_set_freq(uint32_t picture_hz);        /* manual frequency */
void atv_rx_step(int dir);                         /* stored channels, else plan channels */
void atv_rx_fine(int32_t delta_hz);
size_t atv_rx_get_presets(atv_preset_t *out, size_t max);
void atv_rx_tune_preset(int i);
/** Name the current channel (stores it as a user preset). */
void atv_rx_name_current(const char *name);
void atv_rx_clear_presets(void);

/* scan */
void atv_rx_scan(atv_scan_band_t band, uint32_t from_hz, uint32_t to_hz, uint32_t step_hz);
void atv_rx_scan_cancel(void);

/* storage / diagnostics */
void atv_rx_snapshot(void);
/** Capture raw IQ of the ATV stream into PSRAM; then save to microSD (to_sd) or keep for `atv dump`. */
bool atv_rx_capture(uint32_t ms, bool to_sd);
/** Finished capture (NULL if none / busy). Sample rate and tuner frequency of the capture. */
const uint8_t *atv_rx_capture_data(size_t *bytes, uint32_t *rate, uint32_t *center_hz);
void atv_rx_capture_free(void);
void atv_rx_export(void);
void atv_rx_set_debug(bool on);
/** Automatic interference notch (finds one steady tone in the channel and removes it). Saved. */
void atv_rx_set_notch_auto(bool on);
/** Picture sharpness 0..3 (fine-detail boost). Saved. */
void atv_rx_set_sharpness(int level);
int atv_rx_get_sharpness(void);
/** Self-test: feed the decoder a generated PAL B/G picture (bars + checkerboard)
 *  instead of the RTL-SDR samples, at the real stream's rate and timing. */
void atv_rx_set_selftest(bool on);
/** SDR benchmark (DSP task only): decode the generated picture with drawing and
 *  the interference canceller on, at the stream's pace - the worst-case load
 *  of real reception, independent of what the TV channel carries. */
void atv_rx_set_bench_load(bool on);
/** CPU micro-benchmark of the decoder (prints to the console; core it runs on). */
void atv_rx_bench(void);
const char *atv_scan_band_name(atv_scan_band_t b);
const char *atv_deint_name(atv_deint_t d);
const char *atv_aspect_name(atv_aspect_t a);

/* ---- frames (UI task) ---- */
typedef struct {
    const uint8_t *fld[2];      /* newest even / odd field (w x h/2 grey each), fld[1] NULL if progressive */
    int w, h;                   /* full frame size */
    int parity;                 /* parity of the newest field */
    bool interlaced;
    uint32_t seq;
    uint32_t t_ms;              /* when it was published */
} atv_frame_t;
/** Newest fields if newer than last_seq; holds them until atv_rx_frame_release(). */
bool atv_rx_frame_acquire(uint32_t last_seq, atv_frame_t *f);
void atv_rx_frame_release(void);
/** The UI shows the picture now (call at least every 0.5 s while it does);
 *  without it the decoder keeps sync but skips the pixel work. */
void atv_rx_viewing(void);

/* ---- radio.c hooks ---- */
typedef struct {
    bool restart;               /* stream must restart (rate / VIDEO<->AUDIO) */
    bool retune;
    uint32_t center_hz;
    bool gain;                  /* apply gain: hw_auto, else tenth_db */
    bool gain_hw_auto;
    int gain_tenth_db;
} atv_action_t;

/** Tuner centre / rate / audio carrier for the current settings (control task). */
void atv_rx_get_tuning(uint32_t *center_hz, uint32_t *rate, bool *audio, uint32_t *sound_hz);
/** Called by radio.c when the ATV stream (re)started with these values. */
void atv_rx_stream_started(uint32_t center_hz, uint32_t rate);
void atv_rx_stream_stopped(void);
/** ~10 Hz from the control task while the ATV app runs. */
void atv_rx_control_tick(uint32_t now_ms, const int *gains, int ngains, atv_action_t *act);
/** DSP task: one CU8 block (gap = samples were lost before it). */
void atv_rx_process(const uint8_t *iq, size_t bytes, uint32_t center_hz, uint32_t rate, bool gap);
/** DSP task: another app took the tuner - free the decoder (frame buffers stay). */
void atv_rx_release(void);
/** De-emphasis for TV sound in AUDIO mode (us). */
int atv_rx_deemph(void);
/** Restart the TV stream (e.g. a new sample-rate mode); no-op when TV is not running. */
void atv_rx_request_restart(void);
/** Decoder CPU use, % of a core (last second). */
float atv_rx_cpu_pct(void);
/** radio.c registers a function that wakes its control task. */
void atv_rx_set_notify(void (*fn)(void));
/** AM sound (SECAM L) instead of FM in AUDIO mode. */
bool atv_rx_sound_is_am(void);

#ifdef __cplusplus
}
#endif
