#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include "dsp.h"
#include "adsb.h"
#include "ais.h"
#include "rds.h"
#include "dab_rx.h"
#include "dabplus.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    RADIO_NO_DEVICE = 0,
    RADIO_STARTING,
    RADIO_STREAMING,
    RADIO_FAULT,
    RADIO_USB_SAFE_MODE,
} radio_status_t;

/* What the tuner is being used for. Only one at a time - one dongle. */
typedef enum {
    RADIO_APP_LISTEN = 0,   /* audio receiver (+ RDS / APRS / POCSAG / ACARS) */
    RADIO_APP_ADSB,         /* 1090 MHz, 2 MS/s */
    RADIO_APP_AIS,          /* 161.975 + 162.025 MHz */
    RADIO_APP_ISM,          /* 433.92 MHz band monitor */
    RADIO_APP_DAB,          /* DAB+ (Band III, 2.048 MS/s) */
    RADIO_APP_ATV,          /* analog TV (picture at 2.4 MS/s, or TV sound) */
    RADIO_APP_BENCH,        /* sample-rate benchmark (sdr_perf.c) */
    RADIO_APP_COUNT
} radio_app_t;

/* Size of the waterfall on the radio tab; the spectrum takes the height that is left. */
typedef enum {
    RADIO_WF_NORMAL = 0,
    RADIO_WF_SMALL,
    RADIO_WF_OFF,
    RADIO_WF_COUNT
} radio_waterfall_t;

#define RADIO_MAX_GAINS 32
#define RADIO_SQUELCH_OFF (-150)

typedef struct {
    radio_status_t status;
    radio_app_t app;
    char device[128];         /* "Realtek RTL2838UHIDIR [blog_v3_r820t2]" */
    char message[100];        /* last error / hint */
    uint32_t vfo_hz;          /* demodulated channel (listen app) */
    uint32_t center_hz;       /* tuner LO */
    uint32_t sample_rate;
    demod_mode_t mode;
    uint32_t step_hz;
    uint32_t effective_sps;
    uint32_t app_drops;       /* IQ blocks dropped because DSP was late */
    uint32_t usb_overruns;
    float channel_dbfs;
    bool squelch_open;
    bool stereo;              /* WFM: playing in stereo (pilot locked, not switched to mono) */
    bool mono;                /* WFM: mono chosen by the user */
    int squelch_db;
    bool gain_auto;
    int gain_tenth_db;
    int gain_count;
    int gains[RADIO_MAX_GAINS];
    bool has_gain;
    bool has_auto_gain;
    bool bias_tee;
    bool has_bias_tee;
    bool hf_direct;           /* below 24 MHz on a direct-sampling stick (V3): no tuner gain, RTL digital AGC */
    int ppm;
    int deemph_us;
    int brightness;           /* 5..100 % */
    uint8_t zoom;             /* radio tab spectrum: 1 (whole captured band), 2, 4 .. DSP_ZOOM_MAX */
    uint8_t waterfall;        /* radio_waterfall_t */
    bool loc_valid;
    double loc_lat, loc_lon;
    float dsp_load;           /* 0..1 of one core */
} radio_snapshot_t;

/** Install the RTL-SDR driver and start the control + DSP tasks. */
void radio_start(void);

void radio_get_snapshot(radio_snapshot_t *out);

/* All setters are asynchronous and safe to call from any task (UI, console). */
void radio_set_app(radio_app_t app);
void radio_set_vfo(uint32_t hz);
void radio_nudge_vfo(int32_t delta_hz);
void radio_step(int direction);
void radio_set_step(uint32_t hz);
void radio_set_mode(demod_mode_t mode);
void radio_set_gain(bool automatic, int tenth_db);
void radio_set_squelch(int dbfs);
void radio_set_ppm(int ppm);
void radio_set_deemph(int tau_us);
/** WFM: true = always mono, false = stereo when the station has it. */
void radio_set_mono(bool mono);
void radio_set_bias_tee(bool on);
/** RTL2832 digital AGC: -1 automatic (on only for HF direct sampling), 0 off, 1 on. Not saved (console test). */
void radio_set_rtl_agc(int mode);
void radio_set_brightness(int percent);
void radio_set_location(double lat, double lon, bool valid);
/** Stop streaming and keep the dongle idle (e.g. before flashing / unplugging). */
void radio_set_idle(bool idle);
bool radio_is_idle(void);
/** Clear the driver USB fault guard (takes effect on next boot). */
void radio_reset_usb_guard(void);

/**
 * Copy the latest spectrum frame if it is newer than *seq.
 * @return true if out_db was updated. *rate_sps gets the frame's sample rate.
 */
bool radio_get_spectrum(float *out_db, uint32_t *center_hz, uint32_t *rate_sps, uint32_t *seq);

/** Zoom of the radio tab's spectrum, 1..DSP_ZOOM_MAX (rounded down to a power of two). */
void radio_set_zoom(int zoom);
void radio_set_waterfall(radio_waterfall_t size);
/**
 * Like radio_get_spectrum(), but the zoomed view around the tuned frequency when a zoom is set. The view keeps its
 * place while the frequency stays well inside it. *span_hz is the width of the DSP_FFT_SIZE bins.
 */
bool radio_get_view(float *out_db, uint32_t *center_hz, uint32_t *span_hz, uint32_t *seq);

/* Decoder results (safe from the UI task). */
size_t radio_get_aircraft(adsb_aircraft_t *out, size_t max);
size_t radio_get_vessels(ais_vessel_t *out, size_t max);
void radio_get_rds(rds_info_t *out);
void radio_get_decoder_stats(uint32_t *adsb_frames, uint32_t *ais_frames, uint32_t *ism_bursts);

const char *radio_app_name(radio_app_t app);

/* USB stream statistics (refreshed about once a second while streaming). */
typedef struct {
    bool streaming;
    char profile[24];
    uint64_t bytes;
    uint32_t transfers, transfer_errors, short_transfers, overruns, ring_drops;
    uint32_t uptime_ms;
    uint32_t effective_sps, programmed_sps;
    float efficiency;
    uint8_t health;           /* esp_rtl_sdr_health_t */
    char advice[96];
    uint8_t sample_min, sample_max;
} radio_usb_stats_t;
void radio_get_usb_stats(radio_usb_stats_t *out);
/** IQ bytes the driver delivered since boot (wraps), including blocks the app had to drop. */
uint32_t radio_rx_bytes(void);
const char *radio_health_name(uint8_t health);
/** Smallest free stack the DSP task ever had, in bytes. */
uint32_t radio_dsp_stack_free(void);

/* ---- DAB+ ---- */
#define DAB_NUM_CHANNELS 38
const char *radio_dab_channel_name(int idx);
uint32_t radio_dab_channel_hz(int idx);

typedef struct {
    int channel;              /* index into the Band III table */
    bool scanning;
    int scan_pos;             /* channel being scanned */
    int found_count;
    int found[DAB_NUM_CHANNELS];         /* channel indices with an ensemble */
    char found_label[DAB_NUM_CHANNELS][DAB_LABEL_LEN + 1];
    uint32_t playing_sid;     /* 0 = none */
    uint32_t aac_decoded, aac_errors, aac_dropped;
    uint32_t mot_groups, slides_rx, slides_ok;
} radio_dab_state_t;

void radio_dab_set_channel(int idx);     /* also switches to the DAB app */
void radio_dab_scan(void);
void radio_dab_play(uint32_t sid);
void radio_dab_get(radio_dab_state_t *st, dab_ensemble_t *ens, dab_rx_status_t *rx, dabplus_info_t *audio);

#ifdef __cplusplus
}
#endif
