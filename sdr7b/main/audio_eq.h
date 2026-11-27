/*
 * Audio DSP for every output: 10-band graphic equalizer, preamp and a peak limiter.
 *
 * audio_out runs it once on the 48 kHz float audio of every source (FM, DAB+, AM, NFM, SSB...) before the volume,
 * so the speaker, the PCM5102A and Bluetooth all get the equalised sound. Plain C, no allocation, no RTOS (host
 * tested in tests/host/test_audio_eq.c).
 *
 *  - Bands: ISO octave centres 31 Hz .. 16 kHz, RBJ peaking biquads, -12..+12 dB. The filter gains are solved
 *    for the band interaction, so the curve passes through every slider value at its band centre. With every
 *    slider at 0 dB the filters cost nothing.
 *  - Preamp: -12..+6 dB, or automatic: the highest point of the curve is brought back to 0 dB, so boosting a band
 *    does not push the signal into the limiter.
 *  - Limiter: instant attack, 150 ms release, ceiling -0.2 dBFS - an EQ boost never clips.
 *  - Settings can change while audio flows: the new coefficients are taken over at the start of the next block
 *    (a sequence counter, no lock), the filter states are kept, so there is no click.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define AEQ_BANDS 10
#define AEQ_GAIN_MAX 12.0f
#define AEQ_PREAMP_MIN -12.0f
#define AEQ_PREAMP_MAX 6.0f

extern const float aeq_band_hz[AEQ_BANDS];

typedef struct {
    bool enabled;
    bool auto_preamp;   /* preamp = -(highest point of the curve), limited to -12..0 dB */
    bool limiter;
    float preamp_db;    /* used when auto_preamp is off */
    float gain_db[AEQ_BANDS];
    int8_t preset;      /* index into aeq_presets, -1 = custom */
} aeq_settings_t;

typedef struct {
    const char *name;
    float gain_db[AEQ_BANDS];
} aeq_preset_t;

extern const aeq_preset_t aeq_presets[];
extern const int aeq_preset_count;

/* coefficient set: b0 b1 b2 a1 a2 per band (normalised), active bands, linear preamp */
typedef struct {
    float c[AEQ_BANDS][5];
    uint16_t mask;
    float pre;
    bool enabled, limiter;
} aeq_coefs_t;

typedef struct {
    uint32_t fs;
    aeq_coefs_t act;              /* used by the audio path */
    aeq_coefs_t pend;             /* written by aeq_set */
    volatile uint32_t seq;        /* odd while pend is being written */
    uint32_t applied;
    float z[AEQ_BANDS][2][2];     /* DF2T state: band, channel, 2 */
    float lim_gain, lim_rel;
    uint32_t lim_events;          /* blocks in which the limiter worked */
} aeq_t;

void aeq_default(aeq_settings_t *s);
void aeq_init(aeq_t *e, uint32_t fs);
/** New settings (any task); taken over by the next aeq_process call. */
void aeq_set(aeq_t *e, const aeq_settings_t *s);
/** Stereo interleaved, in place. */
void aeq_process(aeq_t *e, float *lr, uint32_t frames);
/** Mono, in place (one channel of filtering - half the cost for mono sources). */
void aeq_process_mono(aeq_t *e, float *m, uint32_t n);
/** Is the processing active (enabled with any band, preamp or limiter to apply)? */
bool aeq_active(const aeq_t *e);

/** Magnitude response of the settings at f Hz, in dB, without preamp (for the curve on the screen). */
float aeq_response_db(const aeq_settings_t *s, uint32_t fs, float f);
/** Response at n frequencies in one go (the filter design is solved once) - for the curve on the screen. */
void aeq_curve(const aeq_settings_t *s, uint32_t fs, const float *freqs, float *out_db, int n);
/** The automatic preamp for these settings (dB). */
float aeq_auto_preamp_db(const aeq_settings_t *s, uint32_t fs);
/** Preamp actually applied (auto or manual), dB. */
float aeq_preamp_db(const aeq_settings_t *s, uint32_t fs);
/** Copies a preset's gains into s (and its index). */
void aeq_apply_preset(aeq_settings_t *s, int preset);

#ifdef __cplusplus
}
#endif
