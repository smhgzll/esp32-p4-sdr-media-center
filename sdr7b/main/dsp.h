/*
 * Small receive DSP chain for the RTL-SDR IQ stream.
 *
 * Input:  CU8 interleaved IQ at DSP_IQ_RATE (960 kS/s).
 * Output: stereo float audio (L, R) at DSP_AUDIO_RATE (48 kHz), plus a channel power
 *         estimate for the S-meter / squelch.
 *
 * WFM : NCO -> FIR/4 (240k) -> FM discriminator -> de-emphasis -> FIR/5 (48k)
 * NFM : NCO -> FIR/4 -> FIR/5 (48k complex) -> channel FIR -> FM disc. -> audio LPF
 * AM  : NCO -> FIR/4 -> FIR/5 -> channel FIR -> envelope -> DC block -> AGC
 * SSB : NCO -> FIR/4 -> FIR/5 -> sideband filter (shift/LPF/shift) -> real -> AGC
 */
#pragma once

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "dsp_util.h"     /* cf32_t */

#ifdef __cplusplus
extern "C" {
#endif

#define DSP_IQ_RATE     960000
#define DSP_MID_RATE    240000
#define DSP_AUDIO_RATE  48000
#define DSP_FFT_SIZE    1024

typedef enum {
    DEMOD_WFM = 0,
    DEMOD_NFM,
    DEMOD_AM,
    DEMOD_USB,
    DEMOD_LSB,
    DEMOD_COUNT
} demod_mode_t;

const char *demod_mode_name(demod_mode_t m);
/** Channel bandwidth shown on the spectrum (Hz, total width). */
uint32_t demod_mode_bandwidth(demod_mode_t m);

typedef struct dsp_chain dsp_chain_t;

dsp_chain_t *dsp_chain_create(void);
void dsp_chain_destroy(dsp_chain_t *d);

/** Change demodulator (resets filter state). Not thread safe vs. process. */
void dsp_chain_set_mode(dsp_chain_t *d, demod_mode_t mode);
/**
 * Decoder taps, called synchronously from dsp_chain_process():
 *  - mpx: WFM only. Raw FM discriminator output at DSP_MID_RATE (240 kHz),
 *         before de-emphasis, scaled so +-75 kHz deviation = +-1.0 (for RDS).
 *  - raw: narrow modes, at DSP_AUDIO_RATE (48 kHz), before audio filtering/AGC.
 *         NFM: discriminator, +-5 kHz deviation = +-1.0 (APRS, POCSAG).
 *         AM : envelope magnitude, unfiltered, with DC (ACARS).
 *         USB/LSB: sideband audio before AGC.
 */
typedef void (*dsp_tap_fn)(void *ctx, const float *x, size_t n);
void dsp_chain_set_taps(dsp_chain_t *d, dsp_tap_fn mpx, void *mpx_ctx, dsp_tap_fn raw, void *raw_ctx);

/** Set the offset of the wanted channel relative to the tuner centre (Hz). */
void dsp_chain_set_offset(dsp_chain_t *d, int32_t offset_hz);
/** WFM de-emphasis time constant in microseconds (50 Europe/TR, 75 US). */
void dsp_chain_set_deemph(dsp_chain_t *d, int tau_us);

/**
 * Process a CU8 block. Writes up to max_audio stereo frames (interleaved
 * L, R floats - audio must hold 2 * max_audio values). WFM decodes FM stereo
 * when the 19 kHz pilot is locked; other modes give L = R.
 * @return number of frames produced.
 */
size_t dsp_chain_process(dsp_chain_t *d, const uint8_t *iq, size_t bytes,
                         float *audio, size_t max_audio);

/** WFM: 19 kHz pilot locked and L-R being decoded. */
bool dsp_chain_stereo(const dsp_chain_t *d);
/** WFM: play L+R only, whatever the station sends (a weak stereo signal hisses; mono is ~20 dB quieter). */
void dsp_chain_set_mono(dsp_chain_t *d, bool mono);
/** WFM: pilot amplitude (fraction of 75 kHz deviation, ~0.09 nominal). */
float dsp_chain_pilot_level(const dsp_chain_t *d);
/** Called with the DSP_MID_RATE signal centred on the tuned channel (flat to about +-80 kHz for WFM, +-50 kHz for the
 *  other modes); NULL switches it off. */
typedef void (*dsp_mid_fn)(void *ctx, const cf32_t *x, uint32_t n);
void dsp_chain_set_mid_tap(dsp_chain_t *d, dsp_mid_fn fn, void *ctx);

/** Mean channel power of the last processed block in dBFS. */
float dsp_chain_channel_dbfs(const dsp_chain_t *d);

/* ---- spectrum ---------------------------------------------------------- */

typedef struct spectrum spectrum_t;

spectrum_t *spectrum_create(void);
/** Feed raw CU8 IQ; computes an FFT every `interval` complex samples. */
bool spectrum_feed(spectrum_t *s, const uint8_t *iq, size_t bytes, uint32_t interval);
/** Copy the averaged, fft-shifted power spectrum in dB (DSP_FFT_SIZE values). */
void spectrum_get_db(spectrum_t *s, float *out_db);
void spectrum_reset(spectrum_t *s);

/*
 * Zoomed view of part of the captured band with real extra resolution: the
 * band is shifted to the view centre, decimated, and transformed with a
 * 2048-point FFT of which the middle DSP_FFT_SIZE bins (= the view) are kept.
 * One frame is DSP_FFT_SIZE dB values over DSP_IQ_RATE / zoom Hz.
 *
 * The input is either the raw IQ, or (cheap, for narrow views) the 240 kHz
 * signal around the tuned channel that the receive chain makes anyway
 * (dsp_chain_set_mid_tap). For each block: begin(), push, finish().
 */
#define DSP_ZOOM_MAX 32     /* powers of two: 2 .. 32 (30 kHz, 29 Hz per bin) */

typedef struct spectrum_zoom spectrum_zoom_t;

spectrum_zoom_t *spectrum_zoom_create(void);
/** Zoom (2..DSP_ZOOM_MAX, a power of two), input rate (DSP_IQ_RATE, or DSP_MID_RATE for zoom >= 8) and the view
 *  centre relative to the centre of the input. Restarts the average. */
void spectrum_zoom_set(spectrum_zoom_t *z, int zoom, uint32_t rate, int32_t offset_hz);
/** The centre of the input moved while the signals stayed continuous (the receive chain was retuned). */
void spectrum_zoom_shift(spectrum_zoom_t *z, int32_t offset_hz);
/** n input samples follow, a frame is wanted every `interval` of them. false: not needed for the next frame, leave
 *  them out. */
bool spectrum_zoom_begin(spectrum_zoom_t *z, uint32_t n, uint32_t interval);
void spectrum_zoom_push_iq(spectrum_zoom_t *z, const uint8_t *iq, uint32_t n);
void spectrum_zoom_push(spectrum_zoom_t *z, const cf32_t *x, uint32_t n);
/** End of the block; true when a new frame is ready. */
bool spectrum_zoom_finish(spectrum_zoom_t *z);
void spectrum_zoom_get_db(spectrum_zoom_t *z, float *out_db);
/** Samples were lost: start the history over. */
void spectrum_zoom_gap(spectrum_zoom_t *z);

#ifdef __cplusplus
}
#endif
