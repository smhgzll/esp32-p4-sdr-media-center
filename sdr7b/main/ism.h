/*
 * 433 MHz ISM band monitor (small rtl_433-style OOK decoder).
 *
 * Input: CU8 IQ at 960 kS/s centred on 433.920 MHz (the whole 433.44-434.40
 * MHz band is visible). Chain:
 *   - 32-point FFT channelizer, non-overlapped (30 kHz bins, 33.3 us frames),
 *     per-bin adaptive noise floor; a burst starts when a bin's 3-frame
 *     energy exceeds ~8.5 dB over its floor (~12 dB in-band better than a
 *     wideband |x|^2 detector).
 *   - Carrier search over the last 1 ms (5 candidates across the bin, then
 *     the frame-to-frame phase advance, alias resolved by energy); a single
 *     32-tap DFT then tracks the exact carrier (no scalloping loss), refined
 *     during the burst and reported with 1 kHz resolution. The last 17 ms
 *     are replayed so weak leading pulses are not lost.
 *   - Envelope (3-frame boxcar) sliced with adaptive threshold + hysteresis
 *     and sub-frame edge interpolation; pulses/gaps in us; a 25 ms gap ends
 *     the package. Mistuning / a second channel lighting up are detected.
 *   - Package analysis: deglitch, pulse/gap histograms, row separation by
 *     long gaps, PWM / PPM / Manchester / PCM classification, bit slicing,
 *     most frequent row.
 *   - Protocols: EV1527 / PT2262 (24-bit PWM, 31T sync; id, button, and
 *     tri-state code when valid), Nexus-TH (36-bit PPM; id, channel, battery,
 *     temperature, humidity; range-checked). Anything else: generic line,
 *     e.g. "433.952 MHz OOK PWM 25p S=320us L=960us G=9.8ms bits[24]=A5F3C1".
 *   - Identical decodes are held for 1 s (3 s max) and collapsed into one
 *     "xN" line; output is rate-limited to 5 lines/s (burst 2).
 *
 * Memory: one ~50 KB object from dsp_alloc() (PSRAM). No allocation in
 * ism_process(); worst-case stack ~1.2 KB plus msglog_add().
 *
 * Threading: ism_process()/ism_reset() from the DSP task; ism_get_stats()
 * from any task (plain 32-bit reads).
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ISM_SAMPLE_RATE 960000

typedef struct ism ism_t;

ism_t *ism_create(void);
void ism_destroy(ism_t *m);
/** Drop all state (noise floors re-learn in ~10 ms), pending lines and stats. */
void ism_reset(ism_t *m);
/** CU8 IQ, any length (frames are carried across calls). */
void ism_process(ism_t *m, const uint8_t *iq, size_t bytes, uint32_t centre_hz, uint32_t now_ms);
/** Emit collapsed lines whose 1 s hold-off has expired (also done by ism_process). */
void ism_flush(ism_t *m, uint32_t now_ms);
/** bursts: packages with pulses; decoded: packages that produced a decode. */
void ism_get_stats(ism_t *m, uint32_t *bursts, uint32_t *decoded);

#ifdef __cplusplus
}
#endif
