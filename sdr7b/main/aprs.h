/*
 * APRS decoder: AX.25 over Bell 202 AFSK (1200 Hz mark / 2200 Hz space,
 * 1200 baud) from the NFM "raw" tap (discriminator, 48 kS/s, +-5 kHz = +-1.0).
 *
 * Demodulator: band-pass prefilter, 1-bit sliding quadrature correlators per
 * tone, four slicers in parallel (per-tone AGC normalised, flat, and +-6 dB
 * twist compensation), each with its own bit-clock PLL, NRZI and HDLC
 * deframer. Frames with a valid FCS are deduplicated (same frame within 5 s)
 * and logged as one TNC2-style line via msglog_add(MSG_APRS, ...), e.g.
 *   TA1ABC-9>APRS,WIDE1-1*,WIDE2-1: !4101.23N/02858.12E>comment [41.0205,28.9687]
 *
 * Not thread-safe: process() from one task; reset() must not race process().
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct aprs aprs_t;

aprs_t *aprs_create(void);
void aprs_destroy(aprs_t *a);
void aprs_reset(aprs_t *a);
/** Feed discriminator samples (48 kS/s). Any block size. */
void aprs_process(aprs_t *a, const float *x, size_t n);
/** Number of unique frames with a good FCS logged since create/reset. */
uint32_t aprs_frames_ok(aprs_t *a);

#ifdef __cplusplus
}
#endif
