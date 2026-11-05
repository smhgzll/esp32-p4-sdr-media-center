/*
 * POCSAG pager decoder (512 / 1200 / 2400 baud, auto-detected) from the NFM
 * "raw" tap (discriminator, 48 kS/s, +-5 kHz = +-1.0).
 *
 * Three rate detectors run in parallel, each with a bit-length moving-average
 * matched filter, a decision-directed slicer threshold (tracks DC from
 * frequency error), a bit-clock PLL, preamble detection, sync-word search in
 * both polarities and BCH(31,21) + parity decoding with up to 2-bit
 * correction. Each message is logged via msglog_add(MSG_POCSAG, ...):
 *   "1234567/3 ALPHA 1200: text", "1234567/0 NUM 512: 0123 456",
 *   "1234567/1 TONE 2400" (address only).
 *
 * Not thread-safe: process() from one task; reset() must not race process().
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct pocsag pocsag_t;

pocsag_t *pocsag_create(void);
void pocsag_destroy(pocsag_t *p);
void pocsag_reset(pocsag_t *p);
/** Feed discriminator samples (48 kS/s). Any block size. */
void pocsag_process(pocsag_t *p, const float *x, size_t n);
/** Number of messages logged since create/reset. */
uint32_t pocsag_msgs_ok(pocsag_t *p);

#ifdef __cplusplus
}
#endif
