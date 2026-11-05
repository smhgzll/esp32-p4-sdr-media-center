/*
 * ACARS (ARINC 618 VHF air/ground datalink) decoder.
 *
 * Input is the AM "raw" tap: envelope magnitude at 48 kS/s, with DC.
 * 2400 bit/s MSK (1200 / 2400 Hz audio tones) is demodulated coherently
 * around 1800 Hz with a combined carrier/bit-clock loop (as acarsdec),
 * then 7-bit odd-parity characters are framed (SYN SYN SOH ... ETX/ETB BCS)
 * and checked with the CRC-16 block check sequence. One msglog line per
 * valid block.
 *
 * acars_process()/acars_reset() run in the DSP task.
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct acars acars_t;

acars_t *acars_create(void);
void acars_destroy(acars_t *a);
void acars_reset(acars_t *a);
void acars_process(acars_t *a, const float *env, size_t n);
/** Number of CRC-valid blocks decoded since create (not cleared by reset). */
uint32_t acars_msgs_ok(acars_t *a);

#ifdef __cplusplus
}
#endif
