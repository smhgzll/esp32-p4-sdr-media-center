/*
 * DAB (ETSI EN 300 401) channel coding helpers: the K=7 rate-1/4 mother
 * convolutional code (generators 0133, 0171, 0145, 0133 octal), puncturing
 * vectors PI1..PI24 / VT, EEP and UEP protection profiles, a soft-decision
 * Viterbi decoder, the energy-dispersal PRBS and the FIB CRC-16.
 *
 * Soft bits are int8: positive = bit 0, negative = bit 1, 0 = erasure.
 * Plain C, no FreeRTOS dependency (host-testable).
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Puncturing description of one convolutionally coded block:
 * seg[i].blocks blocks of 128 mother-code bits (32 info bits) punctured with
 * PI seg[i].pi, then the 24 tail bits punctured with VT (12 bits kept), then
 * `padding` unused bits (UEP only). */
typedef struct {
    struct {
        uint16_t blocks;
        uint8_t pi; /* 1..24 */
    } seg[4];
    uint8_t nseg;
    uint16_t padding;
} dab_punct_t;

/** Number of information bits (excl. tail) = 32 * sum(blocks). */
int dab_punct_info_bits(const dab_punct_t *p);
/** Number of transmitted (punctured) bits incl. tail, excl. padding. */
int dab_punct_coded_bits(const dab_punct_t *p);

/** FIC (Mode I): 21 x PI16, 3 x PI15, tail (2304 coded bits -> 768 info bits). */
void dab_punct_fic(dab_punct_t *p);
/** EEP: option 0 = A, 1 = B; level 1..4; size in CU. Returns bitrate kbit/s
 *  (0 if the combination is invalid). */
int dab_punct_eep(dab_punct_t *p, int option, int level, int size_cu);
/** UEP (short form) table index 0..63. Returns bitrate, fills size/level. */
int dab_punct_uep(dab_punct_t *p, int index, int *size_cu, int *level);

/** Re-inserts erasures: in = coded soft bits (dab_punct_coded_bits(p)),
 *  out = 4 * (info_bits + 6) mother-code soft bits. */
void dab_depuncture(const dab_punct_t *p, const int8_t *in, int8_t *out);
/** Test helper: punctures 4*(info+6) mother bits (0/1 bytes) -> coded bits. */
int dab_puncture(const dab_punct_t *p, const uint8_t *in, uint8_t *out);
/** Test helper: mother-code encoder. bits: nbits 0/1 bytes; out: 4*(nbits+6)
 *  0/1 bytes (6 zero tail bits appended). */
void dab_conv_encode(const uint8_t *bits, int nbits, uint8_t *out);

typedef struct dab_viterbi dab_viterbi_t;

/** max_bits: largest number of information bits per decode call. */
dab_viterbi_t *dab_viterbi_create(int max_bits);
void dab_viterbi_destroy(dab_viterbi_t *v);
/** soft: 4*(nbits+6) depunctured soft bits (trellis terminated by 6 zero
 *  tail bits). out: nbits/8 bytes MSB first (nbits must be a multiple of 8).
 *  Returns the final path metric margin (larger = more confident). */
int dab_viterbi_decode(dab_viterbi_t *v, const int8_t *soft, int nbits, uint8_t *out);

/** Energy dispersal: XORs bytes with the PRBS (x^9+x^5+1, all-ones start). */
void dab_prbs_xor(uint8_t *data, size_t bytes);

/** CRC-16-CCITT (init 0xFFFF, result inverted) as used for FIBs. */
uint16_t dab_crc16(const uint8_t *data, size_t len);
/** True if 32-byte FIB passes the CRC (bytes 30..31). */
bool dab_fib_crc_ok(const uint8_t *fib);

#ifdef __cplusplus
}
#endif
