/*
 * AIS receiver (ITU-R M.1371): both VHF channels, 87B = 161.975 MHz and
 * 88B = 162.025 MHz, from one 960 kS/s CU8 IQ stream.
 *
 * Chain: shared NCO + /5 FIR (960k -> 192k), per channel NCO + /4 FIR
 * (192k -> 48k, 5 samples/symbol), FM discriminator, 5 symbol phases decoded
 * in parallel (NRZI, HDLC, de-stuffing, CRC-16 X.25), dedupe, message decode
 * (types 1-5, 18, 19, 21, 24) into a vessel table.
 *
 * Threading: ais_process()/ais_reset() from the DSP task; the getters may be
 * called from any task (short critical sections).
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define AIS_MAX_VESSELS 128

typedef struct {
    uint32_t mmsi;
    char name[21];        /* trimmed, "" if unknown */
    char callsign[8];     /* "" if unknown */
    uint8_t ship_type;    /* 0 = unknown */
    double lat, lon;      /* degrees, N / E positive */
    bool has_pos;
    float sog_kt, cog_deg; /* < 0 = not available */
    int16_t heading;      /* 511 = n/a */
    uint8_t msg_type_last;
    uint32_t msgs;
    uint32_t last_seen_ms;
    /* extras */
    char dest[21];        /* type 5 destination, "" if unknown */
    char channel;         /* 'A' or 'B': channel of the last message */
} ais_vessel_t;

typedef struct ais ais_t;

ais_t *ais_create(void);     /* input: CU8 IQ at 960,000 S/s */
void ais_destroy(ais_t *a);
void ais_reset(ais_t *a);    /* clears DSP state, vessel table and stats */

/* off_a_hz / off_b_hz: offsets of channel A (161.975 MHz) and B (162.025 MHz)
 * from the tuner centre (e.g. +175000 / +225000 when tuned to 161.800 MHz).
 * Any byte count is accepted; frames may straddle calls. */
void ais_process(ais_t *a, const uint8_t *iq, size_t bytes, int32_t off_a_hz, int32_t off_b_hz,
                 uint32_t now_ms);

/* Most recently seen first; vessels not heard for > 10 min are skipped. */
size_t ais_get_vessels(ais_t *a, ais_vessel_t *out, size_t max, uint32_t now_ms);

/* frames_ok: unique frames passing CRC; crc_errors: frames with a clean
 * preamble + flag that failed CRC on every symbol phase. Either may be NULL. */
void ais_get_stats(ais_t *a, uint32_t *frames_ok, uint32_t *crc_errors);

#ifdef __cplusplus
}
#endif
