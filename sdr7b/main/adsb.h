/*
 * ADS-B / Mode S decoder for 1090 MHz.
 *
 * Input: CU8 IQ at 2,000,000 S/s, tuner centred on 1090 MHz. adsb_process()
 * runs on the DSP task; the getters may be called from any other task
 * (shared data is guarded by a spinlock, held only for short copies).
 *
 * Demodulator: magnitude LUT, preamble search with quiet-zone checks, and a
 * PPM bit slicer with decision feedback that copes with any sub-sample phase
 * (including the worst case of 0.5 sample). CRC-24 checked; DF17 frames with a
 * single bit error are repaired. Decodes DF17/18 (ident, airborne position
 * with CPR global/local decode, velocity), DF11 all-call, and DF0/4/5/16/20/21
 * (address/parity, only for aircraft already in the table; altitude from
 * DF0/4/16/20).
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ADSB_SAMPLE_RATE 2000000
#define ADSB_MAX_AIRCRAFT 64

typedef struct {
    uint32_t icao;            /* 24-bit address */
    char callsign[9];         /* trimmed, "" if unknown */
    int32_t altitude_ft;
    bool has_alt;
    float speed_kt;           /* ground speed (or airspeed for TC19 subtype 3/4) */
    float track_deg;          /* track (or heading for TC19 subtype 3/4) */
    int32_t vrate_fpm;
    bool has_vel;
    double lat, lon;
    bool has_pos;
    uint32_t msgs;
    uint32_t last_seen_ms;
} adsb_aircraft_t;

typedef struct adsb adsb_t;

/** Allocates all state (~160 KB incl. 128 KB magnitude LUT, PSRAM via dsp_alloc).
 *  Returns NULL on allocation failure. */
adsb_t *adsb_create(void);
void adsb_destroy(adsb_t *a);
/** Clears the aircraft table, demodulator state and statistics. Call from the
 *  task that runs adsb_process() (or while it is not running). */
void adsb_reset(adsb_t *a);
/** bytes = 2 * samples (an odd trailing byte is ignored). */
void adsb_process(adsb_t *a, const uint8_t *iq, size_t bytes, uint32_t now_ms);
/** Copies up to max aircraft, most recently seen first; entries older than 60 s
 *  are not returned. Returns the number copied. Single reader task only. */
size_t adsb_get_aircraft(adsb_t *a, adsb_aircraft_t *out, size_t max, uint32_t now_ms);
/** Receiver position, enables single-message (local) CPR decode. */
void adsb_set_receiver(adsb_t *a, double lat, double lon, bool valid);
void adsb_get_stats(adsb_t *a, uint32_t *preambles, uint32_t *frames_ok, uint32_t *frames_fixed);

/* ---- lower-level helpers (also used by the host test) ---- */

/** CRC-24 syndrome of a 56- or 112-bit frame: 0 for a valid DF11(IID 0)/17/18,
 *  the ICAO address for address/parity frames. */
uint32_t adsb_crc_syndrome(const uint8_t *msg, int bits);
/** Feeds one already-demodulated frame (7 or 14 bytes) through CRC check,
 *  error repair and decoding, exactly as the demodulator does. msg may be
 *  modified by the single-bit repair. Returns true if the frame was accepted. */
bool adsb_feed_frame(adsb_t *a, uint8_t *msg, int bits, uint32_t now_ms);
/** Decodes a 13-bit AC field (Q-bit 25 ft or Gillham 100 ft). Returns false if
 *  invalid / metric / not available. */
bool adsb_decode_ac13(uint32_t ac13, int32_t *alt_ft);

#ifdef __cplusplus
}
#endif
