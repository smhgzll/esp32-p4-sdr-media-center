/*
 * RDS (Radio Data System, EN 50067 / IEC 62106) decoder.
 *
 * Input is the WFM "mpx" tap: FM discriminator output at 240 kS/s, before
 * de-emphasis, +-75 kHz deviation = +-1.0.
 *
 * Chain: 19 kHz pilot PLL -> 57 kHz mixer locked to 3x pilot (free-running
 * NCO + Costas loop when there is no pilot) -> FIR/10 -> FIR/2 (12 kS/s)
 * -> Costas loop -> biphase matched filter -> Gardner timing (2375 Hz)
 * -> biphase pairing + differential decoding -> block sync with burst error
 * correction -> groups 0A/0B (PS, PTY, TP/TA/MS) and 2A/2B (RadioText).
 *
 * rds_process()/rds_reset() run in the DSP task; rds_get() may be called
 * from any task.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint16_t pi;
    uint8_t pty;
    bool tp, ta, ms;
    char ps[9];   /* 8 chars + NUL, ASCII, space padded; "" until first complete */
    char rt[65];  /* radiotext, trimmed; "" until available */
    bool valid;   /* synchronized and PI known */
    uint32_t groups_ok, blocks_bad;
} rds_info_t;

typedef struct rds rds_t;

rds_t *rds_create(void);
void rds_destroy(rds_t *r);
/** Called on retune: clears PS/RT/PI and sync. */
void rds_reset(rds_t *r);
void rds_process(rds_t *r, const float *mpx, size_t n);
/** Thread-safe snapshot. */
void rds_get(rds_t *r, rds_info_t *out);

#ifdef __cplusplus
}
#endif
