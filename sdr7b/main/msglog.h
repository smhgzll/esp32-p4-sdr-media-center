/*
 * Thread-safe log of decoded messages (RDS, APRS, POCSAG, ACARS, ADS-B,
 * AIS, ISM). Decoders call msglog_add() from the DSP task; the UI reads
 * entries newer than a sequence number. Each entry is also printed on the
 * serial console.
 */
#pragma once

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    MSG_SYS = 0,
    MSG_RDS,
    MSG_APRS,
    MSG_POCSAG,
    MSG_ACARS,
    MSG_ADSB,
    MSG_AIS,
    MSG_ISM,
    MSG_SRC_COUNT
} msg_src_t;

#define MSGLOG_TEXT_MAX 200

typedef struct {
    uint32_t seq;      /* monotonic, starts at 1 */
    uint32_t t_ms;     /* ms since boot */
    msg_src_t src;
    char text[MSGLOG_TEXT_MAX];
} msg_entry_t;

void msglog_init(void);

/** printf-style; text is truncated to MSGLOG_TEXT_MAX-1. ASCII only please
 *  (the UI font has no glyphs beyond 0x7E - map other chars to '?' or ASCII). */
void msglog_add(msg_src_t src, const char *fmt, ...) __attribute__((format(printf, 2, 3)));

/** Copy up to max entries with seq > after_seq, oldest first. Returns count. */
size_t msglog_read_since(uint32_t after_seq, msg_entry_t *out, size_t max);

const char *msglog_src_name(msg_src_t src);

/** Stop echoing entries to the serial console (binary transfers). */
void msglog_mute(bool mute);

#ifdef __cplusplus
}
#endif
