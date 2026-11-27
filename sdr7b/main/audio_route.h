/*
 * Audio output selection: which of the on-board speaker, the PCM5102A and Bluetooth play, and what happens while
 * a selected Bluetooth device is away. Pure logic (no I/O) so it can be tested on a PC; audio_out.c applies it.
 *
 * Rules
 *  - The user selects any combination of outputs (bit mask). An output plays when it is selected and available:
 *    the speaker always is, the PCM5102A when it is sensed or forced, Bluetooth when a device streams.
 *  - Without Bluetooth in the selection, nothing available falls back to the speaker (the pre-Bluetooth rule:
 *    PCM5102A chosen but unplugged plays on the speaker).
 *  - With Bluetooth in the selection and no selected output available, the fallback setting decides. The default
 *    keeps headphone audio private: silence while waiting for the device to come back. The speaker is used only
 *    when the user chose that fallback.
 *  - Bluetooth switched off by the user counts as not selected.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum {
    AUDIO_OUT_SPEAKER = 1 << 0,
    AUDIO_OUT_DAC = 1 << 1,
    AUDIO_OUT_BT = 1 << 2,
    AUDIO_OUT_ALL = 7,
};

typedef enum {
    AUDIO_FB_WAIT = 0,  /* silence, reconnect the Bluetooth device (default) */
    AUDIO_FB_MUTE,      /* silence, no automatic reconnect */
    AUDIO_FB_SPEAKER,   /* on-board speaker until the device is back */
    AUDIO_FB_DAC,       /* PCM5102A until the device is back (silence without a PCM5102A) */
    AUDIO_FB_COUNT,
} audio_fallback_t;

typedef struct {
    uint8_t selected;   /* AUDIO_OUT_* chosen by the user */
    bool dac_present;   /* PCM5102A sensed or forced */
    bool bt_enabled;    /* Bluetooth switched on */
    bool bt_streaming;  /* a Bluetooth device accepts audio */
    audio_fallback_t fallback;
} audio_route_in_t;

typedef struct {
    uint8_t active;     /* AUDIO_OUT_* that play */
    bool fallback;      /* the fallback rule decided (a selected Bluetooth device is away) */
    bool want_reconnect;/* the fallback asks for the Bluetooth device to be reconnected */
} audio_route_out_t;

audio_route_out_t audio_route_resolve(const audio_route_in_t *in);
const char *audio_fallback_name(audio_fallback_t f);
/** "speaker + Bluetooth", "silence" ... */
void audio_outputs_text(uint8_t mask, char *buf, int cap);

#ifdef __cplusplus
}
#endif
