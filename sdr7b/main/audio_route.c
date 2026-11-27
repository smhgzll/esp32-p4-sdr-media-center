#include "audio_route.h"

#include <stdio.h>
#include <string.h>

audio_route_out_t audio_route_resolve(const audio_route_in_t *in)
{
    audio_route_out_t o = {0};
    uint8_t sel = in->selected & AUDIO_OUT_ALL;
    if (!in->bt_enabled) {
        sel &= (uint8_t)~AUDIO_OUT_BT;
    }
    uint8_t avail = AUDIO_OUT_SPEAKER;
    if (in->dac_present) {
        avail |= AUDIO_OUT_DAC;
    }
    if (in->bt_enabled && in->bt_streaming) {
        avail |= AUDIO_OUT_BT;
    }
    o.active = sel & avail;
    if (o.active) {
        return o;
    }
    if (!(sel & AUDIO_OUT_BT)) {
        o.active = AUDIO_OUT_SPEAKER; /* nothing selected or the PCM5102A is unplugged */
        return o;
    }
    o.fallback = true;
    switch (in->fallback) {
    case AUDIO_FB_SPEAKER:
        o.active = AUDIO_OUT_SPEAKER;
        o.want_reconnect = true;
        break;
    case AUDIO_FB_DAC:
        o.active = in->dac_present ? AUDIO_OUT_DAC : 0;
        o.want_reconnect = true;
        break;
    case AUDIO_FB_MUTE:
        o.active = 0;
        break;
    case AUDIO_FB_WAIT:
    default:
        o.active = 0;
        o.want_reconnect = true;
        break;
    }
    return o;
}

const char *audio_fallback_name(audio_fallback_t f)
{
    static const char *n[] = {"wait for Bluetooth (silence)", "mute", "on-board speaker", "PCM5102A"};
    return (unsigned)f < AUDIO_FB_COUNT ? n[f] : "?";
}

void audio_outputs_text(uint8_t mask, char *buf, int cap)
{
    if (cap <= 0) {
        return;
    }
    buf[0] = '\0';
    if (!(mask & AUDIO_OUT_ALL)) {
        snprintf(buf, cap, "silence");
        return;
    }
    static const char *n[] = {"speaker", "PCM5102A", "Bluetooth"};
    int len = 0;
    for (int i = 0; i < 3; i++) {
        if (mask & (1 << i)) {
            len += snprintf(buf + len, cap > len ? cap - len : 0, "%s%s", len ? " + " : "", n[i]);
        }
    }
}
