#include "msglog.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"

#define LOG_DEPTH 256

static msg_entry_t *s_ring;
static uint32_t s_seq;
static SemaphoreHandle_t s_mtx;
static volatile bool s_mute;

void msglog_mute(bool mute)
{
    s_mute = mute;
}

void msglog_init(void)
{
    if (s_ring) {
        return;
    }
    s_ring = heap_caps_calloc(LOG_DEPTH, sizeof(msg_entry_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_mtx = xSemaphoreCreateMutex();
}

const char *msglog_src_name(msg_src_t src)
{
    static const char *names[MSG_SRC_COUNT] = {"SYS", "RDS", "APRS", "POCSAG", "ACARS", "ADS-B", "AIS", "ISM"};
    return src < MSG_SRC_COUNT ? names[src] : "?";
}

void msglog_add(msg_src_t src, const char *fmt, ...)
{
    if (!s_ring) {
        return;
    }
    char text[MSGLOG_TEXT_MAX];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(text, sizeof(text), fmt, ap);
    va_end(ap);
    for (char *p = text; *p; p++) {
        if ((unsigned char)*p < 0x20 || (unsigned char)*p > 0x7E) {
            *p = (*p == '\n') ? ' ' : '?';
        }
    }
    const uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    const uint32_t seq = ++s_seq;
    msg_entry_t *e = &s_ring[seq % LOG_DEPTH];
    e->seq = seq;
    e->t_ms = now;
    e->src = src;
    memcpy(e->text, text, sizeof(text));
    xSemaphoreGive(s_mtx);
    if (!s_mute) {
        printf("[%s] %s\n", msglog_src_name(src), text);
    }
}

size_t msglog_read_since(uint32_t after_seq, msg_entry_t *out, size_t max)
{
    if (!s_ring || max == 0) {
        return 0;
    }
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    uint32_t first = after_seq + 1;
    if (s_seq >= LOG_DEPTH && first <= s_seq - LOG_DEPTH) {
        first = s_seq - LOG_DEPTH + 1;
    }
    size_t n = 0;
    for (uint32_t q = first; q <= s_seq && n < max; q++) {
        out[n++] = s_ring[q % LOG_DEPTH];
    }
    xSemaphoreGive(s_mtx);
    return n;
}
