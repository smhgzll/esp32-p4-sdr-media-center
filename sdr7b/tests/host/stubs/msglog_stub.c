/* Host stand-in for main/msglog.c: records the messages for test assertions. */
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "msglog.h"

msg_entry_t g_msgs[512];
size_t g_msg_count;

void msglog_init(void) { g_msg_count = 0; }

const char *msglog_src_name(msg_src_t src)
{
    static const char *names[MSG_SRC_COUNT] = {"SYS", "RDS", "APRS", "POCSAG", "ACARS", "ADS-B", "AIS", "ISM"};
    return src < MSG_SRC_COUNT ? names[src] : "?";
}

void msglog_add(msg_src_t src, const char *fmt, ...)
{
    char text[MSGLOG_TEXT_MAX];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(text, sizeof(text), fmt, ap);
    va_end(ap);
    if (g_msg_count < sizeof(g_msgs) / sizeof(g_msgs[0])) {
        msg_entry_t *e = &g_msgs[g_msg_count++];
        e->seq = (uint32_t)g_msg_count;
        e->src = src;
        snprintf(e->text, sizeof(e->text), "%s", text);
    }
    printf("  [%s] %s\n", msglog_src_name(src), text);
}

size_t msglog_read_since(uint32_t after_seq, msg_entry_t *out, size_t max)
{
    size_t n = 0;
    for (size_t i = after_seq; i < g_msg_count && n < max; i++) out[n++] = g_msgs[i];
    return n;
}
