#include "bt_sm.h"

#include <string.h>

void bt_sm_init(bt_sm_t *m, bool auto_reconnect)
{
    memset(m, 0, sizeof(*m));
    m->st = BT_ST_DISABLED;
    m->auto_reconnect = auto_reconnect;
}

uint32_t bt_sm_backoff_ms(uint32_t attempt)
{
    uint32_t d = BT_SM_BACKOFF_MIN_MS;
    while (attempt-- > 0 && d < BT_SM_BACKOFF_MAX_MS) {
        d *= 2;
    }
    return d > BT_SM_BACKOFF_MAX_MS ? BT_SM_BACKOFF_MAX_MS : d;
}

static void go_reconnect_or_ready(bt_sm_t *m, uint32_t now)
{
    if (m->auto_reconnect && m->have_target && !m->user_disconnected) {
        m->st = BT_ST_RECONNECTING;
        m->next_retry_ms = now + bt_sm_backoff_ms(m->attempts);
    } else {
        m->st = BT_ST_READY;
    }
}

bool bt_sm_event(bt_sm_t *m, bt_event_t ev, uint32_t now)
{
    const bt_state_t s = m->st;
    if (ev == BT_EV_DISABLE) {
        if (s == BT_ST_FW_UPDATE) {
            return false; /* never in the middle of a C6 update */
        }
        m->st = BT_ST_DISABLED;
        m->attempts = 0;
        return true;
    }
    switch (s) {
    case BT_ST_DISABLED:
        if (ev == BT_EV_ENABLE) {
            m->st = BT_ST_INITIALIZING;
            return true;
        }
        return false;
    case BT_ST_INITIALIZING:
        if (ev == BT_EV_INIT_OK) {
            go_reconnect_or_ready(m, now);
            if (m->st == BT_ST_RECONNECTING) {
                m->next_retry_ms = now; /* first attempt right away */
            }
            return true;
        }
        if (ev == BT_EV_INIT_FAIL) {
            m->st = BT_ST_ERROR;
            m->errors++;
            return true;
        }
        return false;
    case BT_ST_ERROR:
        if (ev == BT_EV_ENABLE) {
            m->st = BT_ST_INITIALIZING;
            return true;
        }
        if (ev == BT_EV_FW_BEGIN) {
            m->st = BT_ST_FW_UPDATE;
            return true;
        }
        return false;
    case BT_ST_READY:
        switch (ev) {
        case BT_EV_SCAN:
            m->st = BT_ST_SCANNING;
            return true;
        case BT_EV_CONNECT:
            m->st = BT_ST_CONNECTING;
            m->user_disconnected = false;
            return true;
        case BT_EV_RETRY:
            if (!m->have_target) {
                return false;
            }
            m->user_disconnected = false;
            m->attempts = 0;
            m->st = BT_ST_RECONNECTING;
            m->next_retry_ms = now;
            return true;
        case BT_EV_FW_BEGIN:
            m->st = BT_ST_FW_UPDATE;
            return true;
        case BT_EV_CONNECTED: /* a host reconnected a saved device by itself (LE Audio background reconnect) */
            m->st = BT_ST_CONNECTED;
            m->have_target = true;
            m->attempts = 0;
            m->user_disconnected = false;
            return true;
        default:
            return false;
        }
    case BT_ST_SCANNING:
        if (ev == BT_EV_SCAN_DONE) {
            m->st = BT_ST_READY;
            return true;
        }
        return false;
    case BT_ST_CONNECTING:
    case BT_ST_PAIRING:
        switch (ev) {
        case BT_EV_PAIRING:
            m->st = BT_ST_PAIRING;
            return true;
        case BT_EV_CONNECTED:
            m->st = BT_ST_CONNECTED;
            m->have_target = true;
            m->attempts = 0;
            return true;
        case BT_EV_CONNECT_FAIL:
            m->st = BT_ST_READY;
            m->errors++;
            return true;
        default:
            return false;
        }
    case BT_ST_CONNECTED:
    case BT_ST_STREAMING:
        switch (ev) {
        case BT_EV_STREAM_UP:
            m->st = BT_ST_STREAMING;
            return true;
        case BT_EV_STREAM_DOWN:
            m->st = BT_ST_CONNECTED;
            return true;
        case BT_EV_DISCONNECT:
            m->st = BT_ST_DISCONNECTING;
            m->user_disconnected = true;
            return true;
        case BT_EV_LINK_LOST:
            m->link_losses++;
            m->attempts = 0;
            go_reconnect_or_ready(m, now);
            return true;
        case BT_EV_CONNECTED:
            return true;
        default:
            return false;
        }
    case BT_ST_DISCONNECTING:
        if (ev == BT_EV_DISCONNECTED) {
            m->st = BT_ST_READY;
            return true;
        }
        return false;
    case BT_ST_RECONNECTING:
        switch (ev) {
        case BT_EV_CONNECTED:
            m->st = BT_ST_CONNECTED;
            m->attempts = 0;
            return true;
        case BT_EV_CONNECT_FAIL:
            m->attempts++;
            m->next_retry_ms = now + bt_sm_backoff_ms(m->attempts);
            return true;
        case BT_EV_RETRY:
            m->next_retry_ms = now;
            return true;
        case BT_EV_DISCONNECT:
            m->user_disconnected = true;
            m->st = BT_ST_READY;
            return true;
        case BT_EV_SCAN:
            m->st = BT_ST_SCANNING; /* reconnecting resumes only on request or at the next link loss */
            return true;
        case BT_EV_CONNECT:
            m->st = BT_ST_CONNECTING;
            return true;
        case BT_EV_PAIRING:
            return true;
        default:
            return false;
        }
    case BT_ST_FW_UPDATE:
        if (ev == BT_EV_FW_END) {
            m->st = BT_ST_READY;
            return true;
        }
        return false;
    default:
        return false;
    }
}

bool bt_sm_retry_due(const bt_sm_t *m, uint32_t now)
{
    return m->st == BT_ST_RECONNECTING && (int32_t)(now - m->next_retry_ms) >= 0;
}

bt_mode_change_t bt_sm_mode_change(bt_state_t s, bool force)
{
    if (bt_state_busy(s) && s != BT_ST_INITIALIZING) {
        return BT_MODE_CHANGE_BUSY;
    }
    if (bt_state_linked(s) || s == BT_ST_RECONNECTING) {
        return force ? BT_MODE_CHANGE_DISCONNECT : BT_MODE_CHANGE_BUSY;
    }
    return BT_MODE_CHANGE_OK;
}

bool bt_state_busy(bt_state_t s)
{
    return s == BT_ST_INITIALIZING || s == BT_ST_SCANNING || s == BT_ST_PAIRING || s == BT_ST_CONNECTING ||
           s == BT_ST_DISCONNECTING || s == BT_ST_FW_UPDATE;
}

bool bt_state_linked(bt_state_t s)
{
    return s == BT_ST_CONNECTED || s == BT_ST_STREAMING;
}

const char *bt_state_name(bt_state_t s)
{
    static const char *n[BT_ST_COUNT] = {"disabled", "initializing", "ready", "scanning", "pairing", "connecting",
                                         "connected", "streaming", "disconnecting", "reconnecting", "error",
                                         "firmware update"};
    return (unsigned)s < BT_ST_COUNT ? n[s] : "?";
}

const char *bt_event_name(bt_event_t e)
{
    static const char *n[BT_EV_COUNT] = {"enable", "disable", "init ok", "init fail", "scan", "scan done",
                                         "connect", "pairing", "connected", "connect fail", "stream up",
                                         "stream down", "disconnect", "disconnected", "link lost", "retry",
                                         "fw begin", "fw end"};
    return (unsigned)e < BT_EV_COUNT ? n[e] : "?";
}
