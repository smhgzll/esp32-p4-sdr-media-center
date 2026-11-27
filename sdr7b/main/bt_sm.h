/*
 * Bluetooth connection state machine of the Bluetooth manager (bt_manager.c). Pure logic, no RTOS: the manager
 * feeds it events (user requests and what the Bluetooth hosts report) and acts on the state; the host tests drive
 * it directly.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    BT_ST_DISABLED = 0,
    BT_ST_INITIALIZING,
    BT_ST_READY,
    BT_ST_SCANNING,
    BT_ST_PAIRING,
    BT_ST_CONNECTING,
    BT_ST_CONNECTED,
    BT_ST_STREAMING,
    BT_ST_DISCONNECTING,
    BT_ST_RECONNECTING,
    BT_ST_ERROR,
    BT_ST_FW_UPDATE,
    BT_ST_COUNT,
} bt_state_t;

typedef enum {
    BT_EV_ENABLE = 0,
    BT_EV_DISABLE,
    BT_EV_INIT_OK,
    BT_EV_INIT_FAIL,
    BT_EV_SCAN,
    BT_EV_SCAN_DONE,
    BT_EV_CONNECT,       /* user picked a device */
    BT_EV_PAIRING,       /* the host started pairing */
    BT_EV_CONNECTED,     /* link (and encryption) up */
    BT_EV_CONNECT_FAIL,
    BT_EV_STREAM_UP,
    BT_EV_STREAM_DOWN,
    BT_EV_DISCONNECT,    /* user request */
    BT_EV_DISCONNECTED,  /* disconnect finished */
    BT_EV_LINK_LOST,     /* the device went away on its own */
    BT_EV_RETRY,         /* reconnect timer fired / reconnect requested */
    BT_EV_FW_BEGIN,
    BT_EV_FW_END,
    BT_EV_COUNT,
} bt_event_t;

#define BT_SM_BACKOFF_MIN_MS 2000u
#define BT_SM_BACKOFF_MAX_MS 60000u

typedef struct {
    bt_state_t st;
    bool auto_reconnect;    /* user setting */
    bool user_disconnected; /* the last disconnect was asked for: no automatic reconnect until the next connect */
    bool have_target;       /* a remembered device to reconnect to */
    uint32_t attempts;      /* failed reconnect attempts in a row */
    uint32_t next_retry_ms; /* when the next reconnect attempt is due (RECONNECTING) */
    uint32_t link_losses;
    uint32_t errors;
} bt_sm_t;

void bt_sm_init(bt_sm_t *m, bool auto_reconnect);
/** Applies an event. Returns true when it was accepted (the state may stay the same), false when the event is not
 *  valid in the current state (the state is unchanged). */
bool bt_sm_event(bt_sm_t *m, bt_event_t ev, uint32_t now_ms);
/** Reconnect attempt due now (RECONNECTING and the backoff elapsed). */
bool bt_sm_retry_due(const bt_sm_t *m, uint32_t now_ms);
/** Delay before reconnect attempt n (0-based): 2 s doubling up to 60 s. */
uint32_t bt_sm_backoff_ms(uint32_t attempt);
/** A blocking radio operation runs in this state (scan, pairing, connect, disconnect, firmware update). */
bool bt_state_busy(bt_state_t s);
/** A device is connected (CONNECTED or STREAMING). */
bool bt_state_linked(bt_state_t s);
/** Changing the operating mode (who owns the C6's HCI channel) from this state:
 *  OK - nothing is connected or running; DISCONNECT - a device is connected or being reconnected, allowed only
 *  when the user confirmed (force) and then disconnected first; BUSY - a scan, pairing, connection or firmware
 *  update runs: refused, try again when it is done. */
typedef enum { BT_MODE_CHANGE_OK = 0, BT_MODE_CHANGE_DISCONNECT, BT_MODE_CHANGE_BUSY } bt_mode_change_t;
bt_mode_change_t bt_sm_mode_change(bt_state_t s, bool force);
const char *bt_state_name(bt_state_t s);
const char *bt_event_name(bt_event_t e);

#ifdef __cplusplus
}
#endif
