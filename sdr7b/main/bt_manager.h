/*
 * Bluetooth manager: the one place that owns the ESP32-C6 link, the Bluetooth hosts and the radio.
 *
 * Every Bluetooth action (switching on, scanning, pairing, connecting, disconnecting, forgetting, the C6 firmware
 * check and install) runs on its worker task, one at a time - the C6 serves one audio device at a time and the two
 * audio hosts (LE Audio: p4_le_audio, Classic A2DP: p4_bt_classic) do not know about each other. The UI and the
 * console only queue requests and read status snapshots; nothing here blocks them.
 *
 * Operating modes (who owns the C6's HCI channel):
 *   STANDARD      - no audio host. The SDIO link may be up (firmware checks); the HCI channel is free for a
 *                   future BLE host (HID gamepads, keyboards, sensors).
 *   LE AUDIO      - the LE Audio host (BAP unicast client, CSIP, LC3) owns HCI.
 *   CLASSIC AUDIO - the experimental Classic host (A2DP source, SBC, AVRCP) owns HCI.
 * A mode change with a device connected is refused unless forced (the device is then disconnected and the user
 * was asked). Hosts cannot be unloaded: once an audio host ran, STANDARD frees the HCI channel after a restart.
 *
 * Both audio hosts need the experimental C6 firmware (esp32-p4-c6-le-audio); with the Waveshare factory C6
 * firmware they report "not supported" and the firmware page explains why and what is needed.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "bt_audio_sink.h"
#include "bt_firmware.h"
#include "bt_sm.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    BT_MODE_STANDARD = 0,
    BT_MODE_LE_AUDIO,
    BT_MODE_CLASSIC,
    BT_MODE_COUNT,
} bt_mode_t;

/* what a scanned device advertises / its class says (not a promise that audio works) */
enum {
    BT_CAP_LE_AUDIO = 1 << 0,      /* LE Audio services (PACS/ASCS/CAS) advertised */
    BT_CAP_CLASSIC_AUDIO = 1 << 1, /* Classic, class of device audio / rendering: likely an A2DP sink */
    BT_CAP_HID = 1 << 2,           /* HID (BLE HID service / appearance, or Classic peripheral class) */
    BT_CAP_BLE = 1 << 3,           /* plain BLE device */
    BT_CAP_AUDIO_HINT = 1 << 4,    /* audio-looking BLE advertisement without LE Audio (e.g. a Classic headset) */
};

#define BT_MAX_DEVICES 20

typedef struct {
    char name[40];
    char addr[20];
    bt_mode_t transport;   /* BT_MODE_LE_AUDIO (BLE) or BT_MODE_CLASSIC */
    uint8_t caps;          /* BT_CAP_* */
    int8_t rssi;           /* dBm, 0 = not seen in the last scan (remembered device) */
    bool bonded;           /* a pairing key is stored */
    bool usable;           /* can play audio in its transport's mode */
    bool connected;
    /* connect data */
    uint8_t addr_type;
    uint8_t bd[6];
    uint16_t clock_offset;
    uint8_t psr;
    uint32_t cod;
} bt_device_t;

typedef struct {
    bool enabled;
    bt_mode_t mode;
    bt_state_t state;
    bool auto_reconnect;
    int volume;                 /* 0..100 */
    /* C6 link and firmware */
    bool transport_init;        /* esp_hosted started this boot */
    bool transport_up;
    char c6_version[32];        /* "" = unknown */
    bt_fw_probe_t probe;
    bool le_host, classic_host; /* host initialised this boot */
    bool le_supported, classic_supported;
    bool restart_needed;        /* a change takes full effect after a restart (see bt_manager.h) */
    c6_verdict_t fw_verdict;
    bool fw_checked;
    int fw_progress;            /* -1 = no install running */
    /* connection */
    char dev_name[40];
    char dev_addr[20];
    const char *transport_name; /* "LE Audio" / "Classic A2DP" */
    const char *codec;          /* "LC3" / "SBC" */
    uint32_t sample_rate;
    int channels;
    uint32_t bitrate_kbps;
    char codec_cfg[64];         /* "bitpool 32, 128 B/frame" / "10 ms, 120 B/ch, 2 CIS" */
    int battery_pct;            /* -1 = not reported */
    int rssi;
    uint32_t pkts_sent, pkts_lost;
    float pkt_loss_pct;
    bt_sink_stats_t sink;
    char msg[128];              /* what the manager did or why it refused */
    uint32_t gen;               /* changes with every state / list change */
    int ndev;
    uint32_t list_gen;
} bt_status_t;

/** Starts the worker (call once from app_main, early: if Bluetooth was left on, the C6 link comes up while the
 *  internal heap is still unfragmented). Does nothing else while Bluetooth is off. */
esp_err_t bt_manager_start(void);

/* requests (queued; false = the queue is full) */
bool bt_manager_set_enabled(bool on);
bool bt_manager_set_mode(bt_mode_t m, bool force);
bool bt_manager_scan(void);
bool bt_manager_connect(int index, bool force);
/** Classic device by address ("AA:BB:CC:DD:EE:FF", as a PC or phone shows it) - for headphones the inquiry does
 *  not find. Adds it to the list and pages it (it must be in pairing mode for a first pairing). */
bool bt_manager_connect_addr(const char *addr, bool force);
bool bt_manager_disconnect(void);
bool bt_manager_forget(int index); /* -1 = every remembered device */
bool bt_manager_reconnect_now(void);
void bt_manager_set_auto_reconnect(bool on);
void bt_manager_set_volume(int pct);
bool bt_manager_fw_check(void);
/** Installs the carried C6 image; confirm must be "INSTALL" and the last check must have allowed it. */
bool bt_manager_fw_install(const char *confirm);

/* snapshots (any task) */
void bt_manager_get_status(bt_status_t *out);
int bt_manager_get_devices(bt_device_t *out, int max);
bool bt_manager_enabled(void);
/** A C6 firmware install (or its reboot) is in progress: nobody else may reset the C6 now (Wi-Fi checks this). */
bool bt_manager_c6_busy(void);
/** A Bluetooth device accepts audio right now. */
bool bt_manager_streaming(void);
const char *bt_mode_name(bt_mode_t m);
/** Classic link diagnostics / traces for `bt diag` (no keys, no addresses). */
void bt_manager_print_diag(void);

/** NVS housekeeping (preferences, bonds, crash guard) - call periodically from a task with an internal stack
 *  (the UI timer does). */
void bt_manager_service(void);

/* used by bt_firmware.c */
bool bt_manager_transport_initialised(void);

#ifdef __cplusplus
}
#endif
