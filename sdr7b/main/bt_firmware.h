/*
 * ESP32-C6 co-processor firmware management for Bluetooth audio.
 *
 * Reads what the C6 runs (version over esp_hosted RPC, capabilities over HCI), verifies the experimental C6 image
 * this firmware carries (bt_c6/, built from esp32-p4-c6-le-audio with RESULT: PASS) and installs it ONLY on an
 * explicit user request after every check of bt_fwcheck.h has passed. Never at start-up.
 *
 * Recovery (docs/BLUETOOTH.md): the C6 UART is on the 4-pin H4 socket (IO9, GND, U0RXD, U0TXD). bt_fw_c6_reset()
 * pulses the C6 EN line (P4 GPIO54) so that, with IO9 held low on H4, the C6 starts its ROM download mode for
 * esptool (backup: read_flash, restore: write_flash). It refuses while the esp_hosted transport owns the line.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "bt_fwcheck.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    bool done;           /* a probe ran */
    bool hci_ok;         /* the controller answered HCI Reset */
    uint8_t hci_version;
    uint16_t manufacturer;
    uint16_t lmp_subversion;
    uint8_t le_features[8];
    bool cis_central;    /* LE feature bit 28 */
    bool soft_br;        /* 'BRC6' vendor ping (Classic over the BLE radio) */
} bt_fw_probe_t;

/** The C6 image carried by this firmware (NULL / 0 when built without it). */
void bt_fw_image(const uint8_t **img, size_t *len);
/** Parsed and SHA-256-verified image info (verified once, then cached). */
const c6_image_info_t *bt_fw_image_info(void);

/** Version the C6 reports over esp_hosted RPC; transport must be up. */
esp_err_t bt_fw_read_version(char *out, size_t cap);

/** HCI probe with only standard commands (Reset, Read Local Version, LE Read Local Supported Features); the
 *  Classic vendor ping is sent only when the controller reports CIS Central (the experimental firmware).
 *  Must not run while an audio host owns the HCI channel. */
esp_err_t bt_fw_probe(bt_fw_probe_t *out);

/** C6 EN pulse for UART recovery (download mode needs IO9 low on H4). ESP_ERR_INVALID_STATE while the transport is
 *  initialised (it owns the reset line). */
esp_err_t bt_fw_c6_reset(void);

/** Sends the carried image over esp_hosted OTA. The caller checked c6_verdict() and the user confirmed.
 *  progress: 0..100. ESP_OK = the C6 verified the image and restarts into it. */
esp_err_t bt_fw_install(void (*progress)(int pct, void *ctx), void *ctx);

/** Recovery confirmation (NVS, cached in RAM): the user made and verified a UART backup of the original C6 flash.
 *  load: at start (internal stack); set: from the UI / console (internal stack). */
void bt_fw_load_prefs(void);
bool bt_fw_recovery_confirmed(void);
void bt_fw_set_recovery_confirmed(bool on);

#ifdef __cplusplus
}
#endif
