/*
 * ESP32-C6 firmware checks: what the experimental C6 image carried by this firmware is, whether it is intact, and
 * whether installing it is allowed now. Pure logic (the SHA-256 is passed in) so the rules are tested on a PC.
 *
 * Installation is allowed only when every check passes - the C6 answers over SDIO (so the OTA path works), the
 * carried image is a complete, intact c6_firmware image for the ESP32-C6, and the user has confirmed a verified
 * UART backup of the original C6 flash (docs/BLUETOOTH.md). Otherwise the C6 firmware is left untouched and the
 * blockers are listed.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define C6_IMG_MAX_BYTES (1536u * 1024u) /* one OTA slot of the C6 (Waveshare factory and c6_firmware layouts) */
#define C6_CHIP_ID 0x000D

typedef void (*c6_sha256_fn)(const uint8_t *data, size_t len, uint8_t out[32]);

typedef struct {
    bool present;      /* an image is linked into this firmware */
    bool header_ok;    /* ESP image, ESP32-C6, app descriptor, project network_adapter */
    bool hash_ok;      /* the appended SHA-256 matches the image */
    char version[32];  /* app descriptor version, "1.5.4" */
    char idf[32];      /* ESP-IDF it was built with */
    char project[32];
    uint32_t size;
    uint8_t sha256[32];/* of the whole file */
    const char *error; /* first failed check */
} c6_image_info_t;

/** Parses and verifies an image (sha may be NULL: no hash check, hash_ok stays false). */
void c6_image_check(const uint8_t *img, size_t len, c6_sha256_fn sha, c6_image_info_t *out);

typedef struct {
    bool transport_up;       /* SDIO link to the C6 answers */
    bool version_known;      /* the C6 answered the firmware version request (OTA uses the same RPC path) */
    char running[32];        /* version the C6 reports */
    bool hci_ok;             /* the BLE controller answers HCI */
    bool cis_central;        /* LE feature bit 28 - LE Audio CIS link layer present */
    bool soft_br;            /* Classic (Soft-BR) vendor ping answered */
    bool recovery_confirmed; /* the user confirmed a verified UART backup of the original C6 flash */
    bool on_trial;           /* a freshly installed image has not confirmed itself yet */
    c6_image_info_t image;
} c6_facts_t;

#define C6_MAX_BLOCKERS 8
typedef struct {
    bool install_allowed;
    bool already_running;    /* the C6 already runs the carried version */
    int nblockers;
    const char *blockers[C6_MAX_BLOCKERS];
} c6_verdict_t;

void c6_verdict(const c6_facts_t *f, c6_verdict_t *v);

/** Leading "major.minor.patch" of a version string (e.g. "release/ng-v1.0.2-330-g83" -> 1.0.2); false if none. */
bool c6_parse_version(const char *s, int *maj, int *min, int *pat);

#ifdef __cplusplus
}
#endif
