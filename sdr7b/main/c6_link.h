/*
 * The SDIO link to the ESP32-C6 (esp_hosted transport), shared by Bluetooth and Wi-Fi.
 *
 * esp_hosted starts lazily (CONFIG_ESP_HOSTED_SDR7B_LAZY_INIT): the first user that needs the C6 calls
 * c6_link_up(). Starting it twice is harmless - the second caller finds it up. Once up, it stays up until the board
 * restarts (or a C6 reset / firmware install takes it down, after which c6_link_up() brings it back).
 * Thread-safe (mutex); blocks up to timeout_ms. Never call it from the LVGL task.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Start esp_hosted if needed (refused below min_free_internal bytes of internal heap / an 8 KB block) and wait for
 * the C6 transport. ESP_OK = up; ESP_ERR_NO_MEM = not enough internal RAM (why says how much there is);
 * ESP_ERR_TIMEOUT = the C6 did not answer; ESP_FAIL = esp_hosted init failed. why may be NULL. */
esp_err_t c6_link_up(size_t min_free_internal, uint32_t timeout_ms, char *why, size_t why_cap);
/** esp_hosted was started this boot. */
bool c6_link_started(void);
/** The transport is up now. */
bool c6_link_is_up(void);

#ifdef __cplusplus
}
#endif
