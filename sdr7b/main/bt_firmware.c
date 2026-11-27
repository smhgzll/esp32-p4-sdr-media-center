/*
 * ESP32-C6 firmware management - see bt_firmware.h. Nothing here runs at start-up: every function is called from
 * the Bluetooth manager task on a user request.
 */
#include "bt_firmware.h"

#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "mbedtls/sha256.h"
#include "nvs.h"
#include "sdkconfig.h"

#include "esp_hosted_api.h"
#include "esp_hosted_cyberdeck.h"
#include "le_audio.h"

static const char *TAG = "bt_fw";

#if CONFIG_SDR7B_BT_EMBED_C6_IMAGE
extern const uint8_t c6_img_start[] asm("_binary_network_adapter_1_5_4_bin_start");
extern const uint8_t c6_img_end[] asm("_binary_network_adapter_1_5_4_bin_end");
#endif

void bt_fw_image(const uint8_t **img, size_t *len)
{
#if CONFIG_SDR7B_BT_EMBED_C6_IMAGE
    *img = c6_img_start;
    *len = (size_t)(c6_img_end - c6_img_start);
#else
    *img = NULL;
    *len = 0;
#endif
}

static void sha256_fn(const uint8_t *data, size_t len, uint8_t out[32])
{
    mbedtls_sha256(data, len, out, 0);
}

const c6_image_info_t *bt_fw_image_info(void)
{
    static c6_image_info_t info;
    static bool done;
    if (!done) {
        const uint8_t *img;
        size_t len;
        bt_fw_image(&img, &len);
        c6_image_check(img, len, sha256_fn, &info);
        done = true;
        ESP_LOGI(TAG, "carried C6 image: %s %s (%u B, %s)", info.project, info.version, (unsigned)info.size,
                 info.hash_ok ? "SHA-256 ok" : (info.error ? info.error : "?"));
    }
    return &info;
}

esp_err_t bt_fw_read_version(char *out, size_t cap)
{
    if (!esp_hosted_cyberdeck_transport_up()) {
        return ESP_ERR_INVALID_STATE;
    }
    esp_hosted_coprocessor_fwver_t v = {0};
    const esp_err_t err = esp_hosted_get_coprocessor_fwversion(&v);
    if (err == ESP_OK) {
        snprintf(out, cap, "%lu.%lu.%lu", (unsigned long)v.major1, (unsigned long)v.minor1, (unsigned long)v.patch1);
    }
    return err;
}

/* ------------------------------------------------------------------ HCI probe */

static SemaphoreHandle_t s_evt_sem;
static volatile uint16_t s_wait_op;
static uint8_t s_evt[64];
static volatile uint8_t s_evt_len;

static void probe_rx(const uint8_t *d, uint32_t len)
{
    /* H4 event: 04 | evt | plen | ... ; Command Complete 0x0E: num, opcode lo, hi, status, params */
    if (len < 6 || d[0] != 0x04) {
        return;
    }
    uint16_t op = 0;
    if (d[1] == 0x0E && len >= 6) {
        op = (uint16_t)(d[4] | d[5] << 8);
    } else if (d[1] == 0x0F && len >= 7) { /* Command Status: status, num, opcode */
        op = (uint16_t)(d[5] | d[6] << 8);
    } else {
        return;
    }
    if (op != s_wait_op || !s_evt_sem) {
        return;
    }
    const uint32_t n = len < sizeof(s_evt) ? len : sizeof(s_evt);
    memcpy(s_evt, d, n);
    s_evt_len = (uint8_t)n;
    xSemaphoreGive(s_evt_sem);
}

/* Sends one command; returns the status byte (0 = success) or -1 on timeout. ret/rlen: return parameters. */
static int hci_cmd(uint16_t op, const uint8_t *params, uint8_t plen, uint8_t *ret, uint8_t *rlen, int timeout_ms)
{
    uint8_t pkt[4 + 32];
    if (plen > 32) {
        return -1;
    }
    pkt[0] = 0x01;
    pkt[1] = (uint8_t)op;
    pkt[2] = (uint8_t)(op >> 8);
    pkt[3] = plen;
    if (plen) {
        memcpy(&pkt[4], params, plen);
    }
    xSemaphoreTake(s_evt_sem, 0);
    s_wait_op = op;
    if (esp_hosted_cyberdeck_hci_tx(pkt, (uint16_t)(4 + plen)) != 0) {
        s_wait_op = 0;
        return -1;
    }
    if (xSemaphoreTake(s_evt_sem, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
        s_wait_op = 0;
        return -1;
    }
    s_wait_op = 0;
    if (s_evt[1] == 0x0F) {
        return s_evt[3];
    }
    const int status = s_evt[6];
    if (ret && rlen) {
        const int n = s_evt_len > 7 ? s_evt_len - 7 : 0;
        *rlen = (uint8_t)(n > 32 ? 32 : n);
        memcpy(ret, &s_evt[7], *rlen);
    }
    return status;
}

esp_err_t bt_fw_probe(bt_fw_probe_t *o)
{
    memset(o, 0, sizeof(*o));
    if (!esp_hosted_cyberdeck_transport_up()) {
        return ESP_ERR_INVALID_STATE;
    }
    if (!s_evt_sem) {
        s_evt_sem = xSemaphoreCreateBinary();
        if (!s_evt_sem) {
            return ESP_ERR_NO_MEM;
        }
    }
    if (esp_hosted_cyberdeck_add_hci_rx_cb(probe_rx) != ESP_OK) {
        return ESP_ERR_NO_MEM;
    }
    o->done = true;
    uint8_t r[32], rl = 0;
    int st = hci_cmd(0x0C03, NULL, 0, r, &rl, 2000); /* HCI Reset */
    o->hci_ok = st == 0;
    if (o->hci_ok) {
        if (hci_cmd(0x1001, NULL, 0, r, &rl, 1000) == 0 && rl >= 8) { /* Read Local Version Information */
            o->hci_version = r[0];
            o->manufacturer = (uint16_t)(r[4] | r[5] << 8);
            o->lmp_subversion = (uint16_t)(r[6] | r[7] << 8);
        }
        if (hci_cmd(0x2003, NULL, 0, r, &rl, 1000) == 0 && rl >= 8) { /* LE Read Local Supported Features */
            memcpy(o->le_features, r, 8);
            o->cis_central = (r[3] & 0x10) != 0; /* bit 28 */
        }
        if (o->cis_central) {
            /* only the experimental firmware has this vendor command; never sent to a stock controller */
            const uint8_t ping[5] = {'B', 'R', 'C', '6', 0x01};
            if (hci_cmd(0xFC31, ping, sizeof(ping), r, &rl, 1000) == 0 && rl >= 4 && r[0] == 'B' && r[1] == 'R' &&
                r[2] == 'C' && r[3] == '6') {
                o->soft_br = true;
            }
        }
    }
    esp_hosted_cyberdeck_remove_hci_rx_cb(probe_rx);
    ESP_LOGI(TAG, "HCI probe: %s, HCI v%u, manufacturer 0x%04X, CIS central %s, Classic (Soft-BR) %s",
             o->hci_ok ? "controller answers" : "no answer", o->hci_version, o->manufacturer,
             o->cis_central ? "yes" : "no", o->soft_br ? "yes" : "no");
    return o->hci_ok ? ESP_OK : ESP_ERR_TIMEOUT;
}

/* ------------------------------------------------------------------ recovery helper */

extern bool bt_manager_transport_initialised(void);

esp_err_t bt_fw_c6_reset(void)
{
    if (bt_manager_transport_initialised()) {
        return ESP_ERR_INVALID_STATE;
    }
    const int io = CONFIG_ESP_HOSTED_SDIO_GPIO_RESET_SLAVE;
    gpio_reset_pin(io);
    gpio_set_direction(io, GPIO_MODE_OUTPUT);
    gpio_set_level(io, 0);
    vTaskDelay(pdMS_TO_TICKS(100));
    /* release: EN has its own 10 k pull-up and 1 uF (Waveshare schematic) */
    gpio_set_direction(io, GPIO_MODE_INPUT);
    ESP_LOGW(TAG, "C6 EN (GPIO%d) pulsed: with IO9 low on H4 the C6 is in ROM download mode now", io);
    return ESP_OK;
}

/* ------------------------------------------------------------------ install */

esp_err_t bt_fw_install(void (*progress)(int pct, void *ctx), void *ctx)
{
    const c6_image_info_t *ii = bt_fw_image_info();
    if (!ii->hash_ok) {
        return ESP_ERR_INVALID_ARG;
    }
    const uint8_t *img;
    size_t len;
    bt_fw_image(&img, &len);
    return le_audio_c6_install(img, len, progress, ctx);
}

/* ------------------------------------------------------------------ recovery confirmation */

static volatile bool s_recovery;

void bt_fw_load_prefs(void)
{
    nvs_handle_t h;
    uint8_t v = 0;
    if (nvs_open("bt", NVS_READONLY, &h) == ESP_OK) {
        nvs_get_u8(h, "c6_backup", &v);
        nvs_close(h);
    }
    s_recovery = v == 1;
}

bool bt_fw_recovery_confirmed(void)
{
    return s_recovery; /* RAM: also read from the PSRAM-stack manager task */
}

void bt_fw_set_recovery_confirmed(bool on)
{
    s_recovery = on;
    nvs_handle_t h;
    if (nvs_open("bt", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, "c6_backup", on ? 1 : 0);
        nvs_commit(h);
        nvs_close(h);
    }
}
