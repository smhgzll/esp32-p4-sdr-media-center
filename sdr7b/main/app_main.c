/*
 * sdr7b - standalone RTL-SDR receiver for the Waveshare
 * ESP32-P4-WIFI6-Touch-LCD-7B, built on hardcoreerik/esp-rtl-sdr.
 *
 * Board facts this relies on (Waveshare schematic, BSP 3.0.1):
 *  - USB-A "USB OTG 2.0 HS" jack J1 is wired to the P4 HS PHY. Its VBUS comes
 *    from a DIO7003 load switch whose EN is pulled up to Core_5V, so the port
 *    is powered whenever the board is - no GPIO needed.
 *  - ES8311 codec + NS4150B amp (PA_CTRL = GPIO53), I2C on GPIO7/8.
 *  - 1024x600 EK79007 MIPI-DSI panel + GT911 touch.
 */
#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_chip_info.h"
#include "sdkconfig.h"

#include "bsp/esp-bsp.h"
#include "bsp/display.h"
#include "lvgl.h"

#include "audio_out.h"
#include "radio.h"
#include "ui.h"
#include "console.h"
#include "sstv_rx.h"
#include "bt_manager.h"

static const char *TAG = "sdr7b";

void app_main(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    esp_chip_info_t chip;
    esp_chip_info(&chip);
    ESP_LOGI(TAG, "ESP32-P4 rev v%d.%d, %d cores", chip.revision / 100, chip.revision % 100, chip.cores);

    /* The GT911 reports coordinates 180 deg from the panel's native scan.
     * LVGL already rotates touch points together with the display, so:
     *   display 0 deg   -> mirror both touch axes in the driver
     *   display 180 deg -> no mirroring (LVGL's rotation does the flip)
     * Verified on hardware: mirroring at 180 deg gave a fully inverted touch. */
    bsp_display_cfg_t cfg = {
        .lv_adapter_cfg = ESP_LV_ADAPTER_DEFAULT_CONFIG(),
#if CONFIG_SDR7B_DISPLAY_ROTATE_180
        .rotation = ESP_LV_ADAPTER_ROTATE_180,
        .touch_flags = {.swap_xy = 0, .mirror_x = 0, .mirror_y = 0},
#else
        .rotation = ESP_LV_ADAPTER_ROTATE_0,
        .touch_flags = {.swap_xy = 0, .mirror_x = 1, .mirror_y = 1},
#endif
        .tear_avoid_mode = ESP_LV_ADAPTER_TEAR_AVOID_MODE_TRIPLE_PARTIAL,
    };
    /* keep LVGL off core 1, which belongs to the DSP */
    cfg.lv_adapter_cfg.task_core_id = 0;
    cfg.lv_adapter_cfg.task_stack_size = 12 * 1024;
    lv_display_t *disp = bsp_display_start_with_config(&cfg);
    if (!disp) {
        ESP_LOGE(TAG, "display init failed");
    }

    if (audio_out_start() != ESP_OK) {
        ESP_LOGE(TAG, "audio init failed - continuing without sound");
    }

    /* Bluetooth audio: only the manager task starts here; the C6 link comes up only if the user left Bluetooth
     * on (early, while the internal heap is still in one piece) */
    if (bt_manager_start() != ESP_OK) {
        ESP_LOGE(TAG, "Bluetooth manager failed to start");
    }

    radio_start();
    sstv_rx_start();

    if (disp) {
        bsp_display_lock(-1);
        ui_create();
        bsp_display_unlock();
        bsp_display_backlight_on();
        radio_snapshot_t st;
        radio_get_snapshot(&st);
        bsp_display_brightness_set(st.brightness);
    }

    console_start();
    ESP_LOGI(TAG, "ready - connect an RTL-SDR (Blog V4/V4L/V3, Nooelec SMArt v5) to the USB-A port");
}
