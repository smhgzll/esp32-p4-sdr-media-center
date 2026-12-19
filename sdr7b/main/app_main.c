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
#include "bsp/touch.h"
#include "lvgl.h"

#include "audio_out.h"
#include "radio.h"
#include "ui.h"
#include "console.h"
#include "sstv_rx.h"
#include "bt_manager.h"
#include "wifi_manager.h"
#include "web_server.h"
#include "fav.h"
#include "net_audio.h"
#include "raop.h"
#include "cd_player.h"
#include "media_file.h"
#include "media_usb.h"
#include "dlna.h"

static const char *TAG = "sdr7b";

/* bsp_display_start_with_config() with one change: the LVGL draw buffer. The BSP asks for 50 lines in internal RAM
 * (1024 x 50 x 2 = 100 KB, a third of the fast internal RAM); with Wi-Fi on that left no DMA-capable internal RAM at
 * all (the microSD card could not be mounted, 2026-12-07). 20 lines (40 KB) render the same, in more strips. */
#define DRAW_BUF_LINES 20

static esp_lcd_panel_handle_t s_panel;

bool ui_frame_buffers(void *fb[3])
{
    return s_panel && esp_lcd_dpi_panel_get_frame_buffer(s_panel, 3, &fb[0], &fb[1], &fb[2]) == ESP_OK;
}

static lv_display_t *display_start(void)
{
    esp_lv_adapter_config_t acfg = ESP_LV_ADAPTER_DEFAULT_CONFIG();
    acfg.task_core_id = 0; /* keep LVGL off core 1, which belongs to the DSP */
    acfg.task_stack_size = 12 * 1024;
    if (esp_lv_adapter_init(&acfg) != ESP_OK || bsp_display_brightness_init() != ESP_OK) {
        return NULL;
    }
    bsp_lcd_handles_t lcd;
    if (bsp_display_new_with_handles(NULL, &lcd) != ESP_OK) {
        return NULL;
    }
    s_panel = lcd.panel;
    /* The GT911 reports coordinates 180 deg from the panel's native scan.
     * LVGL already rotates touch points together with the display, so:
     *   display 0 deg   -> mirror both touch axes in the driver
     *   display 180 deg -> no mirroring (LVGL's rotation does the flip)
     * Verified on hardware: mirroring at 180 deg gave a fully inverted touch. */
    const esp_lv_adapter_display_config_t dcfg = {
        .panel = lcd.panel,
        .panel_io = lcd.io,
        .profile = {
            .interface = ESP_LV_ADAPTER_PANEL_IF_MIPI_DSI,
#if CONFIG_SDR7B_DISPLAY_ROTATE_180
            .rotation = ESP_LV_ADAPTER_ROTATE_180,
#else
            .rotation = ESP_LV_ADAPTER_ROTATE_0,
#endif
            .hor_res = BSP_LCD_H_RES,
            .ver_res = BSP_LCD_V_RES,
            .buffer_height = DRAW_BUF_LINES,
            .use_psram = false,
            .enable_ppa_accel = false,
            .require_double_buffer = false,
        },
        .tear_avoid_mode = ESP_LV_ADAPTER_TEAR_AVOID_MODE_TRIPLE_PARTIAL,
    };
    lv_display_t *disp = esp_lv_adapter_register_display(&dcfg);
    if (!disp) {
        return NULL;
    }
    const bsp_touch_config_t tcfg = {
#if CONFIG_SDR7B_DISPLAY_ROTATE_180
        .flags = {.swap_xy = 0, .mirror_x = 0, .mirror_y = 0},
#else
        .flags = {.swap_xy = 0, .mirror_x = 1, .mirror_y = 1},
#endif
    };
    esp_lcd_touch_handle_t tp = NULL;
    if (bsp_touch_new(&tcfg, &tp) == ESP_OK && tp) {
        const esp_lv_adapter_touch_config_t touch = ESP_LV_ADAPTER_TOUCH_DEFAULT_CONFIG(disp, tp);
        esp_lv_adapter_register_touch(&touch);
    } else {
        ESP_LOGE(TAG, "touch init failed");
    }
    if (esp_lv_adapter_start() != ESP_OK) {
        return NULL;
    }
    return disp;
}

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

    lv_display_t *disp = display_start();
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
    /* Wi-Fi shares the C6 link; off by default, joins a saved network when it was left on */
    fav_init();        /* favourite stations and songs (NVS) */
    web_server_init(); /* starts with the first Wi-Fi address */
    net_audio_init();  /* network streams (AirPlay) */
    raop_init();       /* AirPlay receiver: listens once Wi-Fi is up */
    dlna_init();       /* DLNA renderer: announces itself once Wi-Fi is up */
    if (wifi_manager_start() != ESP_OK) {
        ESP_LOGE(TAG, "Wi-Fi manager failed to start");
    }

    radio_start();
    sstv_rx_start();
    /* MEDIA: more clients of the USB host the RTL-SDR driver installs (CD / DVD / BD drives, USB sticks) */
    media_usb_init();
    cd_player_init();
    media_file_init();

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
