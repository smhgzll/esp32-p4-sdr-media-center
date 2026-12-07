#include "sdcard.h"

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "bsp/esp32_p4_wifi6_touch_lcd_7b.h"
#include "esp_hosted_cyberdeck.h"

static const char *TAG = "sdcard";
static SemaphoreHandle_t s_mtx;
static portMUX_TYPE s_init_lock = portMUX_INITIALIZER_UNLOCKED;
static bool s_mounted;
static int64_t s_next_try_us;

bool sdcard_mount(void)
{
    portENTER_CRITICAL(&s_init_lock);
    if (!s_mtx) {
        s_mtx = xSemaphoreCreateMutex();
    }
    portEXIT_CRITICAL(&s_init_lock);
    if (!s_mtx) {
        return false;
    }
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    if (!s_mounted && esp_timer_get_time() >= s_next_try_us) {
        /* The SD card (SDMMC slot 0) shares the controller with the ESP32-C6 SDIO link (slot 1): card init
         * changes the shared clock outside the IDF transaction lock, so it runs under esp_hosted's SDMMC lock. */
        esp_hosted_cyberdeck_sdmmc_lock();
        const esp_err_t mret = bsp_sdcard_mount();
        esp_hosted_cyberdeck_sdmmc_unlock();
        if (mret == ESP_OK) {
            s_mounted = true;
            ESP_LOGI(TAG, "microSD mounted at %s", BSP_SD_MOUNT_POINT);
        } else {
            s_next_try_us = esp_timer_get_time() + 10000000;
            ESP_LOGI(TAG, "no microSD card");
        }
    }
    const bool ok = s_mounted;
    xSemaphoreGive(s_mtx);
    return ok;
}

bool sdcard_is_mounted(void)
{
    return s_mounted;
}

const char *sdcard_root(void)
{
    return BSP_SD_MOUNT_POINT;
}
