#include "c6_link.h"

#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_heap_caps.h"
#include "esp_log.h"

#include "esp_hosted_api.h"
#include "esp_hosted_cyberdeck.h"

static const char *TAG = "c6_link";

#define MIN_LARGEST_BLOCK (8 * 1024)

static StaticSemaphore_t s_lock_buf;
static SemaphoreHandle_t s_lock;
static portMUX_TYPE s_init_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile bool s_started;

static void lock(void)
{
    if (!s_lock) {
        portENTER_CRITICAL(&s_init_mux);
        if (!s_lock) {
            s_lock = xSemaphoreCreateMutexStatic(&s_lock_buf);
        }
        portEXIT_CRITICAL(&s_init_mux);
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
}

static void unlock(void)
{
    xSemaphoreGive(s_lock);
}

static void say(char *why, size_t cap, const char *txt, unsigned a, unsigned b)
{
    if (why && cap) {
        snprintf(why, cap, txt, a, b);
    }
}

esp_err_t c6_link_up(size_t min_free_internal, uint32_t timeout_ms, char *why, size_t why_cap)
{
    if (why && why_cap) {
        why[0] = '\0';
    }
    lock();
    esp_err_t err = ESP_OK;
    if (!s_started) {
        const size_t free_int = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
        const size_t big = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL);
        if (free_int < min_free_internal || big < MIN_LARGEST_BLOCK) {
            say(why, why_cap, "Not enough internal RAM to start the C6 link now (%u KB free, block %u B)",
                (unsigned)(free_int / 1024), (unsigned)big);
            unlock();
            return ESP_ERR_NO_MEM;
        }
        ESP_LOGI(TAG, "starting esp_hosted (internal heap %u KB free, largest block %u B)",
                 (unsigned)(free_int / 1024), (unsigned)big);
        if (esp_hosted_init() != ESP_OK) {
            say(why, why_cap, "esp_hosted init failed", 0, 0);
            unlock();
            return ESP_FAIL;
        }
        s_started = true;
        ESP_LOGI(TAG, "esp_hosted started: internal heap %u KB free (was %u KB)",
                 (unsigned)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024), (unsigned)(free_int / 1024));
    }
    if (!esp_hosted_cyberdeck_transport_up()) {
        if (esp_hosted_cyberdeck_connect(timeout_ms) != ESP_OK) {
            say(why, why_cap, "The ESP32-C6 does not answer over SDIO", 0, 0);
            err = ESP_ERR_TIMEOUT;
        }
    }
    unlock();
    return err;
}

bool c6_link_started(void)
{
    return s_started;
}

bool c6_link_is_up(void)
{
    return s_started && esp_hosted_cyberdeck_transport_up();
}
