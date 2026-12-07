/*
 * USB sticks for the MEDIA tab. See media_usb.h.
 */
#include "media_usb.h"

#include <stdio.h>
#include <string.h>
#include <wchar.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_vfs_fat.h"
#include "usb/msc_host.h"
#include "usb/usb_host.h"
#include "usb/msc_host_vfs.h"

#include "msglog.h"

static const char *TAG = "media_usb";

typedef enum { U_OFFER, U_GONE } umsg_id_t;
typedef struct {
    umsg_id_t id;
    uint8_t addr;
    msc_host_device_handle_t dev;
} umsg_t;

static QueueHandle_t s_q;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static media_usb_status_t s_st;
static msc_host_device_handle_t s_dev;
static msc_host_vfs_handle_t s_vfs;

static void msc_event(const msc_host_event_t *ev, void *arg)
{
    (void)arg;
    if (ev->event == MSC_DEVICE_DISCONNECTED) {
        const umsg_t m = {.id = U_GONE, .dev = ev->device.handle};
        xQueueSend(s_q, &m, portMAX_DELAY);
    }
    /* MSC_DEVICE_CONNECTED: ignored - the optical drive driver looks at every mass storage device first and hands
     * the others over with media_usb_offer() */
}

static void events_task(void *arg)
{
    (void)arg;
    for (;;) {
        msc_host_handle_events(portMAX_DELAY);
    }
}

static void wstr(char *out, size_t cap, const wchar_t *w)
{
    size_t k = 0;
    for (size_t i = 0; w[i] && k + 1 < cap; i++) {
        out[k++] = w[i] >= 0x20 && w[i] < 0x7F ? (char)w[i] : '?';
    }
    while (k > 0 && out[k - 1] == ' ') {
        k--;
    }
    out[k] = 0;
}

static void install(uint8_t addr)
{
    if (s_dev) {
        ESP_LOGW(TAG, "one USB stick at a time: device %u ignored", addr);
        return;
    }
    msc_host_device_handle_t dev;
    esp_err_t err = msc_host_install_device(addr, &dev);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "USB device %u: %s", addr, esp_err_to_name(err));
        portENTER_CRITICAL(&s_mux);
        snprintf(s_st.error, sizeof(s_st.error), "not usable (%s)", esp_err_to_name(err));
        portEXIT_CRITICAL(&s_mux);
        return;
    }
    msc_host_device_info_t info;
    memset(&info, 0, sizeof(info));
    msc_host_get_device_info(dev, &info);
    char name[48], man[24], prod[32];
    wstr(man, sizeof(man), info.iManufacturer);
    wstr(prod, sizeof(prod), info.iProduct);
    snprintf(name, sizeof(name), "%s%s%s", man, man[0] ? " " : "", prod);
    const uint32_t mb = (uint32_t)((uint64_t)info.sector_count * info.sector_size / (1024 * 1024));
    const esp_vfs_fat_mount_config_t mc = {
        .format_if_mount_failed = false,
        .max_files = 4,
        .allocation_unit_size = 0,
    };
    msc_host_vfs_handle_t vfs = NULL;
    err = msc_host_vfs_register(dev, MEDIA_USB_MOUNT, &mc, &vfs);
    ESP_LOGI(TAG, "USB stick '%s' %04x:%04x, %u MB: mount %s", name, info.idVendor, info.idProduct, (unsigned)mb,
             esp_err_to_name(err));
    msglog_add(MSG_SYS, "USB stick: %s (%u MB)%s", name, (unsigned)mb, err == ESP_OK ? "" : " - no FAT file system");
    s_dev = dev;
    s_vfs = err == ESP_OK ? vfs : NULL;
    portENTER_CRITICAL(&s_mux);
    s_st.present = true;
    s_st.mounted = err == ESP_OK;
    snprintf(s_st.name, sizeof(s_st.name), "%s", name[0] ? name : "USB stick");
    s_st.vid = info.idVendor;
    s_st.pid = info.idProduct;
    s_st.size_mb = mb;
    if (err == ESP_OK) {
        s_st.error[0] = 0;
    } else {
        snprintf(s_st.error, sizeof(s_st.error), "no FAT file system");
    }
    portEXIT_CRITICAL(&s_mux);
}

static void remove_dev(msc_host_device_handle_t dev)
{
    if (!s_dev || dev != s_dev) {
        return;
    }
    if (s_vfs) {
        msc_host_vfs_unregister(s_vfs); /* open files fail from now on */
        s_vfs = NULL;
    }
    msc_host_uninstall_device(s_dev);
    s_dev = NULL;
    ESP_LOGI(TAG, "USB stick removed");
    msglog_add(MSG_SYS, "USB stick removed");
    portENTER_CRITICAL(&s_mux);
    s_st.present = s_st.mounted = false;
    s_st.name[0] = 0;
    portEXIT_CRITICAL(&s_mux);
}

static void worker(void *arg)
{
    (void)arg;
    const msc_host_driver_config_t cfg = {
        .create_backround_task = false,
        .callback = msc_event,
    };
    /* the RTL-SDR driver installs the USB Host Library; wait for it quietly (msc_host_install logs an error) */
    usb_host_lib_info_t li;
    while (usb_host_lib_info(&li) != ESP_OK || msc_host_install(&cfg) != ESP_OK) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    xTaskCreatePinnedToCoreWithCaps(events_task, "usb_msc_ev", 4096, NULL, 6, NULL, 0,
                                    MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    portENTER_CRITICAL(&s_mux);
    s_st.driver = true;
    portEXIT_CRITICAL(&s_mux);
    ESP_LOGI(TAG, "USB client for sticks registered");
    for (;;) {
        umsg_t m;
        if (xQueueReceive(s_q, &m, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        if (m.id == U_OFFER) {
            install(m.addr);
        } else {
            remove_dev(m.dev);
        }
    }
}

void media_usb_init(void)
{
    if (s_q) {
        return;
    }
    s_q = xQueueCreate(8, sizeof(umsg_t));
    /* PSRAM stack: this task never writes the flash (only the stick) */
    xTaskCreatePinnedToCoreWithCaps(worker, "usb_msc", 4096, NULL, 5, NULL, 0, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
}

void media_usb_offer(uint8_t addr)
{
    if (s_q) {
        const umsg_t m = {.id = U_OFFER, .addr = addr};
        xQueueSend(s_q, &m, 0);
    }
}

void media_usb_set_cd_mount(const char *path)
{
    portENTER_CRITICAL(&s_mux);
    s_st.cd_mounted = path != NULL;
    portEXIT_CRITICAL(&s_mux);
}

void media_usb_get_status(media_usb_status_t *out)
{
    portENTER_CRITICAL(&s_mux);
    *out = s_st;
    portEXIT_CRITICAL(&s_mux);
}
