/*
 * USB device inventory. See usb_info.h.
 */
#include "usb_info.h"

#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "usb/usb_host.h"

static const char *TAG = "usb_info";

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static usb_info_dev_t s_dev[USB_INFO_MAX_DEV]; /* guarded by s_lock */
static size_t s_count;
static bool s_ok;
static volatile bool s_dirty = true;
static TaskHandle_t s_task;

static void str_to_ascii(const usb_str_desc_t *d, char *out, size_t outsz)
{
    size_t k = 0;
    if (d && d->bLength > 2) {
        const size_t n = (d->bLength - 2) / 2;
        for (size_t i = 0; i < n && k + 1 < outsz; i++) {
            const uint16_t c = d->wData[i];
            out[k++] = (c >= 0x20 && c < 0x7F) ? (char)c : '?';
        }
    }
    while (k > 0 && out[k - 1] == ' ') {
        k--;
    }
    out[k] = 0;
}

static void client_event_cb(const usb_host_client_event_msg_t *msg, void *arg)
{
    (void)msg;
    (void)arg;
    s_dirty = true; /* NEW_DEV / DEV_GONE */
}

static void scan(usb_host_client_handle_t client)
{
    uint8_t addrs[USB_INFO_MAX_DEV];
    int n = 0;
    if (usb_host_device_addr_list_fill(sizeof(addrs), addrs, &n) != ESP_OK) {
        n = 0;
    }
    usb_info_dev_t list[USB_INFO_MAX_DEV];
    size_t cnt = 0;
    for (int i = 0; i < n && cnt < USB_INFO_MAX_DEV; i++) {
        usb_device_handle_t dev;
        if (usb_host_device_open(client, addrs[i], &dev) != ESP_OK) {
            continue;
        }
        usb_info_dev_t *o = &list[cnt];
        memset(o, 0, sizeof(*o));
        o->addr = addrs[i];
        usb_device_info_t info;
        if (usb_host_device_info(dev, &info) == ESP_OK) {
            o->speed = (uint8_t)info.speed;
            o->mps0 = info.bMaxPacketSize0;
            o->config_value = info.bConfigurationValue;
            o->parent_port = info.parent.dev_hdl ? info.parent.port_num : 0;
            str_to_ascii(info.str_desc_manufacturer, o->manufacturer, sizeof(o->manufacturer));
            str_to_ascii(info.str_desc_product, o->product, sizeof(o->product));
            str_to_ascii(info.str_desc_serial_num, o->serial, sizeof(o->serial));
        }
        const usb_device_desc_t *dd = NULL;
        if (usb_host_get_device_descriptor(dev, &dd) == ESP_OK && dd) {
            o->vid = dd->idVendor;
            o->pid = dd->idProduct;
            o->bcd_usb = dd->bcdUSB;
            o->bcd_device = dd->bcdDevice;
            o->dev_class = dd->bDeviceClass;
        }
        const usb_config_desc_t *cd = NULL;
        if (usb_host_get_active_config_descriptor(dev, &cd) == ESP_OK && cd) {
            o->max_power_ma = (uint16_t)(cd->bMaxPower * 2);
            o->self_powered = cd->bmAttributes & USB_BM_ATTRIBUTES_SELFPOWER;
            o->remote_wakeup = cd->bmAttributes & USB_BM_ATTRIBUTES_WAKEUP;
            o->num_interfaces = cd->bNumInterfaces;
        }
        usb_host_device_close(client, dev);
        cnt++;
    }
    portENTER_CRITICAL(&s_lock);
    memcpy(s_dev, list, sizeof(usb_info_dev_t) * cnt);
    s_count = cnt;
    portEXIT_CRITICAL(&s_lock);
}

static void usb_info_task(void *arg)
{
    (void)arg;
    usb_host_client_handle_t client = NULL;
    const usb_host_client_config_t cfg = {
        .is_synchronous = false,
        .max_num_event_msg = 5,
        .async = {.client_event_callback = client_event_cb, .callback_arg = NULL},
    };
    while (usb_host_client_register(&cfg, &client) != ESP_OK) {
        vTaskDelay(pdMS_TO_TICKS(2000)); /* host not installed yet (or USB safe mode) */
    }
    ESP_LOGI(TAG, "USB inventory client registered");
    portENTER_CRITICAL(&s_lock);
    s_ok = true;
    portEXIT_CRITICAL(&s_lock);
    TickType_t last = 0;
    while (true) {
        usb_host_client_handle_events(client, pdMS_TO_TICKS(250));
        const TickType_t now = xTaskGetTickCount();
        if (s_dirty || now - last > pdMS_TO_TICKS(10000)) {
            s_dirty = false;
            last = now;
            vTaskDelay(pdMS_TO_TICKS(300)); /* let enumeration / the driver settle */
            scan(client);
        }
    }
}

void usb_info_start(void)
{
    if (s_task) {
        return;
    }
    if (xTaskCreatePinnedToCoreWithCaps(usb_info_task, "usb_info", 6144, NULL, 2, &s_task, 0,
                                        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS) {
        s_task = NULL;
    }
}

void usb_info_refresh(void)
{
    s_dirty = true;
}

size_t usb_info_get(usb_info_dev_t *out, size_t max, bool *ok)
{
    portENTER_CRITICAL(&s_lock);
    const size_t n = s_count < max ? s_count : max;
    memcpy(out, s_dev, sizeof(usb_info_dev_t) * n);
    if (ok) {
        *ok = s_ok;
    }
    portEXIT_CRITICAL(&s_lock);
    return n;
}
