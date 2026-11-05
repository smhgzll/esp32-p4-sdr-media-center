/*
 * Read-only inventory of the devices on the USB host port: registers its own
 * USB host client (next to the RTL-SDR driver's), opens each device briefly
 * and copies the cached descriptors - no control transfers, so it never
 * disturbs streaming.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define USB_INFO_MAX_DEV 8

typedef struct {
    uint8_t addr;
    uint8_t parent_port;      /* 0 = root port */
    uint16_t vid, pid;
    uint16_t bcd_usb, bcd_device;
    uint8_t dev_class;
    uint8_t speed;            /* 0 low, 1 full, 2 high */
    uint8_t mps0;
    uint8_t config_value;
    uint8_t num_interfaces;
    uint16_t max_power_ma;    /* bMaxPower * 2 */
    bool self_powered;
    bool remote_wakeup;
    char manufacturer[32];
    char product[40];
    char serial[24];
} usb_info_dev_t;

/** Starts the inventory task (retries until the USB host is installed). */
void usb_info_start(void);
/** Request a fresh scan (the task also rescans on attach / detach). */
void usb_info_refresh(void);
/** Copy of the last inventory; returns the device count. *ok = host client running. */
size_t usb_info_get(usb_info_dev_t *out, size_t max, bool *ok);

#ifdef __cplusplus
}
#endif
