/*
 * USB storage for the MEDIA tab: a USB stick or card reader (FAT / exFAT is not supported by FatFs here: FAT12/16/32)
 * is mounted at /usb; the file system of a data disc in the CD drive appears at /cd (cd_player.c mounts it).
 *
 * Routing on the shared USB host: every mass storage device is offered to the optical drive driver first
 * (cd_player.c, INQUIRY peripheral type 05h). One that is not an optical drive is handed here (media_usb_offer) and
 * installed with espressif/usb_host_msc - so a CD drive is never claimed by the stick driver and vice versa. The
 * RTL-SDR (vendor class) is claimed by its own driver; usb_info.c lists everything.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MEDIA_USB_MOUNT "/usb"

typedef struct {
    bool driver;          /* MSC client registered */
    bool present;         /* a stick is installed */
    bool mounted;         /* its FAT file system is at /usb */
    char name[48];
    uint16_t vid, pid;
    uint32_t size_mb;
    char error[48];
    bool cd_mounted;      /* a data disc is at /cd */
} media_usb_status_t;

void media_usb_init(void);
/** cd_player.c: the device at addr is a mass storage device but not an optical drive. */
void media_usb_offer(uint8_t addr);
/** cd_player.c: a data disc's file system was mounted at path (NULL = unmounted). */
void media_usb_set_cd_mount(const char *path);
void media_usb_get_status(media_usb_status_t *out);

#ifdef __cplusplus
}
#endif
