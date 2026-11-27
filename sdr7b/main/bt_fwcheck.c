#include "bt_fwcheck.h"

#include <ctype.h>
#include <stdio.h>
#include <string.h>

/* ESP image layout: 24-byte image header, 8-byte first segment header, then esp_app_desc_t (magic 0xABCD5432,
 * secure_version, reserved[2], version[32] at +16, project_name[32] at +48, time[16], date[16], idf_ver[32] at
 * +112). With hash_appended (header byte 23) the last 32 bytes are the SHA-256 of everything before them. */
#define IMG_HDR 24
#define SEG_HDR 8
#define DESC (IMG_HDR + SEG_HDR)
#define APP_MAGIC 0xABCD5432u

static uint32_t le32(const uint8_t *p)
{
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static void copy_str(char *dst, size_t cap, const uint8_t *src, size_t max)
{
    size_t n = 0;
    while (n < max && n + 1 < cap && src[n] != 0) {
        dst[n] = isprint(src[n]) ? (char)src[n] : '?';
        n++;
    }
    dst[n] = '\0';
}

void c6_image_check(const uint8_t *img, size_t len, c6_sha256_fn sha, c6_image_info_t *o)
{
    memset(o, 0, sizeof(*o));
    if (!img || len == 0) {
        o->error = "no C6 image in this firmware";
        return;
    }
    o->present = true;
    o->size = (uint32_t)len;
    if (sha) {
        sha(img, len, o->sha256);
    }
    if (len < DESC + 112 + 32 + 32) {
        o->error = "too short for an ESP image";
        return;
    }
    if (len > C6_IMG_MAX_BYTES) {
        o->error = "larger than a C6 OTA slot (1.5 MB)";
        return;
    }
    if (img[0] != 0xE9) {
        o->error = "not an ESP image (magic)";
        return;
    }
    if ((uint16_t)(img[12] | img[13] << 8) != C6_CHIP_ID) {
        o->error = "image for another chip than the ESP32-C6";
        return;
    }
    if (img[23] != 1) {
        o->error = "no appended SHA-256";
        return;
    }
    if (le32(img + DESC) != APP_MAGIC) {
        o->error = "no application descriptor";
        return;
    }
    copy_str(o->version, sizeof(o->version), img + DESC + 16, 32);
    copy_str(o->project, sizeof(o->project), img + DESC + 48, 32);
    copy_str(o->idf, sizeof(o->idf), img + DESC + 112, 32);
    if (strcmp(o->project, "network_adapter") != 0) {
        o->error = "not an esp_hosted C6 image (project network_adapter)";
        return;
    }
    o->header_ok = true;
    if (!sha) {
        o->error = "SHA-256 not checked";
        return;
    }
    uint8_t h[32];
    sha(img, len - 32, h);
    if (memcmp(h, img + len - 32, 32) != 0) {
        o->error = "SHA-256 mismatch - the image is damaged";
        return;
    }
    o->hash_ok = true;
}

bool c6_parse_version(const char *s, int *maj, int *min, int *pat)
{
    if (!s) {
        return false;
    }
    for (const char *p = s; *p; p++) {
        if (!isdigit((unsigned char)*p) || (p > s && isdigit((unsigned char)p[-1]))) {
            continue;
        }
        int a, b, c, n = 0;
        if (sscanf(p, "%d.%d.%d%n", &a, &b, &c, &n) == 3 && n > 0) {
            *maj = a;
            *min = b;
            *pat = c;
            return true;
        }
    }
    return false;
}

static void add(c6_verdict_t *v, const char *why)
{
    if (v->nblockers < C6_MAX_BLOCKERS) {
        v->blockers[v->nblockers++] = why;
    }
}

void c6_verdict(const c6_facts_t *f, c6_verdict_t *v)
{
    memset(v, 0, sizeof(*v));
    if (!f->image.present) {
        add(v, "this firmware carries no C6 image");
    } else if (!f->image.header_ok) {
        add(v, f->image.error ? f->image.error : "C6 image header invalid");
    } else if (!f->image.hash_ok) {
        add(v, f->image.error ? f->image.error : "C6 image integrity not verified");
    }
    if (!f->transport_up) {
        add(v, "no SDIO link to the C6 (switch Bluetooth on first)");
    } else if (!f->version_known) {
        add(v, "the C6 did not report its firmware version");
    }
    if (f->on_trial) {
        add(v, "a newly installed C6 image is still on trial");
    }
    if (!f->recovery_confirmed) {
        add(v, "no verified UART backup of the original C6 firmware confirmed");
    }
    if (f->version_known && f->image.header_ok && strcmp(f->running, f->image.version) == 0) {
        v->already_running = true;
    }
    v->install_allowed = v->nblockers == 0;
}
