/*
 * DAB+ SlideShow: takes complete MOT objects (DSP task), decodes JPEG
 * (ESP32-P4 hardware decoder) or PNG (libpng) on its own task into RGB565
 * and hands the result to the UI.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "dab_mot.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint16_t *pixels;     /* RGB565, owned by the receiver after dab_sls_take(); NULL = no slide */
    uint16_t w, h;
    uint16_t stride_px;
    char name[DAB_MOT_NAME_MAX + 1];
    const char *format;   /* "JPEG" / "PNG" */
    uint32_t bytes;       /* encoded size */
} dab_slide_t;

typedef struct {
    uint32_t received;    /* image objects received */
    uint32_t decoded;
    uint32_t failed;
} dab_sls_stats_t;

void dab_sls_start(void);
/** dab_mot callback (DSP task). */
void dab_sls_mot_cb(void *ctx, const dab_mot_object_t *obj);
/** Drop the current slide (service change). Any task. */
void dab_sls_clear(void);
/** If a newer slide (or a clear) than *seq exists, moves it to *out and returns
 *  true. The caller frees out->pixels with heap_caps_free(). */
bool dab_sls_take(dab_slide_t *out, uint32_t *seq);
void dab_sls_get_stats(dab_sls_stats_t *st);
/** Decode a JPEG / PNG (by its magic bytes) into RGB565 - cover art of network streams. Needs a big stack (PNG):
 *  call from a task with >= 24 KB. The caller frees out->pixels with heap_caps_free(). */
bool dab_sls_decode_image(const uint8_t *data, size_t len, dab_slide_t *out);

#ifdef __cplusplus
}
#endif
