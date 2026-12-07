/*
 * Cover art of the stream that holds the audio output, shared by every page that shows it (MEDIA tab, the network
 * "now playing" page, the full-screen player). net_audio hands each decoded picture to one taker; this file is that
 * taker and points every bound image at it. LVGL task only.
 */
#include <string.h>

#include "esp_heap_caps.h"
#include "src/misc/cache/instance/lv_image_cache.h"

#include "net_audio.h"
#include "ui_priv.h"

#define BINDS 8

static lv_image_dsc_t s_dsc[2];
static int s_cur = -1;
static uint32_t s_seq;
static struct {
    lv_obj_t *img, *ph;
} s_b[BINDS];

static void apply(int i)
{
    lv_obj_t *img = s_b[i].img, *ph = s_b[i].ph;
    if (!img) {
        return;
    }
    if (s_cur >= 0) {
        lv_image_set_src(img, &s_dsc[s_cur]);
        lv_obj_remove_flag(img, LV_OBJ_FLAG_HIDDEN);
        if (ph) {
            lv_obj_add_flag(ph, LV_OBJ_FLAG_HIDDEN);
        }
    } else {
        lv_image_set_src(img, NULL);
        lv_obj_add_flag(img, LV_OBJ_FLAG_HIDDEN);
        if (ph) {
            lv_obj_remove_flag(ph, LV_OBJ_FLAG_HIDDEN);
        }
    }
}

static void deleted_cb(lv_event_t *e)
{
    lv_obj_t *o = lv_event_get_target(e);
    for (int i = 0; i < BINDS; i++) {
        if (s_b[i].img == o) {
            s_b[i].img = s_b[i].ph = NULL;
        }
    }
}

void ui_art_bind(lv_obj_t *img, lv_obj_t *placeholder)
{
    for (int i = 0; i < BINDS; i++) {
        if (!s_b[i].img) {
            s_b[i].img = img;
            s_b[i].ph = placeholder;
            lv_obj_add_event_cb(img, deleted_cb, LV_EVENT_DELETE, NULL);
            apply(i);
            return;
        }
    }
}

bool ui_art_present(void)
{
    return s_cur >= 0;
}

void ui_art_poll(void)
{
    dab_slide_t sl;
    if (!net_audio_take_art(&sl, &s_seq)) {
        return;
    }
    const int prev = s_cur;
    if (sl.pixels) {
        const int n = prev == 0 ? 1 : 0;
        lv_image_dsc_t *d = &s_dsc[n];
        memset(d, 0, sizeof(*d));
        d->header.magic = LV_IMAGE_HEADER_MAGIC;
        d->header.cf = LV_COLOR_FORMAT_RGB565;
        d->header.w = sl.w;
        d->header.h = sl.h;
        d->header.stride = (uint32_t)sl.stride_px * 2;
        d->data = (const uint8_t *)sl.pixels;
        d->data_size = (uint32_t)sl.stride_px * 2 * sl.h;
        s_cur = n;
    } else {
        s_cur = -1;
    }
    for (int i = 0; i < BINDS; i++) {
        apply(i);
    }
    if (prev >= 0) {
        lv_image_cache_drop(&s_dsc[prev]);
        heap_caps_free((void *)s_dsc[prev].data);
        s_dsc[prev].data = NULL;
    }
}
