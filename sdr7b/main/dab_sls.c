/*
 * DAB+ SlideShow decoder task. See dab_sls.h.
 */
#include "dab_sls.h"

#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "driver/jpeg_decode.h"
#include "png.h"

#include "msglog.h"

static const char *TAG = "dab_sls";

#define MAX_DIM 1024

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static StaticSemaphore_t s_dec_buf;
static SemaphoreHandle_t s_dec_mtx; /* one decode at a time (the JPEG engine is shared with network cover art) */
static TaskHandle_t s_task;

/* encoded object: written by the DSP task when !s_in_busy */
static uint8_t *s_in;
static size_t s_in_len;
static uint16_t s_in_subtype;
static char s_in_name[DAB_MOT_NAME_MAX + 1];
static volatile bool s_in_busy;

/* decoded result, guarded by s_lock */
static dab_slide_t s_out;
static uint32_t s_out_seq;

static dab_sls_stats_t s_stats;
static jpeg_decoder_handle_t s_jpeg;

static void publish(const dab_slide_t *sl)
{
    uint16_t *old = NULL;
    portENTER_CRITICAL(&s_lock);
    old = s_out.pixels; /* never taken by the UI: drop it */
    s_out = *sl;
    s_out_seq++;
    portEXIT_CRITICAL(&s_lock);
    if (old) {
        heap_caps_free(old);
    }
}

/* Needs a little internal DMA memory: created at boot, before the DSP and USB
 * buffers fragment the internal heap. */
static bool jpeg_engine_init(void)
{
    jpeg_decode_engine_cfg_t ecfg = {.intr_priority = 0, .timeout_ms = 200};
    if (jpeg_new_decoder_engine(&ecfg, &s_jpeg) != ESP_OK) {
        s_jpeg = NULL;
        return false;
    }
    return true;
}

static bool decode_jpeg(const uint8_t *data, size_t len, dab_slide_t *sl)
{
    jpeg_decode_picture_info_t info;
    if (jpeg_decoder_get_info(data, len, &info) != ESP_OK || !info.width || !info.height ||
        info.width > MAX_DIM || info.height > MAX_DIM) {
        return false;
    }
    if (!s_jpeg && !jpeg_engine_init()) {
        return false;
    }
    const bool wide_mcu = info.sample_method == JPEG_DOWN_SAMPLING_YUV420 ||
                          info.sample_method == JPEG_DOWN_SAMPLING_YUV422;
    const uint32_t stride = (info.width + (wide_mcu ? 15 : 7)) & ~(uint32_t)(wide_mcu ? 15 : 7);
    const uint32_t ph = (info.height + 15) & ~15u;

    jpeg_decode_memory_alloc_cfg_t icfg = {.buffer_direction = JPEG_DEC_ALLOC_INPUT_BUFFER};
    jpeg_decode_memory_alloc_cfg_t ocfg = {.buffer_direction = JPEG_DEC_ALLOC_OUTPUT_BUFFER};
    size_t in_cap = 0, out_cap = 0;
    uint8_t *in = jpeg_alloc_decoder_mem(len, &icfg, &in_cap);
    uint8_t *out = jpeg_alloc_decoder_mem((size_t)stride * ph * 2, &ocfg, &out_cap);
    bool ok = false;
    if (in && out) {
        memcpy(in, data, len);
        jpeg_decode_cfg_t dcfg = {
            .output_format = JPEG_DECODE_OUT_FORMAT_RGB565,
            .rgb_order = JPEG_DEC_RGB_ELEMENT_ORDER_BGR,
            .conv_std = JPEG_YUV_RGB_CONV_STD_BT601,
        };
        uint32_t out_size = 0;
        const esp_err_t err = jpeg_decoder_process(s_jpeg, &dcfg, in, len, out, out_cap, &out_size);
        ok = err == ESP_OK && out_size >= stride * info.height * 2;
        if (!ok) {
            ESP_LOGW(TAG, "jpeg %ux%u: %s (%u bytes out)", (unsigned)info.width, (unsigned)info.height,
                     esp_err_to_name(err), (unsigned)out_size);
        }
    }
    if (in) {
        heap_caps_free(in);
    }
    if (!ok) {
        if (out) {
            heap_caps_free(out);
        }
        return false;
    }
    sl->pixels = (uint16_t *)out;
    sl->w = (uint16_t)info.width;
    sl->h = (uint16_t)info.height;
    sl->stride_px = (uint16_t)stride;
    sl->format = "JPEG";
    return true;
}

static bool decode_png(const uint8_t *data, size_t len, dab_slide_t *sl)
{
    png_image img;
    memset(&img, 0, sizeof(img));
    img.version = PNG_IMAGE_VERSION;
    if (!png_image_begin_read_from_memory(&img, data, len)) {
        return false;
    }
    if (!img.width || !img.height || img.width > MAX_DIM || img.height > MAX_DIM) {
        png_image_free(&img);
        return false;
    }
    img.format = PNG_FORMAT_RGB;
    const size_t rgb_len = PNG_IMAGE_SIZE(img);
    uint8_t *rgb = heap_caps_malloc(rgb_len, MALLOC_CAP_SPIRAM);
    uint16_t *px = heap_caps_aligned_alloc(64, (size_t)img.width * img.height * 2, MALLOC_CAP_SPIRAM);
    png_color bg = {0x10, 0x16, 0x22};
    bool ok = rgb && px && png_image_finish_read(&img, &bg, rgb, 0, NULL);
    if (ok) {
        for (size_t i = 0; i < (size_t)img.width * img.height; i++) {
            const uint8_t *c = rgb + 3 * i;
            px[i] = (uint16_t)(((c[0] & 0xF8) << 8) | ((c[1] & 0xFC) << 3) | (c[2] >> 3));
        }
    } else {
        png_image_free(&img);
    }
    heap_caps_free(rgb);
    if (!ok) {
        heap_caps_free(px);
        return false;
    }
    sl->pixels = px;
    sl->w = (uint16_t)img.width;
    sl->h = (uint16_t)img.height;
    sl->stride_px = (uint16_t)img.width;
    sl->format = "PNG";
    return true;
}

static void sls_task(void *arg)
{
    (void)arg;
    while (true) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (!s_in_busy) {
            continue;
        }
        dab_slide_t sl;
        memset(&sl, 0, sizeof(sl));
        snprintf(sl.name, sizeof(sl.name), "%s", s_in_name);
        sl.bytes = (uint32_t)s_in_len;
        xSemaphoreTake(s_dec_mtx, portMAX_DELAY);
        const bool ok = s_in_subtype == 1 ? decode_jpeg(s_in, s_in_len, &sl)
                                          : decode_png(s_in, s_in_len, &sl);
        xSemaphoreGive(s_dec_mtx);
        s_in_busy = false;
        if (ok) {
            s_stats.decoded++;
            msglog_add(MSG_SYS, "DAB+ slide %ux%u %s (%u KB) %s", sl.w, sl.h, sl.format,
                       (unsigned)((sl.bytes + 1023) / 1024), sl.name);
            publish(&sl);
        } else {
            s_stats.failed++;
            ESP_LOGW(TAG, "slide '%s' (%u bytes) could not be decoded", s_in_name, (unsigned)s_in_len);
        }
    }
}

static void dec_mtx_init(void)
{
    static portMUX_TYPE m = portMUX_INITIALIZER_UNLOCKED;
    portENTER_CRITICAL(&m);
    if (!s_dec_mtx) {
        s_dec_mtx = xSemaphoreCreateMutexStatic(&s_dec_buf);
    }
    portEXIT_CRITICAL(&m);
}

bool dab_sls_decode_image(const uint8_t *data, size_t len, dab_slide_t *out)
{
    memset(out, 0, sizeof(*out));
    if (!data || len < 8) {
        return false;
    }
    dec_mtx_init();
    bool ok = false;
    xSemaphoreTake(s_dec_mtx, portMAX_DELAY);
    if (data[0] == 0xFF && data[1] == 0xD8) {
        ok = decode_jpeg(data, len, out);
    } else if (!memcmp(data, "\x89PNG", 4)) {
        ok = decode_png(data, len, out);
    }
    xSemaphoreGive(s_dec_mtx);
    out->bytes = (uint32_t)len;
    return ok;
}

void dab_sls_start(void)
{
    dec_mtx_init();
    if (s_task) {
        return;
    }
    s_in = heap_caps_malloc(DAB_MOT_BODY_MAX, MALLOC_CAP_SPIRAM);
    if (!s_in) {
        return;
    }
    if (!jpeg_engine_init()) {
        ESP_LOGW(TAG, "JPEG engine not available yet");
    }
    if (xTaskCreatePinnedToCoreWithCaps(sls_task, "dab_sls", 32 * 1024, NULL, 3, &s_task, 0,
                                        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS) {
        s_task = NULL;
    }
}

void dab_sls_mot_cb(void *ctx, const dab_mot_object_t *obj)
{
    (void)ctx;
    if (obj->content_type != 2 || (obj->content_subtype != 1 && obj->content_subtype != 3)) {
        return; /* not a JPEG / PNG image */
    }
    s_stats.received++;
    if (!s_task || s_in_busy || obj->body_len > DAB_MOT_BODY_MAX) {
        return; /* still decoding the previous one: the carousel repeats */
    }
    memcpy(s_in, obj->body, obj->body_len);
    s_in_len = obj->body_len;
    s_in_subtype = obj->content_subtype;
    snprintf(s_in_name, sizeof(s_in_name), "%s", obj->name);
    s_in_busy = true;
    xTaskNotifyGive(s_task);
}

void dab_sls_clear(void)
{
    dab_slide_t sl;
    memset(&sl, 0, sizeof(sl));
    publish(&sl);
}

bool dab_sls_take(dab_slide_t *out, uint32_t *seq)
{
    bool fresh = false;
    portENTER_CRITICAL(&s_lock);
    if (s_out_seq != *seq) {
        *seq = s_out_seq;
        *out = s_out;
        s_out.pixels = NULL; /* ownership moves to the caller */
        fresh = true;
    }
    portEXIT_CRITICAL(&s_lock);
    return fresh;
}

void dab_sls_get_stats(dab_sls_stats_t *st)
{
    *st = s_stats;
}
