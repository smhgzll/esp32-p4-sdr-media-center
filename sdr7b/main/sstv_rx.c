/*
 * SSTV input / output on the board. See sstv_rx.h.
 */
#include "sstv_rx.h"

#include <dirent.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/stream_buffer.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_codec_dev.h"
#include "bsp/esp32_p4_wifi6_touch_lcd_7b.h"

#include "audio_out.h"
#include "dsp.h"
#include "dsp_util.h"
#include "msglog.h"
#include "sdcard.h"

static const char *TAG = "sstv_rx";

#define IN_RATE DSP_AUDIO_RATE      /* 48 kHz: mic codec and radio audio */
#define DECIM (IN_RATE / SSTV_FS)   /* 3 */
#define BLOCK 960                   /* 20 ms at 48 kHz */
#define RADIO_SB_BYTES (IN_RATE)    /* 0.5 s of int16 */
#define SSTV_DIR BSP_SD_MOUNT_POINT "/SSTV"

static TaskHandle_t s_task;
static StreamBufferHandle_t s_sb;
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static sstv_rx_info_t s_info;          /* guarded by s_lock */
static sstv_t *s_dec;

static volatile sstv_src_t s_src;
static volatile int s_gain_db = 30;
static volatile bool s_gain_dirty;
static volatile int s_manual = -1;
static volatile bool s_stop_req;

static esp_codec_dev_handle_t s_mic;
static bool s_sd_tried;
static int s_file_no;

/* ------------------------------------------------------------ inputs */

static void radio_tap(const float *mono, size_t n)
{
    int16_t tmp[256];
    while (n > 0) {
        const size_t k = n > 256 ? 256 : n;
        for (size_t i = 0; i < k; i++) {
            const float v = mono[i] * 32767.0f;
            tmp[i] = (int16_t)(v > 32767.0f ? 32767 : v < -32768.0f ? -32768 : v);
        }
        xStreamBufferSend(s_sb, tmp, k * sizeof(int16_t), 0);
        mono += k;
        n -= k;
    }
}

static bool mic_open(void)
{
    if (s_mic) {
        return true;
    }
    s_mic = bsp_audio_codec_microphone_init();
    if (!s_mic) {
        ESP_LOGE(TAG, "microphone codec init failed");
        return false;
    }
    esp_codec_dev_sample_info_t fs = {
        .sample_rate = IN_RATE,
        .channel = 2,
        .bits_per_sample = 16,
    };
    const int err = esp_codec_dev_open(s_mic, &fs);
    if (err != ESP_CODEC_DEV_OK) {
        ESP_LOGE(TAG, "mic open: %d", err);
        esp_codec_dev_delete(s_mic);
        s_mic = NULL;
        return false;
    }
    esp_codec_dev_set_in_gain(s_mic, (float)s_gain_db);
    ESP_LOGI(TAG, "microphones open (48 kHz, 2 ch, gain %d dB)", s_gain_db);
    return true;
}

/* ------------------------------------------------------------ SD card */

static void sd_init(void)
{
    if (s_sd_tried) {
        return;
    }
    s_sd_tried = true;
    if (!sdcard_mount()) {
        ESP_LOGI(TAG, "no microSD card - SSTV images are not saved");
        return;
    }
    mkdir(SSTV_DIR, 0777);
    DIR *d = opendir(SSTV_DIR);
    if (d) {
        struct dirent *e;
        while ((e = readdir(d)) != NULL) {
            int k;
            if ((e->d_name[0] == 'S' || e->d_name[0] == 's') && sscanf(e->d_name + 1, "%d", &k) == 1 &&
                k > s_file_no) {
                s_file_no = k;
            }
        }
        closedir(d);
    }
    portENTER_CRITICAL(&s_lock);
    s_info.sd_ok = true;
    portEXIT_CRITICAL(&s_lock);
    ESP_LOGI(TAG, "microSD mounted, next image S%04d.BMP", s_file_no + 1);
}

static void put_le(uint8_t *p, uint32_t v, int n)
{
    for (int i = 0; i < n; i++) {
        p[i] = (uint8_t)(v >> (8 * i));
    }
}

static void save_bmp(const uint16_t *img, int w, int h)
{
    if (!s_info.sd_ok) {
        return;
    }
    char path[64];
    snprintf(path, sizeof(path), SSTV_DIR "/S%04d.BMP", ++s_file_no);
    FILE *f = fopen(path, "wb");
    if (!f) {
        ESP_LOGW(TAG, "cannot write %s", path);
        return;
    }
    const uint32_t stride = ((uint32_t)w * 3 + 3) & ~3u, data = stride * (uint32_t)h;
    uint8_t hdr[54] = {'B', 'M'};
    put_le(hdr + 2, 54 + data, 4);
    put_le(hdr + 10, 54, 4);
    put_le(hdr + 14, 40, 4);
    put_le(hdr + 18, (uint32_t)w, 4);
    put_le(hdr + 22, (uint32_t)h, 4);
    put_le(hdr + 26, 1, 2);
    put_le(hdr + 28, 24, 2);
    put_le(hdr + 34, data, 4);
    fwrite(hdr, 1, sizeof(hdr), f);
    uint8_t *line = heap_caps_calloc(1, stride, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    bool ok = line != NULL;
    for (int y = h - 1; ok && y >= 0; y--) { /* BMP rows are bottom-up, BGR */
        const uint16_t *p = img + (size_t)y * w;
        for (int x = 0; x < w; x++) {
            line[3 * x + 0] = (uint8_t)((p[x] & 31) * 255 / 31);
            line[3 * x + 1] = (uint8_t)(((p[x] >> 5) & 63) * 255 / 63);
            line[3 * x + 2] = (uint8_t)(((p[x] >> 11) & 31) * 255 / 31);
        }
        ok = fwrite(line, 1, stride, f) == stride;
    }
    free(line);
    fclose(f);
    if (ok) {
        portENTER_CRITICAL(&s_lock);
        s_info.saved++;
        snprintf(s_info.last_file, sizeof(s_info.last_file), "S%04d.BMP", s_file_no);
        portEXIT_CRITICAL(&s_lock);
        msglog_add(MSG_SYS, "SSTV image saved to microSD: S%04d.BMP", s_file_no);
    }
}

/* ------------------------------------------------------------ task */

static void publish(void)
{
    sstv_status_t st;
    memset(&st, 0, sizeof(st));
    if (s_dec) {
        sstv_get_status(s_dec, &st);
    }
    portENTER_CRITICAL(&s_lock);
    s_info.source = s_src;
    s_info.ready = s_dec != NULL;
    s_info.mic_ok = s_mic != NULL;
    s_info.mic_gain_db = s_gain_db;
    s_info.st = st;
    portEXIT_CRITICAL(&s_lock);
}

static void sstv_task(void *arg)
{
    (void)arg;
    rfir_t dec;
    if (!rfir_init(&dec, 47, 3600.0f, IN_RATE, DECIM, WIN_HAMMING, BLOCK)) {
        ESP_LOGE(TAG, "no memory for the decimator");
        vTaskDelete(NULL);
        return;
    }
    int16_t *raw = heap_caps_malloc(BLOCK * 2 * sizeof(int16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    float *in = heap_caps_malloc(BLOCK * sizeof(float), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    float *out = heap_caps_malloc(BLOCK * sizeof(float), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    configASSERT(raw && in && out);
    uint32_t seen_seq = 0, seen_done = 0;
    sstv_src_t cur = SSTV_SRC_OFF;

    while (true) {
        const sstv_src_t src = s_src;
        if (src != cur) {
            audio_out_set_tap(src == SSTV_SRC_RADIO ? radio_tap : NULL);
            xStreamBufferReset(s_sb);
            rfir_reset(&dec);
            cur = src;
        }
        if (src == SSTV_SRC_OFF) {
            publish();
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(500));
            continue;
        }
        if (!s_dec) {
            s_dec = sstv_create();
            if (!s_dec) {
                msglog_add(MSG_SYS, "SSTV: out of memory");
                s_src = SSTV_SRC_OFF;
                continue;
            }
            sd_init();
        }

        size_t n = 0;
        if (src == SSTV_SRC_MIC) {
            if (!mic_open()) {
                msglog_add(MSG_SYS, "SSTV: microphone not available");
                s_src = SSTV_SRC_OFF;
                continue;
            }
            if (s_gain_dirty) {
                s_gain_dirty = false;
                esp_codec_dev_set_in_gain(s_mic, (float)s_gain_db);
            }
            if (esp_codec_dev_read(s_mic, raw, BLOCK * 2 * sizeof(int16_t)) == ESP_CODEC_DEV_OK) {
                for (int i = 0; i < BLOCK; i++) {
                    in[i] = ((float)raw[2 * i] + (float)raw[2 * i + 1]) * (0.5f / 32768.0f);
                }
                n = BLOCK;
            } else {
                vTaskDelay(pdMS_TO_TICKS(20));
            }
        } else {
            const size_t got = xStreamBufferReceive(s_sb, raw, BLOCK * sizeof(int16_t), pdMS_TO_TICKS(100));
            n = got / sizeof(int16_t);
            for (size_t i = 0; i < n; i++) {
                in[i] = raw[i] * (1.0f / 32768.0f);
            }
        }

        const int manual = s_manual;
        if (manual >= 0) {
            s_manual = -1;
            sstv_start_manual(s_dec, (sstv_mode_t)manual);
        }
        if (s_stop_req) {
            s_stop_req = false;
            sstv_stop(s_dec);
        }
        if (n) {
            const int k = rfir_run(&dec, in, (int)n, out);
            sstv_process(s_dec, out, (size_t)k);
        }

        sstv_status_t st;
        sstv_get_status(s_dec, &st);
        if (st.image_seq != seen_seq) {
            seen_seq = st.image_seq;
            msglog_add(MSG_SYS, "SSTV: receiving %s (%s)", sstv_mode_name(st.mode), st.manual ? "manual" : "VIS");
        }
        if (st.images_done != seen_done) {
            seen_done = st.images_done;
            msglog_add(MSG_SYS, "SSTV: %s image done, %d/%d lines, slant %+.0f ppm", sstv_mode_name(st.mode),
                       st.lines_done, st.lines_total, st.slant_ppm);
            int w, h;
            const uint16_t *img = sstv_image(s_dec, &w, &h);
            save_bmp(img, w, st.lines_done < h ? st.lines_done : h);
        }
        publish();
    }
}

/* ------------------------------------------------------------ API */

void sstv_rx_start(void)
{
    if (s_task) {
        return;
    }
    s_sb = xStreamBufferCreateWithCaps(RADIO_SB_BYTES, 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_sb) {
        return;
    }
    if (xTaskCreatePinnedToCoreWithCaps(sstv_task, "sstv", 8192, NULL, 4, &s_task, 0,
                                        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS) {
        s_task = NULL;
    }
}

void sstv_rx_set_source(sstv_src_t src)
{
    s_src = src;
    if (s_task) {
        xTaskNotifyGive(s_task);
    }
}

void sstv_rx_set_mic_gain(int db)
{
    s_gain_db = db < 0 ? 0 : db > 37 ? 37 : db;
    s_gain_dirty = true;
}

void sstv_rx_manual(sstv_mode_t mode)
{
    s_manual = (int)mode;
}

void sstv_rx_stop_image(void)
{
    s_stop_req = true;
}

void sstv_rx_get_info(sstv_rx_info_t *out)
{
    portENTER_CRITICAL(&s_lock);
    *out = s_info;
    portEXIT_CRITICAL(&s_lock);
}

const uint16_t *sstv_rx_image(void)
{
    if (!s_dec) {
        return NULL;
    }
    int w, h;
    return sstv_image(s_dec, &w, &h);
}
