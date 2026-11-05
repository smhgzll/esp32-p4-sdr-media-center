#include "dab_player.h"

#include <math.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/idf_additions.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "neaacdec.h"

#include "audio_out.h"

static const char *TAG = "dab_player";

#define AU_MAX      1024        /* DAB+ AUs are < 1 KiB (sub-channel <= 384 kbit/s) */
#define QUEUE_DEPTH 24          /* ~0.5 s at 48 AU/s */
#define OUT_RATE    48000

typedef struct {
    uint16_t len;
    uint32_t config_seq;
    uint8_t asc[8];
    uint8_t asc_len;
    uint8_t data[AU_MAX];
} au_msg_t;

static QueueHandle_t s_q;
static au_msg_t *s_pool;            /* QUEUE_DEPTH + 1 slots, PSRAM */
static QueueHandle_t s_free;        /* indices of free pool slots */
static volatile bool s_reset;
static volatile uint32_t s_decoded, s_errors, s_dropped;

void dab_player_push_au(const uint8_t *au, size_t len, const dabplus_info_t *info)
{
    if (!s_q || len == 0 || len > AU_MAX || !info || info->asc_len == 0) {
        return;
    }
    uint8_t idx;
    if (xQueueReceive(s_free, &idx, 0) != pdTRUE) {
        s_dropped++;
        return;
    }
    au_msg_t *m = &s_pool[idx];
    m->len = (uint16_t)len;
    m->config_seq = info->config_seq;
    m->asc_len = (uint8_t)(info->asc_len > sizeof(m->asc) ? sizeof(m->asc) : info->asc_len);
    memcpy(m->asc, info->asc, m->asc_len);
    memcpy(m->data, au, len);
    xQueueSend(s_q, &idx, 0);
}

void dab_player_reset(void)
{
    s_reset = true;
}

void dab_player_get_stats(uint32_t *decoded, uint32_t *errors, uint32_t *dropped)
{
    if (decoded) *decoded = s_decoded;
    if (errors) *errors = s_errors;
    if (dropped) *dropped = s_dropped;
}

/* Linear-interpolating resampler to 48 kHz for interleaved stereo
 * (DAB+ outputs 32 or 48 kHz). */
typedef struct {
    float pos;      /* fractional read position into the current block */
    float last[2];  /* last frame of the previous block */
} resamp_t;

static size_t resample(resamp_t *r, const float *in, size_t n, uint32_t in_rate, float *out, size_t max)
{
    if (in_rate == OUT_RATE) {
        const size_t k = n < max ? n : max;
        memcpy(out, in, 2 * k * sizeof(float));
        return k;
    }
    const float step = (float)in_rate / (float)OUT_RATE;
    size_t m = 0;
    float p = r->pos;
    while (m < max) {
        const int i = (int)floorf(p);  /* frame index, -1 = previous block's last */
        if (i + 1 >= (int)n) {
            break;
        }
        const float f = p - (float)i;
        for (int c = 0; c < 2; c++) {
            const float a = (i < 0) ? r->last[c] : in[2 * i + c];
            const float b = in[2 * (i + 1) + c];
            out[2 * m + c] = a + (b - a) * f;
        }
        m++;
        p += step;
    }
    r->pos = p - (float)n;
    if (n) {
        r->last[0] = in[2 * (n - 1)];
        r->last[1] = in[2 * (n - 1) + 1];
    }
    return m;
}

static void player_task(void *arg)
{
    (void)arg;
    NeAACDecHandle dec = NULL;
    uint32_t cfg_seq = UINT32_MAX;
    resamp_t rs = {.pos = -1.0f};
    float *pcmf = heap_caps_malloc(sizeof(float) * 2 * 4096, MALLOC_CAP_SPIRAM);
    float *out = heap_caps_malloc(sizeof(float) * 2 * 6200, MALLOC_CAP_SPIRAM);
    assert(pcmf && out);

    while (true) {
        uint8_t idx;
        if (xQueueReceive(s_q, &idx, pdMS_TO_TICKS(500)) != pdTRUE) {
            continue;
        }
        au_msg_t *m = &s_pool[idx];
        if (s_reset) {
            s_reset = false;
            cfg_seq = UINT32_MAX; /* re-init on the next AU */
        }
        if (m->config_seq != cfg_seq || !dec) {
            if (dec) {
                NeAACDecClose(dec);
            }
            dec = NeAACDecOpen();
            NeAACDecConfigurationPtr c = NeAACDecGetCurrentConfiguration(dec);
            c->outputFormat = FAAD_FMT_16BIT;
            c->downMatrix = 1;
            c->defObjectType = LC;
            NeAACDecSetConfiguration(dec, c);
            unsigned long rate = 0;
            unsigned char ch = 0;
            if ((signed char)NeAACDecInit2(dec, m->asc, m->asc_len, &rate, &ch) < 0) {
                ESP_LOGW(TAG, "decoder init failed for ASC (%u bytes)", m->asc_len);
                NeAACDecClose(dec);
                dec = NULL;
                xQueueSend(s_free, &idx, 0);
                continue;
            }
            cfg_seq = m->config_seq;
            rs.pos = -1.0f;
            ESP_LOGI(TAG, "AAC decoder ready: %lu Hz, %u ch", rate, ch);
        }

        NeAACDecFrameInfo fi;
        int16_t *pcm = NeAACDecDecode(dec, &fi, m->data, m->len);
        xQueueSend(s_free, &idx, 0);
        if (fi.error || !pcm || fi.samples == 0) {
            s_errors++;
            continue;
        }
        s_decoded++;
        const unsigned chn = fi.channels ? fi.channels : 1;
        size_t frames = fi.samples / chn;
        if (frames > 4096) {
            frames = 4096;
        }
        /* stereo stays stereo (PCM5102A); mono is duplicated. The decoder
         * may switch between 1 and 2 channels (PS), each frame on its own. */
        for (size_t i = 0; i < frames; i++) {
            const float l = pcm[i * chn] * (1.0f / 32768.0f);
            const float r = chn >= 2 ? pcm[i * chn + 1] * (1.0f / 32768.0f) : l;
            pcmf[2 * i] = l;
            pcmf[2 * i + 1] = r;
        }
        const size_t n = resample(&rs, pcmf, frames, fi.samplerate, out, 6200);
        audio_out_push_stereo(out, n);
    }
}

void dab_player_start(void)
{
    if (s_q) {
        return;
    }
    s_pool = heap_caps_calloc(QUEUE_DEPTH + 1, sizeof(au_msg_t), MALLOC_CAP_SPIRAM);
    s_q = xQueueCreate(QUEUE_DEPTH + 1, sizeof(uint8_t));
    s_free = xQueueCreate(QUEUE_DEPTH + 1, sizeof(uint8_t));
    assert(s_pool && s_q && s_free);
    for (uint8_t i = 0; i <= QUEUE_DEPTH; i++) {
        xQueueSend(s_free, &i, 0);
    }
    /* FAAD2's HE-AAC v2 path keeps two 38x64 complex QMF matrices (~40 KB)
     * on the stack in sbrDecodeSingleFramePS(); internal RAM can't spare a
     * block that big, so this task's stack lives in PSRAM. */
    if (xTaskCreatePinnedToCoreWithCaps(player_task, "dab_aac", 96 * 1024, NULL, 9, NULL, 0,
                                        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS) {
        ESP_LOGE(TAG, "cannot create AAC task");
    }
}
