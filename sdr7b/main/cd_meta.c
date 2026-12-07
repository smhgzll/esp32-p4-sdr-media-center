/*
 * MusicBrainz / Cover Art Archive lookups for Audio CDs, cached on the microSD card. See cd_meta.h.
 * Release selection and the HTTP body handling follow meta.c of esp32_usb_cd_player (Andre Bernet, CC0).
 */
#include "cd_meta.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "cJSON.h"
#include "esp_app_desc.h"
#include "esp_crt_bundle.h"
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"

#include "cd_player.h"
#include "sdcard.h"
#include "wifi_manager.h"

static const char *TAG = "cd_meta";

#define MB_URL_FMT "https://musicbrainz.org/ws/2/discid/%s?toc=%s&inc=recordings+artist-credits+release-groups&cdstubs=no&fmt=json"
#define CAA_URL_FMT "https://coverartarchive.org/%s/%s/front-500"
#define MB_MAX_BYTES (1024 * 1024)
#define COVER_MAX_BYTES (1024 * 1024)
#define CACHE_SUBDIR "/sdr7b/cdmeta"
#define NOT_FOUND_MEMORY 8
static const int RETRY_S[] = {5, 15, 60, 180};
#define MAX_ATTEMPTS ((int)(sizeof(RETRY_S) / sizeof(RETRY_S[0])) + 1)

static struct {
    SemaphoreHandle_t lock;
    TaskHandle_t task;
    /* the disc (lock) */
    cd_disc_t disc;
    char discid[CD_DISCID_LEN + 1];
    char toc[CD_TOC_STR_MAX];
    bool has_cdtext;
    bool job, force;
    uint32_t job_gen;
    int attempts;
    int64_t retry_at;
    /* result (lock) */
    cd_meta_state_t state;
    char err[64];
    char not_found[NOT_FOUND_MEMORY][CD_DISCID_LEN + 1];
    int nf_next;
    bool online;
} M EXT_RAM_BSS_ATTR; /* PSRAM (internal RAM is short); defaults set in cd_meta_init() */

#define LOCK() xSemaphoreTake(M.lock, portMAX_DELAY)
#define UNLOCK() xSemaphoreGive(M.lock)

const char *cd_meta_state_name(cd_meta_state_t s)
{
    static const char *n[CD_META_COUNT] = {"-", "from the card", "waiting for Wi-Fi", "looking up", "found",
                                           "not found", "failed", "off"};
    return (unsigned)s < CD_META_COUNT ? n[s] : "?";
}

static void set_state(cd_meta_state_t s, const char *err)
{
    LOCK();
    M.state = s;
    snprintf(M.err, sizeof(M.err), "%s", err ? err : "");
    UNLOCK();
}

/* cJSON builds thousands of small nodes for a big reply: in PSRAM, internal RAM belongs to Wi-Fi */
static void *ps_malloc(size_t n)
{
    void *p = heap_caps_malloc(n, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    return p ? p : malloc(n);
}

static void ps_free(void *p)
{
    heap_caps_free(p);
}

static void copy_text(char *dst, size_t cap, const char *src)
{
    size_t n = src ? strlen(src) : 0;
    if (n >= cap) {
        n = cap - 1;
        while (n > 0 && ((unsigned char)src[n] & 0xC0) == 0x80) {
            n--;
        }
    }
    if (n) {
        memcpy(dst, src, n);
    }
    dst[n] = 0;
}

static const char *jstr(const cJSON *o, const char *k)
{
    const cJSON *v = cJSON_GetObjectItemCaseSensitive(o, k);
    return cJSON_IsString(v) ? v->valuestring : NULL;
}

static void artist_credit(const cJSON *o, char *out, size_t cap)
{
    char buf[2 * CD_TEXT_LEN] = "";
    const cJSON *c;
    cJSON_ArrayForEach(c, cJSON_GetObjectItemCaseSensitive(o, "artist-credit")) {
        const char *name = jstr(c, "name"), *join = jstr(c, "joinphrase");
        strlcat(buf, name ? name : "", sizeof(buf));
        strlcat(buf, join ? join : "", sizeof(buf));
    }
    copy_text(out, cap, buf);
}

/* ------------------------------------------------------------------ HTTP */

typedef struct {
    uint8_t *buf;
    size_t len, cap, max;
    bool overflow;
} body_t;

static esp_err_t http_event(esp_http_client_event_t *e)
{
    body_t *b = e->user_data;
    if (e->event_id != HTTP_EVENT_ON_DATA || esp_http_client_get_status_code(e->client) != 200 || b->overflow) {
        return ESP_OK; /* only the final reply's body, not those of redirects */
    }
    if (b->len + e->data_len + 1 > b->cap) {
        size_t cap = b->cap ? b->cap * 2 : 32768;
        while (cap < b->len + e->data_len + 1) {
            cap *= 2;
        }
        if (cap > b->max + 1) {
            cap = b->max + 1;
        }
        if (b->len + e->data_len + 1 > cap) {
            b->overflow = true;
            return ESP_OK;
        }
        uint8_t *nb = heap_caps_realloc(b->buf, cap, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!nb) {
            b->overflow = true;
            return ESP_OK;
        }
        b->buf = nb;
        b->cap = cap;
    }
    memcpy(b->buf + b->len, e->data, e->data_len);
    b->len += e->data_len;
    b->buf[b->len] = 0;
    return ESP_OK;
}

static esp_err_t http_get(const char *url, const char *accept, size_t max, uint8_t **body, size_t *len, char *err,
                          size_t errcap)
{
    static char ua[64];
    if (!ua[0]) {
        /* MusicBrainz asks for "application/version ( contact )" */
        snprintf(ua, sizeof(ua), "sdr7b/%s ( ESP32-P4 media player )", esp_app_get_description()->version);
    }
    body_t b = {.max = max};
    esp_http_client_config_t cfg = {
        .url = url,
        .user_agent = ua,
        .timeout_ms = 20000,
        .max_redirection_count = 10,
        .crt_bundle_attach = esp_crt_bundle_attach,
        .event_handler = http_event,
        .user_data = &b,
        .buffer_size = 4096,
        .buffer_size_tx = 1024,
    };
    esp_http_client_handle_t c = esp_http_client_init(&cfg);
    if (!c) {
        snprintf(err, errcap, "no memory");
        return ESP_ERR_NO_MEM;
    }
    esp_http_client_set_header(c, "Accept", accept);
    const int64_t t0 = esp_timer_get_time();
    const esp_err_t e = esp_http_client_perform(c);
    const int status = esp_http_client_get_status_code(c);
    esp_http_client_cleanup(c);
    ESP_LOGI(TAG, "GET %s: %s, HTTP %d, %u bytes, %d ms", url, esp_err_to_name(e), status, (unsigned)b.len,
             (int)((esp_timer_get_time() - t0) / 1000));
    if (e == ESP_OK && status == 200 && !b.overflow && b.len > 0) {
        *body = b.buf;
        *len = b.len;
        return ESP_OK;
    }
    const char *host = strstr(url, "://");
    host = host ? host + 3 : url;
    snprintf(err, errcap, "%.*s: %s, HTTP %d%s", (int)strcspn(host, "/"), host, esp_err_to_name(e), status,
             b.overflow ? ", too large" : "");
    heap_caps_free(b.buf);
    if (e != ESP_OK) {
        return e;
    }
    return status == 404 ? ESP_ERR_NOT_FOUND : b.overflow ? ESP_ERR_INVALID_SIZE : ESP_FAIL;
}

/* ------------------------------------------------------------------ MusicBrainz */

static bool medium_has_disc(const cJSON *medium, const char *discid)
{
    const cJSON *d;
    cJSON_ArrayForEach(d, cJSON_GetObjectItemCaseSensitive(medium, "discs")) {
        const char *id = jstr(d, "id");
        if (id && !strcmp(id, discid)) {
            return true;
        }
    }
    return false;
}

typedef struct {
    cd_mb_text_t *text;
    char release[40], group[40];
    bool front;
} mb_result_t;

static esp_err_t mb_parse(const char *json, const char *discid, int first_track, int tracks, mb_result_t *res)
{
    cJSON *root = cJSON_Parse(json);
    if (!root) {
        return ESP_ERR_INVALID_RESPONSE;
    }
    const cJSON *best_rel = NULL, *best_med = NULL, *rel;
    int best = -1;
    cJSON_ArrayForEach(rel, cJSON_GetObjectItemCaseSensitive(root, "releases")) {
        const cJSON *med, *pick = NULL;
        bool exact = false;
        cJSON_ArrayForEach(med, cJSON_GetObjectItemCaseSensitive(rel, "media")) {
            if (medium_has_disc(med, discid)) {
                pick = med;
                exact = true;
                break;
            }
            const cJSON *tc = cJSON_GetObjectItemCaseSensitive(med, "track-count");
            if (!pick && cJSON_IsNumber(tc) && tc->valueint == tracks) {
                pick = med;
            }
        }
        if (!pick) {
            continue;
        }
        const bool front = cJSON_IsTrue(
            cJSON_GetObjectItemCaseSensitive(cJSON_GetObjectItemCaseSensitive(rel, "cover-art-archive"), "front"));
        const int score = (exact ? 4 : 0) + (front ? 2 : 0);
        if (score > best) {
            best = score;
            best_rel = rel;
            best_med = pick;
        }
    }
    if (!best_rel) {
        cJSON_Delete(root);
        return ESP_ERR_NOT_FOUND;
    }
    cd_mb_text_t *m = heap_caps_calloc(1, sizeof(*m), MALLOC_CAP_SPIRAM);
    if (!m) {
        cJSON_Delete(root);
        return ESP_ERR_NO_MEM;
    }
    copy_text(m->album, sizeof(m->album), jstr(best_rel, "title"));
    artist_credit(best_rel, m->artist, sizeof(m->artist));
    const cJSON *trk;
    cJSON_ArrayForEach(trk, cJSON_GetObjectItemCaseSensitive(best_med, "tracks")) {
        const cJSON *pos = cJSON_GetObjectItemCaseSensitive(trk, "position");
        const int n = cJSON_IsNumber(pos) ? first_track + pos->valueint - 1 : 0;
        if (n < 1 || n > CD_MAX_TRACKS) {
            continue;
        }
        copy_text(m->track[n].title, sizeof(m->track[n].title), jstr(trk, "title"));
        artist_credit(trk, m->track[n].artist, sizeof(m->track[n].artist));
    }
    res->text = m;
    snprintf(res->release, sizeof(res->release), "%s", jstr(best_rel, "id") ? jstr(best_rel, "id") : "");
    const cJSON *rg = cJSON_GetObjectItemCaseSensitive(best_rel, "release-group");
    snprintf(res->group, sizeof(res->group), "%s", jstr(rg, "id") ? jstr(rg, "id") : "");
    res->front = best >= 2 && (best & 2);
    ESP_LOGI(TAG, "MusicBrainz: '%s' by '%s', release %s%s%s", m->album, m->artist, res->release,
             best >= 4 ? " (exact disc ID)" : " (TOC match)", res->front ? ", has cover" : "");
    cJSON_Delete(root);
    return ESP_OK;
}

/* ------------------------------------------------------------------ cache on the card */

static bool cache_dir(char *dir, size_t cap)
{
    if (!sdcard_mount()) {
        return false;
    }
    char p[48];
    snprintf(p, sizeof(p), "%s/sdr7b", sdcard_root());
    mkdir(p, 0775);
    snprintf(dir, cap, "%s" CACHE_SUBDIR, sdcard_root());
    mkdir(dir, 0775);
    return true;
}

static esp_err_t read_file(const char *path, uint8_t **data, size_t *len, size_t max)
{
    FILE *f = fopen(path, "rb");
    if (!f) {
        return ESP_ERR_NOT_FOUND;
    }
    fseek(f, 0, SEEK_END);
    const long size = ftell(f);
    fseek(f, 0, SEEK_SET);
    esp_err_t err = ESP_OK;
    if (size <= 0 || (size_t)size > max) {
        err = ESP_ERR_INVALID_SIZE;
    } else if (!(*data = ps_malloc((size_t)size + 1))) {
        err = ESP_ERR_NO_MEM;
    } else if (fread(*data, 1, (size_t)size, f) != (size_t)size) {
        heap_caps_free(*data);
        err = ESP_FAIL;
    } else {
        (*data)[size] = 0;
        *len = (size_t)size;
    }
    fclose(f);
    return err;
}

static bool write_file(const char *path, const void *data, size_t len)
{
    FILE *f = fopen(path, "wb");
    if (!f) {
        return false;
    }
    const size_t n = fwrite(data, 1, len, f);
    return fclose(f) == 0 && n == len;
}

static void cache_save(const char *discid, const mb_result_t *r, const uint8_t *jpg, size_t jpg_len)
{
    char dir[64], path[112];
    if (!cache_dir(dir, sizeof(dir))) {
        return;
    }
    if (jpg) {
        snprintf(path, sizeof(path), "%s/%s.jpg", dir, discid);
        write_file(path, jpg, jpg_len);
    }
    cJSON *root = cJSON_CreateObject();
    cJSON_AddStringToObject(root, "discid", discid);
    cJSON_AddStringToObject(root, "album", r->text->album);
    cJSON_AddStringToObject(root, "artist", r->text->artist);
    cJSON_AddStringToObject(root, "release", r->release);
    cJSON *arr = cJSON_AddArrayToObject(root, "tracks");
    for (int n = 1; n <= CD_MAX_TRACKS; n++) {
        if (r->text->track[n].title[0] || r->text->track[n].artist[0]) {
            cJSON *t = cJSON_CreateObject();
            cJSON_AddNumberToObject(t, "n", n);
            cJSON_AddStringToObject(t, "title", r->text->track[n].title);
            cJSON_AddStringToObject(t, "artist", r->text->track[n].artist);
            cJSON_AddItemToArray(arr, t);
        }
    }
    char *s = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (s) {
        snprintf(path, sizeof(path), "%s/%s.json", dir, discid);
        if (!write_file(path, s, strlen(s))) {
            ESP_LOGW(TAG, "writing %s failed", path);
        }
        cJSON_free(s);
    }
}

/* true when a .json was found (a .jpg alone gives the cover only) */
static bool cache_load(const char *discid)
{
    char dir[64], path[112];
    if (!cache_dir(dir, sizeof(dir))) {
        return false;
    }
    uint8_t *data = NULL;
    size_t len = 0;
    snprintf(path, sizeof(path), "%s/%s.jpg", dir, discid);
    if (read_file(path, &data, &len, COVER_MAX_BYTES) == ESP_OK) {
        cd_player_set_cover(discid, data, len);
        heap_caps_free(data);
    }
    snprintf(path, sizeof(path), "%s/%s.json", dir, discid);
    if (read_file(path, &data, &len, 256 * 1024) != ESP_OK) {
        return false;
    }
    cJSON *root = cJSON_Parse((const char *)data);
    heap_caps_free(data);
    const char *id = jstr(root, "discid");
    if (!root || !id || strcmp(id, discid)) {
        cJSON_Delete(root);
        return false;
    }
    cd_mb_text_t *m = heap_caps_calloc(1, sizeof(*m), MALLOC_CAP_SPIRAM);
    if (m) {
        copy_text(m->album, sizeof(m->album), jstr(root, "album"));
        copy_text(m->artist, sizeof(m->artist), jstr(root, "artist"));
        const cJSON *t;
        cJSON_ArrayForEach(t, cJSON_GetObjectItemCaseSensitive(root, "tracks")) {
            const cJSON *n = cJSON_GetObjectItemCaseSensitive(t, "n");
            if (cJSON_IsNumber(n) && n->valueint >= 1 && n->valueint <= CD_MAX_TRACKS) {
                copy_text(m->track[n->valueint].title, CD_TEXT_LEN, jstr(t, "title"));
                copy_text(m->track[n->valueint].artist, CD_TEXT_LEN, jstr(t, "artist"));
            }
        }
        cd_player_set_mb_text(discid, m);
    }
    cJSON_Delete(root);
    return true;
}

/* ------------------------------------------------------------------ task */

static void lookup(const char *discid, const char *toc, int first_track, int tracks)
{
    char err[64] = "";
    char url[sizeof(MB_URL_FMT) + CD_DISCID_LEN + CD_TOC_STR_MAX];
    snprintf(url, sizeof(url), MB_URL_FMT, discid, toc);
    set_state(CD_META_LOOKING_UP, NULL);
    uint8_t *body = NULL;
    size_t len = 0;
    esp_err_t e = http_get(url, "application/json", MB_MAX_BYTES, &body, &len, err, sizeof(err));
    mb_result_t r;
    memset(&r, 0, sizeof(r));
    if (e == ESP_OK) {
        e = mb_parse((const char *)body, discid, first_track, tracks, &r);
        heap_caps_free(body);
        if (e == ESP_ERR_INVALID_RESPONSE) {
            snprintf(err, sizeof(err), "MusicBrainz: bad reply");
        }
    }
    if (e == ESP_ERR_NOT_FOUND) {
        LOCK();
        snprintf(M.not_found[M.nf_next], sizeof(M.not_found[0]), "%s", discid);
        M.nf_next = (M.nf_next + 1) % NOT_FOUND_MEMORY;
        M.job = false;
        UNLOCK();
        set_state(CD_META_NOT_FOUND, NULL);
        ESP_LOGI(TAG, "disc %s is not in MusicBrainz", discid);
        return;
    }
    if (e != ESP_OK) {
        LOCK();
        M.attempts++;
        if (M.attempts < MAX_ATTEMPTS) {
            M.retry_at = esp_timer_get_time() + (int64_t)RETRY_S[M.attempts - 1] * 1000000;
        } else {
            M.job = false;
        }
        UNLOCK();
        set_state(CD_META_FAILED, err);
        return;
    }
    /* the cover: the release's, else the release group's */
    uint8_t *jpg = NULL;
    size_t jpg_len = 0;
    char cerr[64];
    snprintf(url, sizeof(url), CAA_URL_FMT, "release", r.release);
    if (!r.front || http_get(url, "image/jpeg", COVER_MAX_BYTES, &jpg, &jpg_len, cerr, sizeof(cerr)) != ESP_OK) {
        if (r.group[0]) {
            snprintf(url, sizeof(url), CAA_URL_FMT, "release-group", r.group);
            if (http_get(url, "image/jpeg", COVER_MAX_BYTES, &jpg, &jpg_len, cerr, sizeof(cerr)) != ESP_OK) {
                jpg = NULL;
            }
        }
    }
    cache_save(discid, &r, jpg, jpg_len);
    if (jpg) {
        cd_player_set_cover(discid, jpg, jpg_len);
        heap_caps_free(jpg);
    }
    cd_player_set_mb_text(discid, r.text); /* takes the text */
    LOCK();
    M.job = false;
    UNLOCK();
    set_state(CD_META_FOUND, NULL);
}

static void meta_task(void *arg)
{
    (void)arg;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1000));
        char discid[CD_DISCID_LEN + 1], toc[CD_TOC_STR_MAX];
        LOCK();
        const bool job = M.job && M.discid[0] && esp_timer_get_time() >= M.retry_at;
        const bool force = M.force;
        const uint32_t gen = M.job_gen;
        const int first = M.disc.count ? M.disc.t[0].number : 1;
        const int tracks = cd_audio_count(&M.disc);
        const bool online = M.online;
        memcpy(discid, M.discid, sizeof(discid));
        memcpy(toc, M.toc, sizeof(toc));
        bool known_unknown = false;
        for (int i = 0; i < NOT_FOUND_MEMORY; i++) {
            known_unknown |= !strcmp(M.not_found[i], discid);
        }
        UNLOCK();
        if (!job) {
            continue;
        }
        if (!force && M.attempts == 0 && M.state == CD_META_IDLE) {
            if (cache_load(discid)) {
                set_state(CD_META_CACHE, NULL);
                LOCK();
                if (gen == M.job_gen) {
                    M.job = false;
                }
                UNLOCK();
                continue;
            }
        }
        if (!force && known_unknown) {
            set_state(CD_META_NOT_FOUND, NULL);
            LOCK();
            M.job = false;
            UNLOCK();
            continue;
        }
        if (!online) {
            set_state(CD_META_OFF, NULL);
            LOCK();
            M.job = false;
            UNLOCK();
            continue;
        }
        if (!wifi_manager_connected()) {
            set_state(CD_META_WAITING, NULL); /* checked again every second */
            continue;
        }
        LOCK();
        M.force = false;
        UNLOCK();
        lookup(discid, toc, first, tracks);
    }
}

void cd_meta_init(void)
{
    if (M.lock) {
        return;
    }
    M.online = true;
    M.lock = xSemaphoreCreateMutex();
    cJSON_Hooks hooks = {.malloc_fn = ps_malloc, .free_fn = ps_free};
    cJSON_InitHooks(&hooks);
    nvs_handle_t h;
    if (nvs_open("cd", NVS_READONLY, &h) == ESP_OK) {
        uint8_t v;
        if (nvs_get_u8(h, "online", &v) == ESP_OK) {
            M.online = v != 0;
        }
        nvs_close(h);
    }
    /* HTTPS (mbedTLS handshake) and the PNG / JPEG cover decoder need a large stack; PSRAM: no flash writes here */
    xTaskCreatePinnedToCoreWithCaps(meta_task, "cd_meta", 32 * 1024, NULL, 3, &M.task, 0,
                                    MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
}

void cd_meta_disc_loaded(const cd_disc_t *disc, bool has_cdtext)
{
    LOCK();
    M.disc = *disc;
    cd_discid(disc, M.discid, M.toc, sizeof(M.toc));
    M.has_cdtext = has_cdtext;
    M.job = M.discid[0] != 0;
    M.job_gen++;
    M.force = false;
    M.attempts = 0;
    M.retry_at = 0;
    M.state = CD_META_IDLE;
    M.err[0] = 0;
    UNLOCK();
    if (M.task) {
        xTaskNotifyGive(M.task);
    }
}

void cd_meta_disc_unloaded(void)
{
    LOCK();
    M.discid[0] = 0;
    M.job = false;
    M.job_gen++;
    M.state = CD_META_IDLE;
    M.err[0] = 0;
    UNLOCK();
}

void cd_meta_refresh(void)
{
    LOCK();
    if (M.discid[0]) {
        M.job = true;
        M.force = true;
        M.attempts = 0;
        M.retry_at = 0;
    }
    UNLOCK();
    if (M.task) {
        xTaskNotifyGive(M.task);
    }
}

cd_meta_state_t cd_meta_get_state(char *err, size_t cap)
{
    if (!M.lock) {
        if (err && cap) {
            err[0] = 0;
        }
        return CD_META_IDLE;
    }
    LOCK();
    const cd_meta_state_t s = M.state;
    if (err && cap) {
        snprintf(err, cap, "%s", M.err);
    }
    UNLOCK();
    return s;
}

void cd_meta_set_online(bool on)
{
    M.online = on;
    nvs_handle_t h;
    if (nvs_open("cd", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, "online", on);
        nvs_commit(h);
        nvs_close(h);
    }
    if (on) {
        cd_meta_refresh();
    }
}

bool cd_meta_get_online(void)
{
    return M.online;
}
