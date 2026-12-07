/*
 * Station directory of the radio map (see radiomap.h).
 */
#include "radiomap.h"

#include <stdio.h>
#include <string.h>
#include <sys/stat.h>

#include "esp_app_desc.h"
#include "esp_crt_bundle.h"
#include "esp_heap_caps.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include "radiomap_parse.h"
#include "sdcard.h"
#include "wifi_manager.h"
#include "worldmap.h"

static const char *TAG = "radiomap";

#define CAP_STATIONS 30000
#define POOL_BYTES   (3u * 1024u * 1024u)
#define RX_BYTES     8192
#define CACHE_DIR    "/sdcard/sdr7b"
#define CACHE_FILE   CACHE_DIR "/radiomap.bin"
#define CACHE_MAGIC  "RMC2" /* RMC1 files may hold a list that was cut short */
/* the list in pages: a page that breaks off is fetched again (from the next server), not the whole list. CSV: about
 * half the bytes of the JSON (~16 MB for the whole list), same stations (tests/host/test_radiomap.c) */
#define LIST_FMT     "/csv/stations/search?has_geo_info=true&hidebroken=true&order=clickcount&reverse=true&offset=%d&limit=%d"
#define PAGE         2500
#define DUP_CHECK    64  /* first stations of a page checked against the last 2 * DUP_CHECK kept: the order can shift */

/* the round-robin name first, then single servers (the API asks clients to spread over them) */
static const char *const HOSTS[] = {"all.api.radio-browser.info", "de1.api.radio-browser.info",
                                    "de2.api.radio-browser.info", "fi1.api.radio-browser.info"};

enum { JOB_LOAD, JOB_CLICK };
typedef struct {
    int job;
    bool refresh;
    uint8_t uuid[16];
} job_t;

typedef struct {
    char magic[4];
    uint32_t count, pool_used, countries;
    int64_t fetched;
    uint32_t cn[26 * 26];
} cache_head_t;

static rm_station_t *s_st;     /* PSRAM */
static char *s_pool;           /* PSRAM; offset 0 = "" */
static uint32_t s_pool_used;
static int s_count;            /* published with release order after the entry is written */
static uint32_t s_cn[26 * 26]; /* country name per code */
static rm_status_t s_status;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static QueueHandle_t s_q;
static rm_parser_t *s_parser;
static char s_ua[48];
static int s_page_base, s_page_recs; /* stations kept before the page, stations read in the page */

/* ------------------------------------------------------------------ store */

static uint32_t pool_add(const char *s)
{
    const size_t n = strlen(s) + 1;
    if (n == 1) {
        return 0;
    }
    if (s_pool_used + n >= POOL_BYTES - 1) {
        return UINT32_MAX;
    }
    const uint32_t o = s_pool_used;
    memcpy(s_pool + o, s, n);
    s_pool_used += (uint32_t)n;
    return o;
}

static void store_reset(void)
{
    __atomic_store_n(&s_count, 0, __ATOMIC_RELEASE);
    s_pool_used = 1;
    s_pool[0] = 0;
    memset(s_cn, 0, sizeof(s_cn));
    portENTER_CRITICAL(&s_mux);
    s_status.count = 0;
    s_status.seen = 0;
    s_status.countries = 0;
    s_status.kbytes = 0;
    portEXIT_CRITICAL(&s_mux);
}

static int cc_index(const char *cc)
{
    const int a = cc[0] - 'A', b = cc[1] - 'A';
    return a >= 0 && a < 26 && b >= 0 && b < 26 ? a * 26 + b : -1;
}

static void on_rec(const rm_rec_t *r, void *user)
{
    (void)user;
    portENTER_CRITICAL(&s_mux);
    s_status.seen++;
    portEXIT_CRITICAL(&s_mux);
    const int n = s_count;
    if (s_page_recs++ < DUP_CHECK && s_page_base > 0) {
        uint8_t u[16];
        if (rm_uuid_parse(r->uuid, u)) {
            for (int k = s_page_base - 1; k >= 0 && k >= s_page_base - 2 * DUP_CHECK; k--) {
                if (!memcmp(s_st[k].uuid, u, 16)) {
                    return; /* already in the previous page */
                }
            }
        }
    }
    if (!rm_rec_usable(r) || n >= CAP_STATIONS) {
        return;
    }
    rm_station_t *st = &s_st[n];
    const uint32_t name = pool_add(r->name[0] ? r->name : "Unnamed station");
    const uint32_t url = pool_add(r->url);
    const uint32_t region = r->region[0] ? pool_add(r->region) : 0;
    if (name == UINT32_MAX || url == UINT32_MAX || region == UINT32_MAX) {
        return; /* the text pool is full */
    }
    wm_project((float)r->lon, (float)r->lat, &st->x, &st->y);
    st->name = name;
    st->url = url;
    st->region = region;
    st->cc[0] = (char)(r->cc[0] >= 'a' && r->cc[0] <= 'z' ? r->cc[0] - 32 : r->cc[0]);
    st->cc[1] = (char)(r->cc[1] >= 'a' && r->cc[1] <= 'z' ? r->cc[1] - 32 : r->cc[1]);
    st->kbps = (uint16_t)(r->kbps > 0 && r->kbps < 65535 ? r->kbps : 0);
    st->codec = (uint8_t)rm_codec_of(r->codec);
    if (!rm_uuid_parse(r->uuid, st->uuid)) {
        memset(st->uuid, 0, sizeof(st->uuid));
    }
    const int ci = cc_index(st->cc);
    int countries_add = 0;
    if (ci >= 0 && !s_cn[ci] && r->country[0]) {
        const uint32_t o = pool_add(r->country);
        if (o != UINT32_MAX) {
            s_cn[ci] = o;
            countries_add = 1;
        }
    }
    __atomic_store_n(&s_count, n + 1, __ATOMIC_RELEASE);
    portENTER_CRITICAL(&s_mux);
    s_status.count = n + 1;
    s_status.countries += countries_add;
    portEXIT_CRITICAL(&s_mux);
}

static void set_state(rm_state_t st, const char *err)
{
    portENTER_CRITICAL(&s_mux);
    s_status.state = st;
    snprintf(s_status.error, sizeof(s_status.error), "%s", err ? err : "");
    portEXIT_CRITICAL(&s_mux);
}

/* ------------------------------------------------------------------ card cache */

static bool cache_load(void)
{
    if (!sdcard_mount()) {
        return false;
    }
    FILE *f = fopen(CACHE_FILE, "rb");
    if (!f) {
        return false;
    }
    cache_head_t *h = heap_caps_malloc(sizeof(*h), MALLOC_CAP_SPIRAM);
    bool ok = h && fread(h, sizeof(*h), 1, f) == 1 && !memcmp(h->magic, CACHE_MAGIC, 4) &&
              h->count <= CAP_STATIONS && h->pool_used <= POOL_BYTES - 1 && h->pool_used >= 1;
    if (ok) {
        store_reset();
        ok = fread(s_st, sizeof(rm_station_t), h->count, f) == h->count &&
             fread(s_pool, 1, h->pool_used, f) == h->pool_used;
    }
    fclose(f);
    if (ok) {
        s_pool_used = h->pool_used;
        s_pool[POOL_BYTES - 1] = 0;
        memcpy(s_cn, h->cn, sizeof(s_cn));
        __atomic_store_n(&s_count, (int)h->count, __ATOMIC_RELEASE);
        portENTER_CRITICAL(&s_mux);
        s_status.count = (int)h->count;
        s_status.seen = (int)h->count;
        s_status.countries = (int)h->countries;
        s_status.from_card = true;
        s_status.fetched = (time_t)h->fetched;
        portEXIT_CRITICAL(&s_mux);
        ESP_LOGI(TAG, "%u stations from %s", (unsigned)h->count, CACHE_FILE);
    } else {
        store_reset();
    }
    heap_caps_free(h);
    return ok;
}

static void cache_save(void)
{
    if (!sdcard_mount()) {
        return;
    }
    mkdir(CACHE_DIR, 0775);
    cache_head_t *h = heap_caps_calloc(1, sizeof(*h), MALLOC_CAP_SPIRAM);
    if (!h) {
        return;
    }
    memcpy(h->magic, CACHE_MAGIC, 4);
    h->count = (uint32_t)s_count;
    h->pool_used = s_pool_used;
    h->countries = (uint32_t)s_status.countries;
    h->fetched = (int64_t)s_status.fetched;
    memcpy(h->cn, s_cn, sizeof(s_cn));
    FILE *f = fopen(CACHE_DIR "/radiomap.tmp", "wb");
    bool ok = f && fwrite(h, sizeof(*h), 1, f) == 1 && fwrite(s_st, sizeof(rm_station_t), h->count, f) == h->count &&
              fwrite(s_pool, 1, s_pool_used, f) == s_pool_used;
    if (f) {
        ok &= fclose(f) == 0;
    }
    heap_caps_free(h);
    if (ok) {
        remove(CACHE_FILE);
        ok = rename(CACHE_DIR "/radiomap.tmp", CACHE_FILE) == 0;
    }
    ESP_LOGI(TAG, "list %s %s", ok ? "saved to" : "could not be saved to", CACHE_FILE);
}

/* ------------------------------------------------------------------ network */

static esp_http_client_handle_t open_get(const char *url)
{
    const esp_http_client_config_t cfg = {
        .url = url,
        .user_agent = s_ua,
        .timeout_ms = 20000,
        .buffer_size = 8192, /* above SPIRAM_MALLOC_ALWAYSINTERNAL: the receive buffer goes to PSRAM */
        .max_redirection_count = 3,
        .crt_bundle_attach = esp_crt_bundle_attach, /* in case a server sends us to https */
    };
    esp_http_client_handle_t c = esp_http_client_init(&cfg);
    if (!c) {
        return NULL;
    }
    if (esp_http_client_open(c, 0) != ESP_OK) {
        esp_http_client_cleanup(c);
        return NULL;
    }
    esp_http_client_fetch_headers(c);
    if (esp_http_client_get_status_code(c) != 200) {
        ESP_LOGW(TAG, "%s: HTTP %d", url, esp_http_client_get_status_code(c));
        esp_http_client_close(c);
        esp_http_client_cleanup(c);
        return NULL;
    }
    return c;
}

/* back to the state before a page that broke off */
static void roll_back(int count, uint32_t pool_used)
{
    __atomic_store_n(&s_count, count, __ATOMIC_RELEASE);
    s_pool_used = pool_used;
    int countries = 0;
    for (int ci = 0; ci < 26 * 26; ci++) {
        if (s_cn[ci] >= pool_used) {
            s_cn[ci] = 0;
        }
        countries += s_cn[ci] != 0;
    }
    portENTER_CRITICAL(&s_mux);
    s_status.count = count;
    s_status.countries = countries;
    portEXIT_CRITICAL(&s_mux);
}

/* the whole list, page by page; true = complete */
static bool fetch(void)
{
    char *rx = heap_caps_malloc(RX_BYTES, MALLOC_CAP_SPIRAM);
    if (!rx || (!s_parser && !(s_parser = heap_caps_malloc(sizeof(rm_parser_t), MALLOC_CAP_SPIRAM)))) {
        heap_caps_free(rx);
        set_state(RM_ERROR, "Out of memory");
        return false;
    }
    store_reset();
    portENTER_CRITICAL(&s_mux);
    s_status.from_card = false;
    portEXIT_CRITICAL(&s_mux);
    const size_t nhosts = sizeof(HOSTS) / sizeof(HOSTS[0]);
    size_t host = 0;
    int offset = 0, fails = 0;
    uint64_t total = 0;
    bool done = false;
    const uint32_t t0 = esp_log_timestamp();
    while (!done && fails < 6 && wifi_manager_connected()) {
        char url[220];
        snprintf(url, sizeof(url), "http://%s" LIST_FMT, HOSTS[host], offset, PAGE);
        const int count0 = s_count;
        const uint32_t pool0 = s_pool_used;
        esp_http_client_handle_t c = open_get(url);
        bool complete = false;
        if (c) {
            rm_parser_init_csv(s_parser, on_rec, NULL);
            s_page_base = count0;
            s_page_recs = 0;
            for (;;) {
                const int n = esp_http_client_read(c, rx, RX_BYTES);
                if (n <= 0) {
                    break;
                }
                rm_parser_feed(s_parser, rx, (size_t)n);
                total += (uint64_t)n;
                portENTER_CRITICAL(&s_mux);
                s_status.kbytes = (uint32_t)(total / 1024);
                portEXIT_CRITICAL(&s_mux);
            }
            complete = esp_http_client_is_complete_data_received(c) && rm_parser_complete(s_parser);
            esp_http_client_close(c);
            esp_http_client_cleanup(c);
        }
        if (complete) {
            offset += s_parser->objects;
            done = s_parser->objects < PAGE;
            fails = 0;
        } else {
            ESP_LOGW(TAG, "%s: page at %d %s", HOSTS[host], offset, c ? "broke off" : "not fetched");
            roll_back(count0, pool0);
            fails++;
            host = (host + 1) % nhosts;
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }
    heap_caps_free(rx);
    ESP_LOGI(TAG, "%u kB in %u ms, %d stations, %d kept%s", (unsigned)(total / 1024),
             (unsigned)(esp_log_timestamp() - t0), offset, s_count, done ? "" : " (incomplete)");
    if (done) {
        const time_t now = time(NULL);
        portENTER_CRITICAL(&s_mux);
        s_status.fetched = now > 1704067200 ? now : 0;
        portEXIT_CRITICAL(&s_mux);
    }
    return done;
}

static void count_rec(const rm_rec_t *r, void *user)
{
    (void)r;
    (*(int *)user)++;
}

typedef struct {
    char url[200];
    bool parse;
} speed_arg_t;

static void speed_task(void *arg);

void radiomap_speedtest_task(const char *url, bool parse, int prio, int core)
{
    speed_arg_t *a = heap_caps_calloc(1, sizeof(*a), MALLOC_CAP_SPIRAM);
    if (!a) {
        return;
    }
    snprintf(a->url, sizeof(a->url), "%s", url);
    a->parse = parse;
    xTaskCreatePinnedToCoreWithCaps(speed_task, "rm_speed", 8192, a, prio, NULL, core,
                                    MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
}

void radiomap_speedtest(const char *url, bool parse)
{
    char *rx = heap_caps_malloc(RX_BYTES, MALLOC_CAP_SPIRAM);
    rm_parser_t *p = parse ? heap_caps_malloc(sizeof(rm_parser_t), MALLOC_CAP_SPIRAM) : NULL;
    esp_http_client_handle_t c = rx && (!parse || p) ? open_get(url) : NULL;
    if (!c) {
        printf("radiomap: could not open %s\n", url);
        heap_caps_free(rx);
        heap_caps_free(p);
        return;
    }
    int recs = 0;
    if (p) {
        if (strstr(url, "/csv/")) {
            rm_parser_init_csv(p, count_rec, &recs);
        } else {
            rm_parser_init(p, count_rec, &recs);
        }
    }
    uint64_t total = 0, reads = 0;
    int64_t parse_us = 0;
    const int64_t t0 = esp_timer_get_time();
    for (;;) {
        const int n = esp_http_client_read(c, rx, RX_BYTES);
        if (n <= 0) {
            break;
        }
        total += (uint64_t)n;
        reads++;
        if (p) {
            const int64_t a = esp_timer_get_time();
            rm_parser_feed(p, rx, (size_t)n);
            parse_us += esp_timer_get_time() - a;
        }
    }
    const int64_t us = esp_timer_get_time() - t0;
    esp_http_client_close(c);
    esp_http_client_cleanup(c);
    printf("radiomap: %u kB in %u ms = %u kB/s, %u reads, parse %u ms, %d stations\n", (unsigned)(total / 1024),
           (unsigned)(us / 1000), (unsigned)(us > 0 ? total * 1000000 / 1024 / (uint64_t)us : 0), (unsigned)reads,
           (unsigned)(parse_us / 1000), recs);
    heap_caps_free(rx);
    heap_caps_free(p);
}

static void speed_task(void *arg)
{
    speed_arg_t *a = arg;
    printf("radiomap: test in a task, priority %u, core %d\n", (unsigned)uxTaskPriorityGet(NULL), xPortGetCoreID());
    radiomap_speedtest(a->url, a->parse);
    heap_caps_free(a);
    vTaskDeleteWithCaps(NULL);
}

static void click(const uint8_t uuid[16])
{
    char id[37], url[160];
    rm_uuid_format(uuid, id);
    snprintf(url, sizeof(url), "http://%s/json/url/%s", HOSTS[0], id);
    esp_http_client_handle_t c = open_get(url);
    if (c) {
        char b[256];
        while (esp_http_client_read(c, b, sizeof(b)) > 0) {
        }
        esp_http_client_close(c);
        esp_http_client_cleanup(c);
    }
}

static void task(void *arg)
{
    (void)arg;
    job_t j;
    for (;;) {
        if (xQueueReceive(s_q, &j, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        if (j.job == JOB_CLICK) {
            if (wifi_manager_connected()) {
                click(j.uuid);
            }
            continue;
        }
        set_state(RM_LOADING, NULL);
        if (!j.refresh && cache_load()) {
            set_state(RM_READY, NULL);
            continue;
        }
        if (!wifi_manager_connected()) {
            set_state(RM_ERROR, "Needs Wi-Fi (Settings - Wi-Fi)");
            continue;
        }
        if (fetch()) {
            set_state(RM_READY, NULL);
            cache_save();
        } else if (s_count) {
            /* keep what came, but do not save it: the next opening fetches the list again */
            set_state(RM_READY, "List incomplete: Update to try again");
        } else {
            set_state(RM_ERROR, "radio-browser.info did not answer");
        }
    }
}

/* ------------------------------------------------------------------ API */

void radiomap_start(bool refresh)
{
    if (!s_q) {
        s_st = heap_caps_malloc(sizeof(rm_station_t) * CAP_STATIONS, MALLOC_CAP_SPIRAM);
        s_pool = heap_caps_malloc(POOL_BYTES, MALLOC_CAP_SPIRAM);
        s_q = xQueueCreate(8, sizeof(job_t));
        if (!s_st || !s_pool || !s_q ||
            xTaskCreatePinnedToCoreWithCaps(task, "radiomap", 8192, NULL, 4, NULL, 0,
                                            MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS) {
            set_state(RM_ERROR, "Out of memory");
            return;
        }
        s_pool[0] = 0;
        s_pool[POOL_BYTES - 1] = 0;
        s_pool_used = 1;
        snprintf(s_ua, sizeof(s_ua), "sdr7b/%s", esp_app_get_description()->version);
    }
    rm_status_t st;
    radiomap_get_status(&st);
    if (st.state == RM_LOADING || (st.state == RM_READY && !refresh)) {
        return;
    }
    const job_t j = {.job = JOB_LOAD, .refresh = refresh};
    if (xQueueSend(s_q, &j, 0) == pdTRUE) {
        set_state(RM_LOADING, NULL);
    }
}

void radiomap_get_status(rm_status_t *out)
{
    portENTER_CRITICAL(&s_mux);
    *out = s_status;
    portEXIT_CRITICAL(&s_mux);
}

int radiomap_count(void)
{
    return __atomic_load_n(&s_count, __ATOMIC_ACQUIRE);
}

const rm_station_t *radiomap_station(int i)
{
    return s_st && i >= 0 && i < radiomap_count() ? &s_st[i] : NULL;
}

const char *radiomap_str(uint32_t off)
{
    return s_pool && off < POOL_BYTES ? s_pool + off : "";
}

/* the everyday names of countries the directory gives a formal name ("The United States Of America") */
static const char *const SHORT_NAMES[][2] = {
    {"GB", "United Kingdom"}, {"US", "United States"},  {"RU", "Russia"},         {"KR", "South Korea"},
    {"KP", "North Korea"},    {"VE", "Venezuela"},      {"TZ", "Tanzania"},       {"MK", "North Macedonia"},
    {"TW", "Taiwan"},         {"IR", "Iran"},           {"AE", "United Arab Emirates"},
    {"MD", "Moldova"},        {"DO", "Dominican Republic"}, {"SY", "Syria"},      {"LA", "Laos"},
    {"CD", "DR Congo"},       {"NL", "Netherlands"},    {"PH", "Philippines"},    {"BO", "Bolivia"},
    {"VN", "Vietnam"},        {"CZ", "Czechia"},        {"PS", "Palestine"},      {"FK", "Falkland Islands"},
    {"SH", "Saint Helena"},   {"KY", "Cayman Islands"}, {"FO", "Faroe Islands"},  {"UM", "US Minor Islands"},
    {"TF", "French Southern Territories"}, {"BS", "Bahamas"}, {"GM", "Gambia"},   {"CF", "Central African Republic"},
};

const char *radiomap_country(const char cc[2])
{
    static char code[3];
    for (size_t k = 0; k < sizeof(SHORT_NAMES) / sizeof(SHORT_NAMES[0]); k++) {
        if (SHORT_NAMES[k][0][0] == cc[0] && SHORT_NAMES[k][0][1] == cc[1]) {
            return SHORT_NAMES[k][1];
        }
    }
    const int i = cc_index(cc);
    if (i >= 0 && s_cn[i]) {
        return radiomap_str(s_cn[i]);
    }
    code[0] = cc[0];
    code[1] = cc[1];
    code[2] = 0;
    return code;
}

const char *radiomap_codec_name(uint8_t codec)
{
    switch (codec) {
    case RM_CODEC_MP3:
        return "MP3";
    case RM_CODEC_AAC:
        return "AAC";
    case RM_CODEC_AACP:
        return "AAC+";
    case RM_CODEC_FLAC:
        return "FLAC";
    default:
        return "";
    }
}

void radiomap_click(int i)
{
    const rm_station_t *st = radiomap_station(i);
    if (!st || !s_q) {
        return;
    }
    job_t j = {.job = JOB_CLICK};
    memcpy(j.uuid, st->uuid, sizeof(j.uuid));
    static const uint8_t zero[16];
    if (memcmp(j.uuid, zero, sizeof(zero))) {
        xQueueSend(s_q, &j, 0);
    }
}
