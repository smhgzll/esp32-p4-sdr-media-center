#include "esp_attr.h"
#include "fav.h"

#include <stdio.h>
#include <string.h>
#include <time.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "nvs.h"

#include "msglog.h"
#include "net_audio.h"
#include "radio.h"
#include "ui.h"

static const char *TAG = "fav";

static fav_stations_t *s_st; /* PSRAM */
static fav_songs_t *s_sg;    /* PSRAM */
static StaticSemaphore_t s_lock_buf;
static SemaphoreHandle_t s_lock;
static volatile uint32_t s_gen;
static int s_last_played = -1;

/* scratch for the DAB snapshots, under s_scratch (any task may ask what plays now) */
static radio_dab_state_t *s_ds;
static dab_ensemble_t *s_ens;
static dabplus_info_t *s_au;
static StaticSemaphore_t s_scratch_buf;
static SemaphoreHandle_t s_scratch;

static void lock(void)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
}

static void unlock(void)
{
    xSemaphoreGive(s_lock);
}

/* NVS writes: the caller runs on an internal-RAM stack (LVGL task). The blobs are copied to internal RAM first
 * because the flash write runs with the cache off. */
static void save_blob(const char *key, const void *src, size_t len)
{
    void *t = heap_caps_malloc(len, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!t) {
        ESP_LOGW(TAG, "no internal RAM to save %s", key);
        return;
    }
    lock();
    memcpy(t, src, len);
    unlock();
    nvs_handle_t h;
    if (nvs_open("fav", NVS_READWRITE, &h) == ESP_OK) {
        const esp_err_t err = nvs_set_blob(h, key, t, len);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "save %s: %s", key, esp_err_to_name(err));
        }
        nvs_commit(h);
        nvs_close(h);
    }
    heap_caps_free(t);
}

static void changed_stations(void)
{
    s_gen++;
    save_blob("st", s_st, sizeof(*s_st));
}

static void changed_songs(void)
{
    s_gen++;
    save_blob("songs", s_sg, sizeof(*s_sg));
}

void fav_init(void)
{
    if (s_st) {
        return;
    }
    s_lock = xSemaphoreCreateMutexStatic(&s_lock_buf);
    s_scratch = xSemaphoreCreateMutexStatic(&s_scratch_buf);
    s_st = heap_caps_calloc(1, sizeof(*s_st), MALLOC_CAP_SPIRAM);
    s_sg = heap_caps_calloc(1, sizeof(*s_sg), MALLOC_CAP_SPIRAM);
    s_ds = heap_caps_calloc(1, sizeof(*s_ds), MALLOC_CAP_SPIRAM);
    s_ens = heap_caps_calloc(1, sizeof(*s_ens), MALLOC_CAP_SPIRAM);
    s_au = heap_caps_calloc(1, sizeof(*s_au), MALLOC_CAP_SPIRAM);
    if (!s_st || !s_sg || !s_ds || !s_ens || !s_au) {
        ESP_LOGE(TAG, "out of memory");
        return;
    }
    fav_stations_init(s_st);
    fav_songs_init(s_sg);
    nvs_handle_t h;
    if (nvs_open("fav", NVS_READONLY, &h) == ESP_OK) {
        size_t len = sizeof(*s_st);
        if (nvs_get_blob(h, "st", s_st, &len) != ESP_OK || len != sizeof(*s_st) || !fav_stations_sanitize(s_st)) {
            fav_stations_init(s_st);
        }
        len = sizeof(*s_sg);
        if (nvs_get_blob(h, "songs", s_sg, &len) != ESP_OK || len != sizeof(*s_sg) || !fav_songs_sanitize(s_sg)) {
            fav_songs_init(s_sg);
        }
        nvs_close(h);
    }
    ESP_LOGI(TAG, "%u stations in %d lists, %u songs", (unsigned)s_st->n, fav_list_count(s_st), (unsigned)s_sg->n);
}

/* ------------------------------------------------------------------ current station */

bool fav_current_station(fav_station_t *out)
{
    if (!s_st) {
        return false;
    }
    memset(out, 0, sizeof(*out));
    radio_snapshot_t rs;
    radio_get_snapshot(&rs);
    if (rs.app == RADIO_APP_LISTEN) {
        out->kind = FAV_RADIO;
        out->hz = rs.vfo_hz;
        out->mode = (uint8_t)rs.mode;
        rds_info_t r;
        radio_get_rds(&r);
        char ps[sizeof(r.ps)];
        fav_clean_text(ps, sizeof(ps), r.ps);
        if (ps[0] && rs.mode == DEMOD_WFM) {
            snprintf(out->name, sizeof(out->name), "%s", ps);
        } else if (rs.vfo_hz >= 30000000) {
            snprintf(out->name, sizeof(out->name), "%.3f MHz %s", rs.vfo_hz / 1e6, demod_mode_name(rs.mode));
        } else {
            snprintf(out->name, sizeof(out->name), "%.1f kHz %s", rs.vfo_hz / 1e3, demod_mode_name(rs.mode));
        }
        return out->hz > 0;
    }
    if (rs.app == RADIO_APP_DAB) {
        xSemaphoreTake(s_scratch, portMAX_DELAY);
        radio_dab_get(s_ds, s_ens, NULL, NULL);
        if (!s_ds->playing_sid) {
            xSemaphoreGive(s_scratch);
            return false;
        }
        out->kind = FAV_DAB;
        out->sid = s_ds->playing_sid;
        out->dab_ch = (uint8_t)s_ds->channel;
        for (int i = 0; i < s_ens->num_services; i++) {
            if (s_ens->services[i].sid == s_ds->playing_sid) {
                fav_clean_text(out->name, sizeof(out->name), s_ens->services[i].label);
            }
        }
        if (!out->name[0]) {
            snprintf(out->name, sizeof(out->name), "DAB %s %08lX", radio_dab_channel_name(s_ds->channel),
                     (unsigned long)s_ds->playing_sid);
        }
        xSemaphoreGive(s_scratch);
        return true;
    }
    return false;
}

int fav_current_index(void)
{
    fav_station_t cur;
    if (!fav_current_station(&cur)) {
        return -1;
    }
    lock();
    const int i = fav_find(s_st, &cur);
    unlock();
    return i;
}

int fav_add_current(int list)
{
    fav_station_t cur;
    if (!fav_current_station(&cur)) {
        return -1;
    }
    cur.list = (uint8_t)(list < 0 || list >= FAV_MAX_LISTS ? 0 : list);
    lock();
    const int i = fav_add(s_st, &cur);
    unlock();
    if (i >= 0) {
        changed_stations();
        msglog_add(MSG_SYS, "Favourite added: %s", cur.name);
    }
    return i;
}

bool fav_toggle_current(int list)
{
    const int i = fav_current_index();
    if (i >= 0) {
        return fav_delete(i);
    }
    return fav_add_current(list) >= 0;
}

bool fav_play(int idx)
{
    if (!s_st) {
        return false;
    }
    lock();
    const bool ok = idx >= 0 && (uint32_t)idx < s_st->n;
    fav_station_t e;
    if (ok) {
        e = s_st->s[idx];
    }
    unlock();
    if (!ok) {
        return false;
    }
    s_last_played = idx;
    if (e.kind == FAV_RADIO) {
        radio_snapshot_t rs;
        radio_get_snapshot(&rs);
        if (rs.app != RADIO_APP_LISTEN) {
            radio_set_app(RADIO_APP_LISTEN);
        }
        radio_set_mode((demod_mode_t)e.mode);
        radio_set_vfo(e.hz);
        ui_show_tab("radio");
    } else {
        radio_dab_set_channel(e.dab_ch); /* switches to DAB+ */
        radio_dab_play(e.sid);           /* selected once the ensemble lists it */
        ui_show_tab("dab");
    }
    return true;
}

bool fav_step(int dir)
{
    if (!s_st) {
        return false;
    }
    int cur = fav_current_index();
    if (cur < 0) {
        cur = s_last_played;
    }
    lock();
    const int list = (cur >= 0 && (uint32_t)cur < s_st->n) ? s_st->s[cur].list : 0;
    const int next = fav_next(s_st, list, cur, dir < 0 ? -1 : 1);
    unlock();
    return next >= 0 && fav_play(next);
}

bool fav_delete(int idx)
{
    lock();
    char name[FAV_NAME_LEN] = "";
    if (idx >= 0 && (uint32_t)idx < s_st->n) {
        memcpy(name, s_st->s[idx].name, sizeof(name));
    }
    const bool ok = fav_del(s_st, idx);
    unlock();
    if (ok) {
        changed_stations();
        msglog_add(MSG_SYS, "Favourite removed: %s", name);
    }
    return ok;
}

bool fav_move_entry(int idx, int dir)
{
    lock();
    const bool ok = fav_move(s_st, idx, dir);
    unlock();
    if (ok) {
        changed_stations();
    }
    return ok;
}

bool fav_rename_entry(int idx, const char *name)
{
    lock();
    const bool ok = fav_rename(s_st, idx, name);
    unlock();
    if (ok) {
        changed_stations();
    }
    return ok;
}

bool fav_set_list(int idx, int list)
{
    lock();
    bool ok = idx >= 0 && (uint32_t)idx < s_st->n && list >= 0 && list < FAV_MAX_LISTS && s_st->lists[list][0];
    if (ok) {
        fav_station_t e = s_st->s[idx];
        e.list = (uint8_t)list;
        ok = fav_add(s_st, &e) >= 0; /* moves it */
    }
    unlock();
    if (ok) {
        changed_stations();
    }
    return ok;
}

int fav_list_create(const char *name)
{
    lock();
    const int i = fav_list_add(s_st, name);
    unlock();
    if (i >= 0) {
        changed_stations();
    }
    return i;
}

bool fav_list_remove(int list)
{
    lock();
    const bool ok = fav_list_del(s_st, list);
    unlock();
    if (ok) {
        changed_stations();
    }
    return ok;
}

bool fav_list_set_name(int list, const char *name)
{
    lock();
    const bool ok = fav_list_rename(s_st, list, name);
    unlock();
    if (ok) {
        changed_stations();
    }
    return ok;
}

/* ------------------------------------------------------------------ songs */

bool fav_now_playing(char *text, size_t tcap, char *station, size_t scap)
{
    text[0] = station[0] = '\0';
    if (!s_st) {
        return false;
    }
    /* a network stream (AirPlay / DLNA) plays: its metadata */
    static EXT_RAM_BSS_ATTR net_audio_status_t ns; /* under s_scratch */
    xSemaphoreTake(s_scratch, portMAX_DELAY);
    net_audio_get_status(&ns);
    if (ns.src != NET_SRC_NONE) {
        char t[FAV_SONG_LEN + 64];
        if (ns.artist[0] && ns.title[0]) {
            snprintf(t, sizeof(t), "%s - %s", ns.artist, ns.title);
        } else {
            snprintf(t, sizeof(t), "%s", ns.title);
        }
        fav_clean_text(text, tcap, t);
        snprintf(station, scap, "%s %s", net_src_name(ns.src), ns.client);
        xSemaphoreGive(s_scratch);
        return text[0] != '\0';
    }
    xSemaphoreGive(s_scratch);
    radio_snapshot_t rs;
    radio_get_snapshot(&rs);
    fav_station_t cur;
    if (fav_current_station(&cur)) {
        snprintf(station, scap, "%s", cur.name);
    }
    if (rs.app == RADIO_APP_LISTEN) {
        rds_info_t r;
        radio_get_rds(&r);
        fav_clean_text(text, tcap, r.rt);
    } else if (rs.app == RADIO_APP_DAB) {
        xSemaphoreTake(s_scratch, portMAX_DELAY);
        radio_dab_get(NULL, NULL, NULL, s_au);
        fav_clean_text(text, tcap, s_au->dls);
        xSemaphoreGive(s_scratch);
    }
    return text[0] != '\0';
}

bool fav_save_song(void)
{
    if (!s_sg) {
        return false;
    }
    char text[FAV_SONG_LEN], station[FAV_NAME_LEN];
    if (!fav_now_playing(text, sizeof(text), station, sizeof(station))) {
        return false;
    }
    const time_t now = time(NULL);
    lock();
    const bool ok = fav_song_add(s_sg, text, station, now > 1600000000 ? (uint32_t)now : 0);
    unlock();
    if (ok) {
        changed_songs();
        msglog_add(MSG_SYS, "Song saved: %s", text);
    }
    return ok;
}

bool fav_song_remove(int idx)
{
    lock();
    const bool ok = fav_song_del(s_sg, idx);
    unlock();
    if (ok) {
        changed_songs();
    }
    return ok;
}

bool fav_songs_clear(void)
{
    lock();
    const bool any = s_sg->n > 0;
    fav_songs_init(s_sg);
    unlock();
    if (any) {
        changed_songs();
    }
    return any;
}

void fav_get_stations(fav_stations_t *out)
{
    if (!s_st) {
        fav_stations_init(out);
        return;
    }
    lock();
    *out = *s_st;
    unlock();
}

void fav_get_songs(fav_songs_t *out)
{
    if (!s_sg) {
        fav_songs_init(out);
        return;
    }
    lock();
    *out = *s_sg;
    unlock();
}

uint32_t fav_gen(void)
{
    return s_gen;
}
