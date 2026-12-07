/*
 * Audio CD player. See cd_player.h.
 *
 * Drive handling (polling with GESN / TEST UNIT READY, tray lock, eject, spin-down, read retries, hung drives) follows
 * esp32_usb_cd_player (cd_player_main.c, player.c) by Andre Bernet (Unlicense OR CC0-1.0); the playback path is
 * sdr7b's: the shared media buffer and resampler of net_audio.c instead of a direct I2S writer.
 *
 * Locking: C.lock guards the state below (short sections, never across USB commands or waits). C.dev_lock is held
 * by whoever issues a command to C.dev, so the drive task can take the handle away on unplug. The reader writes to
 * net_audio under C.lock with a generation check, so after a seek (generation bump + flush) no stale audio gets in.
 */
#include "cd_player.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "nvs.h"
#include "usb/atapi_fs.h"
#include "usb/atapi_host.h"
#include "usb/usb_host.h"

#include "cd_meta.h"
#include "media_usb.h"
#include "msglog.h"
#include "net_audio.h"

static const char *TAG = "cd";

#define CHUNK_SECTORS 16                 /* one READ CD (37 KB) */
#define CHUNK_FRAMES (CHUNK_SECTORS * CD_FRAMES_PER_SECTOR)
#define READ_RETRIES 3
#define SLOW_READ_MS 500
#define PREV_RESTART_S 3
#define PREFILL_MS 1000                  /* buffered before the first sound */
#define POLL_MS 1000
#define HUNG_POLLS 5                     /* transport failures in a row: the drive hangs */
#define CD_MOUNT "/cd"

typedef enum {
    M_CONNECTED,
    M_DISCONNECTED,
    M_CMD,
    M_SPEED,
    M_LOST,       /* another source took the output */
    M_RELEASE,
} msg_id_t;

typedef struct {
    msg_id_t id;
    int a, b;
    void *p;
} msg_t;

static struct {
    SemaphoreHandle_t lock, dev_lock;
    QueueHandle_t q;
    TaskHandle_t read_task;
    /* drive (dev changes only in the drive task, under dev_lock) */
    atapi_host_device_handle_t dev;
    atapi_host_device_info_t info;
    int gesn;                     /* -1 unknown, 0 no, 1 yes */
    bool tray_open, locked;
    int bad_polls;
    esp_err_t last_poll;
    bool disc_loaded;             /* TOC read (audio or data) */
    atapi_fs_handle_t fs;         /* data session mounted at /cd */
    /* disc */
    cd_disc_t disc;
    atapi_cd_text_t *cdtext;
    cd_mb_text_t *mb;
    char discid[CD_DISCID_LEN + 1];
    cd_state_t state;
    char msg[64];
    /* settings */
    bool shuffle, autoplay;
    cd_repeat_t repeat;
    int speed_x, deemph_mode;
    cd_order_t order;
    /* output */
    volatile bool owner;
    /* reader */
    uint32_t gen;
    int rd_idx;
    uint32_t rd_lba, rd_end;
    bool rd_done;
    uint64_t written;
    cd_segs_t segs;
    /* heard */
    int cur_idx;
    uint32_t cur_lba;
    /* drive motor */
    bool spun_down;
    int64_t idle_since;
    /* statistics */
    uint32_t sectors, errors, retries, slow, transport, kbps;
    uint32_t ui_gen;
    /* cover */
    uint8_t *cover;
    size_t cover_len;
    dab_slide_t cover_img;
    uint32_t cover_seq;
} C EXT_RAM_BSS_ATTR; /* PSRAM (internal RAM is short); defaults set in cd_player_init() */

#define LOCK() xSemaphoreTake(C.lock, portMAX_DELAY)
#define UNLOCK() xSemaphoreGive(C.lock)

const char *cd_state_name(cd_state_t s)
{
    static const char *n[CD_ST_COUNT] = {"no drive", "drive error", "no disc", "tray open", "loading",
                                         "data disc", "stopped", "playing", "paused"};
    return (unsigned)s < CD_ST_COUNT ? n[s] : "?";
}

static void post(msg_id_t id, int a, int b)
{
    if (C.q) {
        const msg_t m = {.id = id, .a = a, .b = b};
        xQueueSend(C.q, &m, 0);
    }
}

static void set_state_locked(cd_state_t st, const char *msg)
{
    if (C.state != st) {
        C.ui_gen++;
    }
    C.state = st;
    snprintf(C.msg, sizeof(C.msg), "%s", msg ? msg : "");
}

static void set_state(cd_state_t st, const char *msg)
{
    LOCK();
    set_state_locked(st, msg);
    UNLOCK();
}

/* ------------------------------------------------------------------ text */

static const char *cdtext(atapi_cd_text_field_t f, int n)
{
    return C.cdtext && n >= 0 && n <= ATAPI_MAX_TRACKS ? C.cdtext->text[f][n] : NULL;
}

static void copy_text(char *dst, size_t cap, const char *src)
{
    size_t n = src ? strlen(src) : 0;
    if (n >= cap) { /* keep whole UTF-8 sequences */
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

/* lock held */
static void album_text(char *album, char *artist)
{
    const char *a = cdtext(ATAPI_CDTEXT_TITLE, 0), *p = cdtext(ATAPI_CDTEXT_PERFORMER, 0);
    copy_text(album, CD_TEXT_LEN, a && *a ? a : C.mb ? C.mb->album : "");
    copy_text(artist, CD_TEXT_LEN, p && *p ? p : C.mb ? C.mb->artist : "");
}

/* lock held; artist only when it differs from the album artist */
static void track_text(int number, char *title, char *artist)
{
    const char *t = cdtext(ATAPI_CDTEXT_TITLE, number), *p = cdtext(ATAPI_CDTEXT_PERFORMER, number);
    const bool mb = C.mb && number >= 1 && number <= CD_MAX_TRACKS;
    copy_text(title, CD_TEXT_LEN, t && *t ? t : mb ? C.mb->track[number].title : "");
    copy_text(artist, CD_TEXT_LEN, p && *p ? p : mb ? C.mb->track[number].artist : "");
    char album[CD_TEXT_LEN], aartist[CD_TEXT_LEN];
    album_text(album, aartist);
    if (!strcmp(artist, aartist)) {
        artist[0] = 0;
    }
    if (!title[0]) {
        snprintf(title, CD_TEXT_LEN, "Track %d", number);
    }
}

/* ------------------------------------------------------------------ output */

static void lost_cb(void)
{
    C.owner = false; /* net_audio already belongs to the other source */
    post(M_LOST, 0, 0);
}

/* the heard track's text and the cover to net_audio (drive task) */
static void push_now_playing(void)
{
    if (!C.owner) {
        return;
    }
    char album[CD_TEXT_LEN], artist[CD_TEXT_LEN], title[CD_TEXT_LEN], tartist[CD_TEXT_LEN];
    uint32_t pos = 0, len = 0;
    LOCK();
    album_text(album, artist);
    if (C.cur_idx >= 0) {
        track_text(C.disc.t[C.cur_idx].number, title, tartist);
        len = cd_track_len(&C.disc, C.cur_idx) / CD_SECTORS_PER_S;
        pos = (C.cur_lba - C.disc.t[C.cur_idx].lba) / CD_SECTORS_PER_S;
    } else {
        snprintf(title, sizeof(title), "Audio CD");
        tartist[0] = 0;
    }
    UNLOCK();
    net_audio_set_meta(NET_SRC_CD, title, tartist[0] ? tartist : artist[0] ? artist : "Audio CD", album);
    net_audio_set_progress(NET_SRC_CD, pos, len);
}

static bool ensure_output(void)
{
    if (C.owner && net_audio_active(NET_SRC_CD)) {
        return true;
    }
    char name[48];
    snprintf(name, sizeof(name), "%s %s", C.info.vendor, C.info.product);
    if (!net_audio_begin(NET_SRC_CD, CD_RATE, PREFILL_MS, name, lost_cb)) {
        ESP_LOGE(TAG, "no output buffer");
        return false;
    }
    C.owner = true;
    net_audio_set_format(NET_SRC_CD, "CD-DA", 16, 2);
    if (C.cover && C.cover_len) {
        net_audio_set_art(NET_SRC_CD, C.cover, C.cover_len);
    }
    push_now_playing();
    return true;
}

static void release_output(void)
{
    if (C.owner) {
        C.owner = false;
        net_audio_end(NET_SRC_CD);
    }
}

/* ------------------------------------------------------------------ seeking */

/* lock held: the reader starts over at idx / lba */
static void seek_locked(int idx, uint32_t lba)
{
    C.gen++;
    C.rd_idx = idx;
    C.rd_lba = lba;
    C.rd_end = idx >= 0 ? C.disc.t[idx].end_lba : 0;
    C.rd_done = idx < 0;
    C.written = 0;
    cd_segs_reset(&C.segs);
    if (idx >= 0) {
        cd_segs_push(&C.segs, idx, lba, 0, 0);
    }
    if (C.cur_idx != idx) {
        C.ui_gen++;
    }
    C.cur_idx = idx;
    C.cur_lba = lba;
}

/* drive task */
static void seek(int idx, uint32_t lba)
{
    LOCK();
    seek_locked(idx, lba);
    UNLOCK();
    if (C.owner) {
        net_audio_flush_sync(NET_SRC_CD, 200);
    }
    if (C.read_task) {
        xTaskNotifyGive(C.read_task);
    }
    push_now_playing();
}

static int start_track(void)
{
    if (C.order.n == 0) {
        return -1;
    }
    return C.order.order[0];
}

/* ------------------------------------------------------------------ drive helpers (dev_lock held) */

static void apply_speed(void)
{
    if (!C.dev) {
        return;
    }
    const uint16_t kbps = C.speed_x > 0 ? (uint16_t)(C.speed_x * ATAPI_SPEED_1X_KBPS) : ATAPI_SPEED_MAX;
    const esp_err_t e1 = atapi_host_set_speed(C.dev, kbps);
    const uint32_t end = C.disc.leadout ? C.disc.leadout - 1 : 0;
    const esp_err_t e2 = atapi_host_set_streaming(C.dev, end, C.speed_x > 0 ? kbps : 0xFFFF);
    uint16_t cur = 0, max = 0;
    atapi_host_get_speed(C.dev, &cur, &max);
    ESP_LOGI(TAG, "read speed %s: SET CD SPEED %s, SET STREAMING %s; drive reports %u of %u kB/s",
             C.speed_x > 0 ? "limited" : "max", esp_err_to_name(e1), esp_err_to_name(e2), cur, max);
}

static void spin(bool up)
{
    if (!C.dev) {
        return;
    }
    const int64_t t0 = esp_timer_get_time();
    const esp_err_t err = atapi_host_start_stop(C.dev, up, false);
    ESP_LOGI(TAG, "drive %s: %s (%d ms)", up ? "spin-up" : "spin-down (idle)", esp_err_to_name(err),
             (int)((esp_timer_get_time() - t0) / 1000));
    C.spun_down = !up;
    if (up) {
        apply_speed();
    }
}

/* ------------------------------------------------------------------ reader */

static void reader_task(void *arg)
{
    (void)arg;
    int16_t *buf = heap_caps_malloc(CHUNK_SECTORS * CD_SECTOR_BYTES, MALLOC_CAP_SPIRAM);
    assert(buf);
    cd_deemph_t de;
    cd_deemph_reset(&de);
    uint32_t de_next = UINT32_MAX; /* LBA expected next by the filter: a jump resets it */
    for (;;) {
        LOCK();
        bool active = C.owner && C.dev && C.state != CD_ST_STOPPED &&
                      (C.state == CD_ST_PLAYING || C.state == CD_ST_PAUSED) && !C.rd_done && C.rd_idx >= 0;
        if (active && C.rd_lba >= C.rd_end) {
            /* end of this track: the next one in play order (gapless when it follows on the disc) */
            const uint64_t played = net_audio_played(NET_SRC_CD);
            const int nxt = cd_order_next(&C.order, C.rd_idx, false);
            if (nxt < 0) {
                C.rd_done = true;
                active = false;
                net_audio_end_of_stream(NET_SRC_CD); /* the last frames play out (end of disc) */
            } else if (cd_segs_push(&C.segs, nxt, C.disc.t[nxt].lba, C.written, played)) {
                C.rd_idx = nxt;
                C.rd_lba = C.disc.t[nxt].lba;
                C.rd_end = C.disc.t[nxt].end_lba;
            } else {
                active = false; /* segment map full: wait until something has been heard */
            }
        }
        const uint32_t gen = C.gen, lba = C.rd_lba;
        const int idx = C.rd_idx;
        const uint32_t n = active ? (C.rd_end - lba < CHUNK_SECTORS ? C.rd_end - lba : CHUNK_SECTORS) : 0;
        const bool emph = active && (C.deemph_mode == 2 || (C.deemph_mode == 1 && C.disc.t[idx].preemph));
        const bool spun_down = C.spun_down;
        UNLOCK();
        if (!active || n == 0) {
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(200));
            continue;
        }
        if (net_audio_room(NET_SRC_CD) < n * CD_FRAMES_PER_SECTOR) {
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(40)); /* read-ahead full */
            continue;
        }
        /* read, with retries; a drive that stopped its motor is started first */
        esp_err_t err = ESP_FAIL;
        const int64_t t0 = esp_timer_get_time();
        xSemaphoreTake(C.dev_lock, portMAX_DELAY);
        if (C.dev && spun_down) {
            spin(true);
        }
        for (int attempt = 0; C.dev && attempt < READ_RETRIES && err != ESP_OK; attempt++) {
            err = atapi_host_read_cd_audio(C.dev, lba, n, buf);
            atapi_sense_t sense;
            if (err == ESP_ERR_ATAPI_CHECK_CONDITION && atapi_host_get_last_sense(C.dev, &sense) == ESP_OK &&
                sense.key == ATAPI_SENSE_NOT_READY && sense.asc == 0x04) {
                ESP_LOGI(TAG, "drive not spinning (%s): starting it", atapi_sense_to_str(&sense));
                spin(true);
                err = atapi_host_read_cd_audio(C.dev, lba, n, buf);
            }
            if (err != ESP_OK) {
                C.retries++;
                ESP_LOGW(TAG, "read LBA %u+%u attempt %d: %s", (unsigned)lba, (unsigned)n, attempt + 1,
                         esp_err_to_name(err));
            }
        }
        xSemaphoreGive(C.dev_lock);
        const int ms = (int)((esp_timer_get_time() - t0) / 1000);
        if (err != ESP_OK) {
            memset(buf, 0, n * CD_SECTOR_BYTES); /* keep the timing: silence for an unreadable block */
        }
        if (emph) {
            if (lba != de_next) {
                cd_deemph_reset(&de);
            }
            cd_deemph_run(&de, buf, n * CD_FRAMES_PER_SECTOR);
        }
        de_next = lba + n;
        /* into the media buffer - only if no seek happened meanwhile */
        uint32_t done = 0;
        const uint32_t frames = n * CD_FRAMES_PER_SECTOR;
        while (done < frames) {
            LOCK();
            if (gen != C.gen || !C.owner) {
                UNLOCK();
                break;
            }
            const uint32_t k = net_audio_write(NET_SRC_CD, buf + 2 * done, frames - done, 0);
            done += k;
            C.written += k;
            if (done == frames) {
                C.rd_lba = lba + n;
                C.sectors += n;
                if (err != ESP_OK) {
                    C.errors++;
                }
                if (ms > SLOW_READ_MS) {
                    C.slow++;
                }
                if (ms > 0 && err == ESP_OK) {
                    const uint32_t kbps = (uint32_t)((uint64_t)n * CD_SECTOR_BYTES * 1000u / (uint32_t)ms / 1024u);
                    C.kbps = C.kbps ? (C.kbps * 3 + kbps) / 4 : kbps;
                }
            }
            UNLOCK();
            if (done < frames) {
                vTaskDelay(pdMS_TO_TICKS(10)); /* a flush is pending, or no room yet */
            }
        }
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "read error at LBA %u (%s): silence inserted", (unsigned)lba, esp_err_to_name(err));
        } else if (ms > SLOW_READ_MS) {
            ESP_LOGW(TAG, "slow read at LBA %u: %d ms", (unsigned)lba, ms);
        }
    }
}

/* ------------------------------------------------------------------ disc */

static void unload(const char *why)
{
    if (C.fs) {
        atapi_fs_unmount(C.fs);
        C.fs = NULL;
        media_usb_set_cd_mount(NULL);
    }
    release_output();
    LOCK();
    C.disc_loaded = false;
    seek_locked(-1, 0);
    memset(&C.disc, 0, sizeof(C.disc));
    if (C.cdtext) {
        atapi_cd_text_free(C.cdtext);
        heap_caps_free(C.cdtext);
        C.cdtext = NULL;
    }
    heap_caps_free(C.mb);
    C.mb = NULL;
    C.discid[0] = 0;
    heap_caps_free(C.cover);
    C.cover = NULL;
    C.cover_len = 0;
    uint16_t *px = C.cover_img.pixels;
    memset(&C.cover_img, 0, sizeof(C.cover_img));
    C.cover_seq++;
    C.ui_gen++;
    UNLOCK();
    heap_caps_free(px);
    cd_meta_disc_unloaded();
    if (why) {
        ESP_LOGI(TAG, "disc unloaded (%s)", why);
    }
}

static void load_disc(void)
{
    static EXT_RAM_BSS_ATTR atapi_toc_t toc; /* drive task only */
    set_state(CD_ST_LOADING, "Reading disc");
    xSemaphoreTake(C.dev_lock, portMAX_DELAY);
    esp_err_t err = C.dev ? atapi_host_read_toc(C.dev, &toc) : ESP_ERR_INVALID_STATE;
    atapi_cd_text_t *text = NULL;
    if (err == ESP_OK) {
        text = heap_caps_calloc(1, sizeof(*text), MALLOC_CAP_SPIRAM);
        const esp_err_t te = text ? atapi_host_read_cd_text(C.dev, text) : ESP_ERR_NO_MEM;
        if (te != ESP_OK) {
            if (te != ESP_ERR_NOT_FOUND) {
                ESP_LOGW(TAG, "CD-TEXT: %s", esp_err_to_name(te));
            }
            heap_caps_free(text);
            text = NULL;
        }
    }
    xSemaphoreGive(C.dev_lock);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "READ TOC: %s", esp_err_to_name(err));
        set_state(CD_ST_NO_AUDIO, "Cannot read the disc");
        C.disc_loaded = true; /* do not read it again on every poll; eject still works */
        return;
    }
    cd_disc_t d;
    memset(&d, 0, sizeof(d));
    d.count = toc.num_tracks > CD_MAX_TRACKS ? CD_MAX_TRACKS : toc.num_tracks;
    d.leadout = toc.leadout_lba;
    for (int i = 0; i < d.count; i++) {
        const atapi_toc_entry_t *t = &toc.tracks[i];
        d.t[i].number = t->number;
        d.t[i].audio = !atapi_toc_entry_is_data(t);
        d.t[i].preemph = atapi_toc_entry_has_preemphasis(t);
        d.t[i].session = t->session;
        d.t[i].lba = t->lba;
        d.t[i].end_lba = t->end_lba ? t->end_lba : (i + 1 < d.count ? toc.tracks[i + 1].lba : toc.leadout_lba);
    }
    char id[CD_DISCID_LEN + 1] = "";
    cd_discid(&d, id, NULL, 0);
    const int audio = cd_audio_count(&d);
    LOCK();
    C.disc = d;
    C.cdtext = text;
    snprintf(C.discid, sizeof(C.discid), "%s", id);
    C.disc_loaded = true;
    C.spun_down = false;
    C.idle_since = 0;
    C.errors = C.retries = C.slow = 0;
    cd_order_init(&C.order, &C.disc, C.shuffle, C.repeat, esp_random(), -1);
    seek_locked(audio ? start_track() : -1, audio ? C.disc.t[start_track()].lba : 0);
    set_state_locked(audio ? CD_ST_STOPPED : CD_ST_NO_AUDIO, audio ? "" : "No audio tracks");
    C.ui_gen++;
    UNLOCK();
    ESP_LOGI(TAG, "disc: %d tracks (%d audio), %u sectors, %d session(s), ID %s%s", d.count, audio,
             (unsigned)d.leadout, toc.num_sessions, id[0] ? id : "-", text ? ", CD-TEXT" : "");
    msglog_add(MSG_SYS, "Audio CD: %d tracks%s", audio, text ? " (CD-TEXT)" : "");
    xSemaphoreTake(C.dev_lock, portMAX_DELAY);
    apply_speed();
    xSemaphoreGive(C.dev_lock);
    if (audio < d.count) {
        /* data disc or Enhanced CD: its files under /cd for the music player */
        xSemaphoreTake(C.dev_lock, portMAX_DELAY);
        if (C.dev && atapi_fs_mount(C.dev, NULL, &C.fs) == ESP_OK) {
            if (atapi_fs_vfs_register(C.fs, CD_MOUNT, 4) == ESP_OK) {
                atapi_fs_info_t fi;
                atapi_fs_get_info(C.fs, &fi);
                ESP_LOGI(TAG, "data session mounted at " CD_MOUNT " ('%s')", fi.volume_label);
                media_usb_set_cd_mount(CD_MOUNT);
            }
        }
        xSemaphoreGive(C.dev_lock);
    }
    if (audio) {
        cd_meta_disc_loaded(&C.disc, text != NULL);
        if (C.autoplay) {
            post(M_CMD, CD_CMD_PLAY, 0);
        }
    }
}

/* ------------------------------------------------------------------ commands (drive task) */

static void play(void)
{
    if (!ensure_output()) {
        return;
    }
    net_audio_pause(NET_SRC_CD, false);
    LOCK();
    set_state_locked(CD_ST_PLAYING, "");
    C.idle_since = 0;
    UNLOCK();
    xTaskNotifyGive(C.read_task);
}

static void do_cmd(cd_cmd_t cmd, int arg)
{
    LOCK();
    const cd_state_t st = C.state;
    const bool have = C.disc_loaded && C.order.n > 0;
    const int cur = C.cur_idx;
    const uint32_t pos = cur >= 0 ? (C.cur_lba - C.disc.t[cur].lba) / CD_SECTORS_PER_S : 0;
    UNLOCK();
    if (cmd == CD_CMD_EJECT) {
        return; /* handled by the caller */
    }
    if (!have) {
        return;
    }
    switch (cmd) {
    case CD_CMD_PLAY_PAUSE:
        if (st == CD_ST_PLAYING) {
            do_cmd(CD_CMD_PAUSE, 0);
        } else {
            play();
        }
        break;
    case CD_CMD_PLAY:
        if (st != CD_ST_PLAYING) {
            play();
        }
        break;
    case CD_CMD_PAUSE:
        if (st == CD_ST_PLAYING) {
            net_audio_pause(NET_SRC_CD, true);
            set_state(CD_ST_PAUSED, "");
        }
        break;
    case CD_CMD_STOP:
        if (st == CD_ST_PLAYING || st == CD_ST_PAUSED) {
            set_state(CD_ST_STOPPED, "");
            seek(start_track(), C.disc.t[start_track()].lba);
            net_audio_pause(NET_SRC_CD, false);
        }
        break;
    case CD_CMD_NEXT: {
        const int nxt = cd_order_next(&C.order, cur, true);
        if (nxt >= 0) {
            seek(nxt, C.disc.t[nxt].lba);
        }
        break;
    }
    case CD_CMD_PREV: {
        const int prv = pos >= PREV_RESTART_S || cur < 0 ? cur : cd_order_prev(&C.order, cur);
        if (prv >= 0) {
            seek(prv, C.disc.t[prv].lba);
        }
        break;
    }
    case CD_CMD_TRACK: {
        const int idx = cd_track_by_number(&C.disc, arg);
        if (idx >= 0 && C.disc.t[idx].audio) {
            seek(idx, C.disc.t[idx].lba);
            if (st != CD_ST_PLAYING) {
                play();
            }
        }
        break;
    }
    case CD_CMD_SEEK:
    case CD_CMD_SEEK_REL: {
        if (cur < 0) {
            break;
        }
        int64_t s = cmd == CD_CMD_SEEK ? arg : (int64_t)pos + arg;
        const int64_t len = cd_track_len(&C.disc, cur) / CD_SECTORS_PER_S;
        if (s < 0) {
            s = 0;
        }
        if (s > len - 1) {
            s = len > 1 ? len - 1 : 0;
        }
        seek(cur, C.disc.t[cur].lba + (uint32_t)s * CD_SECTORS_PER_S);
        break;
    }
    default:
        break;
    }
}

static void eject_toggle(void)
{
    if (!C.dev) {
        return;
    }
    const bool open = !C.tray_open;
    if (open) {
        unload("eject");
        if (C.locked) {
            xSemaphoreTake(C.dev_lock, portMAX_DELAY);
            atapi_host_prevent_removal(C.dev, false);
            xSemaphoreGive(C.dev_lock);
            C.locked = false;
        }
        set_state(CD_ST_TRAY_OPEN, "Tray open");
    } else {
        set_state(CD_ST_LOADING, "Loading");
    }
    xSemaphoreTake(C.dev_lock, portMAX_DELAY);
    const esp_err_t err = open ? atapi_host_eject(C.dev) : atapi_host_load(C.dev);
    if (err != ESP_OK) {
        atapi_sense_t s = {0};
        atapi_host_get_last_sense(C.dev, &s);
        ESP_LOGW(TAG, "tray %s: %s, sense %X/%02X/%02X (%s)", open ? "eject" : "load", esp_err_to_name(err), s.key,
                 s.asc, s.ascq, atapi_sense_to_str(&s));
    }
    xSemaphoreGive(C.dev_lock);
    C.tray_open = open;
    C.last_poll = ESP_FAIL;
}

/* ------------------------------------------------------------------ polling (drive task) */

static esp_err_t poll_drive(bool *eject_request, bool *changed)
{
    *eject_request = *changed = false;
    if (C.gesn != 0) {
        atapi_media_status_t ms;
        xSemaphoreTake(C.dev_lock, portMAX_DELAY);
        const esp_err_t err = atapi_host_get_media_status(C.dev, &ms);
        xSemaphoreGive(C.dev_lock);
        if (err == ESP_OK) {
            if (C.gesn < 0) {
                ESP_LOGI(TAG, "drive reports media events (GESN)");
            }
            C.gesn = 1;
            C.tray_open = ms.tray_open;
            *eject_request = ms.event == ATAPI_MEDIA_EVENT_EJECT_REQUEST;
            *changed = ms.event == ATAPI_MEDIA_EVENT_NEW_MEDIA || ms.event == ATAPI_MEDIA_EVENT_MEDIA_CHANGED;
            if (!ms.media_present) {
                return ESP_ERR_ATAPI_NO_MEDIUM;
            }
            if (C.disc_loaded && !*changed) {
                return ESP_OK; /* still there (also while spun down) */
            }
            xSemaphoreTake(C.dev_lock, portMAX_DELAY);
            const esp_err_t r = atapi_host_wait_ready(C.dev, 1000);
            xSemaphoreGive(C.dev_lock);
            return r;
        }
        if (err == ESP_ERR_ATAPI_TRANSPORT || err == ESP_ERR_INVALID_STATE) {
            return err;
        }
        if (C.gesn < 0) {
            ESP_LOGI(TAG, "no media events (GESN: %s): polling TEST UNIT READY", esp_err_to_name(err));
        }
        C.gesn = 0;
    }
    xSemaphoreTake(C.dev_lock, portMAX_DELAY);
    esp_err_t r = atapi_host_wait_ready(C.dev, 1000);
    xSemaphoreGive(C.dev_lock);
    if (r == ESP_ERR_ATAPI_NOT_READY && C.disc_loaded && C.spun_down) {
        r = ESP_OK; /* motor stopped by us, the disc is still there */
    }
    return r;
}

static void poll(void)
{
    bool eject_request, changed;
    const esp_err_t st = poll_drive(&eject_request, &changed);
    C.bad_polls = st == ESP_ERR_ATAPI_TRANSPORT ? C.bad_polls + 1 : 0;
    if (st == ESP_ERR_ATAPI_TRANSPORT) {
        C.transport++;
    }
    if (C.bad_polls == HUNG_POLLS) {
        ESP_LOGE(TAG, "drive not responding (%d failed polls): it needs a power cycle", C.bad_polls);
        unload("drive hangs");
        set_state(CD_ST_DRIVE_ERROR, "Drive not responding - power-cycle it");
        return;
    }
    if (eject_request && !C.tray_open) {
        ESP_LOGI(TAG, "eject button");
        eject_toggle();
        return;
    }
    if (changed && C.disc_loaded) {
        unload("disc changed");
    }
    if (st != C.last_poll) {
        if (st == ESP_ERR_ATAPI_NO_MEDIUM) {
            atapi_sense_t s = {0};
            atapi_host_get_last_sense(C.dev, &s);
            if (C.gesn <= 0 && (s.ascq == 0x01 || s.ascq == 0x02)) {
                C.tray_open = s.ascq == 0x02;
            }
            set_state(C.tray_open ? CD_ST_TRAY_OPEN : CD_ST_NO_DISC, C.tray_open ? "Tray open" : "No disc");
        } else if (st == ESP_ERR_ATAPI_NOT_READY) {
            set_state(CD_ST_LOADING, "Disc spinning up");
        } else if (st != ESP_OK && C.bad_polls < HUNG_POLLS) {
            ESP_LOGW(TAG, "drive: %s", esp_err_to_name(st));
            set_state(CD_ST_DRIVE_ERROR, "Drive error");
        }
        C.last_poll = st;
    }
    if (st == ESP_OK && !C.disc_loaded) {
        C.tray_open = false;
        load_disc();
        if (C.disc_loaded && C.gesn > 0) {
            /* the eject button then only reports a request, so playback stops cleanly first */
            xSemaphoreTake(C.dev_lock, portMAX_DELAY);
            C.locked = atapi_host_prevent_removal(C.dev, true) == ESP_OK;
            xSemaphoreGive(C.dev_lock);
        }
    } else if (st != ESP_OK && C.disc_loaded) {
        unload("disc removed");
        set_state(C.tray_open ? CD_ST_TRAY_OPEN : CD_ST_NO_DISC, C.tray_open ? "Tray open" : "No disc");
    }
}

/* ------------------------------------------------------------------ bookkeeping (drive task, every <= 250 ms) */

static void bookkeeping(void)
{
    static int last_idx = -2;
    static uint32_t last_pos = UINT32_MAX;
    bool ended = false;
    LOCK();
    if (C.owner && C.cur_idx >= 0 && (C.state == CD_ST_PLAYING || C.state == CD_ST_PAUSED)) {
        const uint64_t played = net_audio_played(NET_SRC_CD);
        int idx;
        uint32_t lba;
        if (cd_segs_locate(&C.segs, played, &idx, &lba)) {
            if (idx != C.cur_idx) {
                C.ui_gen++;
            }
            C.cur_idx = idx;
            C.cur_lba = lba < C.disc.t[idx].end_lba ? lba : C.disc.t[idx].end_lba - 1;
        }
        ended = C.state == CD_ST_PLAYING && C.rd_done && C.written > 0 && played >= C.written;
    }
    const int idx = C.cur_idx;
    const uint32_t pos = idx >= 0 ? (C.cur_lba - C.disc.t[idx].lba) / CD_SECTORS_PER_S : 0;
    const bool playing = C.state == CD_ST_PLAYING;
    const bool can_spin_down = C.dev && C.disc_loaded && !C.spun_down && !playing &&
                               CONFIG_SDR7B_CD_SPINDOWN_S > 0;
    const int64_t now = esp_timer_get_time();
    if (playing || !C.disc_loaded) {
        C.idle_since = 0;
    } else if (!C.idle_since) {
        C.idle_since = now;
    }
    const bool spin_down = can_spin_down && C.idle_since &&
                           now - C.idle_since > (int64_t)CONFIG_SDR7B_CD_SPINDOWN_S * 1000000;
    UNLOCK();
    if (ended) {
        ESP_LOGI(TAG, "end of disc");
        set_state(CD_ST_STOPPED, "");
        seek(start_track(), C.disc.t[start_track()].lba);
        last_idx = -2;
        return;
    }
    if (idx != last_idx || pos != last_pos) {
        if (idx != last_idx) {
            push_now_playing(); /* title of the new track */
        } else if (C.owner) {
            uint32_t len = cd_track_len(&C.disc, idx) / CD_SECTORS_PER_S;
            net_audio_set_progress(NET_SRC_CD, pos, len);
        }
        last_idx = idx;
        last_pos = pos;
    }
    if (spin_down && (C.state != CD_ST_PAUSED || net_audio_room(NET_SRC_CD) < CHUNK_FRAMES || !C.owner)) {
        xSemaphoreTake(C.dev_lock, portMAX_DELAY);
        spin(false);
        xSemaphoreGive(C.dev_lock);
    }
}

/* ------------------------------------------------------------------ USB */

static void atapi_event(const atapi_host_event_t *ev, void *arg)
{
    (void)arg;
    if (ev->event == ATAPI_DEVICE_CONNECTED) {
        post(M_CONNECTED, ev->device.address, 0);
    } else {
        msg_t m = {.id = M_DISCONNECTED, .p = ev->device.handle};
        xQueueSend(C.q, &m, portMAX_DELAY);
    }
}

static void usb_events_task(void *arg)
{
    (void)arg;
    while (atapi_host_handle_events(portMAX_DELAY) == ESP_OK) {
    }
    vTaskDelete(NULL);
}

static void connected(uint8_t addr)
{
    if (C.dev) {
        ESP_LOGW(TAG, "one drive at a time: USB device %u ignored", addr);
        media_usb_offer(addr); /* may still be a USB stick */
        return;
    }
    set_state(CD_ST_LOADING, "Drive found");
    atapi_host_device_handle_t dev;
    const esp_err_t err = atapi_host_install_device(addr, &dev);
    if (err == ESP_ERR_NOT_SUPPORTED) {
        set_state(CD_ST_NO_DRIVE, "");
        media_usb_offer(addr); /* a USB stick or card reader: the storage driver may take it */
        return;
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "USB device %u: %s", addr, esp_err_to_name(err));
        set_state(CD_ST_DRIVE_ERROR, "Drive not responding - power-cycle it");
        return;
    }
    atapi_host_device_info_t info;
    atapi_host_get_device_info(dev, &info);
    ESP_LOGI(TAG, "optical drive: %s %s (rev %s), %04x:%04x, subclass %02x", info.vendor, info.product,
             info.revision, info.vid, info.pid, info.interface_subclass);
    msglog_add(MSG_SYS, "CD drive: %s %s", info.vendor, info.product);
    xSemaphoreTake(C.dev_lock, portMAX_DELAY);
    C.dev = dev;
    C.info = info;
    xSemaphoreGive(C.dev_lock);
    C.gesn = -1;
    C.bad_polls = 0;
    C.last_poll = ESP_FAIL;
    C.tray_open = C.locked = false;
    C.spun_down = false;
    C.transport = 0;
    LOCK();
    C.ui_gen++;
    UNLOCK();
}

static void disconnected(atapi_host_device_handle_t h)
{
    if (!C.dev || h != C.dev) {
        return;
    }
    ESP_LOGI(TAG, "optical drive disconnected");
    msglog_add(MSG_SYS, "CD drive disconnected");
    unload("drive gone");
    xSemaphoreTake(C.dev_lock, portMAX_DELAY); /* waits for a read */
    C.dev = NULL;
    xSemaphoreGive(C.dev_lock);
    atapi_host_uninstall_device(h);
    memset(&C.info, 0, sizeof(C.info));
    set_state(CD_ST_NO_DRIVE, "");
}

static void drive_task(void *arg)
{
    (void)arg;
    /* the RTL-SDR driver installs the USB Host Library: register as one more client when it is there */
    const atapi_host_driver_config_t cfg = {.create_background_task = false, .callback = atapi_event};
    usb_host_lib_info_t li; /* asked first: it fails quietly, atapi_host_install logs an error */
    while (usb_host_lib_info(&li) != ESP_OK || atapi_host_install(&cfg) != ESP_OK) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    xTaskCreatePinnedToCoreWithCaps(usb_events_task, "cd_usb", 4096, NULL, 6, NULL, 0,
                                    MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    ESP_LOGI(TAG, "USB client for optical drives registered");
    vTaskDelay(pdMS_TO_TICKS(500));
    atapi_host_scan_existing(); /* a drive plugged in before this client registered */
    int64_t next_poll = 0;
    for (;;) {
        msg_t m;
        if (xQueueReceive(C.q, &m, pdMS_TO_TICKS(250)) == pdTRUE) {
            switch (m.id) {
            case M_CONNECTED:
                connected((uint8_t)m.a);
                next_poll = 0;
                break;
            case M_DISCONNECTED:
                disconnected((atapi_host_device_handle_t)m.p);
                break;
            case M_CMD:
                if (m.a < 0) {
                    push_now_playing(); /* new disc text (cd_player_set_mb_text) */
                } else if (m.a == CD_CMD_EJECT) {
                    eject_toggle();
                } else {
                    do_cmd((cd_cmd_t)m.a, m.b);
                }
                break;
            case M_SPEED:
                xSemaphoreTake(C.dev_lock, portMAX_DELAY);
                if (C.disc_loaded) {
                    apply_speed();
                }
                xSemaphoreGive(C.dev_lock);
                break;
            case M_LOST:
                LOCK();
                if (C.state == CD_ST_PLAYING || C.state == CD_ST_PAUSED) {
                    set_state_locked(CD_ST_STOPPED, "");
                    const int s = start_track();
                    seek_locked(s, s >= 0 ? C.disc.t[s].lba : 0);
                }
                UNLOCK();
                break;
            case M_RELEASE:
                LOCK();
                const bool idle = C.state != CD_ST_PLAYING && C.state != CD_ST_PAUSED;
                UNLOCK();
                if (idle) {
                    release_output();
                }
                break;
            }
        }
        if (C.dev && esp_timer_get_time() >= next_poll) {
            next_poll = esp_timer_get_time() + POLL_MS * 1000;
            poll();
        }
        bookkeeping();
    }
}

/* ------------------------------------------------------------------ API */

static void settings_load(void)
{
    nvs_handle_t h;
    if (nvs_open("cd", NVS_READONLY, &h) != ESP_OK) {
        return;
    }
    uint8_t v;
    if (nvs_get_u8(h, "shuffle", &v) == ESP_OK) {
        C.shuffle = v != 0;
    }
    if (nvs_get_u8(h, "repeat", &v) == ESP_OK && v < CD_REPEAT_COUNT) {
        C.repeat = (cd_repeat_t)v;
    }
    if (nvs_get_u8(h, "autoplay", &v) == ESP_OK) {
        C.autoplay = v != 0;
    }
    if (nvs_get_u8(h, "speed", &v) == ESP_OK && v <= 52) {
        C.speed_x = v;
    }
    if (nvs_get_u8(h, "deemph", &v) == ESP_OK && v <= 2) {
        C.deemph_mode = v;
    }
    nvs_close(h);
}

static void save_u8(const char *key, uint8_t v)
{
    nvs_handle_t h;
    if (nvs_open("cd", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, key, v);
        nvs_commit(h);
        nvs_close(h);
    }
}

void cd_player_init(void)
{
    if (C.q) {
        return;
    }
    C.gesn = -1;
    C.cur_idx = -1;
    C.rd_idx = -1;
    C.speed_x = 4;
    C.deemph_mode = 1;
    C.autoplay = true;
    C.lock = xSemaphoreCreateMutex();
    C.dev_lock = xSemaphoreCreateMutex();
    C.q = xQueueCreate(16, sizeof(msg_t));
    assert(C.lock && C.dev_lock && C.q);
    settings_load();
    snprintf(C.msg, sizeof(C.msg), "Connect a USB CD drive");
    cd_meta_init();
    xTaskCreatePinnedToCoreWithCaps(reader_task, "cd_read", 6144, NULL, 6, &C.read_task, 0,
                                    MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    xTaskCreatePinnedToCoreWithCaps(drive_task, "cd_drive", 8192, NULL, 5, NULL, 0,
                                    MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
}

void cd_player_cmd(cd_cmd_t cmd, int arg)
{
    post(M_CMD, cmd, arg);
}

void cd_player_get_status(cd_status_t *o)
{
    memset(o, 0, sizeof(*o));
    if (!C.lock) {
        return;
    }
    char em[64];
    const cd_meta_state_t ms = cd_meta_get_state(em, sizeof(em));
    LOCK();
    o->state = C.state;
    snprintf(o->message, sizeof(o->message), "%s", C.msg);
    o->drive = C.dev != NULL;
    if (o->drive) {
        snprintf(o->drive_name, sizeof(o->drive_name), "%s %s", C.info.vendor, C.info.product);
        o->vid = C.info.vid;
        o->pid = C.info.pid;
        o->usb_addr = C.info.usb_address;
        o->subclass = C.info.interface_subclass;
    }
    o->gesn = C.gesn > 0;
    o->tray_locked = C.locked;
    o->spun_down = C.spun_down;
    if (C.disc_loaded) {
        o->tracks = cd_audio_count(&C.disc);
        o->data_tracks = C.disc.count - o->tracks;
        o->sessions = C.disc.count ? C.disc.t[C.disc.count - 1].session : 0;
        o->disc_s = cd_audio_sectors(&C.disc) / CD_SECTORS_PER_S;
        snprintf(o->discid, sizeof(o->discid), "%s", C.discid);
        o->cdtext = C.cdtext != NULL;
        album_text(o->album, o->artist);
    }
    o->meta_state = ms;
    snprintf(o->meta_error, sizeof(o->meta_error), "%s", em);
    if (C.cur_idx >= 0 && C.disc_loaded) {
        const cd_track_t *t = &C.disc.t[C.cur_idx];
        o->track = t->number;
        o->len_s = cd_track_len(&C.disc, C.cur_idx) / CD_SECTORS_PER_S;
        o->pos_s = (C.cur_lba - t->lba) / CD_SECTORS_PER_S;
        o->preemph = t->preemph;
        o->deemph = C.deemph_mode == 2 || (C.deemph_mode == 1 && t->preemph);
        track_text(t->number, o->title, o->track_artist);
    }
    o->shuffle = C.shuffle;
    o->repeat = C.repeat;
    o->autoplay = C.autoplay;
    o->speed_x = C.speed_x;
    o->deemph_mode = C.deemph_mode;
    o->sectors_read = C.sectors;
    o->read_errors = C.errors;
    o->retries = C.retries;
    o->slow_reads = C.slow;
    o->transport_errors = C.transport;
    o->read_kbps = C.kbps;
    o->gen = C.ui_gen;
    const bool owner = C.owner;
    UNLOCK();
    if (owner) {
        net_audio_status_t ns;
        net_audio_get_status(&ns);
        o->buffer_ms = ns.buffered_ms;
        o->buffer_cap_ms = ns.capacity_ms;
        o->underruns = ns.underruns;
    }
}

int cd_player_get_tracks(cd_track_info_t *out, int max)
{
    if (!C.lock) {
        return 0;
    }
    LOCK();
    const int n = C.disc_loaded ? (C.disc.count < max ? C.disc.count : max) : 0;
    for (int i = 0; i < n; i++) {
        const cd_track_t *t = &C.disc.t[i];
        out[i].number = t->number;
        out[i].audio = t->audio;
        out[i].preemph = t->preemph;
        out[i].len_s = cd_track_len(&C.disc, i) / CD_SECTORS_PER_S;
        if (t->audio) {
            track_text(t->number, out[i].title, out[i].artist);
        } else {
            snprintf(out[i].title, sizeof(out[i].title), "Data track");
            out[i].artist[0] = 0;
        }
    }
    UNLOCK();
    return n;
}

void cd_player_set_shuffle(bool on)
{
    LOCK();
    C.shuffle = on;
    cd_order_init(&C.order, &C.disc, on, C.repeat, esp_random(), C.cur_idx);
    /* the read-ahead may already hold the next track of the old order: read again from what is heard */
    const bool restart = C.owner && C.rd_idx != C.cur_idx && (C.state == CD_ST_PLAYING || C.state == CD_ST_PAUSED);
    UNLOCK();
    save_u8("shuffle", on);
    if (restart) {
        post(M_CMD, CD_CMD_SEEK_REL, 0);
    }
}

void cd_player_set_repeat(cd_repeat_t r)
{
    if ((unsigned)r >= CD_REPEAT_COUNT) {
        return;
    }
    LOCK();
    C.repeat = r;
    C.order.repeat = r;
    const bool restart = C.owner && (C.rd_idx != C.cur_idx || C.rd_done) &&
                         (C.state == CD_ST_PLAYING || C.state == CD_ST_PAUSED);
    if (C.rd_done && !restart) {
        C.rd_done = false;
    }
    UNLOCK();
    save_u8("repeat", (uint8_t)r);
    if (restart) {
        post(M_CMD, CD_CMD_SEEK_REL, 0);
    }
}

void cd_player_set_autoplay(bool on)
{
    C.autoplay = on;
    save_u8("autoplay", on);
}

void cd_player_set_speed(int x)
{
    if (x < 0 || x > 52) {
        return;
    }
    C.speed_x = x;
    save_u8("speed", (uint8_t)x);
    post(M_SPEED, 0, 0);
}

void cd_player_set_deemph(int mode)
{
    if (mode < 0 || mode > 2) {
        return;
    }
    C.deemph_mode = mode;
    save_u8("deemph", (uint8_t)mode);
}

bool cd_player_take_cover(dab_slide_t *out, uint32_t *seq)
{
    if (!C.lock) {
        return false;
    }
    bool fresh = false;
    LOCK();
    if (*seq != C.cover_seq) {
        *seq = C.cover_seq;
        memset(out, 0, sizeof(*out));
        if (C.cover_img.pixels) {
            *out = C.cover_img;
            const size_t bytes = (size_t)C.cover_img.stride_px * C.cover_img.h * 2;
            out->pixels = heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM);
            if (out->pixels) {
                memcpy(out->pixels, C.cover_img.pixels, bytes);
            }
        }
        fresh = true;
    }
    UNLOCK();
    return fresh;
}

void cd_player_release_if_idle(void)
{
    if (C.owner) {
        post(M_RELEASE, 0, 0);
    }
}

void cd_player_set_mb_text(const char *discid, cd_mb_text_t *text)
{
    bool used = false;
    LOCK();
    if (C.disc_loaded && !strcmp(discid, C.discid)) {
        heap_caps_free(C.mb);
        C.mb = text;
        C.ui_gen++;
        used = true;
    }
    UNLOCK();
    if (!used) {
        heap_caps_free(text);
    } else {
        post(M_CMD, -1, 0); /* wakes the drive task: the title is pushed by the next bookkeeping */
    }
}

void cd_player_set_cover(const char *discid, const uint8_t *data, size_t len)
{
    if (!data || !len) {
        return;
    }
    uint8_t *copy = heap_caps_malloc(len, MALLOC_CAP_SPIRAM);
    if (!copy) {
        return;
    }
    memcpy(copy, data, len);
    dab_slide_t img;
    if (!dab_sls_decode_image(copy, len, &img)) {
        memset(&img, 0, sizeof(img));
        ESP_LOGW(TAG, "cover (%u bytes) not decoded", (unsigned)len);
    }
    uint8_t *old = NULL;
    uint16_t *old_px = NULL;
    bool used = false;
    LOCK();
    if (C.disc_loaded && !strcmp(discid, C.discid)) {
        old = C.cover;
        old_px = C.cover_img.pixels;
        C.cover = copy;
        C.cover_len = len;
        C.cover_img = img;
        C.cover_seq++;
        used = true;
    }
    UNLOCK();
    if (!used) {
        heap_caps_free(copy);
        heap_caps_free(img.pixels);
        return;
    }
    heap_caps_free(old);
    heap_caps_free(old_px);
    if (C.owner) {
        net_audio_set_art(NET_SRC_CD, copy, len);
    }
}

void cd_player_print(const char *what)
{
    cd_status_t s;
    cd_player_get_status(&s);
    if (!what || !strcmp(what, "info") || !strcmp(what, "stats")) {
        printf("CD: %s%s%s\n", cd_state_name(s.state), s.message[0] ? " - " : "", s.message);
        if (s.drive) {
            printf("drive : %s, USB %04x:%04x addr %u, bridge subclass %02x, GESN %s, tray %slocked%s\n",
                   s.drive_name, s.vid, s.pid, s.usb_addr, s.subclass, s.gesn ? "yes" : "no",
                   s.tray_locked ? "" : "not ", s.spun_down ? ", spun down" : "");
        }
        if (s.tracks || s.data_tracks) {
            printf("disc  : %d audio + %d data tracks, %d session(s), %u:%02u, ID %s, CD-TEXT %s, MusicBrainz %s%s%s\n",
                   s.tracks, s.data_tracks, s.sessions, (unsigned)(s.disc_s / 60), (unsigned)(s.disc_s % 60),
                   s.discid[0] ? s.discid : "-", s.cdtext ? "yes" : "no",
                   cd_meta_state_name((cd_meta_state_t)s.meta_state), s.meta_error[0] ? ": " : "", s.meta_error);
            printf("album : %s / %s\n", s.album[0] ? s.album : "-", s.artist[0] ? s.artist : "-");
        }
        if (s.track) {
            printf("track : %d '%s'%s%s  %u:%02u / %u:%02u%s\n", s.track, s.title, s.track_artist[0] ? " - " : "",
                   s.track_artist, (unsigned)(s.pos_s / 60), (unsigned)(s.pos_s % 60), (unsigned)(s.len_s / 60),
                   (unsigned)(s.len_s % 60), s.preemph ? (s.deemph ? "  pre-emphasis: de-emphasis on" :
                                                          "  pre-emphasis: de-emphasis OFF") : "");
        }
        printf("mode  : shuffle %s, repeat %s, autoplay %s, speed %s%d%s, de-emphasis %s\n", s.shuffle ? "on" : "off",
               cd_repeat_name(s.repeat), s.autoplay ? "on" : "off", s.speed_x ? "" : "max", s.speed_x,
               s.speed_x ? "x" : "", s.deemph_mode == 0 ? "off" : s.deemph_mode == 1 ? "auto" : "always");
        printf("reads : %u sectors, %u errors (silence), %u retries, %u slow, %u transport errors, %u kB/s (%.1fx)\n",
               (unsigned)s.sectors_read, (unsigned)s.read_errors, (unsigned)s.retries, (unsigned)s.slow_reads,
               (unsigned)s.transport_errors, (unsigned)s.read_kbps, s.read_kbps / 172.27f);
        printf("buffer: %u of %u ms, underruns %u\n", (unsigned)s.buffer_ms, (unsigned)s.buffer_cap_ms,
               (unsigned)s.underruns);
    }
    if (what && !strcmp(what, "toc")) {
        static EXT_RAM_BSS_ATTR cd_track_info_t t[CD_MAX_TRACKS]; /* console task only */
        const int n = cd_player_get_tracks(t, CD_MAX_TRACKS);
        if (!n) {
            printf("no disc\n");
        }
        for (int i = 0; i < n; i++) {
            printf("%2d %s %3u:%02u  %s%s%s%s\n", t[i].number, t[i].audio ? "audio" : "data ",
                   (unsigned)(t[i].len_s / 60), (unsigned)(t[i].len_s % 60), t[i].title, t[i].artist[0] ? " - " : "",
                   t[i].artist, t[i].preemph ? "  (pre-emphasis)" : "");
        }
    }
}
