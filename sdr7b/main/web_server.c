/*
 * Web remote control - see web_server.h.
 *
 * esp_http_server, one task (core 0, PSRAM stack). Handlers run one at a time, so the JSON buffer and the snapshot
 * copies below are shared statics. mDNS announces sdr7b.local and the _http._tcp service.
 */
#include "esp_attr.h"
#include "web_server.h"

#include <math.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "esp_heap_caps.h"
#include "esp_http_server.h"
#include "esp_app_desc.h"
#include "driver/jpeg_encode.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "mdns.h"

#include "audio_out.h"
#include "audio_route.h"
#include "bt_manager.h"
#include "cd_player.h"
#include "fav.h"
#include "media.h"
#include "net_audio.h"
#include "raop.h"
#include "dlna.h"
#include "msglog.h"
#include "radio.h"
#include "ui.h"
#include "ui_priv.h"
#include "web_util.h"
#include "wifi_manager.h"

static const char *TAG = "web";

#define JSON_CAP (24 * 1024)
#define SPEC_POINTS 256
#define CMD_QUEUE 12
#define HOSTNAME "sdr7b"

extern const char index_html_gz_start[] asm("_binary_index_html_gz_start");
extern const char index_html_gz_end[] asm("_binary_index_html_gz_end");

typedef struct {
    char op[16];
    long a, b;
    bool has_a, has_b;
    char s[48];
} web_cmd_t;

static httpd_handle_t s_srv;
static QueueHandle_t s_cmdq;
static char *s_json; /* PSRAM, JSON_CAP */
static volatile unsigned s_requests;
static int64_t s_scan_after; /* LVGL task: DAB+ scan once the receiver streams */
static bool s_mdns_up;

/* snapshot copies for the handlers (PSRAM) */
static radio_snapshot_t *s_rs;
static radio_dab_state_t *s_ds;
static dab_ensemble_t *s_ens;
static dab_rx_status_t *s_drx;
static dabplus_info_t *s_dau;
static bt_status_t *s_bts;
static wifi_status_t *s_wfs;
static float *s_spec;
static msg_entry_t *s_msgs;
#define MSG_MAX 40
static fav_stations_t *s_fs;
static fav_songs_t *s_fg;

/* ------------------------------------------------------------------ helpers */

static esp_err_t send_json(httpd_req_t *req, jbuf_t *j)
{
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, j->p, (ssize_t)j->len);
}

static void query(httpd_req_t *req, char *q, size_t cap)
{
    q[0] = '\0';
    if (httpd_req_get_url_query_len(req) > 0) {
        httpd_req_get_url_query_str(req, q, cap);
    }
}

static const char *app_key(radio_app_t a)
{
    static const char *k[RADIO_APP_COUNT] = {"listen", "adsb", "ais", "ism", "dab", "atv", "bench"};
    return (unsigned)a < RADIO_APP_COUNT ? k[a] : "?";
}

/* ------------------------------------------------------------------ GET handlers */

static esp_err_t h_index(httpd_req_t *req)
{
    s_requests++;
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
    httpd_resp_set_hdr(req, "Content-Encoding", "gzip");
    return httpd_resp_send(req, index_html_gz_start, index_html_gz_end - index_html_gz_start);
}

static esp_err_t h_status(httpd_req_t *req)
{
    s_requests++;
    radio_get_snapshot(s_rs);
    jbuf_t j;
    jb_init(&j, s_json, JSON_CAP);
    jb_obj_begin(&j, NULL);
    static const char *status_names[] = {"no device", "starting", "streaming", "fault", "USB safe mode"};
    static EXT_RAM_BSS_ATTR net_audio_status_t ns; /* HTTP task only */
    net_audio_get_status(&ns);
    if (radio_is_idle() && ns.src != NET_SRC_NONE) {
        char b[48];
        snprintf(b, sizeof(b), "radio paused for %s", net_src_name(ns.src));
        jb_str(&j, "status", b);
    } else {
        jb_str(&j, "status", (unsigned)s_rs->status < 5 ? status_names[s_rs->status] : "?");
    }
    jb_str(&j, "app", app_key(s_rs->app));
    jb_str(&j, "app_name", radio_app_name(s_rs->app));
    jb_str(&j, "device", s_rs->device);
    jb_str(&j, "msg", s_rs->message);
    jb_int(&j, "vfo", s_rs->vfo_hz);
    jb_int(&j, "center", s_rs->center_hz);
    jb_int(&j, "rate", s_rs->sample_rate);
    jb_str(&j, "mode", demod_mode_name(s_rs->mode));
    jb_int(&j, "step", s_rs->step_hz);
    jb_num(&j, "dbfs", s_rs->channel_dbfs, 1);
    jb_bool(&j, "sql_open", s_rs->squelch_open);
    jb_int(&j, "sql", s_rs->squelch_db);
    jb_bool(&j, "stereo", s_rs->stereo);
    jb_bool(&j, "mono", s_rs->mono);
    jb_bool(&j, "gain_auto", s_rs->gain_auto);
    jb_num(&j, "gain", s_rs->gain_tenth_db / 10.0, 1);
    jb_bool(&j, "has_gain", s_rs->has_gain);
    jb_int(&j, "ppm", s_rs->ppm);
    jb_int(&j, "deemph", s_rs->deemph_us);
    jb_bool(&j, "bias", s_rs->bias_tee);
    jb_bool(&j, "has_bias", s_rs->has_bias_tee);
    jb_int(&j, "bri", s_rs->brightness);
    jb_num(&j, "load", s_rs->dsp_load, 2);
    jb_int(&j, "drops", s_rs->app_drops);

    if (s_rs->app == RADIO_APP_LISTEN) {
        rds_info_t r;
        radio_get_rds(&r);
        jb_obj_begin(&j, "rds");
        char pi[8];
        snprintf(pi, sizeof(pi), "%04X", r.pi);
        jb_str(&j, "pi", r.pi ? pi : "");
        jb_str(&j, "ps", r.ps);
        jb_str(&j, "rt", r.rt);
        jb_int(&j, "pty", r.pty);
        jb_obj_end(&j);
        jb_int(&j, "bw", demod_mode_bandwidth(s_rs->mode));
    }
    if (s_rs->app == RADIO_APP_DAB) {
        radio_dab_get(s_ds, s_ens, s_drx, s_dau);
        jb_obj_begin(&j, "dab");
        jb_str(&j, "ch", radio_dab_channel_name(s_ds->channel));
        jb_int(&j, "ch_idx", s_ds->channel);
        jb_bool(&j, "scanning", s_ds->scanning);
        jb_str(&j, "scan_ch", s_ds->scanning ? radio_dab_channel_name(s_ds->scan_pos) : "");
        jb_bool(&j, "lock", s_drx->ofdm.sync == DAB_SYNC_LOCKED);
        jb_num(&j, "snr", s_drx->ofdm.snr_db, 1);
        jb_str(&j, "ensemble", s_ens->label);
        char sid[12];
        snprintf(sid, sizeof(sid), "%08lX", (unsigned long)s_ds->playing_sid);
        jb_str(&j, "sid", s_ds->playing_sid ? sid : "");
        const char *label = "";
        for (int i = 0; i < s_ens->num_services; i++) {
            if (s_ens->services[i].sid == s_ds->playing_sid) {
                label = s_ens->services[i].label;
            }
        }
        jb_str(&j, "service", label);
        for (int i = 0; i < s_ens->num_services; i++) {
            const dab_service_t *sv = &s_ens->services[i];
            if (sv->sid == s_ds->playing_sid) {
                jb_int(&j, "kbps", sv->subch.bitrate);
                jb_str(&j, "pty", dab_pty_name(sv->pty));
                jb_bool(&j, "dabplus", sv->is_dabplus);
            }
        }
        jb_num(&j, "mer", s_drx->ofdm.mer_db, 1);
        jb_num(&j, "foff", s_drx->ofdm.freq_offset_hz, 0);
        jb_int(&j, "fib_ok", s_drx->fic.fibs_ok);
        jb_int(&j, "fib", s_drx->fic.fibs);
        jb_int(&j, "aac_ok", s_ds->aac_decoded);
        jb_int(&j, "aac_err", s_ds->aac_errors);
        jb_int(&j, "slides", s_ds->slides_ok);
        jb_str(&j, "dls", s_dau->dls);
        jb_bool(&j, "audio_sync", s_dau->sync);
        jb_obj_end(&j);
    }

    jb_obj_begin(&j, "audio");
    jb_int(&j, "vol", audio_out_get_volume());
    jb_bool(&j, "mute", audio_out_get_mute());
    jb_int(&j, "outputs", audio_out_get_outputs());
    jb_int(&j, "active", audio_out_get_active_outputs());
    jb_bool(&j, "dac", audio_out_ext_detected() || audio_out_get_ext_force());
    jb_bool(&j, "fallback", audio_out_fallback_active());
    aeq_settings_t eq;
    audio_out_eq_get(&eq);
    jb_bool(&j, "eq", eq.enabled);
    jb_str(&j, "eq_preset", eq.preset >= 0 && eq.preset < aeq_preset_count ? aeq_presets[eq.preset].name : "Custom");
    jb_obj_end(&j);

    bt_manager_get_status(s_bts);
    jb_obj_begin(&j, "bt");
    jb_bool(&j, "on", s_bts->enabled);
    jb_str(&j, "state", bt_state_name(s_bts->state));
    jb_str(&j, "mode", bt_mode_name(s_bts->mode));
    jb_str(&j, "device", s_bts->dev_name);
    jb_str(&j, "codec", s_bts->codec ? s_bts->codec : "");
    jb_int(&j, "battery", s_bts->battery_pct);
    jb_obj_end(&j);

    wifi_manager_get_status(s_wfs);
    jb_obj_begin(&j, "wifi");
    jb_str(&j, "ssid", s_wfs->ssid);
    jb_str(&j, "ip", s_wfs->ip);
    jb_int(&j, "rssi", s_wfs->rssi);
    jb_int(&j, "ch", s_wfs->channel);
    jb_obj_end(&j);

    jb_obj_begin(&j, "net");
    jb_str(&j, "src", ns.src == NET_SRC_NONE ? "" : net_src_name(ns.src));
    jb_str(&j, "client", ns.client);
    jb_bool(&j, "playing", ns.playing);
    jb_str(&j, "title", ns.title);
    jb_str(&j, "artist", ns.artist);
    jb_str(&j, "album", ns.album);
    jb_int(&j, "pos", ns.position_s);
    jb_int(&j, "dur", ns.duration_s);
    jb_int(&j, "buffer_ms", ns.buffered_ms);
    jb_int(&j, "art", ns.art_bytes ? ns.art_gen : 0);
    raop_status_t rs;
    raop_get_status(&rs);
    jb_bool(&j, "airplay", rs.enabled);
    static EXT_RAM_BSS_ATTR dlna_status_t ds; /* HTTP task only */
    dlna_get_status(&ds);
    jb_bool(&j, "dlna", ds.enabled);
    jb_str(&j, "dlna_state", ds.state);
    jb_str(&j, "dlna_error", ds.error);
    jb_str(&j, "format", ds.format);
    jb_obj_end(&j);

    /* receiver details */
    static EXT_RAM_BSS_ATTR radio_usb_stats_t us; /* HTTP task only */
    radio_get_usb_stats(&us);
    jb_obj_begin(&j, "usb");
    jb_bool(&j, "streaming", us.streaming);
    jb_str(&j, "profile", us.profile);
    jb_int(&j, "sps", us.effective_sps);
    jb_int(&j, "prog_sps", us.programmed_sps);
    jb_num(&j, "eff", us.efficiency * 100.0f, 1);
    jb_int(&j, "mb", (long long)(us.bytes / 1000000));
    jb_int(&j, "errors", us.transfer_errors);
    jb_int(&j, "overruns", us.overruns);
    jb_int(&j, "drops", us.ring_drops);
    jb_str(&j, "health", radio_health_name(us.health));
    jb_str(&j, "advice", us.advice);
    jb_int(&j, "smin", us.sample_min);
    jb_int(&j, "smax", us.sample_max);
    jb_obj_end(&j);
    unsigned under = 0, over = 0;
    audio_out_get_stats(&under, &over);
    jb_int(&j, "audio_under", under);
    jb_int(&j, "audio_over", over);
    uint32_t af = 0, sf = 0, ib = 0;
    radio_get_decoder_stats(&af, &sf, &ib);
    jb_int(&j, "adsb_frames", af);
    jb_int(&j, "ais_frames", sf);
    jb_int(&j, "ism_bursts", ib);
    jb_str(&j, "version", esp_app_get_description()->version);
    jb_str(&j, "mac", s_wfs->mac);
    jb_str(&j, "gw", s_wfs->gw);
    raop_status_t ras;
    raop_get_status(&ras);
    jb_obj_begin(&j, "airplay");
    jb_int(&j, "packets", ras.packets);
    jb_int(&j, "lost", ras.lost);
    jb_int(&j, "resent", ras.resent_rx);
    jb_str(&j, "codec", ras.codec);
    jb_obj_end(&j);

    jb_int(&j, "theme", ui_theme_get());
    jb_arr_begin(&j, "themes");
    for (int i = 0; i < UI_THEME_COUNT; i++) {
        jb_str(&j, NULL, ui_theme_name(i));
    }
    jb_arr_end(&j);
    jb_int(&j, "heap_int", (long long)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
    jb_int(&j, "heap_psram", (long long)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
    jb_int(&j, "uptime", esp_timer_get_time() / 1000000);
    jb_obj_end(&j);
    return send_json(req, &j);
}

/* spectrum, max-pooled to SPEC_POINTS (dB, integers) */
static esp_err_t h_spectrum(httpd_req_t *req)
{
    s_requests++;
    static uint32_t seq;
    static uint32_t center, rate;
    uint32_t c, r;
    if (radio_get_spectrum(s_spec, &c, &r, &seq)) {
        center = c;
        rate = r;
    }
    jbuf_t j;
    jb_init(&j, s_json, JSON_CAP);
    jb_obj_begin(&j, NULL);
    jb_int(&j, "center", center);
    jb_int(&j, "rate", rate);
    jb_arr_begin(&j, "db");
    const int per = DSP_FFT_SIZE / SPEC_POINTS;
    for (int i = 0; i < SPEC_POINTS; i++) {
        float m = -200.0f;
        for (int k = 0; k < per; k++) {
            const float v = s_spec[i * per + k];
            if (v > m) {
                m = v;
            }
        }
        jb_int(&j, NULL, isfinite(m) ? lroundf(m) : -200);
    }
    jb_arr_end(&j);
    jb_obj_end(&j);
    return send_json(req, &j);
}

static esp_err_t h_dab(httpd_req_t *req)
{
    s_requests++;
    radio_dab_get(s_ds, s_ens, s_drx, s_dau);
    jbuf_t j;
    jb_init(&j, s_json, JSON_CAP);
    jb_obj_begin(&j, NULL);
    jb_arr_begin(&j, "channels");
    for (int i = 0; i < DAB_NUM_CHANNELS; i++) {
        jb_str(&j, NULL, radio_dab_channel_name(i));
    }
    jb_arr_end(&j);
    jb_arr_begin(&j, "found");
    for (int i = 0; i < s_ds->found_count; i++) {
        jb_obj_begin(&j, NULL);
        jb_int(&j, "idx", s_ds->found[i]);
        jb_str(&j, "ch", radio_dab_channel_name(s_ds->found[i]));
        jb_str(&j, "label", s_ds->found_label[i]);
        jb_obj_end(&j);
    }
    jb_arr_end(&j);
    jb_int(&j, "ch_idx", s_ds->channel);
    jb_str(&j, "ensemble", s_ens->label);
    jb_arr_begin(&j, "services");
    for (int i = 0; i < s_ens->num_services; i++) {
        const dab_service_t *sv = &s_ens->services[i];
        jb_obj_begin(&j, NULL);
        jb_int(&j, "sid", sv->sid);
        jb_str(&j, "label", sv->label);
        jb_bool(&j, "dabplus", sv->is_dabplus);
        jb_int(&j, "kbps", sv->subch.bitrate);
        jb_str(&j, "pty", dab_pty_name(sv->pty));
        jb_bool(&j, "playing", sv->sid == s_ds->playing_sid);
        jb_obj_end(&j);
    }
    jb_arr_end(&j);
    jb_obj_end(&j);
    return send_json(req, &j);
}

static esp_err_t h_log(httpd_req_t *req)
{
    s_requests++;
    char q[64];
    query(req, q, sizeof(q));
    long after = 0;
    query_get_int(q, "after", &after);
    const size_t n = msglog_read_since((uint32_t)(after < 0 ? 0 : after), s_msgs, MSG_MAX);
    jbuf_t j;
    jb_init(&j, s_json, JSON_CAP);
    jb_arr_begin(&j, NULL);
    for (size_t i = 0; i < n; i++) {
        jb_obj_begin(&j, NULL);
        jb_int(&j, "seq", s_msgs[i].seq);
        jb_int(&j, "t", s_msgs[i].t_ms / 1000);
        jb_str(&j, "src", msglog_src_name(s_msgs[i].src));
        jb_str(&j, "text", s_msgs[i].text);
        jb_obj_end(&j);
    }
    jb_arr_end(&j);
    return send_json(req, &j);
}

static esp_err_t h_eq(httpd_req_t *req)
{
    s_requests++;
    aeq_settings_t eq;
    audio_out_eq_get(&eq);
    jbuf_t j;
    jb_init(&j, s_json, JSON_CAP);
    jb_obj_begin(&j, NULL);
    jb_bool(&j, "on", eq.enabled);
    jb_bool(&j, "auto_preamp", eq.auto_preamp);
    jb_bool(&j, "limiter", eq.limiter);
    jb_num(&j, "preamp", eq.preamp_db, 1);
    jb_int(&j, "preset", eq.preset);
    jb_arr_begin(&j, "hz");
    for (int i = 0; i < AEQ_BANDS; i++) {
        jb_int(&j, NULL, lroundf(aeq_band_hz[i]));
    }
    jb_arr_end(&j);
    jb_arr_begin(&j, "gain");
    for (int i = 0; i < AEQ_BANDS; i++) {
        jb_num(&j, NULL, eq.gain_db[i], 1);
    }
    jb_arr_end(&j);
    jb_arr_begin(&j, "presets");
    for (int i = 0; i < aeq_preset_count; i++) {
        jb_str(&j, NULL, aeq_presets[i].name);
    }
    jb_arr_end(&j);
    jb_obj_end(&j);
    return send_json(req, &j);
}

static esp_err_t h_favs(httpd_req_t *req)
{
    s_requests++;
    fav_get_stations(s_fs);
    fav_get_songs(s_fg);
    const int cur = fav_current_index();
    char np[FAV_SONG_LEN], nps[FAV_NAME_LEN];
    fav_now_playing(np, sizeof(np), nps, sizeof(nps));
    jbuf_t j;
    jb_init(&j, s_json, JSON_CAP);
    jb_obj_begin(&j, NULL);
    jb_int(&j, "current", cur);
    jb_str(&j, "now", np);
    jb_str(&j, "now_station", nps);
    jb_arr_begin(&j, "lists");
    for (int i = 0; i < FAV_MAX_LISTS; i++) {
        if (s_fs->lists[i][0]) {
            jb_obj_begin(&j, NULL);
            jb_int(&j, "i", i);
            jb_str(&j, "name", s_fs->lists[i]);
            jb_obj_end(&j);
        }
    }
    jb_arr_end(&j);
    jb_arr_begin(&j, "stations");
    for (uint32_t i = 0; i < s_fs->n; i++) {
        const fav_station_t *st = &s_fs->s[i];
        char where[40];
        if (st->kind == FAV_DAB) {
            snprintf(where, sizeof(where), "DAB+ %s", radio_dab_channel_name(st->dab_ch));
        } else {
            snprintf(where, sizeof(where), "%.4f MHz %s", st->hz / 1e6, demod_mode_name((demod_mode_t)st->mode));
        }
        jb_obj_begin(&j, NULL);
        jb_int(&j, "i", i);
        jb_int(&j, "list", st->list);
        jb_str(&j, "kind", st->kind == FAV_DAB ? "dab" : "radio");
        jb_str(&j, "name", st->name);
        jb_str(&j, "where", where);
        jb_obj_end(&j);
    }
    jb_arr_end(&j);
    jb_arr_begin(&j, "songs");
    for (uint32_t i = 0; i < s_fg->n; i++) {
        jb_obj_begin(&j, NULL);
        jb_int(&j, "i", i);
        jb_str(&j, "text", s_fg->s[i].text);
        jb_str(&j, "station", s_fg->s[i].station);
        jb_int(&j, "when", s_fg->s[i].when);
        jb_obj_end(&j);
    }
    jb_arr_end(&j);
    jb_obj_end(&j);
    return send_json(req, &j);
}

/* cover art of the network stream, as the sender gave it */
static esp_err_t h_art(httpd_req_t *req)
{
    s_requests++;
    const uint8_t *d;
    size_t n;
    const char *mime;
    if (!net_audio_art_lock(&d, &n, &mime)) {
        httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "no cover art");
        return ESP_FAIL;
    }
    httpd_resp_set_type(req, mime);
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    const esp_err_t err = httpd_resp_send(req, (const char *)d, (ssize_t)n);
    net_audio_art_unlock();
    return err;
}

static EXT_RAM_BSS_ATTR adsb_aircraft_t s_ac[64];
static EXT_RAM_BSS_ATTR ais_vessel_t s_vs[64];
static EXT_RAM_BSS_ATTR bt_device_t s_btd[BT_MAX_DEVICES];

static esp_err_t h_adsb(httpd_req_t *req)
{
    s_requests++;
    const size_t n = radio_get_aircraft(s_ac, 64);
    radio_get_snapshot(s_rs);
    jbuf_t j;
    jb_init(&j, s_json, JSON_CAP);
    jb_obj_begin(&j, NULL);
    jb_bool(&j, "running", s_rs->app == RADIO_APP_ADSB);
    if (s_rs->loc_valid) {
        jb_num(&j, "lat", s_rs->loc_lat, 4);
        jb_num(&j, "lon", s_rs->loc_lon, 4);
    }
    jb_arr_begin(&j, "list");
    for (size_t i = 0; i < n; i++) {
        const adsb_aircraft_t *a = &s_ac[i];
        char icao[8];
        snprintf(icao, sizeof(icao), "%06lX", (unsigned long)a->icao);
        jb_obj_begin(&j, NULL);
        jb_str(&j, "icao", icao);
        jb_str(&j, "call", a->callsign);
        if (a->has_alt) {
            jb_int(&j, "alt", a->altitude_ft);
        }
        if (a->has_vel) {
            jb_num(&j, "spd", a->speed_kt, 0);
            jb_num(&j, "trk", a->track_deg, 0);
            jb_int(&j, "vs", a->vrate_fpm);
        }
        if (a->has_pos) {
            jb_num(&j, "lat", a->lat, 4);
            jb_num(&j, "lon", a->lon, 4);
        }
        jb_int(&j, "msgs", a->msgs);
        jb_int(&j, "age", (esp_timer_get_time() / 1000 - a->last_seen_ms) / 1000);
        jb_obj_end(&j);
    }
    jb_arr_end(&j);
    jb_obj_end(&j);
    return send_json(req, &j);
}

static esp_err_t h_ais(httpd_req_t *req)
{
    s_requests++;
    const size_t n = radio_get_vessels(s_vs, 64);
    radio_get_snapshot(s_rs);
    jbuf_t j;
    jb_init(&j, s_json, JSON_CAP);
    jb_obj_begin(&j, NULL);
    jb_bool(&j, "running", s_rs->app == RADIO_APP_AIS);
    if (s_rs->loc_valid) {
        jb_num(&j, "lat", s_rs->loc_lat, 4);
        jb_num(&j, "lon", s_rs->loc_lon, 4);
    }
    jb_arr_begin(&j, "list");
    for (size_t i = 0; i < n; i++) {
        const ais_vessel_t *v = &s_vs[i];
        jb_obj_begin(&j, NULL);
        jb_int(&j, "mmsi", v->mmsi);
        jb_str(&j, "name", v->name);
        jb_str(&j, "call", v->callsign);
        jb_int(&j, "type", v->ship_type);
        jb_str(&j, "dest", v->dest);
        if (v->has_pos) {
            jb_num(&j, "lat", v->lat, 4);
            jb_num(&j, "lon", v->lon, 4);
        }
        if (v->sog_kt >= 0) {
            jb_num(&j, "sog", v->sog_kt, 1);
        }
        if (v->cog_deg >= 0) {
            jb_num(&j, "cog", v->cog_deg, 0);
        }
        jb_int(&j, "msgs", v->msgs);
        jb_int(&j, "age", (esp_timer_get_time() / 1000 - v->last_seen_ms) / 1000);
        jb_obj_end(&j);
    }
    jb_arr_end(&j);
    jb_obj_end(&j);
    return send_json(req, &j);
}

static esp_err_t h_bt(httpd_req_t *req)
{
    s_requests++;
    bt_manager_get_status(s_bts);
    const int n = bt_manager_get_devices(s_btd, BT_MAX_DEVICES);
    jbuf_t j;
    jb_init(&j, s_json, JSON_CAP);
    jb_obj_begin(&j, NULL);
    jb_bool(&j, "on", s_bts->enabled);
    jb_str(&j, "state", bt_state_name(s_bts->state));
    jb_int(&j, "mode", s_bts->mode);
    jb_str(&j, "mode_name", bt_mode_name(s_bts->mode));
    jb_str(&j, "device", s_bts->dev_name);
    jb_str(&j, "codec", s_bts->codec ? s_bts->codec : "");
    jb_str(&j, "codec_cfg", s_bts->codec_cfg);
    jb_int(&j, "kbps", s_bts->bitrate_kbps);
    jb_int(&j, "battery", s_bts->battery_pct);
    jb_int(&j, "rssi", s_bts->rssi);
    jb_int(&j, "volume", s_bts->volume);
    jb_str(&j, "c6", s_bts->c6_version);
    jb_bool(&j, "le", s_bts->le_supported);
    jb_bool(&j, "classic", s_bts->classic_supported);
    jb_str(&j, "msg", s_bts->msg);
    jb_arr_begin(&j, "devices");
    for (int i = 0; i < n; i++) {
        jb_obj_begin(&j, NULL);
        jb_int(&j, "i", i);
        jb_str(&j, "name", s_btd[i].name);
        jb_int(&j, "rssi", s_btd[i].rssi);
        jb_bool(&j, "bonded", s_btd[i].bonded);
        jb_bool(&j, "usable", s_btd[i].usable);
        jb_bool(&j, "connected", s_btd[i].connected);
        jb_str(&j, "via", bt_mode_name(s_btd[i].transport));
        jb_obj_end(&j);
    }
    jb_arr_end(&j);
    jb_obj_end(&j);
    return send_json(req, &j);
}

/* tap on the display: /api/touch?x=..&y=..[&hold=ms] */
static esp_err_t h_touch(httpd_req_t *req)
{
    s_requests++;
    char q[64];
    query(req, q, sizeof(q));
    long x, y, hold = 60;
    httpd_resp_set_type(req, "application/json");
    if (!query_get_int(q, "x", &x) || !query_get_int(q, "y", &y)) {
        return httpd_resp_sendstr(req, "{\"ok\":false}");
    }
    query_get_int(q, "hold", &hold);
    ui_remote_touch((int)x, (int)y, (int)(hold < 0 ? 0 : hold > 3000 ? 3000 : hold));
    return httpd_resp_sendstr(req, "{\"ok\":true}");
}

/* the display as JPEG (hardware encoder): /api/screen.jpg?q=60 */
static jpeg_encoder_handle_t s_jenc;
static uint8_t *s_jin, *s_jout;
static size_t s_jin_cap, s_jout_cap;

static esp_err_t h_screen_jpg(httpd_req_t *req)
{
    s_requests++;
    char q[32];
    query(req, q, sizeof(q));
    long quality = 60;
    query_get_int(q, "q", &quality);
    quality = quality < 20 ? 20 : quality > 95 ? 95 : quality;
    if (!s_jenc) {
        /* created at boot (web_server_init): creating it later can fail for internal DMA memory, and IDF's
         * failure path crashes (jpeg_release_codec_handle) */
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no JPEG encoder - use /api/screen.bmp");
        return ESP_FAIL;
    }
    int w = 0, h = 0, stride = 0;
    void *snap = ui_snapshot_full(3000, &w, &h, &stride);
    if (!snap) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no snapshot");
        return ESP_FAIL;
    }
    const size_t need = (size_t)w * h * 2;
    if (!s_jin) {
        jpeg_encode_memory_alloc_cfg_t ic = {.buffer_direction = JPEG_ENC_ALLOC_INPUT_BUFFER};
        jpeg_encode_memory_alloc_cfg_t oc = {.buffer_direction = JPEG_ENC_ALLOC_OUTPUT_BUFFER};
        s_jin = jpeg_alloc_encoder_mem(need, &ic, &s_jin_cap);
        s_jout = jpeg_alloc_encoder_mem(need / 2, &oc, &s_jout_cap);
    }
    if (!s_jin || !s_jout || s_jin_cap < need) {
        ui_snapshot_free(snap);
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no memory");
        return ESP_FAIL;
    }
    const uint8_t *px = ((lv_draw_buf_t *)snap)->data;
    for (int y = 0; y < h; y++) {
        memcpy(s_jin + (size_t)y * w * 2, px + (size_t)y * stride, (size_t)w * 2);
    }
    ui_snapshot_free(snap);
    jpeg_encode_cfg_t cfg = {
        .height = (uint32_t)h,
        .width = (uint32_t)w,
        .src_type = JPEG_ENCODE_IN_FORMAT_RGB565,
        .sub_sample = JPEG_DOWN_SAMPLING_YUV420,
        .image_quality = (uint32_t)quality,
    };
    uint32_t out = 0;
    const esp_err_t err = jpeg_encoder_process(s_jenc, &cfg, s_jin, (uint32_t)need, s_jout, (uint32_t)s_jout_cap, &out);
    if (err != ESP_OK || !out) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "JPEG encode failed");
        return ESP_FAIL;
    }
    httpd_resp_set_type(req, "image/jpeg");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, (const char *)s_jout, (ssize_t)out);
}

/* screen as a 16-bit BMP (RGB565 bit fields), sent in rows */
static esp_err_t h_screen(httpd_req_t *req)
{
    s_requests++;
    char q[32];
    query(req, q, sizeof(q));
    long top = 0;
    query_get_int(q, "top", &top); /* 1: the top layer (pages, full-screen TV) instead of the tabs */
    int w = 0, h = 0, stride = 0;
    void *snap = ui_snapshot(top != 0, 2000, &w, &h, &stride);
    if (!snap) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no snapshot");
        return ESP_FAIL;
    }
    const uint32_t row = (uint32_t)w * 2, img = row * (uint32_t)h, off = 14 + 40 + 12;
    uint8_t hd[66];
    memset(hd, 0, sizeof(hd));
    hd[0] = 'B';
    hd[1] = 'M';
    const uint32_t fsz = off + img;
#define PUT32(p, v) do { (p)[0] = (uint8_t)(v); (p)[1] = (uint8_t)((v) >> 8); (p)[2] = (uint8_t)((v) >> 16); (p)[3] = (uint8_t)((v) >> 24); } while (0)
    PUT32(hd + 2, fsz);
    PUT32(hd + 10, off);
    PUT32(hd + 14, 40);
    PUT32(hd + 18, (uint32_t)w);
    PUT32(hd + 22, (uint32_t)(-h)); /* top-down */
    hd[26] = 1;
    hd[28] = 16;
    PUT32(hd + 30, 3); /* BI_BITFIELDS */
    PUT32(hd + 34, img);
    PUT32(hd + 54, 0xF800);
    PUT32(hd + 58, 0x07E0);
    PUT32(hd + 62, 0x001F);
#undef PUT32
    httpd_resp_set_type(req, "image/bmp");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    esp_err_t err = httpd_resp_send_chunk(req, (const char *)hd, sizeof(hd));
    const uint8_t *px = ((lv_draw_buf_t *)snap)->data;
    /* 16 rows per chunk */
    for (int y = 0; y < h && err == ESP_OK; y += 16) {
        const int n = (h - y) < 16 ? (h - y) : 16;
        if ((uint32_t)stride == row) {
            err = httpd_resp_send_chunk(req, (const char *)px + (size_t)y * stride, (ssize_t)(row * n));
        } else {
            for (int k = 0; k < n && err == ESP_OK; k++) {
                err = httpd_resp_send_chunk(req, (const char *)px + (size_t)(y + k) * stride, (ssize_t)row);
            }
        }
    }
    ui_snapshot_free(snap);
    if (err == ESP_OK) {
        err = httpd_resp_send_chunk(req, NULL, 0);
    }
    return err;
}

/* ------------------------------------------------------------------ commands */

/* play a URL (internet radio): /api/playurl?url=...&title=... - runs in the HTTP task (no NVS) */
static esp_err_t h_playurl(httpd_req_t *req)
{
    s_requests++;
    static EXT_RAM_BSS_ATTR char q[1200], url[1024], title[96]; /* HTTP task only */
    query(req, q, sizeof(q));
    httpd_resp_set_type(req, "application/json");
    if (!query_get(q, "url", url, sizeof(url)) || strncmp(url, "http", 4) != 0) {
        return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"url\"}");
    }
    const bool have_title = query_get(q, "title", title, sizeof(title)) && title[0];
    const bool ok = dlna_play_url(url, have_title ? title : NULL);
    return httpd_resp_sendstr(req, ok ? "{\"ok\":true}" : "{\"ok\":false,\"error\":\"DLNA off\"}");
}

static esp_err_t h_cmd(httpd_req_t *req)
{
    s_requests++;
    char q[160];
    query(req, q, sizeof(q));
    web_cmd_t c;
    memset(&c, 0, sizeof(c));
    if (!query_get(q, "op", c.op, sizeof(c.op)) || !c.op[0]) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "op missing");
        return ESP_FAIL;
    }
    c.has_a = query_get_int(q, "a", &c.a);
    c.has_b = query_get_int(q, "b", &c.b);
    query_get(q, "s", c.s, sizeof(c.s));
    const bool ok = s_cmdq && xQueueSend(s_cmdq, &c, 0) == pdTRUE;
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, ok ? "{\"ok\":true}" : "{\"ok\":false,\"error\":\"busy\"}");
}

static bool app_from(const char *s, radio_app_t *out)
{
    static const char *k[] = {"listen", "adsb", "ais", "ism", "dab", "atv"};
    for (int i = 0; i < 6; i++) {
        if (!strcasecmp(s, k[i])) {
            *out = (radio_app_t)i;
            return true;
        }
    }
    return false;
}

static void eq_change(const web_cmd_t *c)
{
    aeq_settings_t eq;
    audio_out_eq_get(&eq);
    if (!strcmp(c->op, "eq") && c->has_a) {
        eq.enabled = c->a != 0;
    } else if (!strcmp(c->op, "eqpreset") && c->has_a && c->a >= 0 && c->a < aeq_preset_count) {
        memcpy(eq.gain_db, aeq_presets[c->a].gain_db, sizeof(eq.gain_db));
        eq.preset = (int8_t)c->a;
        eq.enabled = true;
    } else if (!strcmp(c->op, "eqband") && c->has_a && c->has_b && c->a >= 0 && c->a < AEQ_BANDS) {
        float g = c->b / 10.0f;
        g = g < -AEQ_GAIN_MAX ? -AEQ_GAIN_MAX : g > AEQ_GAIN_MAX ? AEQ_GAIN_MAX : g;
        eq.gain_db[c->a] = g;
        eq.preset = -1;
    } else if (!strcmp(c->op, "eqlimiter") && c->has_a) {
        eq.limiter = c->a != 0;
    } else {
        return;
    }
    audio_out_eq_set(&eq, true);
}

static void run(const web_cmd_t *c)
{
    const char *op = c->op;
    ESP_LOGI(TAG, "cmd %s a=%ld b=%ld s=%s", op, c->a, c->b, c->s);
    /* radio commands end a network stream: the user wants the radio */
    static const char *const radio_ops[] = {"tune", "nudge", "step", "mode", "app", "dabch", "dabscan", "dabplay",
                                            "favplay", "favnext"};
    for (size_t i = 0; i < sizeof(radio_ops) / sizeof(radio_ops[0]); i++) {
        if (!strcmp(op, radio_ops[i])) {
            net_audio_status_t ns;
            net_audio_get_status(&ns);
            if (ns.src != NET_SRC_NONE) {
                net_audio_stop_user();
            }
            break;
        }
    }
    if (!strcmp(op, "tune") && c->has_a && c->a > 0 && c->a < 2000000000L) {
        radio_snapshot_t st;
        radio_get_snapshot(&st);
        if (st.app != RADIO_APP_LISTEN) {
            radio_set_app(RADIO_APP_LISTEN);
        }
        radio_set_vfo((uint32_t)c->a);
    } else if (!strcmp(op, "nudge") && c->has_a) {
        radio_nudge_vfo((int32_t)c->a);
    } else if (!strcmp(op, "step") && c->has_a) {
        radio_step(c->a < 0 ? -1 : 1);
    } else if (!strcmp(op, "setstep") && c->has_a && c->a > 0) {
        radio_set_step((uint32_t)c->a);
    } else if (!strcmp(op, "mode")) {
        for (int i = 0; i < DEMOD_COUNT; i++) {
            if (!strcasecmp(c->s, demod_mode_name((demod_mode_t)i))) {
                radio_set_mode((demod_mode_t)i);
            }
        }
    } else if (!strcmp(op, "gain")) {
        radio_snapshot_t st;
        radio_get_snapshot(&st);
        if (!strcasecmp(c->s, "auto")) {
            radio_set_gain(true, st.gain_tenth_db);
        } else if (c->has_a) {
            radio_set_gain(false, (int)c->a);
        }
    } else if (!strcmp(op, "sql")) {
        radio_set_squelch(!strcasecmp(c->s, "off") || !c->has_a ? RADIO_SQUELCH_OFF : (int)c->a);
    } else if (!strcmp(op, "vol") && c->has_a) {
        audio_out_set_volume((int)c->a);
    } else if (!strcmp(op, "mute") && c->has_a) {
        audio_out_set_mute(c->a != 0);
    } else if (!strcmp(op, "app")) {
        radio_app_t a;
        if (app_from(c->s, &a)) {
            radio_set_app(a);
            static const char *tab[] = {"radio", "aircraft", "ships", "433", "dab", "tv"};
            ui_show_tab(tab[a]);
        }
    } else if (!strcmp(op, "dabch") && c->has_a && c->a >= 0 && c->a < DAB_NUM_CHANNELS) {
        radio_dab_set_channel((int)c->a);
    } else if (!strcmp(op, "dabscan")) {
        radio_snapshot_t st;
        radio_get_snapshot(&st);
        if (st.app != RADIO_APP_DAB || st.status != RADIO_STREAMING) {
            /* the scan needs the DAB+ receiver running: start it, scan once it streams */
            radio_set_app(RADIO_APP_DAB);
            ui_show_tab("dab");
            s_scan_after = esp_timer_get_time() + 4000000;
        } else {
            radio_dab_scan();
        }
    } else if (!strcmp(op, "dabplay") && c->has_a) {
        radio_dab_play((uint32_t)c->a);
    } else if (!strcmp(op, "out") && c->has_a && (c->a & AUDIO_OUT_ALL)) {
        audio_out_set_outputs((uint8_t)(c->a & AUDIO_OUT_ALL));
    } else if (!strncmp(op, "eq", 2)) {
        eq_change(c);
    } else if (!strcmp(op, "bri") && c->has_a) {
        radio_set_brightness((int)c->a);
    } else if (!strcmp(op, "theme") && c->has_a && c->a >= 0 && c->a < UI_THEME_COUNT) {
        ui_theme_set((int)c->a);
    } else if (!strcmp(op, "mono") && c->has_a) {
        radio_set_mono(c->a != 0);
    } else if (!strcmp(op, "bias") && c->has_a) {
        radio_set_bias_tee(c->a != 0);
    } else if (!strcmp(op, "ppm") && c->has_a && c->a > -200 && c->a < 200) {
        radio_set_ppm((int)c->a);
    } else if (!strcmp(op, "deemph") && c->has_a && (c->a == 50 || c->a == 75)) {
        radio_set_deemph((int)c->a);
    } else if (!strcmp(op, "tab")) {
        ui_show_tab(c->s);
    } else if (!strcmp(op, "bt") && c->has_a) {
        bt_manager_set_enabled(c->a != 0);
    } else if (!strcmp(op, "btreconnect")) {
        bt_manager_reconnect_now();
    } else if (!strcmp(op, "btscan")) {
        bt_manager_scan();
    } else if (!strcmp(op, "btconnect") && c->has_a) {
        bt_manager_connect((int)c->a, true);
    } else if (!strcmp(op, "btdisc")) {
        bt_manager_disconnect();
    } else if (!strcmp(op, "btmode") && c->has_a && c->a >= 0 && c->a < BT_MODE_COUNT) {
        bt_manager_set_mode((bt_mode_t)c->a, true);
    } else if (!strcmp(op, "btvol") && c->has_a) {
        bt_manager_set_volume((int)c->a);
    } else if (!strcmp(op, "netstop")) {
        net_audio_stop_user();
    } else if (!strcmp(op, "mediapp")) {
        media_play_pause();
    } else if (!strcmp(op, "medianext")) {
        media_next();
    } else if (!strcmp(op, "mediaprev")) {
        media_prev();
    } else if (!strcmp(op, "mediastop")) {
        media_stop();
    } else if (!strcmp(op, "mediaseek") && c->has_a && c->a > -3600 && c->a < 3600) {
        media_seek_rel((int)c->a);
    } else if (!strcmp(op, "cdplay")) {
        if (c->has_a && c->a > 0) {
            cd_player_cmd(CD_CMD_TRACK, (int)c->a);
        } else {
            cd_player_cmd(CD_CMD_PLAY, 0);
        }
    } else if (!strcmp(op, "cdeject")) {
        cd_player_cmd(CD_CMD_EJECT, 0);
    } else if (!strcmp(op, "webradio") && c->has_a) {
        media_webradio_play((int)c->a);
    } else if (!strcmp(op, "airplay") && c->has_a) {
        raop_set_enabled(c->a != 0);
    } else if (!strcmp(op, "dlna") && c->has_a) {
        dlna_set_enabled(c->a != 0);
    } else if (!strcmp(op, "favadd")) {
        fav_add_current(c->has_a ? (int)c->a : 0);
    } else if (!strcmp(op, "favplay") && c->has_a) {
        fav_play((int)c->a);
    } else if (!strcmp(op, "favnext") && c->has_a) {
        fav_step(c->a < 0 ? -1 : 1);
    } else if (!strcmp(op, "favdel") && c->has_a) {
        fav_delete((int)c->a);
    } else if (!strcmp(op, "favmove") && c->has_a && c->has_b) {
        fav_move_entry((int)c->a, c->b < 0 ? -1 : 1);
    } else if (!strcmp(op, "favren") && c->has_a) {
        fav_rename_entry((int)c->a, c->s);
    } else if (!strcmp(op, "favsetlist") && c->has_a && c->has_b) {
        fav_set_list((int)c->a, (int)c->b);
    } else if (!strcmp(op, "favlist")) {
        fav_list_create(c->s);
    } else if (!strcmp(op, "favlistdel") && c->has_a) {
        fav_list_remove((int)c->a);
    } else if (!strcmp(op, "favlistren") && c->has_a) {
        fav_list_set_name((int)c->a, c->s);
    } else if (!strcmp(op, "songsave")) {
        fav_save_song();
    } else if (!strcmp(op, "songdel") && c->has_a) {
        fav_song_remove((int)c->a);
    } else if (!strcmp(op, "songclear")) {
        fav_songs_clear();
    } else {
        ESP_LOGW(TAG, "unknown command %s", op);
    }
}

void web_server_drain(void)
{
    if (!s_cmdq) {
        return;
    }
    if (s_scan_after && esp_timer_get_time() > s_scan_after) {
        radio_snapshot_t st;
        radio_get_snapshot(&st);
        if (st.app == RADIO_APP_DAB && st.status == RADIO_STREAMING) {
            s_scan_after = 0;
            radio_dab_scan();
        } else if (esp_timer_get_time() > s_scan_after + 15000000) {
            s_scan_after = 0; /* the receiver did not start */
        }
    }
    web_cmd_t c;
    for (int i = 0; i < CMD_QUEUE && xQueueReceive(s_cmdq, &c, 0) == pdTRUE; i++) {
        run(&c);
    }
}

/* ------------------------------------------------------------------ start */

static void mdns_up(void)
{
    if (s_mdns_up) {
        return;
    }
    if (mdns_init() != ESP_OK) {
        ESP_LOGW(TAG, "mDNS init failed");
        return;
    }
    mdns_hostname_set(HOSTNAME);
    mdns_instance_name_set("SDR7B radio");
    mdns_service_add("SDR7B remote control", "_http", "_tcp", 80, NULL, 0);
    s_mdns_up = true;
}

static esp_err_t start_server(void)
{
    if (s_srv) {
        return ESP_OK;
    }
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.task_caps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;
    cfg.stack_size = 12288;
    cfg.core_id = 0;
    cfg.task_priority = 4;
    cfg.max_uri_handlers = 40; /* + the DLNA renderer's (dlna.c) */
    cfg.max_open_sockets = 6;
    cfg.lru_purge_enable = true;
    cfg.recv_wait_timeout = 5;
    cfg.send_wait_timeout = 5;
    esp_err_t err = httpd_start(&s_srv, &cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "HTTP server did not start: %s", esp_err_to_name(err));
        s_srv = NULL;
        return err;
    }
    static const httpd_uri_t uris[] = {
        {.uri = "/", .method = HTTP_GET, .handler = h_index},
        {.uri = "/index.html", .method = HTTP_GET, .handler = h_index},
        {.uri = "/api/status", .method = HTTP_GET, .handler = h_status},
        {.uri = "/api/spectrum", .method = HTTP_GET, .handler = h_spectrum},
        {.uri = "/api/dab", .method = HTTP_GET, .handler = h_dab},
        {.uri = "/api/log", .method = HTTP_GET, .handler = h_log},
        {.uri = "/api/eq", .method = HTTP_GET, .handler = h_eq},
        {.uri = "/api/favs", .method = HTTP_GET, .handler = h_favs},
        {.uri = "/api/art", .method = HTTP_GET, .handler = h_art},
        {.uri = "/api/adsb", .method = HTTP_GET, .handler = h_adsb},
        {.uri = "/api/ais", .method = HTTP_GET, .handler = h_ais},
        {.uri = "/api/bt", .method = HTTP_GET, .handler = h_bt},
        {.uri = "/api/touch", .method = HTTP_POST, .handler = h_touch},
        {.uri = "/api/screen.jpg", .method = HTTP_GET, .handler = h_screen_jpg},
        {.uri = "/api/playurl", .method = HTTP_POST, .handler = h_playurl},
        {.uri = "/api/screen.bmp", .method = HTTP_GET, .handler = h_screen},
        {.uri = "/api/cmd", .method = HTTP_GET, .handler = h_cmd},
        {.uri = "/api/cmd", .method = HTTP_POST, .handler = h_cmd},
    };
    for (size_t i = 0; i < sizeof(uris) / sizeof(uris[0]); i++) {
        httpd_register_uri_handler(s_srv, &uris[i]);
    }
    ESP_LOGI(TAG, "HTTP server on port 80 (internal heap %u KB free)",
             (unsigned)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024));
    return ESP_OK;
}

/* Wi-Fi manager task */
static void on_ip(bool up, const char *ip)
{
    if (!up) {
        return; /* the server listens on any address and survives an address change */
    }
    if (start_server() == ESP_OK) {
        msglog_add(MSG_SYS, "Web remote control: http://%s/ or http://%s.local/", ip, HOSTNAME);
    }
    mdns_up();
}

void web_server_init(void)
{
    if (s_cmdq) {
        return;
    }
    s_cmdq = xQueueCreateWithCaps(CMD_QUEUE, sizeof(web_cmd_t), MALLOC_CAP_SPIRAM);
    s_json = heap_caps_malloc(JSON_CAP, MALLOC_CAP_SPIRAM);
    s_rs = heap_caps_calloc(1, sizeof(*s_rs), MALLOC_CAP_SPIRAM);
    s_ds = heap_caps_calloc(1, sizeof(*s_ds), MALLOC_CAP_SPIRAM);
    s_ens = heap_caps_calloc(1, sizeof(*s_ens), MALLOC_CAP_SPIRAM);
    s_drx = heap_caps_calloc(1, sizeof(*s_drx), MALLOC_CAP_SPIRAM);
    s_dau = heap_caps_calloc(1, sizeof(*s_dau), MALLOC_CAP_SPIRAM);
    s_bts = heap_caps_calloc(1, sizeof(*s_bts), MALLOC_CAP_SPIRAM);
    s_wfs = heap_caps_calloc(1, sizeof(*s_wfs), MALLOC_CAP_SPIRAM);
    s_spec = heap_caps_calloc(DSP_FFT_SIZE, sizeof(float), MALLOC_CAP_SPIRAM);
    s_msgs = heap_caps_calloc(MSG_MAX, sizeof(msg_entry_t), MALLOC_CAP_SPIRAM);
    s_fs = heap_caps_calloc(1, sizeof(*s_fs), MALLOC_CAP_SPIRAM);
    s_fg = heap_caps_calloc(1, sizeof(*s_fg), MALLOC_CAP_SPIRAM);
    if (!s_cmdq || !s_json || !s_rs || !s_ds || !s_ens || !s_drx || !s_dau || !s_bts || !s_wfs || !s_spec ||
        !s_msgs || !s_fs || !s_fg) {
        ESP_LOGE(TAG, "out of memory - no web remote control");
        return;
    }
    for (int i = 0; i < DSP_FFT_SIZE; i++) {
        s_spec[i] = -200.0f;
    }
    /* the hardware JPEG encoder for the live screen: needs a little internal DMA memory, there now (boot) */
    jpeg_encode_engine_cfg_t ec = {.intr_priority = 0, .timeout_ms = 500};
    if (jpeg_new_encoder_engine(&ec, &s_jenc) != ESP_OK) {
        s_jenc = NULL;
        ESP_LOGW(TAG, "no JPEG encoder - the live screen uses BMP");
    }
    wifi_manager_on_ip(on_ip);
}

httpd_handle_t web_server_httpd(void)
{
    return s_srv;
}

bool web_server_running(void)
{
    return s_srv != NULL;
}

unsigned web_server_requests(void)
{
    return s_requests;
}
