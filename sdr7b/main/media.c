/* MEDIA tab back end and the media / cd / audio console commands - see media.h. */
#include "media.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "esp_attr.h"
#include "esp_heap_caps.h"

#include "audio_out.h"
#include "cd_meta.h"
#include "cd_player.h"
#include "dlna.h"
#include "media_file.h"
#include "media_tags.h"
#include "media_usb.h"
#include "raop.h"
#include "sdcard.h"
#include "wifi_manager.h"

#define WR_FILE "/sdcard/sdr7b/webradio.m3u"

/* web radio list (PSRAM); s_wr_idx = the station started from here last (-1 = none / something else) */
static EXT_RAM_BSS_ATTR media_station_t s_wr[MEDIA_WR_MAX];
static int s_wr_n = -1, s_wr_idx = -1;
/* a stream started from elsewhere (the radio map): its name, and how next / previous step (NULL = they do nothing) */
static char s_ext_name[64];
static bool s_ext;
static void (*s_ext_step)(int dir);
static bool s_wr_card;

const char *media_src_name(media_src_t s)
{
    static const char *const n[MS_COUNT] = {"Audio CD", "USB",      "SD card", "AirPlay", "Bluetooth in", "Web radio",
                                            "DLNA",     "SMB",      "Podcasts", "Library", "Video",        "Photos"};
    return (unsigned)s < MS_COUNT ? n[s] : "?";
}

const char *media_src_state_name(media_src_state_t s)
{
    static const char *const n[MSS_COUNT] = {"Not available", "Off",       "Not connected", "Connected", "Ready",
                                             "Buffering",     "Playing",   "Paused",        "Error"};
    return (unsigned)s < MSS_COUNT ? n[s] : "?";
}

static void set(media_src_info_t *o, media_src_state_t st, const char *fmt, ...) __attribute__((format(printf, 3, 4)));
static void set(media_src_info_t *o, media_src_state_t st, const char *fmt, ...)
{
    o->state = st;
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(o->detail, sizeof(o->detail), fmt, ap);
    va_end(ap);
}

static bool file_on(const media_file_status_t *f, const char *root)
{
    return f->index >= 0 && !strncmp(f->path, root, strlen(root)) &&
           (f->state == MF_ST_PLAYING || f->state == MF_ST_PAUSED);
}

/* the status copies are large for the console's internal stack: taken from PSRAM */
typedef struct {
    net_audio_status_t na;
    media_file_status_t mf;
    cd_status_t cd;
    media_usb_status_t us;
    raop_status_t ra;
    dlna_status_t dl;
} scratch_t;

void media_get_sources(media_src_info_t out[MS_COUNT])
{
    memset(out, 0, sizeof(media_src_info_t) * MS_COUNT);
    scratch_t *x = heap_caps_malloc(sizeof(scratch_t), MALLOC_CAP_SPIRAM);
    if (!x) {
        return;
    }
    net_audio_get_status(&x->na);
    media_file_get_status(&x->mf);

    /* Audio CD */
    cd_player_get_status(&x->cd);
    switch (x->cd.state) {
    case CD_ST_NO_DRIVE:
        set(&out[MS_CD], MSS_NOT_CONNECTED, "No drive");
        break;
    case CD_ST_DRIVE_ERROR:
        set(&out[MS_CD], MSS_ERROR, "%s", x->cd.message[0] ? x->cd.message : "Drive does not answer");
        break;
    case CD_ST_NO_DISC:
        set(&out[MS_CD], MSS_CONNECTED, "No disc");
        break;
    case CD_ST_TRAY_OPEN:
        set(&out[MS_CD], MSS_CONNECTED, "Tray open");
        break;
    case CD_ST_LOADING:
        set(&out[MS_CD], MSS_BUFFERING, "Reading the disc");
        break;
    case CD_ST_NO_AUDIO:
        set(&out[MS_CD], file_on(&x->mf, "/cd/") ? MSS_PLAYING : MSS_READY, "Data disc (files)");
        break;
    case CD_ST_STOPPED:
        set(&out[MS_CD], MSS_READY, "%d tracks, %u:%02u", x->cd.tracks, (unsigned)(x->cd.disc_s / 60),
            (unsigned)(x->cd.disc_s % 60));
        break;
    case CD_ST_PLAYING:
        set(&out[MS_CD], x->na.src == NET_SRC_CD && !x->na.playing ? MSS_BUFFERING : MSS_PLAYING, "Track %d of %d",
            x->cd.track, x->cd.tracks);
        break;
    case CD_ST_PAUSED:
        set(&out[MS_CD], MSS_PAUSED, "Track %d of %d", x->cd.track, x->cd.tracks);
        break;
    default:
        break;
    }

    /* USB stick */
    media_usb_get_status(&x->us);
    if (!x->us.driver) {
        set(&out[MS_USB], MSS_NOT_CONNECTED, "USB host not ready");
    } else if (!x->us.present) {
        set(&out[MS_USB], MSS_NOT_CONNECTED, "No USB stick");
    } else if (!x->us.mounted) {
        set(&out[MS_USB], MSS_ERROR, "%s", x->us.error[0] ? x->us.error : "Cannot read it");
    } else {
        set(&out[MS_USB], file_on(&x->mf, MEDIA_USB_MOUNT "/") ? (x->mf.state == MF_ST_PAUSED ? MSS_PAUSED : MSS_PLAYING)
                                                            : MSS_READY,
            "%s", x->us.name[0] ? x->us.name : "USB stick");
    }

    /* microSD */
    if (!sdcard_is_mounted()) {
        set(&out[MS_SD], MSS_NOT_CONNECTED, "No card (tap to check)");
    } else {
        set(&out[MS_SD], file_on(&x->mf, "/sdcard/") ? (x->mf.state == MF_ST_PAUSED ? MSS_PAUSED : MSS_PLAYING) : MSS_READY,
            "microSD card");
    }

    const bool net = wifi_manager_connected();

    /* AirPlay */
    raop_get_status(&x->ra);
    if (!x->ra.enabled) {
        set(&out[MS_AIRPLAY], MSS_OFF, "Off in Settings");
    } else if (!x->ra.running) {
        set(&out[MS_AIRPLAY], MSS_NOT_CONNECTED, "Needs Wi-Fi");
    } else if (x->na.src == NET_SRC_AIRPLAY) {
        set(&out[MS_AIRPLAY], x->na.paused ? MSS_PAUSED : x->na.playing ? MSS_PLAYING : MSS_BUFFERING, "%s",
            x->na.client[0] ? x->na.client : "Sender");
    } else if (x->ra.session) {
        set(&out[MS_AIRPLAY], MSS_CONNECTED, "%s", x->ra.client[0] ? x->ra.client : "Sender");
    } else {
        set(&out[MS_AIRPLAY], MSS_READY, "As \"%s\"", x->ra.name);
    }

    set(&out[MS_BT_IN], MSS_NOT_AVAILABLE, "C6 firmware sends only");

    /* web radio and DLNA share the network player */
    dlna_get_status(&x->dl);
    const bool dl_on = x->na.src == NET_SRC_DLNA;
    const bool is_radio = dl_on && !strcmp(x->na.client, "this device") && (s_wr_idx >= 0 || s_ext);
    if (!net) {
        set(&out[MS_WEBRADIO], MSS_NOT_CONNECTED, "Needs Wi-Fi");
    } else if (is_radio) {
        set(&out[MS_WEBRADIO], x->na.playing ? MSS_PLAYING : MSS_BUFFERING, "%s",
            s_ext ? s_ext_name : s_wr[s_wr_idx].name);
    } else {
        set(&out[MS_WEBRADIO], MSS_READY, "%d stations", media_webradio_count());
    }
    if (!x->dl.enabled) {
        set(&out[MS_DLNA], MSS_OFF, "Off in Settings");
    } else if (!x->dl.running) {
        set(&out[MS_DLNA], MSS_NOT_CONNECTED, "Needs Wi-Fi");
    } else if (dl_on && !is_radio) {
        set(&out[MS_DLNA], x->na.paused ? MSS_PAUSED : x->na.playing ? MSS_PLAYING : MSS_BUFFERING, "%s",
            x->na.client[0] ? x->na.client : "Control point");
    } else if (x->dl.error[0] && !strcmp(x->dl.state, "STOPPED")) {
        set(&out[MS_DLNA], MSS_ERROR, "%s", x->dl.error);
    } else {
        set(&out[MS_DLNA], MSS_READY, "As \"SDR7B\"");
    }

    set(&out[MS_SMB], MSS_NOT_AVAILABLE, "Not in this firmware");
    set(&out[MS_PODCAST], MSS_NOT_AVAILABLE, "Not in this firmware");
    set(&out[MS_LIBRARY], MSS_NOT_AVAILABLE, "Browse folders instead");
    set(&out[MS_VIDEO], MSS_NOT_AVAILABLE, "Not in this firmware");
    set(&out[MS_PHOTOS], MSS_NOT_AVAILABLE, "Not in this firmware");
    heap_caps_free(x);
}


/* ------------------------------------------------------------------ transport */

net_src_t media_active(void)
{
    net_audio_status_t na;
    net_audio_get_status(&na);
    return na.src;
}

static bool radio_station_playing(void)
{
    net_audio_status_t na;
    net_audio_get_status(&na);
    return na.src == NET_SRC_DLNA && !strcmp(na.client, "this device") && (s_wr_idx >= 0 || s_ext);
}

bool media_webradio_playing(void)
{
    return radio_station_playing();
}

bool media_stream_play(const char *url, const char *name, void (*step)(int dir))
{
    if (!url || !wifi_manager_connected() || !dlna_play_url(url, name)) {
        return false;
    }
    snprintf(s_ext_name, sizeof(s_ext_name), "%s", name ? name : "");
    s_ext = true;
    s_ext_step = step;
    s_wr_idx = -1;
    return true;
}

void media_play_pause(void)
{
    net_audio_status_t na;
    net_audio_get_status(&na);
    switch (na.src) {
    case NET_SRC_CD:
        cd_player_cmd(CD_CMD_PLAY_PAUSE, 0);
        break;
    case NET_SRC_FILE:
        media_file_cmd(MF_CMD_PLAY_PAUSE, 0);
        break;
    case NET_SRC_DLNA:
        if (radio_station_playing()) {
            dlna_stop(); /* a live stream: stop rather than hold the connection */
        } else {
            net_audio_pause(NET_SRC_DLNA, !na.paused);
        }
        break;
    case NET_SRC_NONE: {
        /* nothing holds the output: the music queue if there is one, else the CD */
        media_file_status_t mf;
        media_file_get_status(&mf);
        cd_status_t cd;
        cd_player_get_status(&cd);
        if (mf.count > 0) {
            media_file_cmd(MF_CMD_PLAY, 0);
        } else if (cd.state == CD_ST_STOPPED) {
            cd_player_cmd(CD_CMD_PLAY, 0);
        }
        break;
    }
    default:
        break; /* AirPlay: the sender decides */
    }
}

void media_next(void)
{
    switch (media_active()) {
    case NET_SRC_CD:
        cd_player_cmd(CD_CMD_NEXT, 0);
        break;
    case NET_SRC_FILE:
        media_file_cmd(MF_CMD_NEXT, 0);
        break;
    case NET_SRC_DLNA:
        if (radio_station_playing() && s_ext) {
            if (s_ext_step) {
                s_ext_step(1);
            }
        } else if (radio_station_playing() && media_webradio_count() > 0) {
            media_webradio_play((s_wr_idx + 1) % media_webradio_count());
        }
        break;
    default:
        break;
    }
}

void media_prev(void)
{
    switch (media_active()) {
    case NET_SRC_CD:
        cd_player_cmd(CD_CMD_PREV, 0);
        break;
    case NET_SRC_FILE:
        media_file_cmd(MF_CMD_PREV, 0);
        break;
    case NET_SRC_DLNA:
        if (radio_station_playing() && s_ext) {
            if (s_ext_step) {
                s_ext_step(-1);
            }
        } else if (radio_station_playing() && media_webradio_count() > 0) {
            const int n = media_webradio_count();
            media_webradio_play((s_wr_idx + n - 1) % n);
        }
        break;
    default:
        break;
    }
}

void media_stop(void)
{
    switch (media_active()) {
    case NET_SRC_CD:
        cd_player_cmd(CD_CMD_STOP, 0);
        break;
    case NET_SRC_FILE:
        media_file_cmd(MF_CMD_STOP, 0);
        break;
    case NET_SRC_DLNA:
        dlna_stop();
        break;
    case NET_SRC_AIRPLAY:
        net_audio_stop_user();
        break;
    default:
        break;
    }
}

void media_seek_rel(int seconds)
{
    switch (media_active()) {
    case NET_SRC_CD:
        cd_player_cmd(CD_CMD_SEEK_REL, seconds);
        break;
    case NET_SRC_FILE:
        media_file_cmd(MF_CMD_SEEK_REL, seconds);
        break;
    default:
        break;
    }
}

void media_release_if_idle(void)
{
    cd_player_release_if_idle();
    media_file_release_if_idle();
}

/* ------------------------------------------------------------------ web radio */

/* examples until there is a list on the card (public streams; availability is up to their operators) */
static const media_station_t k_builtin[] = {
    {"Radio Paradise", "http://stream.radioparadise.com/mp3-128"},
    {"SomaFM Groove Salad", "http://ice1.somafm.com/groovesalad-128-mp3"},
    {"SomaFM Secret Agent", "http://ice1.somafm.com/secretagent-128-mp3"},
    {"SomaFM Drone Zone", "http://ice1.somafm.com/dronezone-128-mp3"},
};
#define K_BUILTIN_N ((int)(sizeof(k_builtin) / sizeof(k_builtin[0])))

int media_webradio_load(void)
{
    int n = 0;
    bool card = false;
    if (sdcard_mount()) {
        FILE *f = fopen(WR_FILE, "rb");
        if (f) {
            char line[256], name[48] = "";
            while (n < MEDIA_WR_MAX && fgets(line, sizeof(line), f)) {
                size_t k = strlen(line);
                while (k && (line[k - 1] == '\n' || line[k - 1] == '\r' || line[k - 1] == ' ')) {
                    line[--k] = 0;
                }
                const char *l = line;
                if (!memcmp(l, "\xEF\xBB\xBF", 3)) {
                    l += 3;
                }
                if (!strncasecmp(l, "#EXTINF:", 8)) {
                    const char *c = strchr(l, ',');
                    media_text_8bit((const uint8_t *)(c ? c + 1 : ""), c ? strlen(c + 1) : 0, name, sizeof(name));
                } else if (!strncasecmp(l, "http://", 7) || !strncasecmp(l, "https://", 8)) {
                    if (strlen(l) < sizeof(s_wr[0].url)) {
                        snprintf(s_wr[n].url, sizeof(s_wr[n].url), "%s", l);
                        snprintf(s_wr[n].name, sizeof(s_wr[n].name), "%s", name[0] ? name : l + (l[4] == 's' ? 8 : 7));
                        n++;
                    }
                    name[0] = 0;
                }
            }
            fclose(f);
            card = n > 0;
        }
    }
    if (!n) {
        for (int i = 0; i < K_BUILTIN_N; i++) {
            s_wr[i] = k_builtin[i];
        }
        n = K_BUILTIN_N;
    }
    s_wr_card = card;
    s_wr_n = n;
    return n;
}

int media_webradio_count(void)
{
    return s_wr_n < 0 ? media_webradio_load() : s_wr_n;
}

bool media_webradio_get(int i, media_station_t *out)
{
    if (i < 0 || i >= media_webradio_count()) {
        return false;
    }
    *out = s_wr[i];
    return true;
}

bool media_webradio_play(int i)
{
    if (i < 0 || i >= media_webradio_count() || !wifi_manager_connected()) {
        return false;
    }
    if (!dlna_play_url(s_wr[i].url, s_wr[i].name)) {
        return false;
    }
    s_wr_idx = i;
    s_ext = false;
    return true;
}

bool media_webradio_from_card(void)
{
    return s_wr_card;
}

/* ------------------------------------------------------------------ console */

static char *rest_of_line(void)
{
    char *r = strtok(NULL, "");
    while (r && (*r == ' ' || *r == '\t')) {
        r++;
    }
    return r && *r ? r : NULL;
}

static void print_sources(void)
{
    media_src_info_t s[MS_COUNT];
    media_get_sources(s);
    for (int i = 0; i < MS_COUNT; i++) {
        printf("  %-13s %-14s %s\n", media_src_name((media_src_t)i), media_src_state_name(s[i].state), s[i].detail);
    }
}

static void print_ls(const char *dir)
{
    media_dirent_t *e = heap_caps_malloc(sizeof(media_dirent_t) * 400, MALLOC_CAP_SPIRAM);
    if (!e) {
        printf("out of memory\n");
        return;
    }
    bool more = false;
    const int n = media_file_list_dir(dir, e, 400, &more);
    if (n < 0) {
        printf("cannot open %s\n", dir);
    }
    for (int i = 0; i < n; i++) {
        printf("  %s%s%s\n", e[i].name, e[i].dir ? "/" : "",
               e[i].kind == MF_KIND_UNSUPPORTED_AUDIO ? "  (not supported)" : "");
    }
    if (more) {
        printf("  ... (first 400 shown)\n");
    }
    heap_caps_free(e);
}

void console_media_cmd(char *arg)
{
    if (!arg || !strcasecmp(arg, "help")) {
        printf("media sources | status | stats | ls [dir] | play <file|folder|list.m3u> | resume |\n"
               "      pause | stop | next | prev | seek <s>|+s|-s | shuffle on|off | repeat off|all|one |\n"
               "      queue | goto <n> (queue entry) | radio [list|load|<n>] | release\n"
               "  paths: /sdcard/..., /usb/... (USB stick), /cd/... (data disc)\n");
        return;
    }
    if (!strcasecmp(arg, "sources")) {
        print_sources();
    } else if (!strcasecmp(arg, "status")) {
        media_file_print("status");
    } else if (!strcasecmp(arg, "stats")) {
        net_audio_status_t na;
        net_audio_get_status(&na);
        printf("output: %s", na.src == NET_SRC_NONE ? "radio\n" : net_src_name(na.src));
        if (na.src != NET_SRC_NONE) {
            printf(" from \"%s\", %u Hz -> 48000 Hz, %s%s, buffer %u ms (holds up to %u), underruns %u\n", na.client,
                   (unsigned)na.rate, na.playing ? "playing" : "waiting", na.paused ? ", paused" : "",
                   (unsigned)na.buffered_ms, (unsigned)na.capacity_ms, (unsigned)na.underruns);
            if (na.codec[0]) {
                printf("  material %s, %u bit, %u ch\n", na.codec, na.bits, na.channels);
            }
        }
        media_file_print("status");
    } else if (!strcasecmp(arg, "ls")) {
        const char *d = rest_of_line();
        if (!d) {
            if (sdcard_mount()) {
                printf("%s/\n", sdcard_root());
            }
            media_usb_status_t us;
            media_usb_get_status(&us);
            if (us.mounted) {
                printf("%s/  (%s)\n", MEDIA_USB_MOUNT, us.name);
            }
            if (us.cd_mounted) {
                printf("/cd/  (data disc)\n");
            }
            return;
        }
        if (!strncmp(d, "/sdcard", 7)) {
            sdcard_mount();
        }
        print_ls(d);
    } else if (!strcasecmp(arg, "play")) {
        const char *p = rest_of_line();
        if (p && !strncmp(p, "/sdcard", 7)) {
            sdcard_mount();
        }
        printf("%s\n", p && media_file_play(p, 0) ? "ok" : "usage: media play /sdcard/Music/Album");
    } else if (!strcasecmp(arg, "resume")) {
        printf("%s\n", media_file_resume() ? "ok" : "nothing saved");
    } else if (!strcasecmp(arg, "pause") || !strcasecmp(arg, "play-pause")) {
        media_play_pause();
        printf("ok\n");
    } else if (!strcasecmp(arg, "stop")) {
        media_stop();
        printf("ok\n");
    } else if (!strcasecmp(arg, "next")) {
        media_next();
        printf("ok\n");
    } else if (!strcasecmp(arg, "prev")) {
        media_prev();
        printf("ok\n");
    } else if (!strcasecmp(arg, "goto")) {
        const char *v = rest_of_line();
        const int n = v ? atoi(v) : 0;
        media_file_status_t st;
        media_file_get_status(&st);
        if (n >= 1 && n <= st.count) {
            media_file_cmd(MF_CMD_INDEX, n - 1);
            printf("ok\n");
        } else {
            printf("usage: media goto 1..%d\n", st.count);
        }
    } else if (!strcasecmp(arg, "seek")) {
        const char *v = rest_of_line();
        if (!v) {
            printf("usage: media seek 90 | +10 | -10\n");
            return;
        }
        if (*v == '+' || *v == '-') {
            media_seek_rel(atoi(v));
        } else if (media_active() == NET_SRC_CD) {
            cd_player_cmd(CD_CMD_SEEK, atoi(v));
        } else {
            media_file_cmd(MF_CMD_SEEK, atoi(v));
        }
        printf("ok\n");
    } else if (!strcasecmp(arg, "shuffle")) {
        const char *v = rest_of_line();
        media_file_set_shuffle(v && !strcasecmp(v, "on"));
        printf("ok\n");
    } else if (!strcasecmp(arg, "repeat")) {
        const char *v = rest_of_line();
        media_file_set_repeat(!v ? MF_REPEAT_OFF : !strcasecmp(v, "all") ? MF_REPEAT_ALL
                                                 : !strcasecmp(v, "one") ? MF_REPEAT_ONE : MF_REPEAT_OFF);
        printf("ok\n");
    } else if (!strcasecmp(arg, "queue")) {
        media_file_print("queue");
    } else if (!strcasecmp(arg, "radio")) {
        const char *v = rest_of_line();
        if (v && !strcasecmp(v, "load")) {
            media_webradio_load();
        } else if (v && *v >= '0' && *v <= '9') {
            printf("%s\n", media_webradio_play(atoi(v) - 1) ? "ok" : "no such station, or no Wi-Fi");
            return;
        }
        const int n = media_webradio_count();
        printf("web radio: %d stations %s\n", n,
               media_webradio_from_card() ? "from " WR_FILE : "(built-in examples; put your own in " WR_FILE ")");
        for (int i = 0; i < n; i++) {
            media_station_t st;
            if (media_webradio_get(i, &st)) {
                printf(" %c%2d  %-28s %s\n", i == s_wr_idx ? '>' : ' ', i + 1, st.name, st.url);
            }
        }
    } else if (!strcasecmp(arg, "release")) {
        media_release_if_idle();
        printf("ok\n");
    } else {
        printf("unknown - media help\n");
    }
}

void console_cd_cmd(char *arg)
{
    if (!arg || !strcasecmp(arg, "info") || !strcasecmp(arg, "stats")) {
        cd_player_print("info");
        return;
    }
    const char *v = rest_of_line();
    if (!strcasecmp(arg, "help")) {
        printf("cd info | toc | play [n] | pause | stop | next | prev | seek <s>|+s|-s | eject |\n"
               "   speed 0|1|2|4|8... (0 = drive maximum) | shuffle on|off | repeat off|all|one |\n"
               "   autoplay on|off | deemph off|auto|always | online on|off | lookup\n");
        return;
    }
    if (!strcasecmp(arg, "toc")) {
        cd_player_print("toc");
        return;
    } else if (!strcasecmp(arg, "play")) {
        if (v) {
            cd_player_cmd(CD_CMD_TRACK, atoi(v));
        } else {
            cd_player_cmd(CD_CMD_PLAY, 0);
        }
    } else if (!strcasecmp(arg, "pause")) {
        cd_player_cmd(CD_CMD_PLAY_PAUSE, 0);
    } else if (!strcasecmp(arg, "stop")) {
        cd_player_cmd(CD_CMD_STOP, 0);
    } else if (!strcasecmp(arg, "next")) {
        cd_player_cmd(CD_CMD_NEXT, 0);
    } else if (!strcasecmp(arg, "prev")) {
        cd_player_cmd(CD_CMD_PREV, 0);
    } else if (!strcasecmp(arg, "seek") && v) {
        cd_player_cmd(*v == '+' || *v == '-' ? CD_CMD_SEEK_REL : CD_CMD_SEEK, atoi(v));
    } else if (!strcasecmp(arg, "eject")) {
        cd_player_cmd(CD_CMD_EJECT, 0);
    } else if (!strcasecmp(arg, "speed") && v) {
        cd_player_set_speed(atoi(v));
    } else if (!strcasecmp(arg, "shuffle") && v) {
        cd_player_set_shuffle(!strcasecmp(v, "on"));
    } else if (!strcasecmp(arg, "repeat") && v) {
        cd_player_set_repeat(!strcasecmp(v, "all") ? CD_REPEAT_ALL : !strcasecmp(v, "one") ? CD_REPEAT_ONE
                                                                                         : CD_REPEAT_OFF);
    } else if (!strcasecmp(arg, "autoplay") && v) {
        cd_player_set_autoplay(!strcasecmp(v, "on"));
    } else if (!strcasecmp(arg, "deemph") && v) {
        cd_player_set_deemph(!strcasecmp(v, "off") ? 0 : !strcasecmp(v, "always") ? 2 : 1);
    } else if (!strcasecmp(arg, "online") && v) {
        cd_meta_set_online(!strcasecmp(v, "on"));
    } else if (!strcasecmp(arg, "lookup")) {
        cd_meta_refresh();
    } else if (!strcasecmp(arg, "rip")) {
        printf("ripping is not implemented in this firmware\n");
        return;
    } else {
        printf("unknown - cd help\n");
        return;
    }
    printf("ok\n");
}

void console_audio_cmd(char *arg)
{
    if (arg && !strcasecmp(arg, "help")) {
        printf("audio [source | samplerate | bitperfect]\n");
        return;
    }
    if (arg && !strcasecmp(arg, "bitperfect")) {
        printf("bit-perfect output: not available. Every source is resampled to 48 kHz (windowed-sinc) and passes\n"
               "the equaliser and the volume; the I2S outputs run at a fixed 48 kHz. 16-bit CD audio is therefore\n"
               "not delivered bit for bit to the DAC.\n");
        return;
    }
    net_audio_status_t na;
    net_audio_get_status(&na);
    const bool rate_only = arg && !strcasecmp(arg, "samplerate");
    if (na.src == NET_SRC_NONE) {
        printf("source: radio (RTL-SDR / DAB+ / TV demodulators), output 48000 Hz\n");
        return;
    }
    if (rate_only) {
        printf("stream %u Hz -> output 48000 Hz%s\n", (unsigned)na.rate, na.rate == 48000 ? " (no rate change)" : "");
        return;
    }
    printf("source: %s from \"%s\"%s%s\n", net_src_name(na.src), na.client, na.paused ? ", paused" : "",
           na.playing ? "" : ", waiting for data");
    printf("chain : %s%s%u Hz -> resampler -> 48000 Hz -> equaliser -> volume -> outputs (speaker / DAC / Bluetooth)\n",
           na.codec[0] ? na.codec : "", na.codec[0] ? " " : "", (unsigned)na.rate);
    if (na.bits) {
        printf("material: %u bit, %u channel%s\n", na.bits, na.channels, na.channels == 1 ? "" : "s");
    }
}
