/*
 * DLNA / UPnP MediaRenderer - see dlna.h.
 *
 * Tasks (core 0, PSRAM stacks, they never write flash):
 *  - "dlna_ssdp": answers M-SEARCH, announces the device (ssdp:alive) every 10 minutes and sends the GENA events.
 *  - "dlna_play": fetches the URL (esp_http_client, ICY titles), detects the format, decodes (minimp3, FAAD2,
 *    dr_flac, WAV / L16) and writes to net_audio (which paces the download).
 * SOAP control and SUBSCRIBE / UNSUBSCRIBE run in the web server's task.
 */
#include "esp_attr.h"
#include "dlna.h"

#include <math.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_crt_bundle.h"
#include "esp_heap_caps.h"
#include "esp_http_client.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "lwip/sockets.h"
#include "nvs.h"

#include "dr_flac.h"
#include "minimp3.h"
#include "neaacdec.h"

#include "dlna_util.h"
#include "msglog.h"
#include "net_audio.h"
#include "web_server.h"
#include "wifi_manager.h"

static const char *TAG = "dlna";

#define SSDP_PORT 1900
#define SSDP_GROUP "239.255.255.250"
#define ALIVE_PERIOD_S 600
#define URI_MAX 1024
#define META_MAX 6144
#define BODY_MAX 16384
#define MAX_SUBS 6
#define IBUF 32768
#define BUFFER_MS 1500
#define DEV_NAME "SDR7B"

typedef enum { TS_NO_MEDIA, TS_STOPPED, TS_PLAYING, TS_PAUSED, TS_TRANSITIONING } ts_t;
static const char *const k_ts_name[] = {"NO_MEDIA_PRESENT", "STOPPED", "PLAYING", "PAUSED_PLAYBACK", "TRANSITIONING"};

enum { SVC_AVT, SVC_RC, SVC_CM, SVC_COUNT };
static const char *const k_svc_type[SVC_COUNT] = {"urn:schemas-upnp-org:service:AVTransport:1",
                                                  "urn:schemas-upnp-org:service:RenderingControl:1",
                                                  "urn:schemas-upnp-org:service:ConnectionManager:1"};
static const char *const k_svc_name[SVC_COUNT] = {"AVTransport", "RenderingControl", "ConnectionManager"};

static const char k_sink[] =
    "http-get:*:audio/mpeg:*,http-get:*:audio/mp3:*,http-get:*:audio/aac:*,http-get:*:audio/x-aac:*,"
    "http-get:*:audio/aacp:*,http-get:*:audio/flac:*,http-get:*:audio/x-flac:*,http-get:*:audio/wav:*,"
    "http-get:*:audio/x-wav:*,http-get:*:audio/L16;rate=44100;channels=2:*,http-get:*:audio/L16;rate=48000;channels=2:*";

/* ------------------------------------------------------------------ state */

static SemaphoreHandle_t s_lock;
static volatile bool s_enabled = true, s_running, s_handlers;
static char s_uuid[48], s_ip[16];
static volatile ts_t s_ts = TS_NO_MEDIA;
static char *s_uri, *s_meta, *s_next_uri, *s_next_meta; /* PSRAM, under s_lock */
static EXT_RAM_BSS_ATTR dlna_meta_t s_m;
static volatile int s_volume = 100;
static volatile bool s_mute;
static volatile uint32_t s_dur_ms, s_pos_ms, s_bytes;
static char s_err[96], s_fmt[12], s_ctrl[48];
static volatile bool s_play_req, s_stop_req, s_pause_req, s_resume_req;
static volatile int64_t s_seek_ms = -1;
static volatile uint32_t s_uri_gen;
static TaskHandle_t s_player, s_ssdp_task;
static char *s_scpd[SVC_COUNT]; /* built at start (PSRAM) */
static char *s_body, *s_resp;   /* SOAP buffers (web server task) */
static char *s_evt;             /* event buffer (SSDP task) */

typedef struct {
    bool used, initial;
    int svc;
    char sid[48];
    char cb[192];
    uint32_t seq;
    int64_t expires_us;
} sub_t;
static EXT_RAM_BSS_ATTR sub_t s_subs[MAX_SUBS]; /* under s_lock */
static volatile uint32_t s_evt_dirty; /* bit per service */

static void set_state(ts_t t)
{
    if (s_ts != t) {
        s_ts = t;
        s_evt_dirty |= 1u << SVC_AVT;
    }
}

static float vol_db(int v)
{
    return v <= 0 ? -144.0f : 40.0f * log10f((float)v / 100.0f); /* (v/100)^2 */
}

/* ------------------------------------------------------------------ SCPD */

typedef struct {
    const char *name, *dir, *var;
} arg_t;
typedef struct {
    const char *name;
    const arg_t *args;
} act_t;
typedef struct {
    const char *name, *type;
    bool events;
    const char *allowed; /* "A|B" */
    const char *range;   /* "min max step" */
} var_t;

#define IN(n, v) {n, "in", v}
#define OUT(n, v) {n, "out", v}
#define END {NULL, NULL, NULL}
#define IID IN("InstanceID", "A_ARG_TYPE_InstanceID")

static const arg_t a_set_uri[] = {IID, IN("CurrentURI", "AVTransportURI"), IN("CurrentURIMetaData", "AVTransportURIMetaData"), END};
static const arg_t a_set_next[] = {IID, IN("NextURI", "NextAVTransportURI"), IN("NextURIMetaData", "NextAVTransportURIMetaData"), END};
static const arg_t a_media[] = {IID, OUT("NrTracks", "NumberOfTracks"), OUT("MediaDuration", "CurrentMediaDuration"),
                                OUT("CurrentURI", "AVTransportURI"), OUT("CurrentURIMetaData", "AVTransportURIMetaData"),
                                OUT("NextURI", "NextAVTransportURI"), OUT("NextURIMetaData", "NextAVTransportURIMetaData"),
                                OUT("PlayMedium", "PlaybackStorageMedium"), OUT("RecordMedium", "RecordStorageMedium"),
                                OUT("WriteStatus", "RecordMediumWriteStatus"), END};
static const arg_t a_tinfo[] = {IID, OUT("CurrentTransportState", "TransportState"),
                                OUT("CurrentTransportStatus", "TransportStatus"), OUT("CurrentSpeed", "TransportPlaySpeed"), END};
static const arg_t a_pos[] = {IID, OUT("Track", "CurrentTrack"), OUT("TrackDuration", "CurrentTrackDuration"),
                              OUT("TrackMetaData", "CurrentTrackMetaData"), OUT("TrackURI", "CurrentTrackURI"),
                              OUT("RelTime", "RelativeTimePosition"), OUT("AbsTime", "AbsoluteTimePosition"),
                              OUT("RelCount", "RelativeCounterPosition"), OUT("AbsCount", "AbsoluteCounterPosition"), END};
static const arg_t a_caps[] = {IID, OUT("PlayMedia", "PossiblePlaybackStorageMedia"),
                               OUT("RecMedia", "PossibleRecordStorageMedia"), OUT("RecQualityModes", "PossibleRecordQualityModes"), END};
static const arg_t a_tset[] = {IID, OUT("PlayMode", "CurrentPlayMode"), OUT("RecQualityMode", "CurrentRecordQualityMode"), END};
static const arg_t a_iid[] = {IID, END};
static const arg_t a_play[] = {IID, IN("Speed", "TransportPlaySpeed"), END};
static const arg_t a_seek[] = {IID, IN("Unit", "A_ARG_TYPE_SeekMode"), IN("Target", "A_ARG_TYPE_SeekTarget"), END};
static const arg_t a_actions[] = {IID, OUT("Actions", "CurrentTransportActions"), END};
static const act_t k_avt_acts[] = {{"SetAVTransportURI", a_set_uri}, {"SetNextAVTransportURI", a_set_next},
                                   {"GetMediaInfo", a_media}, {"GetTransportInfo", a_tinfo},
                                   {"GetPositionInfo", a_pos}, {"GetDeviceCapabilities", a_caps},
                                   {"GetTransportSettings", a_tset}, {"Stop", a_iid}, {"Play", a_play},
                                   {"Pause", a_iid}, {"Seek", a_seek}, {"Next", a_iid}, {"Previous", a_iid},
                                   {"GetCurrentTransportActions", a_actions}, {NULL, NULL}};
static const var_t k_avt_vars[] = {
    {"TransportState", "string", false, "STOPPED|PLAYING|TRANSITIONING|PAUSED_PLAYBACK|NO_MEDIA_PRESENT", NULL},
    {"TransportStatus", "string", false, "OK|ERROR_OCCURRED", NULL},
    {"PlaybackStorageMedium", "string", false, "NONE|NETWORK", NULL},
    {"RecordStorageMedium", "string", false, "NOT_IMPLEMENTED", NULL},
    {"PossiblePlaybackStorageMedia", "string", false, NULL, NULL},
    {"PossibleRecordStorageMedia", "string", false, NULL, NULL},
    {"CurrentPlayMode", "string", false, "NORMAL", NULL},
    {"TransportPlaySpeed", "string", false, "1", NULL},
    {"RecordMediumWriteStatus", "string", false, "NOT_IMPLEMENTED", NULL},
    {"CurrentRecordQualityMode", "string", false, "NOT_IMPLEMENTED", NULL},
    {"PossibleRecordQualityModes", "string", false, NULL, NULL},
    {"NumberOfTracks", "ui4", false, NULL, "0 1 1"},
    {"CurrentTrack", "ui4", false, NULL, "0 1 1"},
    {"CurrentTrackDuration", "string", false, NULL, NULL},
    {"CurrentMediaDuration", "string", false, NULL, NULL},
    {"CurrentTrackMetaData", "string", false, NULL, NULL},
    {"CurrentTrackURI", "string", false, NULL, NULL},
    {"AVTransportURI", "string", false, NULL, NULL},
    {"AVTransportURIMetaData", "string", false, NULL, NULL},
    {"NextAVTransportURI", "string", false, NULL, NULL},
    {"NextAVTransportURIMetaData", "string", false, NULL, NULL},
    {"RelativeTimePosition", "string", false, NULL, NULL},
    {"AbsoluteTimePosition", "string", false, NULL, NULL},
    {"RelativeCounterPosition", "i4", false, NULL, NULL},
    {"AbsoluteCounterPosition", "i4", false, NULL, NULL},
    {"CurrentTransportActions", "string", false, NULL, NULL},
    {"LastChange", "string", true, NULL, NULL},
    {"A_ARG_TYPE_SeekMode", "string", false, "REL_TIME|ABS_TIME|TRACK_NR", NULL},
    {"A_ARG_TYPE_SeekTarget", "string", false, NULL, NULL},
    {"A_ARG_TYPE_InstanceID", "ui4", false, NULL, NULL},
    {NULL, NULL, false, NULL, NULL}};

static const arg_t a_presets[] = {IID, OUT("CurrentPresetNameList", "PresetNameList"), END};
static const arg_t a_selpreset[] = {IID, IN("PresetName", "A_ARG_TYPE_PresetName"), END};
static const arg_t a_getmute[] = {IID, IN("Channel", "A_ARG_TYPE_Channel"), OUT("CurrentMute", "Mute"), END};
static const arg_t a_setmute[] = {IID, IN("Channel", "A_ARG_TYPE_Channel"), IN("DesiredMute", "Mute"), END};
static const arg_t a_getvol[] = {IID, IN("Channel", "A_ARG_TYPE_Channel"), OUT("CurrentVolume", "Volume"), END};
static const arg_t a_setvol[] = {IID, IN("Channel", "A_ARG_TYPE_Channel"), IN("DesiredVolume", "Volume"), END};
static const act_t k_rc_acts[] = {{"ListPresets", a_presets}, {"SelectPreset", a_selpreset}, {"GetMute", a_getmute},
                                  {"SetMute", a_setmute}, {"GetVolume", a_getvol}, {"SetVolume", a_setvol},
                                  {NULL, NULL}};
static const var_t k_rc_vars[] = {{"PresetNameList", "string", false, NULL, NULL},
                                  {"LastChange", "string", true, NULL, NULL},
                                  {"Mute", "boolean", false, NULL, NULL},
                                  {"Volume", "ui2", false, NULL, "0 100 1"},
                                  {"A_ARG_TYPE_Channel", "string", false, "Master", NULL},
                                  {"A_ARG_TYPE_InstanceID", "ui4", false, NULL, NULL},
                                  {"A_ARG_TYPE_PresetName", "string", false, "FactoryDefaults", NULL},
                                  {NULL, NULL, false, NULL, NULL}};

static const arg_t a_proto[] = {OUT("Source", "SourceProtocolInfo"), OUT("Sink", "SinkProtocolInfo"), END};
static const arg_t a_ids[] = {OUT("ConnectionIDs", "CurrentConnectionIDs"), END};
static const arg_t a_cinfo[] = {IN("ConnectionID", "A_ARG_TYPE_ConnectionID"), OUT("RcsID", "A_ARG_TYPE_RcsID"),
                                OUT("AVTransportID", "A_ARG_TYPE_AVTransportID"),
                                OUT("ProtocolInfo", "A_ARG_TYPE_ProtocolInfo"),
                                OUT("PeerConnectionManager", "A_ARG_TYPE_ConnectionManager"),
                                OUT("PeerConnectionID", "A_ARG_TYPE_ConnectionID"), OUT("Direction", "A_ARG_TYPE_Direction"),
                                OUT("Status", "A_ARG_TYPE_ConnectionStatus"), END};
static const act_t k_cm_acts[] = {{"GetProtocolInfo", a_proto}, {"GetCurrentConnectionIDs", a_ids},
                                  {"GetCurrentConnectionInfo", a_cinfo}, {NULL, NULL}};
static const var_t k_cm_vars[] = {
    {"SourceProtocolInfo", "string", true, NULL, NULL},
    {"SinkProtocolInfo", "string", true, NULL, NULL},
    {"CurrentConnectionIDs", "string", true, NULL, NULL},
    {"A_ARG_TYPE_ConnectionStatus", "string", false, "OK|ContentFormatMismatch|InsufficientBandwidth|UnreliableChannel|Unknown", NULL},
    {"A_ARG_TYPE_ConnectionManager", "string", false, NULL, NULL},
    {"A_ARG_TYPE_Direction", "string", false, "Input|Output", NULL},
    {"A_ARG_TYPE_ProtocolInfo", "string", false, NULL, NULL},
    {"A_ARG_TYPE_ConnectionID", "i4", false, NULL, NULL},
    {"A_ARG_TYPE_AVTransportID", "i4", false, NULL, NULL},
    {"A_ARG_TYPE_RcsID", "i4", false, NULL, NULL},
    {NULL, NULL, false, NULL, NULL}};

static char *build_scpd(const act_t *acts, const var_t *vars)
{
    const size_t cap = 12 * 1024;
    char *b = heap_caps_malloc(cap, MALLOC_CAP_SPIRAM);
    if (!b) {
        return NULL;
    }
    size_t n = (size_t)snprintf(b, cap, "<?xml version=\"1.0\"?>\n<scpd xmlns=\"urn:schemas-upnp-org:service-1-0\">"
                                        "<specVersion><major>1</major><minor>0</minor></specVersion><actionList>");
#define ADD(...) n += (size_t)snprintf(b + n, n < cap ? cap - n : 0, __VA_ARGS__)
    for (const act_t *a = acts; a->name; a++) {
        ADD("<action><name>%s</name><argumentList>", a->name);
        for (const arg_t *g = a->args; g->name; g++) {
            ADD("<argument><name>%s</name><direction>%s</direction><relatedStateVariable>%s</relatedStateVariable>"
                "</argument>",
                g->name, g->dir, g->var);
        }
        ADD("</argumentList></action>");
    }
    ADD("</actionList><serviceStateTable>");
    for (const var_t *v = vars; v->name; v++) {
        ADD("<stateVariable sendEvents=\"%s\"><name>%s</name><dataType>%s</dataType>", v->events ? "yes" : "no",
            v->name, v->type);
        if (v->allowed) {
            ADD("<allowedValueList>");
            const char *p = v->allowed;
            while (*p) {
                const char *e = strchr(p, '|');
                const int l = e ? (int)(e - p) : (int)strlen(p);
                ADD("<allowedValue>%.*s</allowedValue>", l, p);
                p += l + (e ? 1 : 0);
            }
            ADD("</allowedValueList>");
        }
        if (v->range) {
            int mn, mx, st;
            if (sscanf(v->range, "%d %d %d", &mn, &mx, &st) == 3) {
                ADD("<allowedValueRange><minimum>%d</minimum><maximum>%d</maximum><step>%d</step></allowedValueRange>",
                    mn, mx, st);
            }
        }
        ADD("</stateVariable>");
    }
    ADD("</serviceStateTable></scpd>\n");
#undef ADD
    if (n >= cap) {
        ESP_LOGE(TAG, "SCPD too long");
    }
    return b;
}

/* ------------------------------------------------------------------ HTTP: descriptions */

static esp_err_t h_desc(httpd_req_t *req)
{
    char b[2048];
    int n = snprintf(b, sizeof(b),
                     "<?xml version=\"1.0\"?>\n<root xmlns=\"urn:schemas-upnp-org:device-1-0\" "
                     "xmlns:dlna=\"urn:schemas-dlna-org:device-1-0\"><specVersion><major>1</major><minor>0</minor>"
                     "</specVersion><device><deviceType>urn:schemas-upnp-org:device:MediaRenderer:1</deviceType>"
                     "<friendlyName>" DEV_NAME "</friendlyName><manufacturer>sdr7b</manufacturer>"
                     "<modelDescription>RTL-SDR receiver with a network speaker</modelDescription>"
                     "<modelName>SDR7B</modelName><modelNumber>1</modelNumber><UDN>%s</UDN>"
                     "<dlna:X_DLNADOC>DMR-1.50</dlna:X_DLNADOC><presentationURL>http://%s/</presentationURL>"
                     "<serviceList>",
                     s_uuid, s_ip);
    static const char *const path[SVC_COUNT] = {"avt", "rc", "cm"};
    for (int i = 0; i < SVC_COUNT; i++) {
        n += snprintf(b + n, sizeof(b) - (size_t)n,
                      "<service><serviceType>%s</serviceType><serviceId>urn:upnp-org:serviceId:%s</serviceId>"
                      "<SCPDURL>/dlna/%s.xml</SCPDURL><controlURL>/dlna/%s/ctrl</controlURL>"
                      "<eventSubURL>/dlna/%s/evt</eventSubURL></service>",
                      k_svc_type[i], k_svc_name[i], path[i], path[i], path[i]);
    }
    n += snprintf(b + n, sizeof(b) - (size_t)n, "</serviceList></device></root>\n");
    httpd_resp_set_type(req, "text/xml; charset=\"utf-8\"");
    return httpd_resp_send(req, b, n);
}

static esp_err_t h_scpd(httpd_req_t *req)
{
    const int svc = (int)(intptr_t)req->user_ctx;
    httpd_resp_set_type(req, "text/xml; charset=\"utf-8\"");
    return httpd_resp_send(req, s_scpd[svc], HTTPD_RESP_USE_STRLEN);
}

/* ------------------------------------------------------------------ SOAP */

static void peer_name(httpd_req_t *req)
{
    struct sockaddr_in6 a;
    socklen_t l = sizeof(a);
    if (getpeername(httpd_req_to_sockfd(req), (struct sockaddr *)&a, &l) == 0) {
        char ip[48] = "";
        if (a.sin6_family == AF_INET) {
            inet_ntoa_r(((struct sockaddr_in *)&a)->sin_addr, ip, sizeof(ip));
        } else {
            /* IPv4-mapped */
            inet_ntoa_r(*(struct in_addr *)&a.sin6_addr.un.u32_addr[3], ip, sizeof(ip));
        }
        snprintf(s_ctrl, sizeof(s_ctrl), "%s", ip);
    }
}

static esp_err_t soap_reply(httpd_req_t *req, int svc, const char *action, const char *args)
{
    const int n = snprintf(s_resp, BODY_MAX,
                           "<?xml version=\"1.0\" encoding=\"utf-8\"?>\n<s:Envelope xmlns:s=\"http://schemas.xmlsoap.org/soap/envelope/\" "
                           "s:encodingStyle=\"http://schemas.xmlsoap.org/soap/encoding/\"><s:Body><u:%sResponse xmlns:u=\"%s\">%s"
                           "</u:%sResponse></s:Body></s:Envelope>\n",
                           action, k_svc_type[svc], args ? args : "", action);
    httpd_resp_set_type(req, "text/xml; charset=\"utf-8\"");
    httpd_resp_set_hdr(req, "EXT", "");
    return httpd_resp_send(req, s_resp, n < BODY_MAX ? n : BODY_MAX - 1);
}

static esp_err_t soap_fault(httpd_req_t *req, int code, const char *desc)
{
    const int n = snprintf(s_resp, BODY_MAX,
                           "<?xml version=\"1.0\" encoding=\"utf-8\"?>\n<s:Envelope xmlns:s=\"http://schemas.xmlsoap.org/soap/envelope/\" "
                           "s:encodingStyle=\"http://schemas.xmlsoap.org/soap/encoding/\"><s:Body><s:Fault>"
                           "<faultcode>s:Client</faultcode><faultstring>UPnPError</faultstring><detail>"
                           "<UPnPError xmlns=\"urn:schemas-upnp-org:control-1-0\"><errorCode>%d</errorCode>"
                           "<errorDescription>%s</errorDescription></UPnPError></detail></s:Fault></s:Body></s:Envelope>\n",
                           code, desc);
    httpd_resp_set_status(req, "500 Internal Server Error");
    httpd_resp_set_type(req, "text/xml; charset=\"utf-8\"");
    return httpd_resp_send(req, s_resp, n);
}

static uint32_t position_ms(void)
{
    return s_pos_ms;
}

static void time_str(uint32_t ms, char *b, size_t cap)
{
    dlna_fmt_time(ms / 1000, b, cap);
}

static const char *actions_now(void)
{
    switch (s_ts) {
    case TS_PLAYING:
        return "Pause,Stop,Seek";
    case TS_PAUSED:
        return "Play,Stop,Seek";
    case TS_STOPPED:
        return "Play";
    case TS_TRANSITIONING:
        return "Stop";
    default:
        return "";
    }
}

static esp_err_t avt_action(httpd_req_t *req, const char *act, const char *body, size_t blen)
{
    char tmp[64];
    if (!strcmp(act, "SetAVTransportURI") || !strcmp(act, "SetNextAVTransportURI")) {
        const bool next = act[3] == 'N';
        char *uri = heap_caps_malloc(URI_MAX, MALLOC_CAP_SPIRAM), *meta = heap_caps_malloc(META_MAX, MALLOC_CAP_SPIRAM);
        if (!uri || !meta) {
            heap_caps_free(uri);
            heap_caps_free(meta);
            return soap_fault(req, 501, "Action Failed");
        }
        uri[0] = meta[0] = '\0';
        xml_get(body, blen, next ? "NextURI" : "CurrentURI", uri, URI_MAX);
        xml_get(body, blen, next ? "NextURIMetaData" : "CurrentURIMetaData", meta, META_MAX);
        xml_unescape(uri);
        xml_unescape(meta);
        xSemaphoreTake(s_lock, portMAX_DELAY);
        if (next) {
            snprintf(s_next_uri, URI_MAX, "%s", uri);
            snprintf(s_next_meta, META_MAX, "%s", meta);
        } else {
            snprintf(s_uri, URI_MAX, "%s", uri);
            snprintf(s_meta, META_MAX, "%s", meta);
            dlna_didl_meta(meta, strlen(meta), &s_m);
            s_dur_ms = s_m.duration_ms;
            s_pos_ms = 0;
            s_uri_gen++;
        }
        xSemaphoreGive(s_lock);
        heap_caps_free(uri);
        heap_caps_free(meta);
        if (!next) {
            peer_name(req);
            const bool was_playing = s_ts == TS_PLAYING || s_ts == TS_TRANSITIONING || s_ts == TS_PAUSED;
            ESP_LOGI(TAG, "URI from %s: %.120s", s_ctrl, s_uri);
            if (was_playing) {
                s_play_req = true; /* a new track while playing: switch to it */
                set_state(TS_TRANSITIONING);
            } else {
                s_stop_req = true;
                set_state(s_uri[0] ? TS_STOPPED : TS_NO_MEDIA);
            }
            s_evt_dirty |= 1u << SVC_AVT;
            if (s_player) {
                xTaskNotifyGive(s_player);
            }
        }
        return soap_reply(req, SVC_AVT, act, NULL);
    }
    if (!strcmp(act, "Play")) {
        if (!s_uri[0]) {
            return soap_fault(req, 701, "Transition not available");
        }
        peer_name(req);
        if (s_ts == TS_PAUSED) {
            s_resume_req = true;
        } else if (s_ts != TS_PLAYING && s_ts != TS_TRANSITIONING) {
            s_play_req = true;
            set_state(TS_TRANSITIONING);
        }
        if (s_player) {
            xTaskNotifyGive(s_player);
        }
        return soap_reply(req, SVC_AVT, act, NULL);
    }
    if (!strcmp(act, "Pause")) {
        if (s_ts == TS_PLAYING) {
            s_pause_req = true;
        }
        return soap_reply(req, SVC_AVT, act, NULL);
    }
    if (!strcmp(act, "Stop")) {
        s_stop_req = true;
        if (s_player) {
            xTaskNotifyGive(s_player);
        }
        return soap_reply(req, SVC_AVT, act, NULL);
    }
    if (!strcmp(act, "Seek")) {
        char unit[16] = "", target[32] = "";
        xml_get(body, blen, "Unit", unit, sizeof(unit));
        xml_get(body, blen, "Target", target, sizeof(target));
        uint32_t ms;
        if ((!strcmp(unit, "REL_TIME") || !strcmp(unit, "ABS_TIME")) && dlna_parse_time(target, &ms)) {
            s_seek_ms = ms;
            return soap_reply(req, SVC_AVT, act, NULL);
        }
        return soap_fault(req, 710, "Seek mode not supported");
    }
    if (!strcmp(act, "GetTransportInfo")) {
        char a[256];
        snprintf(a, sizeof(a),
                 "<CurrentTransportState>%s</CurrentTransportState><CurrentTransportStatus>%s</CurrentTransportStatus>"
                 "<CurrentSpeed>1</CurrentSpeed>",
                 k_ts_name[s_ts], s_err[0] ? "ERROR_OCCURRED" : "OK");
        return soap_reply(req, SVC_AVT, act, a);
    }
    if (!strcmp(act, "GetPositionInfo") || !strcmp(act, "GetMediaInfo")) {
        char d[16], p[16];
        time_str(s_dur_ms, d, sizeof(d));
        time_str(position_ms(), p, sizeof(p));
        char *a = heap_caps_malloc(BODY_MAX, MALLOC_CAP_SPIRAM), *esc = heap_caps_malloc(BODY_MAX / 2, MALLOC_CAP_SPIRAM);
        if (!a || !esc) {
            heap_caps_free(a);
            heap_caps_free(esc);
            return soap_fault(req, 501, "Action Failed");
        }
        xSemaphoreTake(s_lock, portMAX_DELAY);
        static EXT_RAM_BSS_ATTR char uri_e[URI_MAX + 256], nu[URI_MAX + 256]; /* web server task only */
        xml_escape(uri_e, sizeof(uri_e), s_uri);
        xml_escape(esc, BODY_MAX / 2, s_meta);
        if (act[3] == 'P') {
            snprintf(a, BODY_MAX,
                     "<Track>%d</Track><TrackDuration>%s</TrackDuration><TrackMetaData>%s</TrackMetaData>"
                     "<TrackURI>%s</TrackURI><RelTime>%s</RelTime><AbsTime>%s</AbsTime>"
                     "<RelCount>2147483647</RelCount><AbsCount>2147483647</AbsCount>",
                     s_uri[0] ? 1 : 0, d, esc, uri_e, p, p);
        } else {
            xml_escape(nu, sizeof(nu), s_next_uri);
            snprintf(a, BODY_MAX,
                     "<NrTracks>%d</NrTracks><MediaDuration>%s</MediaDuration><CurrentURI>%s</CurrentURI>"
                     "<CurrentURIMetaData>%s</CurrentURIMetaData><NextURI>%s</NextURI><NextURIMetaData></NextURIMetaData>"
                     "<PlayMedium>NETWORK</PlayMedium><RecordMedium>NOT_IMPLEMENTED</RecordMedium>"
                     "<WriteStatus>NOT_IMPLEMENTED</WriteStatus>",
                     s_uri[0] ? 1 : 0, d, uri_e, esc, nu);
        }
        xSemaphoreGive(s_lock);
        const esp_err_t r = soap_reply(req, SVC_AVT, act, a);
        heap_caps_free(a);
        heap_caps_free(esc);
        return r;
    }
    if (!strcmp(act, "GetDeviceCapabilities")) {
        return soap_reply(req, SVC_AVT, act,
                          "<PlayMedia>NETWORK</PlayMedia><RecMedia>NOT_IMPLEMENTED</RecMedia>"
                          "<RecQualityModes>NOT_IMPLEMENTED</RecQualityModes>");
    }
    if (!strcmp(act, "GetTransportSettings")) {
        return soap_reply(req, SVC_AVT, act, "<PlayMode>NORMAL</PlayMode><RecQualityMode>NOT_IMPLEMENTED</RecQualityMode>");
    }
    if (!strcmp(act, "GetCurrentTransportActions")) {
        snprintf(tmp, sizeof(tmp), "<Actions>%s</Actions>", actions_now());
        return soap_reply(req, SVC_AVT, act, tmp);
    }
    if (!strcmp(act, "Next") || !strcmp(act, "Previous")) {
        return soap_reply(req, SVC_AVT, act, NULL);
    }
    return soap_fault(req, 401, "Invalid Action");
}

static esp_err_t rc_action(httpd_req_t *req, const char *act, const char *body, size_t blen)
{
    char v[32], a[96];
    if (!strcmp(act, "GetVolume")) {
        snprintf(a, sizeof(a), "<CurrentVolume>%d</CurrentVolume>", s_volume);
        return soap_reply(req, SVC_RC, act, a);
    }
    if (!strcmp(act, "SetVolume")) {
        if (!xml_get(body, blen, "DesiredVolume", v, sizeof(v))) {
            return soap_fault(req, 402, "Invalid Args");
        }
        int x = atoi(v);
        s_volume = x < 0 ? 0 : x > 100 ? 100 : x;
        net_audio_set_volume_db(NET_SRC_DLNA, s_mute ? -144.0f : vol_db(s_volume));
        s_evt_dirty |= 1u << SVC_RC;
        return soap_reply(req, SVC_RC, act, NULL);
    }
    if (!strcmp(act, "GetMute")) {
        snprintf(a, sizeof(a), "<CurrentMute>%d</CurrentMute>", s_mute ? 1 : 0);
        return soap_reply(req, SVC_RC, act, a);
    }
    if (!strcmp(act, "SetMute")) {
        if (!xml_get(body, blen, "DesiredMute", v, sizeof(v))) {
            return soap_fault(req, 402, "Invalid Args");
        }
        s_mute = !strcmp(v, "1") || !strcasecmp(v, "true");
        net_audio_set_volume_db(NET_SRC_DLNA, s_mute ? -144.0f : vol_db(s_volume));
        s_evt_dirty |= 1u << SVC_RC;
        return soap_reply(req, SVC_RC, act, NULL);
    }
    if (!strcmp(act, "ListPresets")) {
        return soap_reply(req, SVC_RC, act, "<CurrentPresetNameList>FactoryDefaults</CurrentPresetNameList>");
    }
    if (!strcmp(act, "SelectPreset")) {
        return soap_reply(req, SVC_RC, act, NULL);
    }
    return soap_fault(req, 401, "Invalid Action");
}

static esp_err_t cm_action(httpd_req_t *req, const char *act)
{
    if (!strcmp(act, "GetProtocolInfo")) {
        char a[sizeof(k_sink) + 64];
        snprintf(a, sizeof(a), "<Source></Source><Sink>%s</Sink>", k_sink);
        return soap_reply(req, SVC_CM, act, a);
    }
    if (!strcmp(act, "GetCurrentConnectionIDs")) {
        return soap_reply(req, SVC_CM, act, "<ConnectionIDs>0</ConnectionIDs>");
    }
    if (!strcmp(act, "GetCurrentConnectionInfo")) {
        return soap_reply(req, SVC_CM, act,
                          "<RcsID>0</RcsID><AVTransportID>0</AVTransportID><ProtocolInfo></ProtocolInfo>"
                          "<PeerConnectionManager></PeerConnectionManager><PeerConnectionID>-1</PeerConnectionID>"
                          "<Direction>Input</Direction><Status>OK</Status>");
    }
    return soap_fault(req, 401, "Invalid Action");
}

static esp_err_t h_ctrl(httpd_req_t *req)
{
    if (!s_enabled) {
        return httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "off");
    }
    const int svc = (int)(intptr_t)req->user_ctx;
    char hdr[160], act[48];
    if (httpd_req_get_hdr_value_str(req, "SOAPACTION", hdr, sizeof(hdr)) != ESP_OK || !soap_action(hdr, act, sizeof(act))) {
        return soap_fault(req, 401, "Invalid Action");
    }
    const size_t len = req->content_len < BODY_MAX - 1 ? req->content_len : BODY_MAX - 1;
    size_t got = 0;
    while (got < len) {
        const int r = httpd_req_recv(req, s_body + got, len - got);
        if (r <= 0) {
            return ESP_FAIL;
        }
        got += (size_t)r;
    }
    s_body[got] = '\0';
    ESP_LOGD(TAG, "%s %s", k_svc_name[svc], act);
    switch (svc) {
    case SVC_AVT:
        return avt_action(req, act, s_body, got);
    case SVC_RC:
        return rc_action(req, act, s_body, got);
    default:
        return cm_action(req, act);
    }
}

/* ------------------------------------------------------------------ GENA */

static esp_err_t h_sub(httpd_req_t *req)
{
    const int svc = (int)(intptr_t)req->user_ctx;
    char sid[48] = "", cb[200] = "", to[32] = "";
    httpd_req_get_hdr_value_str(req, "SID", sid, sizeof(sid));
    httpd_req_get_hdr_value_str(req, "CALLBACK", cb, sizeof(cb));
    httpd_req_get_hdr_value_str(req, "TIMEOUT", to, sizeof(to));
    int secs = 1800;
    if (!strncasecmp(to, "Second-", 7) && atoi(to + 7) > 0) {
        secs = atoi(to + 7);
        if (secs > 7200) {
            secs = 7200;
        }
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    sub_t *s = NULL;
    if (sid[0]) { /* renewal */
        for (int i = 0; i < MAX_SUBS; i++) {
            if (s_subs[i].used && !strcmp(s_subs[i].sid, sid)) {
                s = &s_subs[i];
            }
        }
        if (!s) {
            xSemaphoreGive(s_lock);
            httpd_resp_set_status(req, "412 Precondition Failed");
            return httpd_resp_send(req, NULL, 0);
        }
    } else {
        /* CALLBACK: <http://addr:port/path> */
        char *lt = strchr(cb, '<'), *gt = lt ? strchr(lt, '>') : NULL;
        if (!lt || !gt || strncmp(lt + 1, "http://", 7)) {
            xSemaphoreGive(s_lock);
            httpd_resp_set_status(req, "412 Precondition Failed");
            return httpd_resp_send(req, NULL, 0);
        }
        *gt = '\0';
        int slot = 0;
        for (int i = 0; i < MAX_SUBS; i++) {
            if (!s_subs[i].used) {
                slot = i;
                break;
            }
            if (s_subs[i].expires_us < s_subs[slot].expires_us) {
                slot = i; /* full: replace the oldest */
            }
        }
        s = &s_subs[slot];
        memset(s, 0, sizeof(*s));
        s->used = true;
        s->svc = svc;
        snprintf(s->cb, sizeof(s->cb), "%s", lt + 1);
        const uint32_t r = esp_random();
        snprintf(s->sid, sizeof(s->sid), "uuid:%08lx-%04x-4%03x-8000-%012llx", (unsigned long)r,
                 (unsigned)(esp_random() & 0xFFFF), (unsigned)(esp_random() & 0xFFF),
                 (unsigned long long)(esp_random() & 0xFFFFFFFFFFull));
        s->initial = true;
    }
    s->expires_us = esp_timer_get_time() + (int64_t)secs * 1000000;
    char sid_out[48], to_out[24];
    snprintf(sid_out, sizeof(sid_out), "%s", s->sid);
    snprintf(to_out, sizeof(to_out), "Second-%d", secs);
    xSemaphoreGive(s_lock);
    httpd_resp_set_hdr(req, "SID", sid_out);
    httpd_resp_set_hdr(req, "TIMEOUT", to_out);
    httpd_resp_set_hdr(req, "SERVER", "FreeRTOS UPnP/1.0 SDR7B/1");
    return httpd_resp_send(req, NULL, 0);
}

static esp_err_t h_unsub(httpd_req_t *req)
{
    char sid[48] = "";
    httpd_req_get_hdr_value_str(req, "SID", sid, sizeof(sid));
    xSemaphoreTake(s_lock, portMAX_DELAY);
    for (int i = 0; i < MAX_SUBS; i++) {
        if (s_subs[i].used && !strcmp(s_subs[i].sid, sid)) {
            s_subs[i].used = false;
        }
    }
    xSemaphoreGive(s_lock);
    return httpd_resp_send(req, NULL, 0);
}

/* the event body for a service (s_evt) */
static int event_body(int svc)
{
    static EXT_RAM_BSS_ATTR char inner[2048], esc[4096];
    if (svc == SVC_CM) {
        return snprintf(s_evt, 8192,
                        "<?xml version=\"1.0\"?>\n<e:propertyset xmlns:e=\"urn:schemas-upnp-org:event-1-0\">"
                        "<e:property><SourceProtocolInfo></SourceProtocolInfo></e:property>"
                        "<e:property><SinkProtocolInfo>%s</SinkProtocolInfo></e:property>"
                        "<e:property><CurrentConnectionIDs>0</CurrentConnectionIDs></e:property></e:propertyset>\n",
                        k_sink);
    }
    if (svc == SVC_RC) {
        snprintf(inner, sizeof(inner),
                 "<Event xmlns=\"urn:schemas-upnp-org:metadata-1-0/RCS/\"><InstanceID val=\"0\">"
                 "<Volume channel=\"Master\" val=\"%d\"/><Mute channel=\"Master\" val=\"%d\"/></InstanceID></Event>",
                 s_volume, s_mute ? 1 : 0);
    } else {
        char d[16], uri_e[512];
        time_str(s_dur_ms, d, sizeof(d));
        xSemaphoreTake(s_lock, portMAX_DELAY);
        xml_escape(uri_e, sizeof(uri_e), s_uri);
        xSemaphoreGive(s_lock);
        snprintf(inner, sizeof(inner),
                 "<Event xmlns=\"urn:schemas-upnp-org:metadata-1-0/AVT/\"><InstanceID val=\"0\">"
                 "<TransportState val=\"%s\"/><TransportStatus val=\"%s\"/><CurrentTransportActions val=\"%s\"/>"
                 "<AVTransportURI val=\"%s\"/><CurrentTrackURI val=\"%s\"/><CurrentTrackDuration val=\"%s\"/>"
                 "<CurrentMediaDuration val=\"%s\"/><NumberOfTracks val=\"%d\"/><CurrentTrack val=\"%d\"/>"
                 "<TransportPlaySpeed val=\"1\"/><CurrentPlayMode val=\"NORMAL\"/></InstanceID></Event>",
                 k_ts_name[s_ts], s_err[0] ? "ERROR_OCCURRED" : "OK", actions_now(), uri_e, uri_e, d, d,
                 s_uri[0] ? 1 : 0, s_uri[0] ? 1 : 0);
    }
    xml_escape(esc, sizeof(esc), inner);
    return snprintf(s_evt, 8192,
                    "<?xml version=\"1.0\"?>\n<e:propertyset xmlns:e=\"urn:schemas-upnp-org:event-1-0\">"
                    "<e:property><LastChange>%s</LastChange></e:property></e:propertyset>\n",
                    esc);
}

static void send_event(sub_t *s)
{
    const int n = event_body(s->svc);
    esp_http_client_config_t cfg = {
        .url = s->cb,
        .method = HTTP_METHOD_NOTIFY,
        .timeout_ms = 2000,
        .disable_auto_redirect = true,
    };
    esp_http_client_handle_t c = esp_http_client_init(&cfg);
    if (!c) {
        return;
    }
    char seq[12];
    snprintf(seq, sizeof(seq), "%lu", (unsigned long)s->seq);
    esp_http_client_set_header(c, "Content-Type", "text/xml; charset=\"utf-8\"");
    esp_http_client_set_header(c, "NT", "upnp:event");
    esp_http_client_set_header(c, "NTS", "upnp:propchange");
    esp_http_client_set_header(c, "SID", s->sid);
    esp_http_client_set_header(c, "SEQ", seq);
    esp_http_client_set_post_field(c, s_evt, n);
    const esp_err_t err = esp_http_client_perform(c);
    esp_http_client_cleanup(c);
    s->seq++;
    if (err != ESP_OK) {
        ESP_LOGD(TAG, "event to %s: %s", s->cb, esp_err_to_name(err));
    }
}

static void events_flush(void)
{
    const uint32_t dirty = s_evt_dirty;
    s_evt_dirty = 0;
    const int64_t now = esp_timer_get_time();
    for (int i = 0; i < MAX_SUBS; i++) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        sub_t s = s_subs[i];
        bool go = false;
        if (s.used && now > s.expires_us) {
            s_subs[i].used = false; /* expired */
        } else if (s.used && (s.initial || (dirty & (1u << s.svc)))) {
            s_subs[i].initial = false;
            go = true;
        }
        xSemaphoreGive(s_lock);
        if (go) {
            send_event(&s);
            xSemaphoreTake(s_lock, portMAX_DELAY);
            if (s_subs[i].used && !strcmp(s_subs[i].sid, s.sid)) {
                s_subs[i].seq = s.seq;
            }
            xSemaphoreGive(s_lock);
        }
    }
}

/* ------------------------------------------------------------------ SSDP */

static const char *const k_nt[] = {"upnp:rootdevice", NULL /* uuid */, "urn:schemas-upnp-org:device:MediaRenderer:1",
                                   "urn:schemas-upnp-org:service:AVTransport:1",
                                   "urn:schemas-upnp-org:service:RenderingControl:1",
                                   "urn:schemas-upnp-org:service:ConnectionManager:1"};
#define NNT (sizeof(k_nt) / sizeof(k_nt[0]))

static void usn_for(int i, char *b, size_t cap)
{
    if (!k_nt[i]) {
        snprintf(b, cap, "%s", s_uuid);
    } else {
        snprintf(b, cap, "%s::%s", s_uuid, k_nt[i]);
    }
}

static void ssdp_notify(int sock, bool alive)
{
    struct sockaddr_in to = {.sin_family = AF_INET, .sin_port = htons(SSDP_PORT)};
    inet_aton(SSDP_GROUP, &to.sin_addr);
    for (size_t i = 0; i < NNT; i++) {
        char usn[160], b[512];
        usn_for((int)i, usn, sizeof(usn));
        const int n = snprintf(b, sizeof(b),
                               "NOTIFY * HTTP/1.1\r\nHOST: 239.255.255.250:1900\r\nCACHE-CONTROL: max-age=1800\r\n"
                               "LOCATION: http://%s:80/dlna/desc.xml\r\nNT: %s\r\nNTS: %s\r\n"
                               "SERVER: FreeRTOS UPnP/1.0 SDR7B/1\r\nUSN: %s\r\n\r\n",
                               s_ip, k_nt[i] ? k_nt[i] : s_uuid, alive ? "ssdp:alive" : "ssdp:byebye", usn);
        sendto(sock, b, (size_t)n, 0, (struct sockaddr *)&to, sizeof(to));
    }
}

static void ssdp_answer(int sock, const char *st, const struct sockaddr_in *from)
{
    const bool all = !strcmp(st, "ssdp:all");
    for (size_t i = 0; i < NNT; i++) {
        const char *nt = k_nt[i] ? k_nt[i] : s_uuid;
        if (!all && strcmp(st, nt) != 0) {
            continue;
        }
        char usn[160], b[512];
        usn_for((int)i, usn, sizeof(usn));
        const int n = snprintf(b, sizeof(b),
                               "HTTP/1.1 200 OK\r\nCACHE-CONTROL: max-age=1800\r\nEXT:\r\n"
                               "LOCATION: http://%s:80/dlna/desc.xml\r\nSERVER: FreeRTOS UPnP/1.0 SDR7B/1\r\n"
                               "ST: %s\r\nUSN: %s\r\n\r\n",
                               s_ip, nt, usn);
        sendto(sock, b, (size_t)n, 0, (const struct sockaddr *)from, sizeof(*from));
    }
}

static int ssdp_open(void)
{
    int s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (s < 0) {
        return -1;
    }
    int one = 1;
    setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    struct sockaddr_in a = {.sin_family = AF_INET, .sin_port = htons(SSDP_PORT), .sin_addr.s_addr = htonl(INADDR_ANY)};
    if (bind(s, (struct sockaddr *)&a, sizeof(a)) != 0) {
        close(s);
        return -1;
    }
    struct ip_mreq m;
    inet_aton(SSDP_GROUP, &m.imr_multiaddr);
    inet_aton(s_ip, &m.imr_interface);
    if (setsockopt(s, IPPROTO_IP, IP_ADD_MEMBERSHIP, &m, sizeof(m)) != 0) {
        ESP_LOGW(TAG, "multicast join failed");
    }
    uint8_t ttl = 2;
    setsockopt(s, IPPROTO_IP, IP_MULTICAST_TTL, &ttl, sizeof(ttl));
    struct in_addr ifa;
    inet_aton(s_ip, &ifa);
    setsockopt(s, IPPROTO_IP, IP_MULTICAST_IF, &ifa, sizeof(ifa));
    return s;
}

static void ssdp_task(void *arg)
{
    (void)arg;
    int sock = -1;
    char ip_used[16] = "";
    int64_t next_alive = 0;
    static EXT_RAM_BSS_ATTR char pkt[1024];
    for (;;) {
        if (!s_enabled || !wifi_manager_connected() || !s_ip[0]) {
            if (sock >= 0) {
                ssdp_notify(sock, false);
                close(sock);
                sock = -1;
                s_running = false;
            }
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }
        if (sock < 0 || strcmp(ip_used, s_ip) != 0) {
            if (sock >= 0) {
                close(sock);
            }
            sock = ssdp_open();
            if (sock < 0) {
                vTaskDelay(pdMS_TO_TICKS(5000));
                continue;
            }
            snprintf(ip_used, sizeof(ip_used), "%s", s_ip);
            next_alive = 0;
            s_running = true;
            msglog_add(MSG_SYS, "DLNA: ready as \"" DEV_NAME "\"");
        }
        const int64_t now = esp_timer_get_time();
        if (now >= next_alive) {
            ssdp_notify(sock, true);
            /* three times at the start (UDP), then every ALIVE_PERIOD_S */
            static int burst;
            next_alive = now + (burst < 2 ? 2000000 : (int64_t)ALIVE_PERIOD_S * 1000000);
            burst = burst < 2 ? burst + 1 : burst;
        }
        fd_set fds;
        FD_ZERO(&fds);
        FD_SET(sock, &fds);
        struct timeval tv = {.tv_sec = 0, .tv_usec = 200000};
        if (select(sock + 1, &fds, NULL, NULL, &tv) > 0) {
            struct sockaddr_in from;
            socklen_t fl = sizeof(from);
            const int n = recvfrom(sock, pkt, sizeof(pkt) - 1, 0, (struct sockaddr *)&from, &fl);
            if (n > 0) {
                pkt[n] = '\0';
                char st[160];
                int mx;
                if (ssdp_msearch(pkt, (size_t)n, st, sizeof(st), &mx)) {
                    ssdp_answer(sock, st, &from);
                }
            }
        }
        events_flush();
    }
}

/* ------------------------------------------------------------------ HTTP input */

typedef struct {
    esp_http_client_handle_t c;
    int64_t len;      /* content length, -1 unknown */
    int64_t pos;      /* audio bytes delivered (absolute, without ICY metadata) */
    int metaint, left;
    int hdr_metaint;  /* icy-metaint of the last response */
    char mime[64];
    bool seekable;
} hin_t;

/* response headers: esp_http_client_get_header() only reads the request's headers, so the ICY interval and the
 * content type are taken here (without it the ICY metadata stayed in the audio: one damaged frame every
 * metaint bytes, and with long titles a decoder busy on garbage) */
static esp_err_t hin_event(esp_http_client_event_t *e)
{
    hin_t *h = e->user_data;
    if (e->event_id == HTTP_EVENT_ON_HEADER && h && e->header_key && e->header_value) {
        if (!strcasecmp(e->header_key, "icy-metaint")) {
            h->hdr_metaint = atoi(e->header_value);
        } else if (!strcasecmp(e->header_key, "Content-Type")) {
            snprintf(h->mime, sizeof(h->mime), "%s", e->header_value);
        }
    }
    return ESP_OK;
}

static void hin_close(hin_t *h)
{
    if (h->c) {
        esp_http_client_close(h->c);
        esp_http_client_cleanup(h->c);
        h->c = NULL;
    }
}

static bool hin_open(hin_t *h, const char *url, int64_t offset)
{
    hin_close(h);
    esp_http_client_config_t cfg = {
        .url = url,
        .timeout_ms = 10000,
        .buffer_size = 8192, /* above SPIRAM_MALLOC_ALWAYSINTERNAL: the receive buffer goes to PSRAM */
        .user_agent = "SDR7B/1 DLNA",
        .max_redirection_count = 5,
        .crt_bundle_attach = esp_crt_bundle_attach,
        .event_handler = hin_event,
        .user_data = h,
    };
    h->c = esp_http_client_init(&cfg);
    if (!h->c) {
        return false;
    }
    esp_http_client_set_header(h->c, "Icy-MetaData", "1");
    if (offset > 0) {
        char r[40];
        snprintf(r, sizeof(r), "bytes=%lld-", (long long)offset);
        esp_http_client_set_header(h->c, "Range", r);
    }
    for (int redirects = 0; redirects < 5; redirects++) {
        h->hdr_metaint = 0;
        h->mime[0] = '\0';
        if (esp_http_client_open(h->c, 0) != ESP_OK) {
            hin_close(h);
            return false;
        }
        h->len = esp_http_client_fetch_headers(h->c);
        const int code = esp_http_client_get_status_code(h->c);
        if (code == 301 || code == 302 || code == 303 || code == 307 || code == 308) {
            esp_http_client_set_redirection(h->c);
            esp_http_client_close(h->c);
            continue;
        }
        if (code != 200 && code != 206) {
            snprintf(s_err, sizeof(s_err), "HTTP %d", code);
            hin_close(h);
            return false;
        }
        break;
    }
    h->metaint = h->hdr_metaint > 0 && h->hdr_metaint < (1 << 20) ? h->hdr_metaint : 0;
    h->left = h->metaint;
    h->pos = offset;
    if (h->len > 0) {
        h->len += offset; /* total */
    }
    h->seekable = h->len > 0 && !h->metaint;
    return true;
}

static int raw_read(hin_t *h, uint8_t *b, int n)
{
    return esp_http_client_read(h->c, (char *)b, n);
}

/* audio bytes, ICY metadata taken out (its StreamTitle goes to the metadata) */
static int hin_read(hin_t *h, uint8_t *b, int n)
{
    if (!h->c) {
        return -1;
    }
    if (h->metaint <= 0) {
        const int r = raw_read(h, b, n);
        if (r > 0) {
            h->pos += r;
            s_bytes += (uint32_t)r;
        }
        return r;
    }
    if (h->left == 0) {
        uint8_t lb;
        if (raw_read(h, &lb, 1) != 1) {
            return 0;
        }
        int ml = lb * 16;
        if (ml) {
            char meta[4081];
            int got = 0;
            while (got < ml) {
                const int r = raw_read(h, (uint8_t *)meta + got, ml - got);
                if (r <= 0) {
                    return r;
                }
                got += r;
            }
            meta[ml] = '\0';
            char t[96];
            if (icy_title(meta, (size_t)ml, t, sizeof(t)) && t[0]) {
                /* "Artist - Title" */
                char *dash = strstr(t, " - ");
                if (dash) {
                    *dash = '\0';
                    net_audio_set_meta(NET_SRC_DLNA, dash + 3, t, NULL);
                } else {
                    net_audio_set_meta(NET_SRC_DLNA, t, "", NULL);
                }
            }
        }
        h->left = h->metaint;
    }
    const int k = n < h->left ? n : h->left;
    const int r = raw_read(h, b, k);
    if (r > 0) {
        h->left -= r;
        h->pos += r;
        s_bytes += (uint32_t)r;
    }
    return r;
}

/* ------------------------------------------------------------------ player */

typedef struct {
    hin_t in;
    const char *url;
    uint8_t *ib;     /* IBUF */
    int off, have;
    bool eof;
    uint32_t rate;
    int channels;
    uint64_t frames; /* decoded since the start / last seek */
    uint32_t base_ms;
    bool begun;
    /* PCM (WAV / L16), kept for seeks */
    uint32_t pcm_rate;
    int pcm_ch, pcm_bits;
    bool pcm_be, pcm_known;
    int64_t pcm_data_off;
} play_t;

static int16_t *s_pcm; /* 2 * 4608 */

static bool fill(play_t *p)
{
    if (p->off > IBUF / 2) {
        memmove(p->ib, p->ib + p->off, (size_t)(p->have - p->off));
        p->have -= p->off;
        p->off = 0;
    }
    if (p->eof || p->have >= IBUF) {
        return p->have > p->off;
    }
    const int r = hin_read(&p->in, p->ib + p->have, IBUF - p->have);
    if (r > 0) {
        p->have += r;
    } else {
        p->eof = true;
    }
    return p->have > p->off;
}

static void stop_cb(void)
{
    s_stop_req = true; /* another stream took the output, or STOP on the device */
}

/* frames of interleaved int16 at the stream's rate; mono is doubled; false = stop */
static bool out(play_t *p, int16_t *pcm, int frames, int ch, uint32_t rate)
{
    if (frames <= 0) {
        return true;
    }
    if (!p->begun || rate != p->rate) {
        if (!net_audio_begin(NET_SRC_DLNA, rate, BUFFER_MS, s_ctrl[0] ? s_ctrl : "DLNA", stop_cb)) {
            snprintf(s_err, sizeof(s_err), "no memory for the stream");
            return false;
        }
        p->begun = true;
        p->rate = rate;
        net_audio_set_volume_db(NET_SRC_DLNA, s_mute ? -144.0f : vol_db(s_volume));
        xSemaphoreTake(s_lock, portMAX_DELAY);
        net_audio_set_meta(NET_SRC_DLNA, s_m.title, s_m.artist, s_m.album);
        xSemaphoreGive(s_lock);
        set_state(TS_PLAYING);
    }
    if (ch == 1) {
        for (int i = frames - 1; i >= 0; i--) {
            pcm[2 * i] = pcm[2 * i + 1] = pcm[i];
        }
    }
    int done = 0;
    while (done < frames) {
        if (s_stop_req || s_play_req || s_seek_ms >= 0 || !net_audio_active(NET_SRC_DLNA)) {
            return false;
        }
        if (s_pause_req) {
            s_pause_req = false;
            net_audio_pause(NET_SRC_DLNA, true);
            set_state(TS_PAUSED);
            while (!s_resume_req && !s_stop_req && !s_play_req) {
                ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(200));
            }
            s_resume_req = false;
            net_audio_pause(NET_SRC_DLNA, false);
            if (s_stop_req || s_play_req) {
                return false;
            }
            set_state(TS_PLAYING);
        }
        done += (int)net_audio_write(NET_SRC_DLNA, pcm + 2 * done, (uint32_t)(frames - done), 500);
    }
    p->frames += (uint64_t)frames;
    const uint32_t buffered = net_audio_buffered(NET_SRC_DLNA);
    const uint64_t played = p->frames > buffered ? p->frames - buffered : 0;
    s_pos_ms = p->base_ms + (uint32_t)(played * 1000 / p->rate);
    if (s_dur_ms) {
        net_audio_set_progress(NET_SRC_DLNA, s_pos_ms / 1000, s_dur_ms / 1000);
    }
    return true;
}

static void skip_id3(play_t *p)
{
    while (fill(p) && p->have - p->off >= 10 && !memcmp(p->ib + p->off, "ID3", 3)) {
        const uint8_t *h = p->ib + p->off;
        uint32_t sz = ((uint32_t)(h[6] & 0x7F) << 21) | ((uint32_t)(h[7] & 0x7F) << 14) | ((uint32_t)(h[8] & 0x7F) << 7) |
                      (h[9] & 0x7F);
        sz += 10 + ((h[5] & 0x10) ? 10 : 0);
        while (sz > 0) {
            const int a = p->have - p->off;
            const int k = (int)sz < a ? (int)sz : a;
            p->off += k;
            sz -= (uint32_t)k;
            if (sz && !fill(p)) {
                return;
            }
        }
    }
}

static bool play_mp3(play_t *p)
{
    static EXT_RAM_BSS_ATTR mp3dec_t dec; /* player task only */
    mp3dec_init(&dec);
    skip_id3(p);
    for (;;) {
        if (p->have - p->off < 2048 && !p->eof) {
            fill(p);
        }
        if (p->have <= p->off) {
            return true; /* end */
        }
        mp3dec_frame_info_t fi;
        const int n = mp3dec_decode_frame(&dec, p->ib + p->off, p->have - p->off, s_pcm, &fi);
        if (fi.frame_bytes == 0) {
            if (p->eof) {
                return true;
            }
            if (p->have - p->off >= IBUF / 2) {
                p->off += 1; /* garbage without a frame */
            }
            fill(p);
            continue;
        }
        p->off += fi.frame_bytes;
        if (n > 0 && !out(p, s_pcm, n, fi.channels, (uint32_t)fi.hz)) {
            return false;
        }
    }
}

/* length of the ADTS frame at b (header included), 0 = no ADTS header there */
static int adts_len(const uint8_t *b, int n)
{
    if (n < 7 || b[0] != 0xFF || (b[1] & 0xF6) != 0xF0) {
        return 0;
    }
    const int len = ((b[3] & 3) << 11) | (b[4] << 3) | (b[5] >> 5);
    return len >= 7 ? len : 0;
}

/*
 * ADTS frame by frame: the decoder gets one whole frame. It used to get whatever was buffered and, on an error, the
 * stream moved on by one byte - a frame that had not fully arrived counted as an error and threw the stream out of
 * step (hundreds of errors in 10 s on a good stream, and a decoder busy on garbage).
 */
static bool play_aac(play_t *p)
{
    skip_id3(p);
    NeAACDecHandle dec = NeAACDecOpen();
    if (!dec) {
        return false;
    }
    NeAACDecConfigurationPtr c = NeAACDecGetCurrentConfiguration(dec);
    c->outputFormat = FAAD_FMT_16BIT;
    c->downMatrix = 1;
    NeAACDecSetConfiguration(dec, c);
    unsigned long rate = 0;
    unsigned char ch = 0;
    fill(p);
    const long used = NeAACDecInit(dec, p->ib + p->off, (unsigned long)(p->have - p->off), &rate, &ch);
    if (used < 0) {
        snprintf(s_err, sizeof(s_err), "AAC: no ADTS stream");
        NeAACDecClose(dec);
        return true;
    }
    p->off += (int)used;
    bool ok = true;
    /* decoding cost, logged every minute of audio */
    int64_t dec_us = 0;
    uint64_t dec_frames = 0;
    uint32_t errors = 0, skipped = 0;
    int bad_run = 0;     /* frames in a row that did not decode */
    int lost = 0;        /* bytes skipped since the last good frame */
    for (;;) {
        if (p->have - p->off < 4096 && !p->eof) {
            fill(p);
        }
        const int avail = p->have - p->off;
        if (avail < 7) {
            break;
        }
        const uint8_t *b = p->ib + p->off;
        const int fl = adts_len(b, avail);
        if (!fl) { /* out of step: on to the next sync word */
            int k = 1;
            while (k + 1 < avail && !(b[k] == 0xFF && (b[k + 1] & 0xF6) == 0xF0)) {
                k++;
            }
            p->off += k;
            skipped += (uint32_t)k;
            lost += k;
            if (lost > 256 * 1024) {
                snprintf(s_err, sizeof(s_err), "AAC: no frames in the stream");
                break;
            }
            continue;
        }
        if (fl > avail) { /* the rest of the frame is still on its way */
            if (p->eof) {
                break;
            }
            fill(p);
            continue;
        }
        NeAACDecFrameInfo fi;
        const int64_t t0 = esp_timer_get_time();
        int16_t *pcm = NeAACDecDecode(dec, &fi, p->ib + p->off, (unsigned long)fl);
        dec_us += esp_timer_get_time() - t0;
        if (fi.error) {
            errors++;
            p->off += 1; /* a sync word by chance, or a damaged frame: look for the next */
            lost++;
            if (++bad_run % 32 == 0) {
                vTaskDelay(1); /* never hold the core on garbage */
            }
            if (bad_run > 2000) {
                snprintf(s_err, sizeof(s_err), "AAC: %s", NeAACDecGetErrorMessage(fi.error));
                break;
            }
            continue;
        }
        bad_run = 0;
        lost = 0;
        p->off += fi.bytesconsumed ? (int)fi.bytesconsumed : fl;
        if (fi.samplerate && fi.channels) {
            dec_frames += fi.samples / fi.channels;
            if (dec_frames >= (uint64_t)fi.samplerate * 60) {
                ESP_LOGI(TAG, "AAC %u Hz, %u ch, type %u, SBR %u, PS %u: decoding %d %% of the time, %u errors, "
                              "%u bytes skipped",
                         (unsigned)fi.samplerate, (unsigned)fi.channels, (unsigned)fi.object_type, (unsigned)fi.sbr,
                         (unsigned)fi.ps, (int)(dec_us / 600000), (unsigned)errors, (unsigned)skipped);
                dec_us = 0;
                dec_frames = 0;
                errors = 0;
                skipped = 0;
            }
        }
        const int chn = fi.channels ? fi.channels : 1;
        const int frames = (int)(fi.samples / (unsigned long)chn);
        if (!pcm || frames <= 0 || frames > 2304) {
            continue;
        }
        if (chn == 2) {
            memcpy(s_pcm, pcm, (size_t)frames * 4);
        } else {
            for (int i = 0; i < frames; i++) {
                s_pcm[i] = pcm[i * chn];
            }
        }
        if (!out(p, s_pcm, frames, chn == 2 ? 2 : 1, fi.samplerate)) {
            ok = false;
            break;
        }
    }
    NeAACDecClose(dec);
    return ok;
}

/* dr_flac callbacks */
static size_t fl_read(void *u, void *b, size_t n)
{
    play_t *p = u;
    size_t got = 0;
    while (got < n) {
        if (p->have > p->off) {
            const size_t k = (size_t)(p->have - p->off) < n - got ? (size_t)(p->have - p->off) : n - got;
            memcpy((uint8_t *)b + got, p->ib + p->off, k);
            p->off += (int)k;
            got += k;
        } else if (!fill(p)) {
            break;
        }
    }
    return got;
}

static int64_t fl_tell_pos(play_t *p)
{
    return p->in.pos - (p->have - p->off);
}

static drflac_bool32 fl_seek(void *u, int offset, drflac_seek_origin origin)
{
    play_t *p = u;
    int64_t target = origin == DRFLAC_SEEK_CUR ? fl_tell_pos(p) + offset : origin == DRFLAC_SEEK_SET ? offset : -1;
    if (target < 0) {
        return DRFLAC_FALSE;
    }
    const int64_t cur = fl_tell_pos(p);
    if (target >= cur && target - cur < 65536) {
        /* forward: read on */
        uint8_t junk[256];
        int64_t left = target - cur;
        while (left > 0) {
            const size_t k = left > (int64_t)sizeof(junk) ? sizeof(junk) : (size_t)left;
            if (fl_read(p, junk, k) != k) {
                return DRFLAC_FALSE;
            }
            left -= (int64_t)k;
        }
        return DRFLAC_TRUE;
    }
    if (!p->in.seekable || !hin_open(&p->in, p->url, target)) {
        return DRFLAC_FALSE;
    }
    p->off = p->have = 0;
    p->eof = false;
    return DRFLAC_TRUE;
}

static drflac_bool32 fl_tell(void *u, drflac_int64 *pos)
{
    *pos = fl_tell_pos(u);
    return DRFLAC_TRUE;
}

static void *fl_malloc(size_t sz, void *u)
{
    (void)u;
    return heap_caps_malloc(sz, MALLOC_CAP_SPIRAM);
}

static void *fl_realloc(void *ptr, size_t sz, void *u)
{
    (void)u;
    return heap_caps_realloc(ptr, sz, MALLOC_CAP_SPIRAM);
}

static void fl_free(void *ptr, void *u)
{
    (void)u;
    heap_caps_free(ptr);
}

static bool play_flac(play_t *p)
{
    const drflac_allocation_callbacks al = {NULL, fl_malloc, fl_realloc, fl_free};
    drflac *f = drflac_open(fl_read, fl_seek, fl_tell, p, &al);
    if (!f) {
        snprintf(s_err, sizeof(s_err), "FLAC: cannot open");
        return true;
    }
    if (!s_dur_ms && f->totalPCMFrameCount && f->sampleRate) {
        s_dur_ms = (uint32_t)(f->totalPCMFrameCount * 1000 / f->sampleRate);
    }
    bool ok = true;
    const int ch = f->channels;
    for (;;) {
        if (s_seek_ms >= 0 && !s_stop_req && !s_play_req) {
            const uint32_t ms = (uint32_t)s_seek_ms;
            s_seek_ms = -1;
            if (drflac_seek_to_pcm_frame(f, (drflac_uint64)ms * f->sampleRate / 1000)) {
                net_audio_flush(NET_SRC_DLNA);
                p->base_ms = ms;
                p->frames = 0;
            }
        }
        const int per = ch <= 2 ? 1152 : 1152 * 2 / ch;
        static EXT_RAM_BSS_ATTR int16_t mc[2 * 1152 * 4];
        const drflac_uint64 n = drflac_read_pcm_frames_s16(f, (drflac_uint64)per, ch <= 2 ? s_pcm : mc);
        if (n == 0) {
            break;
        }
        if (ch > 2) {
            for (drflac_uint64 i = 0; i < n; i++) {
                s_pcm[2 * i] = mc[i * ch];
                s_pcm[2 * i + 1] = mc[i * ch + 1];
            }
        }
        if (!out(p, s_pcm, (int)n, ch == 1 ? 1 : 2, f->sampleRate)) {
            if (s_seek_ms >= 0 && !s_stop_req && !s_play_req) {
                continue; /* the seek is done at the top of the loop */
            }
            ok = false;
            break;
        }
    }
    drflac_close(f);
    return ok;
}

static bool play_pcm(play_t *p, bool wav)
{
    if (!p->pcm_known) {
        /* the first open: from the WAV header / the L16 content type */
        p->pcm_rate = 44100;
        p->pcm_ch = 2;
        p->pcm_bits = 16;
        p->pcm_be = !wav;
        p->pcm_data_off = 0;
        if (wav) {
            fill(p);
            size_t off;
            if (!wav_parse(p->ib + p->off, (size_t)(p->have - p->off), &p->pcm_rate, &p->pcm_ch, &p->pcm_bits, &off) ||
                (p->pcm_bits != 16 && p->pcm_bits != 24) || p->pcm_ch < 1 || p->pcm_ch > 2) {
                snprintf(s_err, sizeof(s_err), "WAV: unsupported (%d bit, %d ch)", p->pcm_bits, p->pcm_ch);
                return true;
            }
            p->off += (int)off;
            p->pcm_data_off = (int64_t)off;
            if (!s_dur_ms && p->in.len > 0) {
                s_dur_ms = (uint32_t)((uint64_t)(p->in.len - (int64_t)off) * 1000 /
                                      ((uint64_t)p->pcm_rate * p->pcm_ch * (p->pcm_bits / 8)));
            }
        } else {
            dlna_l16_params(p->in.mime, &p->pcm_rate, &p->pcm_ch);
        }
        p->pcm_known = true;
    }
    const uint32_t rate = p->pcm_rate;
    const int ch = p->pcm_ch, bits = p->pcm_bits;
    const bool be = p->pcm_be;
    const int bpf = ch * (bits / 8);
    for (;;) {
        if (p->have - p->off < bpf * 1024 && !p->eof) {
            fill(p);
        }
        int frames = (p->have - p->off) / bpf;
        if (frames <= 0) {
            break;
        }
        if (frames > 1152) {
            frames = 1152;
        }
        const uint8_t *s = p->ib + p->off;
        for (int i = 0; i < frames * ch; i++) {
            if (bits == 16) {
                s_pcm[i] = be ? (int16_t)(s[2 * i] << 8 | s[2 * i + 1]) : (int16_t)(s[2 * i] | s[2 * i + 1] << 8);
            } else {
                s_pcm[i] = (int16_t)(s[3 * i + 1] | s[3 * i + 2] << 8);
            }
        }
        p->off += frames * bpf;
        if (!out(p, s_pcm, frames, ch, rate)) {
            return false;
        }
    }
    return true;
}

/* bytes to start from for a seek (CBR estimate / exact for PCM); -1 = cannot */
static int64_t seek_offset(const play_t *p, dlna_fmt_t f, uint32_t ms)
{
    if (!p->in.seekable || !s_dur_ms || p->in.len <= 0) {
        return -1;
    }
    if ((f == DLNA_FMT_WAV || f == DLNA_FMT_L16) && p->pcm_known) {
        const int64_t bpf = (int64_t)p->pcm_ch * (p->pcm_bits / 8);
        return p->pcm_data_off + (int64_t)ms * p->pcm_rate / 1000 * bpf;
    }
    if (f == DLNA_FMT_MP3 || f == DLNA_FMT_AAC) {
        return (int64_t)((double)p->in.len * ms / s_dur_ms); /* constant bit rate estimate */
    }
    return -1;
}

static void play_one(const char *url)
{
    static EXT_RAM_BSS_ATTR play_t p;
    memset(&p, 0, sizeof(p));
    p.ib = heap_caps_malloc(IBUF, MALLOC_CAP_SPIRAM);
    if (!p.ib) {
        return;
    }
    p.url = url;
    s_err[0] = '\0';
    s_bytes = 0;
    s_pos_ms = 0;
    int64_t start = 0;
    dlna_fmt_t f = DLNA_FMT_UNKNOWN;
    for (;;) {
        if (!hin_open(&p.in, url, start)) {
            if (!s_err[0]) {
                snprintf(s_err, sizeof(s_err), "cannot open the URL");
            }
            break;
        }
        p.off = p.have = 0;
        p.eof = false;
        p.frames = 0;
        fill(&p);
        if (f == DLNA_FMT_UNKNOWN) {
            f = dlna_format(p.in.mime, url, p.ib, (size_t)p.have);
            snprintf(s_fmt, sizeof(s_fmt), "%s", dlna_fmt_name(f));
            ESP_LOGI(TAG, "%s (%s, %lld bytes%s)", dlna_fmt_name(f), p.in.mime, (long long)p.in.len,
                     p.in.metaint ? ", ICY" : "");
        }
        bool more;
        switch (f) {
        case DLNA_FMT_MP3:
            more = play_mp3(&p);
            break;
        case DLNA_FMT_AAC:
            more = play_aac(&p);
            break;
        case DLNA_FMT_FLAC:
            more = play_flac(&p);
            break;
        case DLNA_FMT_WAV:
            more = play_pcm(&p, true);
            break;
        case DLNA_FMT_L16:
            more = play_pcm(&p, false);
            break;
        default:
            snprintf(s_err, sizeof(s_err), "%s is not supported", dlna_fmt_name(f));
            more = true;
            break;
        }
        (void)more;
        if (s_seek_ms >= 0 && !s_stop_req && !s_play_req) {
            const uint32_t ms = (uint32_t)s_seek_ms;
            s_seek_ms = -1;
            const int64_t o = seek_offset(&p, f, ms);
            if (o >= 0) {
                start = o;
                p.base_ms = ms;
                net_audio_flush(NET_SRC_DLNA);
                continue;
            }
        }
        break;
    }
    hin_close(&p.in);
    heap_caps_free(p.ib);
    p.ib = NULL;
    /* let the buffer play out unless it was stopped */
    if (!s_stop_req && !s_play_req && p.begun) {
        for (int i = 0; i < 100 && net_audio_buffered(NET_SRC_DLNA) > 0 && net_audio_active(NET_SRC_DLNA); i++) {
            vTaskDelay(pdMS_TO_TICKS(50));
        }
    }
}

static void player_task(void *arg)
{
    (void)arg;
    static EXT_RAM_BSS_ATTR char url[URI_MAX];
    for (;;) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(500));
        if (s_stop_req) {
            s_stop_req = false;
            net_audio_end(NET_SRC_DLNA);
            if (s_ts != TS_NO_MEDIA) {
                set_state(TS_STOPPED);
            }
        }
        if (!s_play_req) {
            continue;
        }
        s_play_req = false;
        s_seek_ms = -1;
        xSemaphoreTake(s_lock, portMAX_DELAY);
        snprintf(url, sizeof(url), "%s", s_uri);
        xSemaphoreGive(s_lock);
        if (!url[0]) {
            continue;
        }
        set_state(TS_TRANSITIONING);
        msglog_add(MSG_SYS, "DLNA: playing for %s", s_ctrl[0] ? s_ctrl : "?");
        play_one(url);
        if (s_play_req) {
            continue; /* a new URI: the next round plays it */
        }
        const bool stopped = s_stop_req;
        s_stop_req = false;
        /* the next track (SetNextAVTransportURI), unless stopped */
        bool next = false;
        if (!stopped && !s_err[0]) {
            xSemaphoreTake(s_lock, portMAX_DELAY);
            if (s_next_uri[0]) {
                snprintf(s_uri, URI_MAX, "%s", s_next_uri);
                snprintf(s_meta, META_MAX, "%s", s_next_meta);
                s_next_uri[0] = s_next_meta[0] = '\0';
                dlna_didl_meta(s_meta, strlen(s_meta), &s_m);
                s_dur_ms = s_m.duration_ms;
                next = true;
            }
            xSemaphoreGive(s_lock);
        }
        if (next) {
            s_play_req = true;
            xTaskNotifyGive(s_player);
            continue;
        }
        net_audio_end(NET_SRC_DLNA);
        if (s_err[0]) {
            msglog_add(MSG_SYS, "DLNA: %s", s_err);
        }
        set_state(TS_STOPPED);
    }
}

/* ------------------------------------------------------------------ start */

static void register_handlers(void)
{
    httpd_handle_t h = web_server_httpd();
    if (!h || s_handlers) {
        return;
    }
    static const char *const path[SVC_COUNT] = {"avt", "rc", "cm"};
    static char uris[SVC_COUNT][4][24];
    httpd_uri_t u = {.uri = "/dlna/desc.xml", .method = HTTP_GET, .handler = h_desc};
    httpd_register_uri_handler(h, &u);
    for (int i = 0; i < SVC_COUNT; i++) {
        snprintf(uris[i][0], sizeof(uris[i][0]), "/dlna/%s.xml", path[i]);
        snprintf(uris[i][1], sizeof(uris[i][1]), "/dlna/%s/ctrl", path[i]);
        snprintf(uris[i][2], sizeof(uris[i][2]), "/dlna/%s/evt", path[i]);
        httpd_uri_t a = {.uri = uris[i][0], .method = HTTP_GET, .handler = h_scpd, .user_ctx = (void *)(intptr_t)i};
        httpd_uri_t b = {.uri = uris[i][1], .method = HTTP_POST, .handler = h_ctrl, .user_ctx = (void *)(intptr_t)i};
        httpd_uri_t c = {.uri = uris[i][2], .method = HTTP_SUBSCRIBE, .handler = h_sub, .user_ctx = (void *)(intptr_t)i};
        httpd_uri_t d = {.uri = uris[i][2], .method = HTTP_UNSUBSCRIBE, .handler = h_unsub, .user_ctx = (void *)(intptr_t)i};
        httpd_register_uri_handler(h, &a);
        httpd_register_uri_handler(h, &b);
        httpd_register_uri_handler(h, &c);
        httpd_register_uri_handler(h, &d);
    }
    s_handlers = true;
}

static void on_ip(bool up, const char *ip)
{
    if (!up) {
        return;
    }
    snprintf(s_ip, sizeof(s_ip), "%s", ip);
    wifi_status_t ws;
    wifi_manager_get_status(&ws);
    unsigned m[6] = {0};
    sscanf(ws.mac, "%x:%x:%x:%x:%x:%x", &m[0], &m[1], &m[2], &m[3], &m[4], &m[5]);
    snprintf(s_uuid, sizeof(s_uuid), "uuid:73647237-6200-4d52-8000-%02x%02x%02x%02x%02x%02x", m[0], m[1], m[2], m[3],
             m[4], m[5]);
    register_handlers();
}

void dlna_set_enabled(bool on)
{
    s_enabled = on;
    nvs_handle_t h;
    if (nvs_open("dlna", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, "on", on ? 1 : 0);
        nvs_commit(h);
        nvs_close(h);
    }
    if (!on) {
        dlna_stop();
    }
}

void dlna_get_status(dlna_status_t *o)
{
    memset(o, 0, sizeof(*o));
    o->enabled = s_enabled;
    o->running = s_running;
    snprintf(o->state, sizeof(o->state), "%s", k_ts_name[s_ts]);
    if (s_lock) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        snprintf(o->uri, sizeof(o->uri), "%s", s_uri ? s_uri : "");
        for (int i = 0; i < MAX_SUBS; i++) {
            o->subscribers += s_subs[i].used;
        }
        xSemaphoreGive(s_lock);
    }
    snprintf(o->format, sizeof(o->format), "%s", s_fmt);
    snprintf(o->error, sizeof(o->error), "%s", s_err);
    snprintf(o->controller, sizeof(o->controller), "%s", s_ctrl);
    o->bytes = s_bytes;
}

bool dlna_play_url(const char *url, const char *title)
{
    if (!s_player || !url || strncmp(url, "http", 4) != 0) {
        return false;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    snprintf(s_uri, URI_MAX, "%s", url);
    s_meta[0] = '\0';
    memset(&s_m, 0, sizeof(s_m));
    if (title) {
        snprintf(s_m.title, sizeof(s_m.title), "%s", title);
    }
    s_dur_ms = 0;
    s_uri_gen++;
    xSemaphoreGive(s_lock);
    snprintf(s_ctrl, sizeof(s_ctrl), "this device");
    s_play_req = true;
    set_state(TS_TRANSITIONING);
    xTaskNotifyGive(s_player);
    return true;
}

void dlna_stop(void)
{
    s_stop_req = true;
    if (s_player) {
        xTaskNotifyGive(s_player);
    }
}

void dlna_init(void)
{
    if (s_player) {
        return;
    }
    nvs_handle_t h;
    if (nvs_open("dlna", NVS_READONLY, &h) == ESP_OK) {
        uint8_t v;
        if (nvs_get_u8(h, "on", &v) == ESP_OK) {
            s_enabled = v != 0;
        }
        nvs_close(h);
    }
    s_lock = xSemaphoreCreateMutex();
    s_uri = heap_caps_calloc(1, URI_MAX, MALLOC_CAP_SPIRAM);
    s_next_uri = heap_caps_calloc(1, URI_MAX, MALLOC_CAP_SPIRAM);
    s_meta = heap_caps_calloc(1, META_MAX, MALLOC_CAP_SPIRAM);
    s_next_meta = heap_caps_calloc(1, META_MAX, MALLOC_CAP_SPIRAM);
    s_body = heap_caps_malloc(BODY_MAX, MALLOC_CAP_SPIRAM);
    s_resp = heap_caps_malloc(BODY_MAX, MALLOC_CAP_SPIRAM);
    s_evt = heap_caps_malloc(8192, MALLOC_CAP_SPIRAM);
    s_pcm = heap_caps_malloc(2 * 4608 * sizeof(int16_t), MALLOC_CAP_SPIRAM);
    s_scpd[SVC_AVT] = build_scpd(k_avt_acts, k_avt_vars);
    s_scpd[SVC_RC] = build_scpd(k_rc_acts, k_rc_vars);
    s_scpd[SVC_CM] = build_scpd(k_cm_acts, k_cm_vars);
    if (!s_lock || !s_uri || !s_next_uri || !s_meta || !s_next_meta || !s_body || !s_resp || !s_evt || !s_pcm ||
        !s_scpd[0] || !s_scpd[1] || !s_scpd[2]) {
        ESP_LOGE(TAG, "out of memory - no DLNA");
        return;
    }
    /* minimp3 keeps ~16 KB of scratch on the stack; FAAD2's HE-AAC v2 path (SBR + parametric stereo, common on web
     * radio) ~60 KB more: 28 KB overflowed on such a stream (stack protection fault). As dab_player.c: 96 KB, PSRAM. */
    /* priority below the LVGL task (6): a decoder busy on a bad stream must not freeze the screen; the network
     * buffer (BUFFER_MS) carries the sound over the screen's work */
    if (xTaskCreatePinnedToCoreWithCaps(player_task, "dlna_play", 96 * 1024, NULL, 5, &s_player, 0,
                                        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS ||
        xTaskCreatePinnedToCoreWithCaps(ssdp_task, "dlna_ssdp", 8 * 1024, NULL, 5, &s_ssdp_task, 0,
                                        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS) {
        ESP_LOGE(TAG, "no task - no DLNA");
        return;
    }
    wifi_manager_on_ip(on_ip);
    ESP_LOGI(TAG, "DLNA renderer %s", s_enabled ? "on" : "off");
}
