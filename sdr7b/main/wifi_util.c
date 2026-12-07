#include "wifi_util.h"

#include <ctype.h>
#include <string.h>

static void copy_str(char *dst, size_t cap, const char *src)
{
    size_t n = src ? strnlen(src, cap - 1) : 0;
    memcpy(dst, src ? src : "", n);
    dst[n] = '\0';
}

int wifi_aps_merge(const wifi_ap_t *in, int n, wifi_ap_t *out, int max)
{
    int m = 0;
    for (int i = 0; i < n; i++) {
        if (!in[i].ssid[0]) {
            continue; /* hidden network: joined only by name */
        }
        int j = 0;
        while (j < m && strncmp(out[j].ssid, in[i].ssid, WIFI_SSID_MAX) != 0) {
            j++;
        }
        if (j < m) {
            if (in[i].rssi > out[j].rssi) {
                out[j] = in[i]; /* the same network on another access point / band: keep the strongest */
            }
            continue;
        }
        if (m < max) {
            out[m] = in[i];
            out[m].ssid[WIFI_SSID_MAX] = '\0';
            m++;
        } else {
            /* full: replace the weakest if this one is stronger */
            int w = 0;
            for (int k = 1; k < m; k++) {
                if (out[k].rssi < out[w].rssi) {
                    w = k;
                }
            }
            if (m > 0 && in[i].rssi > out[w].rssi) {
                out[w] = in[i];
                out[w].ssid[WIFI_SSID_MAX] = '\0';
            }
        }
    }
    /* insertion sort, strongest first (stable) */
    for (int i = 1; i < m; i++) {
        wifi_ap_t t = out[i];
        int j = i - 1;
        while (j >= 0 && out[j].rssi < t.rssi) {
            out[j + 1] = out[j];
            j--;
        }
        out[j + 1] = t;
    }
    return m;
}

static int rank(const wifi_ap_t *a)
{
    return (a->flags & WIFI_AP_CONNECTED) ? 0 : (a->flags & WIFI_AP_SAVED) ? 1 : 2;
}

void wifi_aps_mark(wifi_ap_t *aps, int n, const wifi_saved_t *saved, const char *connected_ssid)
{
    for (int i = 0; i < n; i++) {
        aps[i].flags = 0;
        if (saved && wifi_saved_find(saved, aps[i].ssid) >= 0) {
            aps[i].flags |= WIFI_AP_SAVED;
        }
        if (connected_ssid && connected_ssid[0] && !strncmp(aps[i].ssid, connected_ssid, WIFI_SSID_MAX)) {
            aps[i].flags |= WIFI_AP_CONNECTED;
        }
    }
    for (int i = 1; i < n; i++) {
        wifi_ap_t t = aps[i];
        int j = i - 1;
        while (j >= 0 && (rank(&aps[j]) > rank(&t) || (rank(&aps[j]) == rank(&t) && aps[j].rssi < t.rssi))) {
            aps[j + 1] = aps[j];
            j--;
        }
        aps[j + 1] = t;
    }
}

int wifi_rssi_bars(int rssi)
{
    if (rssi >= -55) {
        return 4;
    }
    if (rssi >= -65) {
        return 3;
    }
    if (rssi >= -75) {
        return 2;
    }
    if (rssi >= -85) {
        return 1;
    }
    return 0;
}

const char *wifi_sec_name(wifi_sec_t s)
{
    static const char *n[WIFI_SEC_COUNT] = {"open", "WEP", "WPA", "WPA2", "WPA3", "OWE", "Enterprise", "other"};
    return (unsigned)s < WIFI_SEC_COUNT ? n[s] : "?";
}

bool wifi_sec_needs_pass(wifi_sec_t s)
{
    return s == WIFI_SEC_WEP || s == WIFI_SEC_WPA || s == WIFI_SEC_WPA2 || s == WIFI_SEC_WPA3 ||
           s == WIFI_SEC_OTHER;
}

static bool all_hex(const char *p, size_t n)
{
    for (size_t i = 0; i < n; i++) {
        if (!isxdigit((unsigned char)p[i])) {
            return false;
        }
    }
    return true;
}

bool wifi_pass_ok(wifi_sec_t s, const char *pass, const char **why)
{
    const char *dummy;
    if (!why) {
        why = &dummy;
    }
    *why = "";
    const size_t n = pass ? strlen(pass) : 0;
    switch (s) {
    case WIFI_SEC_OPEN:
    case WIFI_SEC_OWE:
        return true; /* no password (ignored) */
    case WIFI_SEC_ENTERPRISE:
        *why = "802.1X (Enterprise) networks are not supported";
        return false;
    case WIFI_SEC_WEP:
        if (n == 5 || n == 13 || ((n == 10 || n == 26) && all_hex(pass, n))) {
            return true;
        }
        *why = "WEP key: 5 or 13 characters, or 10 or 26 hex digits";
        return false;
    case WIFI_SEC_OTHER:
        if (n == 0 || n <= WIFI_PASS_MAX) {
            return true; /* unknown security: let the network decide */
        }
        *why = "Too long (max. 64 characters)";
        return false;
    default: /* WPA / WPA2 / WPA3 */
        if (n >= 8 && n <= 63) {
            return true;
        }
        if (n == 64 && all_hex(pass, n)) {
            return true; /* raw PSK */
        }
        *why = n < 8 ? "The password has at least 8 characters" : "Too long (max. 63 characters)";
        return false;
    }
}

bool wifi_ssid_ok(const char *ssid)
{
    return ssid && ssid[0] && strlen(ssid) <= WIFI_SSID_MAX;
}

const char *wifi_reason_text(int r)
{
    switch (r) {
    case 0:
        return "";
    case 2:
        return "authentication expired";
    case 3:
    case 8:
    case 36:
        return "disconnected";
    case 4:
        return "disconnected (inactive)";
    case 5:
        return "the access point is full";
    case 14:
        return "security error (MIC failure)";
    case 15:
    case 204:
        return "wrong password";
    case 23:
        return "802.1X authentication failed";
    case 34:
        return "signal too weak";
    case 39:
        return "timeout";
    case 200:
        return "signal lost";
    case 201:
        return "network not found";
    case 202:
        return "authentication failed (wrong password?)";
    case 203:
        return "association failed";
    case 205:
        return "connection failed";
    case 207:
        return "roaming";
    case 210:
        return "network not found with this security";
    case 211:
        return "the network's security is too weak";
    case 212:
        return "signal too weak";
    default:
        return "disconnected";
    }
}

bool wifi_reason_is_auth(int r)
{
    return r == 15 || r == 204 || r == 202 || r == 23 || r == 14;
}

bool wifi_reason_is_not_found(int r)
{
    return r == 201 || r == 210;
}

void wifi_saved_init(wifi_saved_t *s)
{
    memset(s, 0, sizeof(*s));
    s->magic = WIFI_SAVED_MAGIC;
}

bool wifi_saved_sanitize(wifi_saved_t *s)
{
    if (s->magic != WIFI_SAVED_MAGIC || s->n > WIFI_MAX_SAVED) {
        wifi_saved_init(s);
        return false;
    }
    uint32_t w = 0;
    for (uint32_t i = 0; i < s->n; i++) {
        s->c[i].ssid[WIFI_SSID_MAX] = '\0';
        s->c[i].pass[WIFI_PASS_MAX] = '\0';
        if (s->c[i].ssid[0]) {
            s->c[w++] = s->c[i];
        }
    }
    for (uint32_t i = w; i < WIFI_MAX_SAVED; i++) {
        memset(&s->c[i], 0, sizeof(s->c[i]));
    }
    s->n = w;
    return true;
}

int wifi_saved_find(const wifi_saved_t *s, const char *ssid)
{
    if (!ssid || !ssid[0]) {
        return -1;
    }
    for (uint32_t i = 0; i < s->n; i++) {
        if (!strncmp(s->c[i].ssid, ssid, WIFI_SSID_MAX + 1)) {
            return (int)i;
        }
    }
    return -1;
}

static void move_front(wifi_saved_t *s, int i)
{
    if (i <= 0) {
        return;
    }
    wifi_cred_t t = s->c[i];
    memmove(&s->c[1], &s->c[0], (size_t)i * sizeof(wifi_cred_t));
    s->c[0] = t;
}

bool wifi_saved_put(wifi_saved_t *s, const char *ssid, const char *pass)
{
    if (!wifi_ssid_ok(ssid) || (pass && strlen(pass) > WIFI_PASS_MAX)) {
        return false;
    }
    int i = wifi_saved_find(s, ssid);
    if (i < 0) {
        if (s->n < WIFI_MAX_SAVED) {
            s->n++;
        }
        i = (int)s->n - 1; /* a new slot, or the oldest one when full */
    }
    copy_str(s->c[i].ssid, sizeof(s->c[i].ssid), ssid);
    memset(s->c[i].pass, 0, sizeof(s->c[i].pass));
    copy_str(s->c[i].pass, sizeof(s->c[i].pass), pass);
    move_front(s, i);
    return true;
}

void wifi_saved_touch(wifi_saved_t *s, const char *ssid)
{
    move_front(s, wifi_saved_find(s, ssid));
}

bool wifi_saved_del(wifi_saved_t *s, const char *ssid)
{
    const int i = wifi_saved_find(s, ssid);
    if (i < 0) {
        return false;
    }
    memmove(&s->c[i], &s->c[i + 1], (s->n - (uint32_t)i - 1) * sizeof(wifi_cred_t));
    s->n--;
    memset(&s->c[s->n], 0, sizeof(wifi_cred_t)); /* no password left behind */
    return true;
}

int wifi_pick_saved(const wifi_saved_t *s, const wifi_ap_t *aps, int n, uint32_t skip)
{
    for (uint32_t i = 0; i < s->n; i++) {
        if (skip & (1u << i)) {
            continue;
        }
        if (!aps || n <= 0) {
            return (int)i;
        }
        for (int k = 0; k < n; k++) {
            if (!strncmp(aps[k].ssid, s->c[i].ssid, WIFI_SSID_MAX + 1)) {
                return (int)i;
            }
        }
    }
    return -1;
}

uint32_t wifi_backoff_ms(uint32_t attempt)
{
    uint32_t d = WIFI_BACKOFF_MIN_MS;
    while (attempt-- > 0 && d < WIFI_BACKOFF_MAX_MS) {
        d *= 2;
    }
    return d > WIFI_BACKOFF_MAX_MS ? WIFI_BACKOFF_MAX_MS : d;
}
