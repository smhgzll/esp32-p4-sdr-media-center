/*
 * Host tests of the Wi-Fi helpers (main/wifi_util.c): scan merge and order, signal bars, password rules,
 * disconnect reasons, saved-network list (MRU, eviction, delete, sanitize), pick and back-off.
 *
 * cc -O2 -Wall -I ../../main test_wifi.c ../../main/wifi_util.c -o test_wifi && ./test_wifi
 */
#include <stdio.h>
#include <string.h>

#include "wifi_util.h"

static int g_fail, g_pass;

#define CHECK(cond, ...)                                                                            \
    do {                                                                                            \
        if (cond) {                                                                                 \
            g_pass++;                                                                               \
        } else {                                                                                    \
            g_fail++;                                                                               \
            printf("  FAIL %s:%d: ", __FILE__, __LINE__);                                           \
            printf(__VA_ARGS__);                                                                    \
            printf("\n");                                                                           \
        }                                                                                           \
    } while (0)

static wifi_ap_t ap(const char *ssid, int rssi, int ch, wifi_sec_t sec)
{
    wifi_ap_t a;
    memset(&a, 0, sizeof(a));
    snprintf(a.ssid, sizeof(a.ssid), "%s", ssid);
    a.rssi = (int8_t)rssi;
    a.channel = (uint8_t)ch;
    a.sec = (uint8_t)sec;
    return a;
}

static void test_merge(void)
{
    wifi_ap_t in[8] = {ap("Home", -70, 1, WIFI_SEC_WPA2), ap("", -40, 6, WIFI_SEC_WPA2), ap("Cafe", -50, 11, WIFI_SEC_OPEN),
                       ap("Home", -48, 6, WIFI_SEC_WPA2), ap("Neighbour", -88, 3, WIFI_SEC_WPA3),
                       ap("Cafe", -80, 1, WIFI_SEC_OPEN)};
    wifi_ap_t out[8];
    int m = wifi_aps_merge(in, 6, out, 8);
    CHECK(m == 3, "merged count %d", m);
    CHECK(!strcmp(out[0].ssid, "Home") && out[0].rssi == -48 && out[0].channel == 6, "strongest Home first: %s %d",
          out[0].ssid, out[0].rssi);
    CHECK(!strcmp(out[1].ssid, "Cafe") && out[1].rssi == -50, "Cafe second");
    CHECK(!strcmp(out[2].ssid, "Neighbour"), "weakest last");
    for (int i = 0; i < m; i++) {
        CHECK(out[i].ssid[0] != '\0', "no hidden SSID in the list");
    }

    /* capacity: the weakest drop out */
    wifi_ap_t many[10];
    for (int i = 0; i < 10; i++) {
        char n[8];
        snprintf(n, sizeof(n), "N%d", i);
        many[i] = ap(n, -90 + i * 5, 1, WIFI_SEC_WPA2);
    }
    m = wifi_aps_merge(many, 10, out, 4);
    CHECK(m == 4, "capped at 4: %d", m);
    CHECK(!strcmp(out[0].ssid, "N9") && !strcmp(out[3].ssid, "N6"), "the 4 strongest kept: %s..%s", out[0].ssid,
          out[3].ssid);

    /* 32-byte SSID (no terminator in the radio's field) */
    wifi_ap_t l = ap("", -60, 1, WIFI_SEC_WPA2);
    memset(l.ssid, 'A', 32);
    l.ssid[32] = '\0';
    m = wifi_aps_merge(&l, 1, out, 8);
    CHECK(m == 1 && strlen(out[0].ssid) == 32, "32-byte SSID kept");
}

static void test_mark(void)
{
    wifi_saved_t s;
    wifi_saved_init(&s);
    wifi_saved_put(&s, "Saved", "password1");
    wifi_ap_t a[4] = {ap("Strong", -40, 1, WIFI_SEC_WPA2), ap("Saved", -80, 6, WIFI_SEC_WPA2),
                      ap("Now", -70, 11, WIFI_SEC_WPA2), ap("Other", -60, 3, WIFI_SEC_OPEN)};
    wifi_aps_mark(a, 4, &s, "Now");
    CHECK(!strcmp(a[0].ssid, "Now") && (a[0].flags & WIFI_AP_CONNECTED), "connected first: %s", a[0].ssid);
    CHECK(!strcmp(a[1].ssid, "Saved") && (a[1].flags & WIFI_AP_SAVED), "saved second: %s", a[1].ssid);
    CHECK(!strcmp(a[2].ssid, "Strong") && !strcmp(a[3].ssid, "Other"), "rest by signal: %s %s", a[2].ssid, a[3].ssid);
    CHECK(a[2].flags == 0, "no flags on an unknown network");
    wifi_aps_mark(a, 4, NULL, NULL);
    CHECK(!strcmp(a[0].ssid, "Strong"), "no saved / connected: by signal");
}

static void test_bars_and_names(void)
{
    CHECK(wifi_rssi_bars(-30) == 4 && wifi_rssi_bars(-55) == 4, "4 bars");
    CHECK(wifi_rssi_bars(-56) == 3 && wifi_rssi_bars(-65) == 3, "3 bars");
    CHECK(wifi_rssi_bars(-75) == 2 && wifi_rssi_bars(-85) == 1 && wifi_rssi_bars(-86) == 0, "2/1/0 bars");
    for (int i = 0; i < WIFI_SEC_COUNT; i++) {
        CHECK(wifi_sec_name((wifi_sec_t)i)[0] != '?', "name for security %d", i);
    }
    CHECK(!strcmp(wifi_sec_name((wifi_sec_t)99), "?"), "unknown security");
    CHECK(wifi_sec_needs_pass(WIFI_SEC_WPA2) && !wifi_sec_needs_pass(WIFI_SEC_OPEN) &&
              !wifi_sec_needs_pass(WIFI_SEC_OWE),
          "needs password");
}

static void test_pass(void)
{
    const char *why;
    CHECK(wifi_pass_ok(WIFI_SEC_OPEN, "", &why), "open: no password");
    CHECK(!wifi_pass_ok(WIFI_SEC_WPA2, "1234567", &why) && why[0], "WPA2: 7 chars refused (%s)", why);
    CHECK(wifi_pass_ok(WIFI_SEC_WPA2, "12345678", &why), "WPA2: 8 chars ok");
    char p63[64], p64[65];
    memset(p63, 'x', 63);
    p63[63] = '\0';
    memset(p64, 'a', 64);
    p64[64] = '\0';
    CHECK(wifi_pass_ok(WIFI_SEC_WPA3, p63, &why), "63 chars ok");
    CHECK(wifi_pass_ok(WIFI_SEC_WPA2, p64, &why), "64 hex = PSK ok");
    p64[10] = 'z';
    CHECK(!wifi_pass_ok(WIFI_SEC_WPA2, p64, &why), "64 non-hex refused");
    CHECK(wifi_pass_ok(WIFI_SEC_WEP, "abcde", NULL) && wifi_pass_ok(WIFI_SEC_WEP, "0123456789", NULL) &&
              !wifi_pass_ok(WIFI_SEC_WEP, "abcdef", NULL) && !wifi_pass_ok(WIFI_SEC_WEP, "012345678g", NULL),
          "WEP lengths");
    CHECK(!wifi_pass_ok(WIFI_SEC_ENTERPRISE, "whatever1", &why) && strstr(why, "Enterprise"), "enterprise refused");
    CHECK(wifi_pass_ok(WIFI_SEC_WPA2, "pass with spaces ok", NULL), "spaces allowed");
    CHECK(wifi_ssid_ok("a") && !wifi_ssid_ok("") && !wifi_ssid_ok(NULL), "ssid length");
    char s33[34];
    memset(s33, 's', 33);
    s33[33] = '\0';
    CHECK(!wifi_ssid_ok(s33), "33-byte ssid refused");
}

static void test_reasons(void)
{
    CHECK(!strcmp(wifi_reason_text(15), "wrong password") && !strcmp(wifi_reason_text(204), "wrong password"),
          "handshake timeout = wrong password");
    CHECK(!strcmp(wifi_reason_text(201), "network not found"), "201");
    CHECK(wifi_reason_text(9999)[0] != '\0', "unknown reason has a text");
    CHECK(wifi_reason_is_auth(15) && wifi_reason_is_auth(202) && !wifi_reason_is_auth(201) && !wifi_reason_is_auth(200),
          "auth reasons");
    CHECK(wifi_reason_is_not_found(201) && !wifi_reason_is_not_found(15), "not found reasons");
}

static void test_saved(void)
{
    wifi_saved_t s;
    wifi_saved_init(&s);
    CHECK(s.n == 0 && s.magic == WIFI_SAVED_MAGIC, "init");
    CHECK(wifi_saved_put(&s, "A", "aaaaaaaa"), "put A");
    CHECK(wifi_saved_put(&s, "B", "bbbbbbbb"), "put B");
    CHECK(s.n == 2 && !strcmp(s.c[0].ssid, "B") && !strcmp(s.c[1].ssid, "A"), "MRU order B A");
    CHECK(wifi_saved_put(&s, "A", "newpass1"), "update A");
    CHECK(s.n == 2 && !strcmp(s.c[0].ssid, "A") && !strcmp(s.c[0].pass, "newpass1"), "A updated and in front");
    wifi_saved_touch(&s, "B");
    CHECK(!strcmp(s.c[0].ssid, "B"), "touch moves to front");
    wifi_saved_touch(&s, "missing");
    CHECK(!strcmp(s.c[0].ssid, "B") && s.n == 2, "touch of unknown is a no-op");

    for (int i = 0; i < WIFI_MAX_SAVED + 2; i++) {
        char n[8];
        snprintf(n, sizeof(n), "N%d", i);
        wifi_saved_put(&s, n, "password");
    }
    CHECK(s.n == WIFI_MAX_SAVED, "capped at %d: %u", WIFI_MAX_SAVED, (unsigned)s.n);
    char last[8];
    snprintf(last, sizeof(last), "N%d", WIFI_MAX_SAVED + 1);
    CHECK(!strcmp(s.c[0].ssid, last), "newest in front: %s", s.c[0].ssid);
    CHECK(wifi_saved_find(&s, "A") < 0 && wifi_saved_find(&s, "B") < 0, "oldest evicted");
    CHECK(wifi_saved_find(&s, "N2") >= 0, "N2 still there");

    CHECK(wifi_saved_del(&s, "N2") && s.n == WIFI_MAX_SAVED - 1 && wifi_saved_find(&s, "N2") < 0, "delete N2");
    CHECK(!wifi_saved_del(&s, "N2"), "delete twice");
    CHECK(s.c[s.n].ssid[0] == '\0' && s.c[s.n].pass[0] == '\0', "freed slot wiped");

    CHECK(!wifi_saved_put(&s, "", "x"), "empty ssid refused");
    char p65[66];
    memset(p65, 'p', 65);
    p65[65] = '\0';
    CHECK(!wifi_saved_put(&s, "Long", p65), "65-char password refused");
    CHECK(wifi_saved_put(&s, "Open", NULL) && !strcmp(s.c[0].pass, ""), "open network saved without password");

    /* sanitize */
    wifi_saved_t bad;
    memset(&bad, 0x41, sizeof(bad));
    CHECK(!wifi_saved_sanitize(&bad) && bad.n == 0, "garbage reset");
    wifi_saved_t ok = s;
    ok.c[1].ssid[0] = '\0'; /* a hole */
    const uint32_t n0 = ok.n;
    CHECK(wifi_saved_sanitize(&ok) && ok.n == n0 - 1, "hole removed: %u -> %u", (unsigned)n0, (unsigned)ok.n);
    ok.n = WIFI_MAX_SAVED + 1;
    CHECK(!wifi_saved_sanitize(&ok) && ok.n == 0, "count too big -> reset");
}

static void test_pick_backoff(void)
{
    wifi_saved_t s;
    wifi_saved_init(&s);
    CHECK(wifi_pick_saved(&s, NULL, 0, 0) == -1, "nothing saved");
    wifi_saved_put(&s, "Far", "password");
    wifi_saved_put(&s, "Home", "password");
    wifi_saved_put(&s, "Office", "password"); /* order: Office Home Far */
    wifi_ap_t a[2] = {ap("Far", -50, 1, WIFI_SEC_WPA2), ap("Home", -80, 6, WIFI_SEC_WPA2)};
    int i = wifi_pick_saved(&s, a, 2, 0);
    CHECK(i >= 0 && !strcmp(s.c[i].ssid, "Home"), "most recent visible: %s", i >= 0 ? s.c[i].ssid : "-");
    i = wifi_pick_saved(&s, a, 2, 1u << 1);
    CHECK(i >= 0 && !strcmp(s.c[i].ssid, "Far"), "skip Home -> Far");
    CHECK(wifi_pick_saved(&s, a, 2, (1u << 1) | (1u << 2)) == -1, "all visible skipped");
    CHECK(wifi_pick_saved(&s, NULL, 0, 0) == 0, "no scan: most recent");
    CHECK(wifi_pick_saved(&s, NULL, 0, 1) == 1, "no scan, first skipped");

    CHECK(wifi_backoff_ms(0) == 2000 && wifi_backoff_ms(1) == 4000 && wifi_backoff_ms(4) == 32000, "doubling");
    CHECK(wifi_backoff_ms(5) == 60000 && wifi_backoff_ms(100) == 60000 && wifi_backoff_ms(0xFFFFFFFFu) == 60000,
          "capped at 60 s");
}

int main(void)
{
    test_merge();
    test_mark();
    test_bars_and_names();
    test_pass();
    test_reasons();
    test_saved();
    test_pick_backoff();
    printf("%s: %d passed, %d failed\n", g_fail ? "FAIL" : "OK", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
