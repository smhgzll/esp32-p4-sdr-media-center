/*
 * Host test for main/ais.c: builds real AIS frames (CRC, bit stuffing, flags,
 * NRZI), GMSK-modulates them (BT 0.4, 9600 Bd, +-2.4 kHz) onto channel A/B
 * offsets in a 960 kS/s CU8 stream with noise, carrier error and random
 * amplitude, and checks the decoded vessel table.
 *
 *   cc -O2 -Wall -Wextra -I stubs -I ../../main test_ais.c ../../main/ais.c ../../main/dsp_util.c \
 *      stubs/msglog_stub.c -lm -o test_ais && ./test_ais
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <time.h>
#include "ais.h"
#include "msglog.h"

#define FS 960000
#define SPS 100                 /* samples per symbol at 960k */
#define DEV 2400.0
#define BT 0.4

extern msg_entry_t g_msgs[512];
extern size_t g_msg_count;

/* ---------------- deterministic RNG ---------------- */
static uint64_t s_rng = 0x1234567887654321ull;
static double urand(void) {
    s_rng ^= s_rng << 13; s_rng ^= s_rng >> 7; s_rng ^= s_rng << 17;
    return (double)(s_rng >> 11) / 9007199254740992.0;
}
static double grand(void) {
    double u1 = urand(), u2 = urand();
    if (u1 < 1e-300) u1 = 1e-300;
    return sqrt(-2 * log(u1)) * cos(2 * M_PI * u2);
}

/* ---------------- message bit builder ---------------- */
typedef struct { uint8_t bit[1100]; int n; } bitv_t;

static void put(bitv_t *b, uint32_t v, int len) { for (int i = len - 1; i >= 0; i--) b->bit[b->n++] = (v >> i) & 1; }
static void put_s(bitv_t *b, int32_t v, int len) { put(b, (uint32_t)v & ((1u << len) - 1), len); }
static void put_txt(bitv_t *b, const char *s, int nch) {
    size_t l = strlen(s);
    for (int i = 0; i < nch; i++) { int c = (size_t)i < l ? s[i] : '@'; put(b, (uint32_t)(c >= 64 ? c - 64 : c) & 63, 6); }
}
static void put_armored(bitv_t *b, const char *p) {
    for (; *p; p++) { int v = *p - 48; if (v > 40) v -= 8; put(b, (uint32_t)v, 6); }
}
static int32_t deg_raw(double d) { return (int32_t)lround(d * 600000.0); }

static bitv_t msg_type1(uint32_t mmsi, double lat, double lon, int sog10, int cog10, int hdg, int sec) {
    bitv_t b = {.n = 0};
    put(&b, 1, 6); put(&b, 0, 2); put(&b, mmsi, 30); put(&b, 0, 4); put_s(&b, -128, 8);
    put(&b, (uint32_t)sog10, 10); put(&b, 1, 1); put_s(&b, deg_raw(lon), 28); put_s(&b, deg_raw(lat), 27);
    put(&b, (uint32_t)cog10, 12); put(&b, (uint32_t)hdg, 9); put(&b, (uint32_t)sec, 6);
    put(&b, 0, 2); put(&b, 0, 3); put(&b, 0, 1); put(&b, 0, 19);
    return b; /* 168 */
}
static bitv_t msg_type4(uint32_t mmsi, double lat, double lon) {
    bitv_t b = {.n = 0};
    put(&b, 4, 6); put(&b, 0, 2); put(&b, mmsi, 30); put(&b, 2026, 14); put(&b, 11, 4); put(&b, 5, 5);
    put(&b, 12, 5); put(&b, 30, 6); put(&b, 15, 6); put(&b, 1, 1); put_s(&b, deg_raw(lon), 28);
    put_s(&b, deg_raw(lat), 27); put(&b, 7, 4); put(&b, 0, 10); put(&b, 0, 1); put(&b, 0, 19);
    return b; /* 168 */
}
static bitv_t msg_type5(uint32_t mmsi, const char *cs, const char *name, int type, const char *dest) {
    bitv_t b = {.n = 0};
    put(&b, 5, 6); put(&b, 0, 2); put(&b, mmsi, 30); put(&b, 0, 2); put(&b, 9876543, 30);
    put_txt(&b, cs, 7); put_txt(&b, name, 20); put(&b, (uint32_t)type, 8);
    put(&b, 100, 9); put(&b, 20, 9); put(&b, 10, 6); put(&b, 10, 6); put(&b, 1, 4);
    put(&b, 11, 4); put(&b, 6, 5); put(&b, 14, 5); put(&b, 0, 6); put(&b, 85, 8);
    put_txt(&b, dest, 20); put(&b, 0, 1); put(&b, 0, 1);
    return b; /* 424 */
}
static bitv_t msg_type18(uint32_t mmsi, double lat, double lon, int sog10, int cog10, int hdg) {
    bitv_t b = {.n = 0};
    put(&b, 18, 6); put(&b, 0, 2); put(&b, mmsi, 30); put(&b, 0, 8); put(&b, (uint32_t)sog10, 10);
    put(&b, 0, 1); put_s(&b, deg_raw(lon), 28); put_s(&b, deg_raw(lat), 27); put(&b, (uint32_t)cog10, 12);
    put(&b, (uint32_t)hdg, 9); put(&b, 30, 6); put(&b, 0, 2); put(&b, 1, 1); put(&b, 0, 1); put(&b, 1, 1);
    put(&b, 1, 1); put(&b, 1, 1); put(&b, 0, 1); put(&b, 0, 1); put(&b, 0, 20);
    return b; /* 168 */
}
static bitv_t msg_type19(uint32_t mmsi, double lat, double lon, int sog10, int cog10, const char *name, int type) {
    bitv_t b = {.n = 0};
    put(&b, 19, 6); put(&b, 0, 2); put(&b, mmsi, 30); put(&b, 0, 8); put(&b, (uint32_t)sog10, 10);
    put(&b, 0, 1); put_s(&b, deg_raw(lon), 28); put_s(&b, deg_raw(lat), 27); put(&b, (uint32_t)cog10, 12);
    put(&b, 511, 9); put(&b, 30, 6); put(&b, 0, 4); put_txt(&b, name, 20); put(&b, (uint32_t)type, 8);
    put(&b, 0, 30); put(&b, 1, 4); put(&b, 0, 1); put(&b, 0, 1); put(&b, 0, 1); put(&b, 0, 4);
    return b; /* 312 */
}
static bitv_t msg_type21(uint32_t mmsi, const char *name, double lat, double lon) {
    bitv_t b = {.n = 0};
    put(&b, 21, 6); put(&b, 0, 2); put(&b, mmsi, 30); put(&b, 5, 5); put_txt(&b, name, 20); put(&b, 1, 1);
    put_s(&b, deg_raw(lon), 28); put_s(&b, deg_raw(lat), 27); put(&b, 0, 30); put(&b, 7, 4); put(&b, 60, 6);
    put(&b, 0, 1); put(&b, 0, 8); put(&b, 0, 1); put(&b, 0, 1); put(&b, 0, 1); put(&b, 0, 1);
    return b; /* 272 */
}
static bitv_t msg_type24a(uint32_t mmsi, const char *name) {
    bitv_t b = {.n = 0};
    put(&b, 24, 6); put(&b, 0, 2); put(&b, mmsi, 30); put(&b, 0, 2); put_txt(&b, name, 20);
    return b; /* 160 */
}
static bitv_t msg_type24b(uint32_t mmsi, int type, const char *cs) {
    bitv_t b = {.n = 0};
    put(&b, 24, 6); put(&b, 0, 2); put(&b, mmsi, 30); put(&b, 1, 2); put(&b, (uint32_t)type, 8);
    put_txt(&b, "ACM", 3); put(&b, 0, 24); put_txt(&b, cs, 7); put(&b, 0, 30); put(&b, 0, 6);
    return b; /* 168 */
}

/* ---------------- HDLC framing ---------------- */
static uint16_t crc16_x25_ref(const uint8_t *p, int n) {
    uint16_t c = 0xFFFF;
    for (int i = 0; i < n; i++) { c ^= p[i]; for (int k = 0; k < 8; k++) c = (c & 1) ? (c >> 1) ^ 0x8408 : c >> 1; }
    return c ^ 0xFFFF;
}

/* Raw on-air bits (before NRZI): training sequence, flag, stuffed data+FCS, flag. */
static int build_tx(const bitv_t *m, uint8_t *tx) {
    uint8_t bytes[160] = {0};
    int nbytes = (m->n + 7) / 8, n = 0;
    for (int i = 0; i < m->n; i++) if (m->bit[i]) bytes[i >> 3] |= 0x80 >> (i & 7);
    uint16_t fcs = crc16_x25_ref(bytes, nbytes);
    bytes[nbytes++] = fcs & 0xFF; bytes[nbytes++] = fcs >> 8;
    for (int i = 0; i < 24; i++) tx[n++] = i & 1;
    for (int i = 0; i < 8; i++) tx[n++] = (0x7E >> i) & 1;
    int ones = 0;
    for (int i = 0; i < nbytes; i++)
        for (int k = 0; k < 8; k++) {
            int bit = (bytes[i] >> k) & 1;
            tx[n++] = bit;
            if (bit) { if (++ones == 5) { tx[n++] = 0; ones = 0; } } else ones = 0;
        }
    for (int i = 0; i < 8; i++) tx[n++] = (0x7E >> i) & 1;
    for (int i = 0; i < 4; i++) tx[n++] = 1; /* ramp-down */
    return n;
}

/* ---------------- GMSK modulator ---------------- */
static double s_g[6 * SPS + 1];
static void gmsk_init(void) {
    const double K = M_PI * BT * sqrt(2.0 / log(2.0));
    for (int i = 0; i <= 6 * SPS; i++) {
        double tau = (double)i / SPS - 3.0;
        s_g[i] = 0.5 * (erf(K * (tau + 0.5)) - erf(K * (tau - 0.5)));
    }
}
/* add frame into iq (interleaved float), starting at sample start */
static void add_frame(float *iq, long nsamp, long start, const bitv_t *m, double f_off, double amp) {
    static uint8_t tx[1400];
    static int8_t lev[1400];
    int ntx = build_tx(m, tx);
    int level = 1;
    for (int i = 0; i < ntx; i++) { if (tx[i] == 0) level = -level; lev[i] = (int8_t)level; }
    double ph = urand() * 2 * M_PI;
    long len = (long)ntx * SPS;
    for (long n = 0; n < len && start + n < nsamp; n++) {
        double t = (double)n / SPS, f = 0;
        int k0 = (int)floor(t - 3.5), k1 = (int)ceil(t + 2.5);
        for (int k = k0; k <= k1; k++) {
            if (k < 0 || k >= ntx) continue;
            double tau = t - k - 0.5;
            if (tau < -3 || tau > 3) continue;
            f += lev[k] * s_g[(int)lround((tau + 3) * SPS)];
        }
        ph += 2 * M_PI * (DEV * f + f_off) / FS;
        double a = amp;
        if (n < SPS) a *= (double)n / SPS; /* ramp-up over one symbol */
        iq[2 * (start + n)] += (float)(a * cos(ph));
        iq[2 * (start + n) + 1] += (float)(a * sin(ph));
    }
}

static uint8_t *to_cu8(const float *iq, long nsamp, double sigma) {
    uint8_t *o = malloc(2 * nsamp);
    for (long i = 0; i < 2 * nsamp; i++) {
        double x = (iq[i] + sigma * grand()) * 127.5 + 127.5 + (urand() - 0.5);
        o[i] = x < 0 ? 0 : x > 255 ? 255 : (uint8_t)x;
    }
    return o;
}

static long s_call_bytes = 16384; /* bytes per ais_process() call */
static void feed(ais_t *a, const uint8_t *iq, long nsamp, int32_t oa, int32_t ob, uint32_t t0_ms) {
    for (long off = 0; off < 2 * nsamp; off += s_call_bytes) {
        long len = 2 * nsamp - off < s_call_bytes ? 2 * nsamp - off : s_call_bytes;
        ais_process(a, iq + off, (size_t)len, oa, ob, t0_ms + (uint32_t)((off / 2) * 1000 / FS));
    }
}

/* ---------------- checks ---------------- */
static int s_fail;
static void check(int ok, const char *name, const char *detail) {
    printf("%-44s %s  %s\n", name, ok ? "PASS" : "FAIL", detail ? detail : "");
    if (!ok) s_fail++;
}

static const ais_vessel_t *find(const ais_vessel_t *v, size_t n, uint32_t mmsi) {
    for (size_t i = 0; i < n; i++) if (v[i].mmsi == mmsi) return &v[i];
    return NULL;
}

static int near(double a, double b, double tol) { return fabs(a - b) <= tol; }

typedef struct { bitv_t m; int ch; double t; } fspec_t;

static uint32_t run_scenario(ais_t *a, const fspec_t *fs, int nf, double dur, int32_t oa, int32_t ob,
                             double sigma, uint32_t t0_ms, double amp_lo, double amp_hi, double cfo_max) {
    long nsamp = (long)(dur * FS);
    float *iq = calloc(2 * nsamp, sizeof(float));
    for (int i = 0; i < nf; i++) {
        double cfo = (urand() * 2 - 1) * cfo_max;
        double amp = amp_lo + urand() * (amp_hi - amp_lo);
        add_frame(iq, nsamp, (long)(fs[i].t * FS), &fs[i].m, (fs[i].ch ? ob : oa) + cfo, amp);
    }
    uint8_t *cu8 = to_cu8(iq, nsamp, sigma);
    uint32_t f0; ais_get_stats(a, &f0, NULL);
    feed(a, cu8, nsamp, oa, ob, t0_ms);
    uint32_t f1; ais_get_stats(a, &f1, NULL);
    free(iq); free(cu8);
    return f1 - f0;
}

static size_t count_msgs_with(const char *s) {
    size_t n = 0;
    for (size_t i = 0; i < g_msg_count; i++) if (strstr(g_msgs[i].text, s)) n++;
    return n;
}

static void test_main_scenario(void) {
    const uint32_t V1 = 271043210, V2 = 211234560, V3 = 244123456, ATON = 992351000, BASE = 2655123;
    fspec_t f[12];
    int n = 0;
    f[n++] = (fspec_t){msg_type1(V1, 41.0123, 28.9734, 123, 2450, 244, 10), 0, 0.050};
    f[n++] = (fspec_t){msg_type5(V1, "TCA1234", "YAVUZ SULTAN", 60, "ISTANBUL"), 1, 0.100};
    bitv_t k1 = {.n = 0}; put_armored(&k1, "177KQJ5000G?tO`K>RA1wUbN0TKH");
    f[n++] = (fspec_t){k1, 0, 0.160};
    bitv_t k5 = {.n = 0};
    put_armored(&k5, "55?MbV02;H;s<HtKR20EHE:0@T4@Dn2222222216L961O5Gf0NSQEp6ClRp8");
    put_armored(&k5, "88888888880"); k5.n -= 2;
    f[n++] = (fspec_t){k5, 1, 0.165};  /* overlaps the previous frame on the other channel */
    f[n++] = (fspec_t){msg_type18(V2, -33.8765, 151.2109, 54, 876, 511), 0, 0.230};
    f[n++] = (fspec_t){msg_type24a(V2, "SEA BREEZE"), 1, 0.280};
    f[n++] = (fspec_t){msg_type24b(V2, 37, "DA1234"), 0, 0.330};
    f[n++] = (fspec_t){msg_type1(V1, 41.0130, 28.9741, 125, 2461, 245, 20), 1, 0.380};
    f[n++] = (fspec_t){msg_type21(ATON, "NORTH PIER LIGHT", 54.3210, 10.1234), 0, 0.430};
    f[n++] = (fspec_t){msg_type4(BASE, 59.1234, -4.5678), 1, 0.480};
    f[n++] = (fspec_t){f[4].m, 1, 0.530}; /* identical frame on the other channel -> deduped */
    f[n++] = (fspec_t){msg_type19(V3, -12.5, -77.25, 71, 1805, "OCEAN CLASSB", 36), 0, 0.580};

    ais_t *a = ais_create();
    msglog_init();
    uint32_t got = run_scenario(a, f, n, 0.70, 175000, 225000, 0.02, 1000, 0.12, 0.45, 450);
    uint32_t ok, err; ais_get_stats(a, &ok, &err);
    char d[160];
    snprintf(d, sizeof d, "frames_ok=%u (expect 11), crc_errors=%u", (unsigned)got, (unsigned)err);
    check(got == 11, "main: 12 frames (1 dup) A/B +-450 Hz", d);

    ais_vessel_t v[AIS_MAX_VESSELS];
    uint32_t now = 1000 + 700;
    size_t nv = ais_get_vessels(a, v, AIS_MAX_VESSELS, now);
    snprintf(d, sizeof d, "%zu vessels", nv);
    check(nv == 7, "main: vessel count", d);

    const ais_vessel_t *p = find(v, nv, V1);
    int c = p && !strcmp(p->name, "YAVUZ SULTAN") && !strcmp(p->callsign, "TCA1234") && p->ship_type == 60 &&
            !strcmp(p->dest, "ISTANBUL") && p->has_pos && p->lat == deg_raw(41.0130) / 600000.0 &&
            p->lon == deg_raw(28.9741) / 600000.0 && near(p->sog_kt, 12.5, 1e-4) && near(p->cog_deg, 246.1, 1e-3) &&
            p->heading == 245 && p->msg_type_last == 1 && p->msgs == 3;
    if (p) snprintf(d, sizeof d, "'%s' %s t%u >%s %.6f %.6f %.1fkn %.1fdeg hdg %d msgs %u", p->name, p->callsign,
                    p->ship_type, p->dest, p->lat, p->lon, p->sog_kt, p->cog_deg, p->heading, (unsigned)p->msgs);
    check(c, "type 1 + type 5 (YAVUZ SULTAN)", p ? d : "missing");

    p = find(v, nv, 477553000);
    c = p && p->has_pos && near(p->lat, 47.582833, 1e-6) && near(p->lon, -122.345832, 2e-6) && p->sog_kt == 0 &&
        near(p->cog_deg, 51.0, 1e-4) && p->heading == 181;
    if (p) snprintf(d, sizeof d, "%.6f %.6f %.1fkn %.1fdeg hdg %d", p->lat, p->lon, p->sog_kt, p->cog_deg, p->heading);
    check(c, "AIVDM type 1 (477553000, gpsd sample)", p ? d : "missing");

    p = find(v, nv, 351759000);
    c = p && !strcmp(p->name, "EVER DIADEM") && !strcmp(p->callsign, "3FOF8") && p->ship_type == 70 &&
        !strcmp(p->dest, "NEW YORK") && !p->has_pos;
    if (p) snprintf(d, sizeof d, "'%s' %s type %u >%s", p->name, p->callsign, p->ship_type, p->dest);
    check(c, "AIVDM type 5 (351759000, gpsd sample)", p ? d : "missing");

    p = find(v, nv, V2);
    c = p && !strcmp(p->name, "SEA BREEZE") && !strcmp(p->callsign, "DA1234") && p->ship_type == 37 && p->has_pos &&
        p->lat == deg_raw(-33.8765) / 600000.0 && p->lon == deg_raw(151.2109) / 600000.0 &&
        near(p->sog_kt, 5.4, 1e-4) && near(p->cog_deg, 87.6, 1e-3) && p->heading == 511 && p->msgs == 3;
    if (p) snprintf(d, sizeof d, "'%s' %s t%u %.6f %.6f %.1fkn %.1fdeg msgs %u", p->name, p->callsign, p->ship_type,
                    p->lat, p->lon, p->sog_kt, p->cog_deg, (unsigned)p->msgs);
    check(c, "type 18 + 24A + 24B (SEA BREEZE)", p ? d : "missing");

    p = find(v, nv, V3);
    c = p && !strcmp(p->name, "OCEAN CLASSB") && p->ship_type == 36 && p->lat == -12.5 && p->lon == -77.25 &&
        near(p->sog_kt, 7.1, 1e-4) && near(p->cog_deg, 180.5, 1e-3);
    check(c, "type 19 (OCEAN CLASSB)", p ? p->name : "missing");

    p = find(v, nv, ATON);
    c = p && !strcmp(p->name, "NORTH PIER LIGHT") && p->lat == deg_raw(54.3210) / 600000.0 &&
        p->lon == deg_raw(10.1234) / 600000.0;
    check(c, "type 21 AtoN (NORTH PIER LIGHT)", p ? p->name : "missing");

    p = find(v, nv, BASE);
    c = p && p->has_pos && p->lat == deg_raw(59.1234) / 600000.0 && p->lon == deg_raw(-4.5678) / 600000.0 &&
        p->msg_type_last == 4;
    check(c, "type 4 base station", p ? "" : "missing");

    c = nv >= 2 && v[0].mmsi == V3 && v[1].mmsi == BASE;
    for (size_t i = 1; i < nv; i++) if ((int32_t)(v[i - 1].last_seen_ms - v[i].last_seen_ms) < 0) c = 0;
    check(c, "vessel list most-recent first", NULL);

    snprintf(d, sizeof d, "%zu lines for %u, %zu total", count_msgs_with("271043210"), (unsigned)V1, g_msg_count);
    c = count_msgs_with("271043210") == 2 && count_msgs_with("271043210 'YAVUZ SULTAN'") == 1 && g_msg_count == 9;
    for (size_t i = 0; i < g_msg_count; i++) if (strlen(g_msgs[i].text) > 110) c = 0;
    check(c, "msglog: first seen + name learned, throttled", d);

    ais_vessel_t v3[3];
    size_t n3 = ais_get_vessels(a, v3, 3, now);
    check(n3 == 3 && v3[0].mmsi == V3 && v3[1].mmsi == BASE, "get_vessels max=3", NULL);
    check(ais_get_vessels(a, v, AIS_MAX_VESSELS, now + 11 * 60000) == 0, "vessels dropped after 10 min", NULL);

    ais_reset(a);
    ais_get_stats(a, &ok, &err);
    check(ok == 0 && ais_get_vessels(a, v, AIS_MAX_VESSELS, now) == 0, "reset clears table + stats", NULL);
    ais_destroy(a);
}

static void test_offsets(const char *name, int32_t oa, int32_t ob) {
    fspec_t f[3];
    f[0] = (fspec_t){msg_type1(366123456, -0.5, -0.25, 1022, 3599, 359, 1), 0, 0.03};
    f[1] = (fspec_t){msg_type5(366123456, "WDB1234", "LADY @", 52, "SFO"), 1, 0.04};
    f[2] = (fspec_t){msg_type18(366999999, 37.8, -122.4, 1023, 3600, 511), 1, 0.12};
    ais_t *a = ais_create();
    msglog_init();
    uint32_t got = run_scenario(a, f, 3, 0.2, oa, ob, 0.02, 0, 0.2, 0.4, 300);
    ais_vessel_t v[8];
    size_t nv = ais_get_vessels(a, v, 8, 200);
    const ais_vessel_t *p = find(v, nv, 366123456), *q = find(v, nv, 366999999);
    int c = got == 3 && p && !strcmp(p->name, "LADY") && p->lat == -0.5 && p->lon == -0.25 &&
            near(p->sog_kt, 102.2, 1e-3) && near(p->cog_deg, 359.9, 1e-3) && p->heading == 359 &&
            q && q->sog_kt < 0 && q->cog_deg < 0 && q->heading == 511;
    char d[96]; snprintf(d, sizeof d, "frames_ok=%u", (unsigned)got);
    check(c, name, d);
    ais_destroy(a);
}

static void test_noise(void) {
    ais_t *a = ais_create();
    msglog_init();
    uint32_t got = run_scenario(a, NULL, 0, 3.0, 175000, 225000, 0.15, 0, 0, 0, 0);
    uint32_t ok, err; ais_get_stats(a, &ok, &err);
    ais_vessel_t v[4];
    char d[96]; snprintf(d, sizeof d, "frames=%u crc_err=%u msgs=%zu", (unsigned)got, (unsigned)err, g_msg_count);
    check(got == 0 && ais_get_vessels(a, v, 4, 3000) == 0 && g_msg_count == 0, "noise only (3 s) -> nothing", d);
    ais_destroy(a);
}

/* Decode ratio vs C/N in 10 kHz (~ Eb/N0) with +-cfo random carrier error. */
static double sens(double cnr_db, double cfo, int nframes) {
    const double amp = 0.05;
    double sigma = sqrt(amp * amp / pow(10, cnr_db / 10) * (FS / 10000.0) / 2);
    fspec_t *f = malloc(sizeof(fspec_t) * nframes);
    for (int i = 0; i < nframes; i++)
        f[i] = (fspec_t){msg_type1(200000000, 10 + i * 0.01, 20, 100, 900, 90, i % 60), i & 1, 0.01 + i * 0.035};
    ais_t *a = ais_create();
    msglog_init();
    uint32_t got = run_scenario(a, f, nframes, 0.05 + nframes * 0.035, 175000, 225000, sigma, 0, amp, amp, cfo);
    ais_destroy(a);
    free(f);
    return (double)got / nframes;
}

static void test_sensitivity(void) {
    static const double cnr[] = {8, 10, 12, 14, 17, 20};
    double r[6];
    printf("sensitivity (C/N in 10 kHz, cfo +-400 Hz, 60 frames):");
    for (int i = 0; i < 6; i++) { r[i] = sens(cnr[i], 400, 60); printf(" %.0fdB:%3.0f%%", cnr[i], r[i] * 100); fflush(stdout); }
    printf("\n");
    char d[64]; snprintf(d, sizeof d, "%.0f%% @12 dB, %.0f%% @14 dB, %.0f%% @17 dB", r[2] * 100, r[3] * 100, r[4] * 100);
    check(r[2] >= 0.4 && r[3] >= 0.85 && r[4] >= 0.97 && r[5] >= 0.99, "sensitivity", d);
    double rc = sens(20, 1500, 40);
    snprintf(d, sizeof d, "%.0f%% decoded", rc * 100);
    check(rc >= 0.95, "carrier error +-1.5 kHz @20 dB", d);
}

static void test_throughput(void) {
    const long nsamp = FS * 5;
    float *iq = calloc(2 * nsamp, sizeof(float));
    for (int i = 0; i < 100; i++) {
        bitv_t m = msg_type1(300000000, 1 + i * 0.001, 2, 3, 4, 5, 6);
        add_frame(iq, nsamp, (long)(i * 0.049 * FS), &m, (i & 1) ? 225000 : 175000, 0.3);
    }
    uint8_t *cu8 = to_cu8(iq, nsamp, 0.05);
    ais_t *a = ais_create();
    msglog_init();
    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    feed(a, cu8, nsamp, 175000, 225000, 0);
    clock_gettime(CLOCK_MONOTONIC, &t1);
    double s = (t1.tv_sec - t0.tv_sec) + (t1.tv_nsec - t0.tv_nsec) * 1e-9;
    uint32_t ok; ais_get_stats(a, &ok, NULL);
    printf("throughput: 5 s of IQ in %.3f s = %.1f MS/s (%.0fx real time), %u/100 frames\n", s, nsamp / s / 1e6,
           5.0 / s, (unsigned)ok);
    check(ok >= 99, "throughput run decodes", NULL);
    ais_destroy(a); free(iq); free(cu8);
}

int main(void) {
    gmsk_init();
    test_main_scenario();
    test_offsets("offsets -25k/+25k (shared front end)", -25000, 25000);
    s_call_bytes = 12345; /* odd: exercises the split I/Q byte carry */
    test_offsets("offsets -300k/+150k, odd 12345-byte calls", -300000, 150000);
    s_call_bytes = 16384;
    test_noise();
    test_sensitivity();
    test_throughput();
    if (s_fail) printf("%d FAILED\n", s_fail); else printf("ALL PASS\n");
    return s_fail != 0;
}
