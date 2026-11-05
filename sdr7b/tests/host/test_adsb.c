/*
 * Host test for main/adsb.c: reference frames from "The 1090 MHz Riddle",
 * CRC / Gillham / CPR checks, and frames modulated into CU8 at 2 MS/s with
 * random carrier phase/frequency, amplitude, noise and sub-sample timing.
 *
 *   cc -O2 -Wall -Wextra -I stubs -I ../../main test_adsb.c ../../main/adsb.c \
 *      ../../main/dsp_util.c stubs/msglog_stub.c -lm -o test_adsb && ./test_adsb
 */
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <time.h>
#include <fcntl.h>
#include <unistd.h>
#include "adsb.h"
#include "msglog.h"

extern msg_entry_t g_msgs[512];
extern size_t g_msg_count;

#define FS 2000000.0

static int g_fail;

static void check(const char *name, int ok, const char *fmt, ...) __attribute__((format(printf, 3, 4)));
static void check(const char *name, int ok, const char *fmt, ...)
{
    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    printf("%-44s %-60s %s\n", name, buf, ok ? "PASS" : "FAIL");
    if (!ok) g_fail++;
}

/* ---------------------------------------------------------------- utils */

/* The msglog stub echoes every message; silence it during bulk tests. */
static int quiet_fd = -1;
static void quiet(int on)
{
    fflush(stdout);
    if (on && quiet_fd < 0) {
        quiet_fd = dup(1);
        int nul = open("/dev/null", O_WRONLY);
        dup2(nul, 1);
        close(nul);
    } else if (!on && quiet_fd >= 0) {
        dup2(quiet_fd, 1);
        close(quiet_fd);
        quiet_fd = -1;
    }
}

static uint64_t rng_s = 0x9E3779B97F4A7C15ull;
static uint32_t rnd(void)
{
    rng_s ^= rng_s << 13;
    rng_s ^= rng_s >> 7;
    rng_s ^= rng_s << 17;
    return (uint32_t)(rng_s >> 11);
}
static double urand(void) { return (rnd() & 0xFFFFFF) / 16777216.0; }
static double grand(void)
{
    double u = urand() + 1e-12, v = urand();
    return sqrt(-2 * log(u)) * cos(2 * M_PI * v);
}

static int hex2bytes(const char *h, uint8_t *out)
{
    int n = 0;
    while (h[0] && h[1]) {
        unsigned v;
        sscanf(h, "%2x", &v);
        out[n++] = (uint8_t)v;
        h += 2;
    }
    return n;
}

/* Independent bitwise CRC-24 (poly 0xFFF409) over the first bits-24 bits. */
static uint32_t ref_crc(const uint8_t *m, int bits)
{
    uint32_t crc = 0;
    for (int i = 0; i < bits - 24; i++) {
        int b = (m[i >> 3] >> (7 - (i & 7))) & 1;
        int top = ((crc >> 23) & 1) ^ b;
        crc = (crc << 1) & 0xFFFFFF;
        if (top) crc ^= 0xFFF409;
    }
    return crc;
}
static void set_parity(uint8_t *m, int bits, uint32_t xor_with)
{
    uint32_t p = ref_crc(m, bits) ^ xor_with;
    int n = bits / 8;
    m[n - 3] = (uint8_t)(p >> 16);
    m[n - 2] = (uint8_t)(p >> 8);
    m[n - 1] = (uint8_t)p;
}

/* Independent Gillham encoder (alt in ft, multiple of 100) -> 13-bit AC field */
static uint32_t gillham_encode(int alt)
{
    int a100 = alt / 100 + 12;            /* >= 0 */
    int n500 = a100 / 5, n100 = a100 % 5; /* 0..4 */
    int idx = n100 + 1;                   /* 1..5 */
    if (n500 & 1) idx = 6 - idx;
    static const int c_code[6] = {0, 1, 3, 2, 6, 4}; /* C1 C2 C4 bits (C1=4,C2=2,C4=1) */
    int c = c_code[idx];
    int gray = n500 ^ (n500 >> 1); /* bits D2 D4 A1 A2 A4 B1 B2 B4 (MSB..LSB) */
    int D2 = (gray >> 7) & 1, D4 = (gray >> 6) & 1, A1 = (gray >> 5) & 1, A2 = (gray >> 4) & 1;
    int A4 = (gray >> 3) & 1, B1 = (gray >> 2) & 1, B2 = (gray >> 1) & 1, B4 = gray & 1;
    int C1 = (c >> 2) & 1, C2 = (c >> 1) & 1, C4 = c & 1;
    /* AC13: C1 A1 C2 A2 C4 A4 M B1 Q B2 D2 B4 D4 */
    return (uint32_t)(C1 << 12 | A1 << 11 | C2 << 10 | A2 << 9 | C4 << 8 | A4 << 7 | B1 << 5 | B2 << 3 |
                      D2 << 2 | B4 << 1 | D4);
}
static uint32_t q_encode(int alt) /* 25 ft AC13 */
{
    uint32_t n = (uint32_t)((alt + 1000) / 25);
    return ((n & 0x7E0) << 2) | ((n & 0x10) << 1) | 0x10 | (n & 0xF);
}

/* DF4/DF20 surveillance altitude reply for icao */
static void make_df4(uint8_t *m, int df, uint32_t icao, uint32_t ac13)
{
    int bits = df >= 16 ? 112 : 56;
    memset(m, 0, 14);
    m[0] = (uint8_t)(df << 3);
    m[2] = (uint8_t)((ac13 >> 8) & 0x1F);
    m[3] = (uint8_t)ac13;
    set_parity(m, bits, icao);
}
static void make_df11(uint8_t *m, uint32_t icao)
{
    memset(m, 0, 14);
    m[0] = (11 << 3) | 5;
    m[1] = (uint8_t)(icao >> 16);
    m[2] = (uint8_t)(icao >> 8);
    m[3] = (uint8_t)icao;
    set_parity(m, 56, 0);
}
static void make_ident(uint8_t *m, uint32_t icao, const char *cs)
{
    static const char cset[] = "#ABCDEFGHIJKLMNOPQRSTUVWXYZ##### ###############0123456789######";
    memset(m, 0, 14);
    m[0] = (17 << 3) | 5;
    m[1] = (uint8_t)(icao >> 16);
    m[2] = (uint8_t)(icao >> 8);
    m[3] = (uint8_t)icao;
    m[4] = (4 << 3);
    uint64_t v = 0;
    const size_t len = strlen(cs);
    for (size_t i = 0; i < 8; i++) {
        char c = i < len ? cs[i] : ' ';
        int code = (int)(strchr(cset + 1, c) - cset);
        v = (v << 6) | (uint64_t)code;
    }
    for (int i = 0; i < 6; i++) m[5 + i] = (uint8_t)(v >> (40 - 8 * i));
    set_parity(m, 112, 0);
}

/* ------------------------------------------------------------ modulator */

typedef struct {
    float *re, *im;
    int n;
} fsig_t;

static fsig_t sig_new(int n, double noise_sigma)
{
    fsig_t s = {malloc(sizeof(float) * n), malloc(sizeof(float) * n), n};
    for (int i = 0; i < n; i++) {
        s.re[i] = (float)(noise_sigma * grand());
        s.im[i] = (float)(noise_sigma * grand());
    }
    return s;
}

/* Adds a Mode S frame starting at fractional sample position t0. Each sample
 * integrates one chip length (box filter), so a 0.5 sample offset smears every
 * sample across two chips. */
static void sig_add_frame(fsig_t *s, const uint8_t *msg, int bits, double t0, double amp, double freq)
{
    uint8_t chips[16 + 224];
    static const uint8_t pre[16] = {1, 0, 1, 0, 0, 0, 0, 1, 0, 1, 0, 0, 0, 0, 0, 0};
    memcpy(chips, pre, 16);
    for (int k = 0; k < bits; k++) {
        int b = (msg[k >> 3] >> (7 - (k & 7))) & 1;
        chips[16 + 2 * k] = (uint8_t)b;
        chips[16 + 2 * k + 1] = (uint8_t)!b;
    }
    const int nch = 16 + 2 * bits;
    const double ph0 = urand() * 2 * M_PI;
    for (int j = (int)floor(t0) - 1; j < (int)ceil(t0) + nch + 1; j++) {
        if (j < 0 || j >= s->n) continue;
        double x = j - t0;
        int k = (int)floor(x);
        double f = x - k;
        double c0 = (k >= 0 && k < nch) ? chips[k] : 0;
        double c1 = (k + 1 >= 0 && k + 1 < nch) ? chips[k + 1] : 0;
        double env = amp * ((1 - f) * c0 + f * c1);
        if (env == 0) continue;
        double ph = ph0 + 2 * M_PI * freq * j / FS;
        s->re[j] += (float)(env * cos(ph));
        s->im[j] += (float)(env * sin(ph));
    }
}

static uint8_t q8(double v)
{
    double x = floor(v + 127.5 + urand()); /* dithered rounding around 127.5 */
    return x < 0 ? 0 : x > 255 ? 255 : (uint8_t)x;
}
static uint8_t *sig_cu8(const fsig_t *s)
{
    uint8_t *b = malloc(2 * (size_t)s->n);
    for (int i = 0; i < s->n; i++) {
        b[2 * i] = q8(s->re[i]);
        b[2 * i + 1] = q8(s->im[i]);
    }
    return b;
}
static void sig_free(fsig_t *s)
{
    free(s->re);
    free(s->im);
}

/* chunk <= 0: random even chunk sizes */
static void feed(adsb_t *a, const uint8_t *iq, int nsamp, int chunk, uint32_t t_ms)
{
    size_t off = 0, total = 2 * (size_t)nsamp;
    while (off < total) {
        size_t len = chunk > 0 ? (size_t)chunk : (size_t)(2 + 2 * (rnd() % 16384));
        if (len > total - off) len = total - off;
        adsb_process(a, iq + off, len, t_ms + (uint32_t)(off / 2 / 2000));
        off += len;
    }
}

static const adsb_aircraft_t *find(const adsb_aircraft_t *l, size_t n, uint32_t icao)
{
    for (size_t i = 0; i < n; i++)
        if (l[i].icao == icao) return &l[i];
    return NULL;
}

/* ---------------------------------------------------------------- tests */

static const char *F_IDENT = "8D4840D6202CC371C32CE0576098";
static const char *F_EVEN = "8D40621D58C382D690C8AC2863A7";
static const char *F_ODD = "8D40621D58C386435CC412692AD6";
static const char *F_VEL = "8D485020994409940838175B284F";

static void test_crc(void)
{
    const char *fr[] = {F_IDENT, F_EVEN, F_ODD, F_VEL};
    int ok = 1;
    for (int i = 0; i < 4; i++) {
        uint8_t m[14];
        hex2bytes(fr[i], m);
        ok &= adsb_crc_syndrome(m, 112) == 0;
        ok &= ref_crc(m, 112) == (((uint32_t)m[11] << 16) | (m[12] << 8) | m[13]);
    }
    uint8_t m[14];
    make_df4(m, 4, 0xABCDEF, 0x1234 & 0x1FAF);
    ok &= adsb_crc_syndrome(m, 56) == 0xABCDEF;
    check("crc24 reference frames", ok, "syndrome 0 for 4 frames, AP=ICAO for DF4");
}

static void test_gillham(void)
{
    int bad = 0, n = 0;
    for (int alt = -1000; alt <= 126700; alt += 100, n++) {
        int32_t d;
        if (!adsb_decode_ac13(gillham_encode(alt), &d) || d != alt) {
            if (bad < 3) printf("   gillham %d -> %d\n", alt, (int)d);
            bad++;
        }
    }
    int qbad = 0;
    for (int alt = -1000; alt <= 50175; alt += 25) {
        int32_t d;
        if (!adsb_decode_ac13(q_encode(alt), &d) || d != alt) qbad++;
    }
    check("altitude Gillham + Q-bit", bad == 0 && qbad == 0, "%d Gillham codes, %d bad; Q-bit bad %d", n, bad, qbad);
}

static void test_reference_frames(void)
{
    adsb_t *a = adsb_create();
    uint8_t m[14];
    adsb_aircraft_t l[8];
    msglog_init();

    hex2bytes(F_IDENT, m);
    int ok = adsb_feed_frame(a, m, 112, 1000);
    hex2bytes(F_ODD, m);
    ok &= adsb_feed_frame(a, m, 112, 1500);
    hex2bytes(F_EVEN, m);
    ok &= adsb_feed_frame(a, m, 112, 2000);
    hex2bytes(F_VEL, m);
    ok &= adsb_feed_frame(a, m, 112, 2500);
    size_t n = adsb_get_aircraft(a, l, 8, 3000);

    const adsb_aircraft_t *k = find(l, n, 0x4840D6);
    check("ident TC4 4840D6", ok && k && strcmp(k->callsign, "KLM1023") == 0, "callsign '%s'", k ? k->callsign : "?");

    const adsb_aircraft_t *p = find(l, n, 0x40621D);
    int pok = p && p->has_pos && fabs(p->lat - 52.25720) < 1e-4 && fabs(p->lon - 3.91937) < 1e-4 && p->has_alt &&
              p->altitude_ft == 38000;
    check("CPR global even/odd 40621D", pok, "lat %.5f lon %.5f alt %d", p ? p->lat : 0, p ? p->lon : 0,
          p ? (int)p->altitude_ft : 0);

    const adsb_aircraft_t *v = find(l, n, 0x485020);
    int vok = v && v->has_vel && fabsf(v->speed_kt - 159.2f) < 0.1f && fabsf(v->track_deg - 182.88f) < 0.05f &&
              v->vrate_fpm == -832;
    check("velocity TC19 485020", vok, "%.2f kt %.2f deg %d fpm", v ? (double)v->speed_kt : 0,
          v ? (double)v->track_deg : 0, v ? (int)v->vrate_fpm : 0);

    check("sorted most-recent first", n == 3 && l[0].icao == 0x485020 && l[2].icao == 0x4840D6, "n=%zu first %06X",
          n, n ? (unsigned)l[0].icao : 0);

    /* message throttling: new(ident) for 4840D6 (callsign known at creation) ,
     * new + pos for 40621D, new for 485020 -> 4 lines */
    int lines = (int)g_msg_count;
    hex2bytes(F_EVEN, m);
    adsb_feed_frame(a, m, 112, 2600);
    hex2bytes(F_IDENT, m);
    adsb_feed_frame(a, m, 112, 2700);
    check("msglog throttled", lines == 4 && g_msg_count == 4, "%d lines, %zu after repeats", lines, g_msg_count);
    int fmt = 0;
    for (size_t i = 0; i < g_msg_count; i++)
        if (strstr(g_msgs[i].text, "40621D") && strstr(g_msgs[i].text, "FL380") &&
            strstr(g_msgs[i].text, "52.257N 3.919E"))
            fmt = 1;
    check("msglog position line", fmt, "contains '40621D ... FL380 52.257N 3.919E'");

    /* DF4 / DF20 address-parity: accepted only for known ICAO */
    make_df4(m, 4, 0x40621D, gillham_encode(37500));
    int a1 = adsb_feed_frame(a, m, 56, 2800);
    n = adsb_get_aircraft(a, l, 8, 2800);
    p = find(l, n, 0x40621D);
    int g_ok = a1 && p && p->altitude_ft == 37500;
    make_df4(m, 20, 0x40621D, q_encode(37975));
    int a2 = adsb_feed_frame(a, m, 112, 2900);
    n = adsb_get_aircraft(a, l, 8, 2900);
    p = find(l, n, 0x40621D);
    g_ok &= a2 && p && p->altitude_ft == 37975;
    make_df4(m, 4, 0x40621D, gillham_encode(12300)); /* implausible jump */
    int aj = adsb_feed_frame(a, m, 56, 2950);
    make_df4(m, 4, 0x123456, q_encode(10000));
    int a3 = adsb_feed_frame(a, m, 56, 3000);
    check("DF4/DF20 altitude, unknown ICAO rejected", g_ok && !a3 && !aj,
          "Gillham 37500, Q 37975, jump -> %d, unknown -> %d", aj, a3);

    make_df11(m, 0x123456);
    int a4 = adsb_feed_frame(a, m, 56, 3100);
    make_df4(m, 4, 0x123456, q_encode(10000));
    int a5 = adsb_feed_frame(a, m, 56, 3200);
    m[3] ^= 1; /* corrupt: AP no longer matches a known ICAO */
    int a6 = adsb_feed_frame(a, m, 56, 3300);
    check("DF11 all-call enables DF4", a4 && a5 && !a6, "df11 %d df4 %d corrupt %d", a4, a5, a6);

    /* ageing */
    n = adsb_get_aircraft(a, l, 8, 3300 + 61000);
    check("entries older than 60 s dropped", n == 0, "n=%zu at +61 s", n);
    adsb_destroy(a);
}

static void test_local_cpr(void)
{
    adsb_t *a = adsb_create();
    adsb_set_receiver(a, 52.258, 3.918, true);
    uint8_t m[14];
    adsb_aircraft_t l[4];
    hex2bytes(F_EVEN, m);
    adsb_feed_frame(a, m, 112, 100);
    size_t n = adsb_get_aircraft(a, l, 4, 100);
    int ok = n == 1 && l[0].has_pos && fabs(l[0].lat - 52.25720) < 1e-4 && fabs(l[0].lon - 3.91937) < 1e-4;
    double la1 = n ? l[0].lat : 0, lo1 = n ? l[0].lon : 0;
    /* receiver 150 km away still resolves the right zone */
    adsb_reset(a);
    adsb_set_receiver(a, 51.0, 4.9, true);
    hex2bytes(F_ODD, m);
    adsb_feed_frame(a, m, 112, 100);
    n = adsb_get_aircraft(a, l, 4, 100);
    ok &= n == 1 && l[0].has_pos && fabs(l[0].lat - 52.2658) < 1e-3 && fabs(l[0].lon - 3.9389) < 1e-3;
    check("CPR local decode (receiver ref)", ok, "even %.5f %.5f, odd %.4f %.4f", la1, lo1, n ? l[0].lat : 0,
          n ? l[0].lon : 0);
    adsb_destroy(a);
}

/* Reference frames + DF11/DF4 modulated at assorted offsets incl. 0.5 sample */
static void test_modulated(void)
{
    adsb_t *a = adsb_create();
    msglog_init();
    const int N = 400000; /* 0.2 s */
    fsig_t s = sig_new(N, 3.0);
    uint8_t df11[14], df4[14];
    make_df11(df11, 0x40621D);
    make_df4(df4, 4, 0x40621D, gillham_encode(37000));
    double offs[] = {0.0, 0.5, 0.25, 0.75, 0.5, 0.1, 0.9, 0.5};
    const uint8_t *frames[8];
    int bits[8];
    uint8_t buf[8][14];
    const char *hx[] = {F_IDENT, F_ODD, F_EVEN, F_VEL};
    for (int i = 0; i < 4; i++) {
        hex2bytes(hx[i], buf[i]);
        frames[i] = buf[i];
        bits[i] = 112;
    }
    frames[4] = df11; bits[4] = 56;
    frames[5] = df4; bits[5] = 56;
    hex2bytes(F_IDENT, buf[6]); frames[6] = buf[6]; bits[6] = 112;
    hex2bytes(F_VEL, buf[7]); frames[7] = buf[7]; bits[7] = 112;
    /* frame 2 straddles the 8192-sample (16384-byte) block boundary at 3*8192 */
    double starts[8] = {3000, 12000, 3 * 8192 - 100, 40000, 60000, 61000, 90000, 8192 * 20 - 3};
    double amps[8] = {60, 45, 35, 100, 40, 30, 50, 80};
    for (int i = 0; i < 8; i++)
        sig_add_frame(&s, frames[i], bits[i], starts[i] + offs[i], amps[i], (urand() - 0.5) * 8000);
    uint8_t *iq = sig_cu8(&s);
    feed(a, iq, N, 16384, 5000);
    uint32_t pre, ok, fx;
    adsb_get_stats(a, &pre, &ok, &fx);
    adsb_aircraft_t l[8];
    size_t n = adsb_get_aircraft(a, l, 8, 5300);
    const adsb_aircraft_t *k = find(l, n, 0x4840D6), *p = find(l, n, 0x40621D), *v = find(l, n, 0x485020);
    int good = ok == 8 && k && !strcmp(k->callsign, "KLM1023") && p && p->has_pos && fabs(p->lat - 52.2572) < 1e-3 &&
               fabs(p->lon - 3.9194) < 1e-3 && p->altitude_ft == 37000 && v && v->has_vel && v->vrate_fpm == -832;
    check("modulated ref frames, 16384-byte blocks", good, "frames_ok %u/8 (pre %u) alt %d", ok, pre,
          p ? (int)p->altitude_ft : 0);

    /* same stream, random block sizes */
    adsb_t *b = adsb_create();
    feed(b, iq, N, 0, 5000);
    adsb_get_stats(b, &pre, &ok, &fx);
    check("modulated ref frames, random block sizes", ok == 8, "frames_ok %u/8", ok);
    adsb_destroy(b);

    /* odd-aligned input buffer (byte-wise LUT index path) */
    uint8_t *odd = malloc(2 * (size_t)N + 1);
    memcpy(odd + 1, iq, 2 * (size_t)N);
    b = adsb_create();
    feed(b, odd + 1, N, 16384, 5000);
    adsb_get_stats(b, &pre, &ok, &fx);
    check("modulated ref frames, unaligned buffer", ok == 8, "frames_ok %u/8", ok);
    adsb_destroy(b);
    free(odd);
    free(iq);
    sig_free(&s);
    adsb_destroy(a);
}

/* Many random ident frames: decode rate vs amplitude and sub-sample phase.
 * SNR here = peak amplitude / total noise rms. */
#define RF_AMPS 12
#define RF_OFFS 8
#define RF_REPS 10
static void test_random_frames(void)
{
    const int NF = RF_AMPS * RF_OFFS * RF_REPS;
    const int N = NF * 400 + 1000;
    const double sigma = 3.0;
    fsig_t s = sig_new(N, sigma);
    for (int i = 0; i < NF; i++) {
        uint8_t m[14];
        char cs[9];
        for (int c = 0; c < 7; c++) cs[c] = (char)(c < 3 ? 'A' + rnd() % 26 : '0' + rnd() % 10);
        cs[7] = 0;
        make_ident(m, (rnd() & 0xFFFFFF) | 1, cs);
        const int ai = i % RF_AMPS, oi = (i / RF_AMPS) % RF_OFFS;
        sig_add_frame(&s, m, 112, 500 + i * 400 + oi / (double)RF_OFFS, 8 + ai * 8, (urand() - 0.5) * 6000);
    }
    uint8_t *iq = sig_cu8(&s);
    adsb_t *a = adsb_create();
    quiet(1);
    feed(a, iq, N, 0, 0); /* back-to-back frames 200 us apart, random block sizes */
    uint32_t pre, ok, fx;
    adsb_get_stats(a, &pre, &ok, &fx);

    /* per-frame success: re-run each frame on a freshly reset decoder */
    static int got[RF_AMPS][RF_OFFS];
    fsig_t ns = sig_new(8192, sigma);
    uint8_t *nq = sig_cu8(&ns);
    for (int i = 0; i < NF; i++) {
        adsb_reset(a);
        adsb_process(a, nq, 2 * 8192, 0); /* settle the noise estimate */
        const size_t o = 2 * (size_t)(i * 400 + 300);
        adsb_process(a, iq + o, 2 * 580, 0);
        adsb_process(a, nq, 2 * 300, 0); /* flush history */
        uint32_t okb;
        adsb_get_stats(a, NULL, &okb, NULL);
        got[i % RF_AMPS][(i / RF_AMPS) % RF_OFFS] += okb == 1;
    }
    quiet(0);
    printf("   decode rate (of %d) by SNR (rows) and timing offset in samples (cols):\n   SNR dB ", RF_REPS);
    for (int o = 0; o < RF_OFFS; o++) printf(" %5.3f", o / (double)RF_OFFS);
    printf("\n");
    int strong_bad = 0, mid = 0, mid_n = 0;
    for (int ai = 0; ai < RF_AMPS; ai++) {
        const double amp = 8 + ai * 8;
        printf("   %5.1f  ", 20 * log10(amp / (sigma * sqrt(2.0))));
        for (int o = 0; o < RF_OFFS; o++) {
            printf(" %5d", got[ai][o]);
            if (amp >= 48) strong_bad += RF_REPS - got[ai][o];
            if (amp >= 32 && amp < 48) { mid += got[ai][o]; mid_n += RF_REPS; }
        }
        printf("\n");
    }
    check("random DF17, back-to-back stream", ok >= (uint32_t)(NF * 0.75), "frames_ok %u/%d, fixed %u, preambles %u", ok, NF,
          fx, pre);
    check("  SNR >= 21 dB, all offsets: 100%", strong_bad == 0, "%d missed of %d", strong_bad, 7 * RF_OFFS * RF_REPS);
    check("  SNR 17.5..19.5 dB, all offsets: >= 90%", mid >= mid_n * 0.9, "%d/%d", mid, mid_n);
    free(nq);
    sig_free(&ns);
    free(iq);
    sig_free(&s);
    adsb_destroy(a);
}

static void test_bit_error(void)
{
    const int N = 20000;
    fsig_t s = sig_new(N, 2.0);
    uint8_t m[14];
    hex2bytes(F_IDENT, m);
    m[7] ^= 0x10; /* single bit error in ME */
    sig_add_frame(&s, m, 112, 5000.5, 50, 1500);
    hex2bytes(F_VEL, m);
    m[2] ^= 0x01; m[9] ^= 0x40; /* two errors: must be rejected */
    sig_add_frame(&s, m, 112, 12000.5, 50, -1500);
    uint8_t *iq = sig_cu8(&s);
    adsb_t *a = adsb_create();
    msglog_init();
    feed(a, iq, N, 16384, 0);
    uint32_t pre, ok, fx;
    adsb_get_stats(a, &pre, &ok, &fx);
    adsb_aircraft_t l[4];
    size_t n = adsb_get_aircraft(a, l, 4, 10);
    check("DF17 single-bit repair, 2-bit reject", ok == 1 && fx == 1 && n == 1 && !strcmp(l[0].callsign, "KLM1023"),
          "ok %u fixed %u n %zu cs '%s'", ok, fx, n, n ? l[0].callsign : "");
    free(iq);
    sig_free(&s);
    adsb_destroy(a);
}

static void test_noise(void)
{
    const double sig[] = {0.4, 3.0, 12.0, 40.0};
    for (int t = 0; t < 4; t++) {
        const int N = 2000000; /* 1 s per run, run 2x */
        fsig_t s = sig_new(N, sig[t]);
        uint8_t *iq = sig_cu8(&s);
        adsb_t *a = adsb_create();
        msglog_init();
        feed(a, iq, N, 16384, 0);
        feed(a, iq, N, 16384, 1000);
        uint32_t pre, ok, fx;
        adsb_get_stats(a, &pre, &ok, &fx);
        char name[64];
        snprintf(name, sizeof(name), "noise only 2 s, sigma %.1f", sig[t]);
        check(name, ok == 0 && g_msg_count == 0, "frames %u, preambles %u (%.0f/s)", ok, pre, pre / 2.0);
        free(iq);
        sig_free(&s);
        adsb_destroy(a);
    }
}

static void test_table(void)
{
    adsb_t *a = adsb_create();
    uint8_t m[14];
    quiet(1);
    for (uint32_t i = 0; i < 70; i++) {
        make_df11(m, 0x100000 + i);
        adsb_feed_frame(a, m, 56, 1000 + i * 10);
    }
    quiet(0);
    adsb_aircraft_t l[80];
    size_t n = adsb_get_aircraft(a, l, 80, 2000);
    int ok = n == 64 && l[0].icao == 0x100000 + 69 && l[63].icao == 0x100000 + 6 && !find(l, n, 0x100005);
    size_t n2 = adsb_get_aircraft(a, l, 5, 2000);
    ok &= n2 == 5 && l[4].icao == 0x100000 + 65;
    check("table 64 entries, oldest evicted", ok, "n=%zu newest %06X oldest %06X", n, (unsigned)l[0].icao,
          (unsigned)(n2 ? l[n2 - 1].icao : 0));
    adsb_destroy(a);
}

static double time_feed(adsb_t *a, const uint8_t *iq, int n, int reps)
{
    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    for (int r = 0; r < reps; r++) feed(a, iq, n, 16384, (uint32_t)r * 2000);
    clock_gettime(CLOCK_MONOTONIC, &t1);
    const double sec = (t1.tv_sec - t0.tv_sec) + (t1.tv_nsec - t0.tv_nsec) * 1e-9;
    return (double)n * reps / sec;
}

static void test_throughput(void)
{
    const int N = 4000000; /* 2 s */
    const int reps = 5;
    fsig_t s = sig_new(N, 3.0);
    uint8_t *iq = sig_cu8(&s);
    adsb_t *a = adsb_create();
    msglog_init();
    const double r_noise = time_feed(a, iq, N, reps);
    free(iq);
    uint8_t m[14];
    for (int i = 0; i < 600; i++) { /* 300 frames/s */
        make_ident(m, 0x300000 + (rnd() % 40), "TEST123");
        sig_add_frame(&s, m, 112, 1000 + i * 6600 + urand(), 40 + urand() * 60, (urand() - 0.5) * 6000);
    }
    iq = sig_cu8(&s);
    adsb_reset(a);
    quiet(1);
    const double r_busy = time_feed(a, iq, N, reps);
    quiet(0);
    uint32_t pre, ok, fx;
    adsb_get_stats(a, &pre, &ok, &fx);
    check("throughput, noise only (host)", r_noise > 20e6, "%.1f MS/s = %.0fx realtime", r_noise / 1e6, r_noise / FS);
    check("throughput, 300 frames/s (host)", r_busy > 20e6 && ok >= 600 * reps * 98 / 100,
          "%.1f MS/s = %.0fx realtime; frames %u/%d", r_busy / 1e6, r_busy / FS, ok, 600 * reps);
    free(iq);
    sig_free(&s);
    adsb_destroy(a);
}

int main(void)
{
    test_crc();
    test_gillham();
    test_reference_frames();
    test_local_cpr();
    test_modulated();
    test_bit_error();
    test_random_frames();
    test_noise();
    test_table();
    test_throughput();
    printf("%s\n", g_fail ? "SOME FAILED" : "ALL PASS");
    return g_fail ? 1 : 0;
}
