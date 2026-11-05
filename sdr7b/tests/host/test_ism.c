/*
 * Host test for main/ism.c: synthesise OOK transmissions (EV1527 remote,
 * Nexus-TH sensor, generic PWM) as CU8 IQ at 960 kS/s with noise, random
 * per-pulse carrier phase and +-10 % timing jitter; check the decoded lines.
 *
 *   cc -O2 -Wall -Wextra -I stubs -I ../../main test_ism.c ../../main/ism.c ../../main/dsp_util.c \
 *      stubs/msglog_stub.c -lm -o test_ism && ./test_ism
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <time.h>
#include "ism.h"
#include "msglog.h"

extern msg_entry_t g_msgs[512];
extern size_t g_msg_count;

#define FS 960000.0
#define CENTRE 433920000u
#define NOISE_LSB 10.0 /* noise std per I/Q component, in LSB */

#ifndef SEED
#define SEED 12345
#endif
static uint32_t rng = SEED;
static double urand(void) { rng = rng * 1664525u + 1013904223u; return ((rng >> 8) + 0.5) / 16777216.0; }
static double grand(void) { return sqrt(-2 * log(urand())) * cos(2 * M_PI * urand()); }
static double jit(void) { return 0.9 + 0.2 * urand(); }

/* ---- signal builder ---- */
static uint8_t *g_buf;
static size_t g_n, g_cap; /* samples */
static double g_f, g_amp;

static void sig_begin(double seconds) {
    g_cap = (size_t)(seconds * FS) + 1;
    g_buf = realloc(g_buf, 2 * g_cap);
    g_n = 0;
}
static void sig_carrier(double off_hz, double snr_db) {
    const double sigma = NOISE_LSB / 127.5;
    const double nbw = 2 * sigma * sigma * 20000.0 / FS; /* noise power in 20 kHz */
    g_f = off_hz;
    g_amp = sqrt(pow(10, snr_db / 10) * nbw);
}
static void seg(int on, double us) {
    size_t n = (size_t)(us * 1e-6 * FS + 0.5);
    const double sigma = NOISE_LSB / 127.5, ph0 = 2 * M_PI * urand();
    for (size_t i = 0; i < n && g_n < g_cap; i++, g_n++) {
        double re = sigma * grand(), im = sigma * grand();
        if (on) {
            double p = 2 * M_PI * g_f * (double)g_n / FS + ph0;
            re += g_amp * cos(p); im += g_amp * sin(p);
        }
        double a = re * 127.5 + 127.5, b = im * 127.5 + 127.5;
        g_buf[2 * g_n] = (uint8_t)(a < 0 ? 0 : a > 255 ? 255 : lrint(a));
        g_buf[2 * g_n + 1] = (uint8_t)(b < 0 ? 0 : b > 255 ? 255 : lrint(b));
    }
}
static void pulse(double us) { seg(1, us * jit()); }
static void gap(double us) { seg(0, us * jit()); }

static void ev1527(uint32_t code, double T, int reps) {
    for (int r = 0; r < reps; r++) {
        pulse(T); gap(31 * T);
        for (int i = 23; i >= 0; i--) {
            if ((code >> i) & 1) { pulse(3 * T); gap(T); } else { pulse(T); gap(3 * T); }
        }
    }
    pulse(T); /* closing sync pulse */
}

static void nexus(int id, int ch, int bat_ok, int t10, int hum, int reps) {
    uint8_t b[5];
    b[0] = (uint8_t)id;
    b[1] = (uint8_t)((bat_ok ? 0x80 : 0) | ((ch - 1) << 4) | ((t10 >> 8) & 0x0F));
    b[2] = (uint8_t)(t10 & 0xFF);
    b[3] = (uint8_t)(0xF0 | ((hum >> 4) & 0x0F));
    b[4] = (uint8_t)((hum & 0x0F) << 4);
    for (int r = 0; r < reps; r++) {
        for (int i = 0; i < 36; i++) {
            int bit = (b[i >> 3] >> (7 - (i & 7))) & 1;
            pulse(500); gap(bit ? 2000 : 1000);
        }
        pulse(500); gap(4000);
    }
}

static void pwm32(uint32_t code, int reps) {
    for (int r = 0; r < reps; r++) {
        for (int i = 31; i >= 0; i--) {
            if ((code >> i) & 1) { pulse(1000); gap(500); } else { pulse(500); gap(1000); }
        }
        pulse(500); gap(6000);
    }
}

/* IEEE Manchester (1 = low-high), half bit T; the leading low half merges into the silence */
static void manchester(uint32_t code, double T, int reps) {
    for (int r = 0; r < reps; r++) {
        int hb[66], n = 0;
        for (int i = 31; i >= 0; i--) {
            int b = (code >> i) & 1;
            hb[n++] = !b; hb[n++] = b;
        }
        int i = 0;
        while (i < n && !hb[i]) i++;
        while (i < n) {
            int v = hb[i], k = 0;
            while (i < n && hb[i] == v) { i++; k++; }
            if (v) pulse(k * T); else if (i < n) gap(k * T);
        }
        gap(10000);
    }
}

/* ---- run ---- */
static double g_cpu_s, g_sig_s;
static uint32_t g_line_ms[512];

static ism_t *g_ism;
static uint32_t g_ms0; /* time base continues across sig chunks within one case */
static size_t g_msg0;

static void case_begin(void) {
    if (g_ism) ism_destroy(g_ism);
    g_ism = ism_create();
    g_ms0 = 1000;
    g_msg0 = g_msg_count;
}

static void feed(void) {
    const size_t bytes = 2 * g_n;
    clock_t c0 = clock();
    for (size_t off = 0; off < bytes; off += 16384) {
        size_t len = bytes - off < 16384 ? bytes - off : 16384;
        uint32_t now = g_ms0 + (uint32_t)((off / 2) / 960);
        size_t before = g_msg_count;
        ism_process(g_ism, g_buf + off, len, CENTRE, now);
        for (size_t k = before; k < g_msg_count && k < 512; k++) g_line_ms[k] = now;
    }
    g_cpu_s += (double)(clock() - c0) / CLOCKS_PER_SEC;
    g_sig_s += g_n / FS;
    g_ms0 += (uint32_t)(g_n / 960);
}

static int lines(void) { return (int)(g_msg_count - g_msg0); }

static const char *find_line(const char *a, const char *b, const char *c) {
    for (size_t i = g_msg0; i < g_msg_count; i++) {
        const char *t = g_msgs[i].text;
        if ((!a || strstr(t, a)) && (!b || strstr(t, b)) && (!c || strstr(t, c))) return t;
    }
    return NULL;
}

static int report(const char *name, int ok) {
    uint32_t bursts, dec;
    ism_get_stats(g_ism, &bursts, &dec);
    printf("%-44s lines=%d bursts=%u decoded=%u  %s\n", name, lines(), bursts, dec, ok ? "PASS" : "FAIL");
    return ok;
}

static double line_mhz(const char *t) { return t ? atof(t) : 0; }

/* Collapsed repeat count: exactly one "xN" with sent-1 <= N <= sent (at
 * 10-12 dB SNR an occasional frame is lost to a noise hit). */
static int reps_ok(const char *t, int sent) {
    const char *x = t ? strstr(t, " x") : NULL;
    int n = x ? atoi(x + 2) : 0;
    return n >= sent - 1 && n <= sent;
}

static int t_ev1527(const char *name, double off, double snr, uint32_t code, double T, const char *want, double mhz) {
    case_begin();
    sig_begin(2.0);
    sig_carrier(off, snr);
    seg(0, 50000);
    ev1527(code, T, 6);
    seg(0, 1500000);
    feed();
    const char *l = find_line(want, NULL, NULL);
    int ok = lines() == 1 && l && reps_ok(l, 6) && fabs(line_mhz(l) - mhz) <= 0.0015;
    return report(name, ok);
}

static int t_nexus(const char *name, double off, double snr, int id, int ch, int bat, int t10, int hum,
                   const char *want, double mhz) {
    case_begin();
    sig_begin(2.0);
    sig_carrier(off, snr);
    seg(0, 50000);
    nexus(id, ch, bat, t10, hum, 10);
    seg(0, 1300000);
    feed();
    const char *l = find_line(want, NULL, NULL);
    int ok = lines() == 1 && l && reps_ok(l, 10) && fabs(line_mhz(l) - mhz) <= 0.0015;
    return report(name, ok);
}

static int t_collapse(void) {
    case_begin();
    sig_begin(2.5);
    sig_carrier(30000, 12);
    seg(0, 50000);
    ev1527(0x123456, 350, 6);
    seg(0, 300000);
    ev1527(0x123456, 350, 6);
    seg(0, 1500000);
    feed();
    int ok = lines() == 1 && reps_ok(find_line("code=123456", NULL, NULL), 12);
    return report("EV1527 2 trains 300 ms apart -> one x12", ok);
}

static int t_generic(void) {
    case_begin();
    sig_begin(2.0);
    sig_carrier(-60000, 12);
    seg(0, 50000);
    pwm32(0xDEADBEEF, 4);
    seg(0, 1500000);
    feed();
    int ok = lines() == 1 && reps_ok(find_line("433.860 MHz OOK PWM 33p", "bits[32]=DEADBEEF", NULL), 4);
    return report("generic PWM 32 bit -60 kHz 12 dB", ok);
}

static int t_manchester(void) {
    case_begin();
    sig_begin(2.0);
    sig_carrier(200000, 12);
    seg(0, 50000);
    manchester(0xB3A5F00D, 500, 3);
    seg(0, 1500000);
    feed();
    int ok = lines() == 1 && reps_ok(find_line("434.120 MHz OOK MC", "bits[32]=B3A5F00D", NULL), 3);
    return report("generic Manchester 32 bit +200 kHz 12 dB", ok);
}

static int t_noise(void) {
    case_begin();
    sig_begin(6.0);
    sig_carrier(0, -100);
    seg(0, 6000000);
    feed();
    return report("noise only 6 s -> no lines", lines() == 0);
}

static int t_rate(void) {
    case_begin();
    sig_begin(6.0);
    sig_carrier(-200000, 15);
    seg(0, 50000);
    for (int i = 0; i < 20; i++) { /* 20 different remotes, one every ~100 ms */
        ev1527(0x100000u + (uint32_t)i * 0x1111u, 300, 3);
        seg(0, 30000);
    }
    seg(0, 4000000);
    feed();
    int worst = 0, n = lines();
    for (int i = 0; i < n; i++) {
        int c = 0;
        for (int j = i; j < n; j++) if (g_line_ms[g_msg0 + j] - g_line_ms[g_msg0 + i] < 1000) c++;
        if (c > worst) worst = c;
    }
    printf("    rate limit: %d lines, max %d in any 1 s window\n", n, worst);
    return report("20 remotes in 2 s -> rate limited", worst <= 6 && n >= 8);
}

int main(void) {
    int ok = 1;
    msglog_init();
    ok &= t_ev1527("EV1527 +30 kHz 12 dB, 6 repeats", 30000, 12, 0xA5F3C1, 320,
                   "433.950 MHz EV1527 id=A5F3C btn=1 code=A5F3C1 T=", 433.950);
    ok &= t_ev1527("EV1527 +30 kHz 10 dB, T=400us", 30000, 10, 0x5AC3E8, 400, "code=5AC3E8", 433.950);
    ok &= t_ev1527("EV1527 +45 kHz (bin edge) 12 dB", 45000, 12, 0x3C5A96, 300, "code=3C5A96", 433.965);
    ok &= t_ev1527("EV1527 -400 kHz 30 dB (strong)", -400000, 30, 0xC0FFEE, 280, "code=C0FFEE", 433.520);
    ok &= t_ev1527("PT2262 tri-state -310 kHz 15 dB", -310000, 15, 0x0F35CF, 330, "tri=001101FF1011", 433.610);
    ok &= t_nexus("Nexus-TH -120 kHz 12 dB, 10 repeats", -120000, 12, 0xA7, 2, 1, 234, 56,
                  "433.800 MHz Nexus-TH id=A7 ch=2 bat=OK T=23.4C H=56%", 433.800);
    ok &= t_nexus("Nexus-TH -120 kHz 10 dB, negative temp", -120000, 10, 0x3C, 3, 0, -57, 81,
                  "Nexus-TH id=3C ch=3 bat=LOW T=-5.7C H=81%", 433.800);
    ok &= t_nexus("Nexus-TH +257 kHz 12 dB", 257000, 12, 0x11, 1, 1, 0, 99, "id=11 ch=1 bat=OK T=0.0C H=99%",
                  434.177);
    ok &= t_collapse();
    ok &= t_generic();
    ok &= t_manchester();
    ok &= t_noise();
    ok &= t_rate();
    printf("throughput: %.1f s of signal in %.3f s CPU = %.1f MS/s (%.0fx real time at 960 kS/s)\n", g_sig_s,
           g_cpu_s, g_sig_s * FS / g_cpu_s / 1e6, g_sig_s / g_cpu_s);
    printf("%s\n", ok ? "ALL PASS" : "SOME FAILED");
    if (g_ism) ism_destroy(g_ism);
    free(g_buf);
    return ok ? 0 : 1;
}
