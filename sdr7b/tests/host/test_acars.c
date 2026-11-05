/*
 * Host test for main/acars.c: build ACARS blocks (odd parity, CRC-16 BCS),
 * MSK-modulate them (1200/2400 Hz, 2400 bit/s, continuous phase) onto an AM
 * carrier, take the envelope of carrier + complex noise at 48 kS/s and feed
 * it to the decoder in odd-sized blocks.
 *
 *   cc -O2 -Wall -Wextra -I stubs -I ../../main test_acars.c ../../main/acars.c \
 *      ../../main/dsp_util.c stubs/msglog_stub.c -lm -o test_acars && ./test_acars
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <time.h>

#include "acars.h"
#include "msglog.h"

extern msg_entry_t g_msgs[512];
extern size_t g_msg_count;

#define FS 48000.0

static int g_fail;
static double g_proc_s, g_proc_samples;

/* ---------------- frame builder ---------------- */

typedef struct {
    uint8_t *b;
    int n, cap;
} bits_t;

static void put_bit(bits_t *s, int v)
{
    if (s->n == s->cap) {
        s->cap = s->cap ? s->cap * 2 : 8192;
        s->b = realloc(s->b, (size_t)s->cap);
    }
    s->b[s->n++] = (uint8_t)v;
}

static void put_byte(bits_t *s, uint8_t c)
{
    for (int i = 0; i < 8; i++) {
        put_bit(s, (c >> i) & 1); /* LSB first */
    }
}

static uint8_t par(uint8_t c)
{
    c &= 0x7F;
    return (__builtin_popcount(c) & 1) ? c : (uint8_t)(c | 0x80);
}

static uint16_t crc_update(uint16_t crc, uint8_t c)
{
    crc ^= c;
    for (int i = 0; i < 8; i++) {
        crc = (crc & 1) ? (uint16_t)((crc >> 1) ^ 0x8408) : (uint16_t)(crc >> 1);
    }
    return crc;
}

/* flip: bit index (within the CRC-covered bytes) to corrupt, -1 = none */
static int g_term = 0x03; /* ETX, or ETB (0x17) for "more blocks follow" */

static void add_frame(bits_t *s, char mode, const char *addr, char ack, const char *label, char bid,
                      const char *text, int flip1, int flip2)
{
    uint8_t f[300];
    int n = 0;
    f[n++] = par((uint8_t)mode);
    for (int i = 0; i < 7; i++) {
        f[n++] = par((uint8_t)addr[i]);
    }
    f[n++] = par((uint8_t)ack);
    f[n++] = par((uint8_t)label[0]);
    f[n++] = par((uint8_t)label[1]);
    f[n++] = par((uint8_t)bid);
    if (text) {
        f[n++] = par(0x02);
        for (const char *p = text; *p; p++) {
            f[n++] = par((uint8_t)*p);
        }
    }
    f[n++] = par((uint8_t)g_term);
    uint16_t crc = 0;
    for (int i = 0; i < n; i++) {
        crc = crc_update(crc, f[i]);
    }
    if (flip1 >= 0) {
        f[flip1 / 8] ^= (uint8_t)(1u << (flip1 % 8));
    }
    if (flip2 >= 0) {
        f[flip2 / 8] ^= (uint8_t)(1u << (flip2 % 8));
    }
    for (int i = 0; i < 16; i++) {
        put_byte(s, 0xFF); /* pre-key */
    }
    put_byte(s, par('+'));
    put_byte(s, par('*'));
    put_byte(s, 0x16);
    put_byte(s, 0x16);
    put_byte(s, 0x01);
    for (int i = 0; i < n; i++) {
        put_byte(s, f[i]);
    }
    put_byte(s, (uint8_t)(crc & 0xFF));
    put_byte(s, (uint8_t)(crc >> 8));
    put_byte(s, 0x7F); /* DEL */
}

/* ---------------- AM / MSK synthesis ---------------- */

static double gauss(void)
{
    double u1 = (rand() + 1.0) / (RAND_MAX + 2.0), u2 = (rand() + 1.0) / (RAND_MAX + 2.0);
    return sqrt(-2 * log(u1)) * cos(2 * M_PI * u2);
}

typedef struct {
    double ppm, depth, carrier, noise, t0, phase0;
    double gap_s; /* carrier-only time before each burst (also after the last) */
} am_cfg_t;

/* bursts: frames separated by carrier-off gaps (ground and aircraft take turns) */
static float *synth(const am_cfg_t *c, bits_t *bursts, int nb, int *nout)
{
    const double T = 1.0 / 2400 / (1 + c->ppm * 1e-6);
    double total = c->t0;
    for (int i = 0; i < nb; i++) {
        total += c->gap_s + bursts[i].n * T;
    }
    total += c->gap_s + 0.05;
    const int n = (int)(total * FS);
    float *x = malloc(sizeof(float) * n);
    int si = 0;
    double t_start = c->t0;
    for (int bi = 0; bi <= nb; bi++) {
        /* gap: no carrier for the first half, carrier only for the second */
        const double gap_end = t_start + c->gap_s;
        for (; si < n && si / FS < gap_end; si++) {
            const double a = (si / FS < t_start + c->gap_s / 2) ? 0.0 : c->carrier;
            x[si] = (float)hypot(a + c->noise * gauss(), c->noise * gauss());
        }
        if (bi == nb) {
            break;
        }
        const bits_t *b = &bursts[bi];
        const double ts = gap_end;
        double *phs = malloc(sizeof(double) * b->n);
        int *fq = malloc(sizeof(int) * b->n);
        double p = c->phase0 + bi;
        for (int k = 0, prev = 1; k < b->n; k++) {
            fq[k] = (b->b[k] == prev) ? 2400 : 1200; /* MSK: 2400 Hz = no change */
            prev = b->b[k];
            phs[k] = p;
            p += (fq[k] == 2400) ? 2 * M_PI : M_PI;
        }
        for (; si < n; si++) {
            const double t = si / FS - ts;
            const int k = (int)floor(t / T);
            if (k >= b->n) {
                break;
            }
            const double ph = phs[k] + 2 * M_PI * fq[k] * (1 + c->ppm * 1e-6) * (t - k * T);
            const double a = c->carrier * (1 + c->depth * cos(ph));
            x[si] = (float)hypot(a + c->noise * gauss(), c->noise * gauss());
        }
        free(phs);
        free(fq);
        t_start = si / FS;
    }
    for (; si < n; si++) {
        x[si] = (float)hypot(c->noise * gauss(), c->noise * gauss());
    }
    *nout = n;
    return x;
}

static void run(acars_t *a, const float *x, int n)
{
    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    int off = 0, i = 0;
    while (off < n) {
        int len = 400 + (i++ % 11) * 7 - 35;
        if (len > n - off) {
            len = n - off;
        }
        acars_process(a, x + off, (size_t)len);
        off += len;
    }
    clock_gettime(CLOCK_MONOTONIC, &t1);
    g_proc_s += (t1.tv_sec - t0.tv_sec) + (t1.tv_nsec - t0.tv_nsec) * 1e-9;
    g_proc_samples += n;
}

/* ---------------- tests ---------------- */

static int check(const char *what, int ok)
{
    if (!ok) {
        printf("    check failed: %s\n", what);
        g_fail++;
    }
    return ok;
}

static void report(const char *name, int f0)
{
    printf("%-50s msgs=%zu  %s\n", name, g_msg_count, g_fail == f0 ? "PASS" : "FAIL");
}

static const char *L1 = "REG .N12345 FLT XA0001 LBL H1 BLK 2: #DFB HELLO WORLD 123";

static void test_single(acars_t *a, double ppm, double noise, double t0, double ph0, const char *name)
{
    const int f0 = g_fail;
    msglog_init();
    acars_reset(a);
    bits_t b = {0};
    add_frame(&b, '2', ".N12345", 0x15, "H1", '2', "M01AXA0001#DFB HELLO WORLD 123", -1, -1);
    am_cfg_t c = {.ppm = ppm, .depth = 0.6, .carrier = 0.4, .noise = noise, .t0 = t0, .phase0 = ph0, .gap_s = 0.2};
    int n;
    float *x = synth(&c, &b, 1, &n);
    run(a, x, n);
    check("1 message", g_msg_count == 1);
    if (g_msg_count >= 1) {
        check("text", strcmp(g_msgs[0].text, L1) == 0);
        check("src", g_msgs[0].src == MSG_ACARS);
    }
    report(name, f0);
    free(x);
    free(b.b);
}

static void test_multi(acars_t *a)
{
    const int f0 = g_fail;
    msglog_init();
    acars_reset(a);
    const uint32_t ok0 = acars_msgs_ok(a);
    bits_t b[4] = {{0}};
    add_frame(&b[0], '2', ".TC-JJA", 0x15, "_\x7f", 'A', NULL, -1, -1);
    add_frame(&b[1], '2', ".TC-LGH", 'A', "15", '5', "M12ATK0001FST01EGLLLTFJN51234E0012345 340\r\n 120 M48", -1,
              -1);
    add_frame(&b[2], 'X', ".D-AIZZ", 0x15, "SA", 'B',
              "\r\n0EV120034V/\r\nWEATHER REQ  LTFM\t\x01 OK ", -1, -1);
    /* ETB: more blocks follow */
    g_term = 0x17;
    add_frame(&b[3], '2', ".TC-JJB", 0x15, "H1", 'C', "PART ONE OF A LONGER UPLINK MESSAGE", -1, -1);
    g_term = 0x03;
    am_cfg_t c = {.ppm = -100, .depth = 0.8, .carrier = 0.3, .noise = 0.03, .t0 = 0.0123, .phase0 = 0.4, .gap_s = 0.15};
    int n;
    float *x = synth(&c, b, 4, &n);
    run(a, x, n);
    static const char *exp[4] = {
        "REG .TC-JJA LBL _d BLK A",
        "REG .TC-LGH FLT TK0001 LBL 15 BLK 5: FST01EGLLLTFJN51234E0012345 340 120 M48",
        "REG .D-AIZZ LBL SA BLK B: 0EV120034V/ WEATHER REQ LTFM OK",
        "REG .TC-JJB LBL H1 BLK C: PART ONE OF A LONGER UPLINK MESSAGE",
    };
    check("4 messages", g_msg_count == 4);
    for (size_t i = 0; i < g_msg_count && i < 4; i++) {
        if (!check(exp[i], strcmp(g_msgs[i].text, exp[i]) == 0)) {
            printf("      got: %s\n", g_msgs[i].text);
        }
    }
    check("msgs_ok counter", acars_msgs_ok(a) - ok0 == 4);
    report("4 bursts (no text, downlink, ctrl chars, plain), -100 ppm", f0);
    free(x);
    for (int i = 0; i < 4; i++) {
        free(b[i].b);
    }
}

static void test_errors(acars_t *a)
{
    const int f0 = g_fail;
    msglog_init();
    acars_reset(a);
    bits_t b[3] = {{0}};
    /* 1 bit error in the text: repaired via parity + CRC */
    add_frame(&b[0], '2', ".N12345", 0x15, "H1", '2', "M01AXA0001#DFB HELLO WORLD 123", 8 * 20 + 3, -1);
    /* 2 errors in different characters: rejected */
    add_frame(&b[1], '2', ".N12345", 0x15, "H1", '2', "M01AXA0001#DFB HELLO WORLD 123", 8 * 20 + 3, 8 * 25 + 1);
    /* 2 errors in one character (parity looks fine): CRC rejects */
    add_frame(&b[2], '2', ".N12345", 0x15, "H1", '2', "M01AXA0001#DFB HELLO WORLD 123", 8 * 20 + 3, 8 * 20 + 4);
    am_cfg_t c = {.ppm = 100, .depth = 0.6, .carrier = 0.4, .noise = 0.02, .t0 = 0.003, .phase0 = 2.0, .gap_s = 0.2};
    int n;
    float *x = synth(&c, b, 3, &n);
    run(a, x, n);
    check("exactly 1 message", g_msg_count == 1);
    if (g_msg_count >= 1) {
        check("repaired text", strcmp(g_msgs[0].text, L1) == 0);
    }
    report("bit errors: 1 repaired, 2 rejected", f0);
    free(x);
    for (int i = 0; i < 3; i++) {
        free(b[i].b);
    }
}

/* acquisition robustness: every combination of tone phase and bit timing */
static void test_acquisition(acars_t *a)
{
    const int f0 = g_fail;
    int ok = 0;
    const int tot = 60;
    for (int r = 0; r < tot; r++) {
        msglog_init();
        acars_reset(a);
        bits_t b = {0};
        add_frame(&b, '2', ".N12345", 0x15, "H1", '2', "M01AXA0001#DFB HELLO WORLD 123", -1, -1);
        am_cfg_t c = {.ppm = (r & 1) ? 100 : -100, .depth = 0.5, .carrier = 0.4, .noise = 0.05,
                      .t0 = r * 0.0000137, .phase0 = r * 0.77, .gap_s = 0.1};
        int n;
        float *x = synth(&c, &b, 1, &n);
        run(a, x, n);
        ok += g_msg_count == 1 && strcmp(g_msgs[0].text, L1) == 0;
        free(x);
        free(b.b);
    }
    check("all frames decoded", ok == tot);
    char name[80];
    snprintf(name, sizeof(name), "acquisition: %d/%d random phase/timing, depth 0.5", ok, tot);
    g_msg_count = (size_t)ok;
    report(name, f0);
}

static void test_noise(acars_t *a, double carrier, const char *name)
{
    const int f0 = g_fail;
    msglog_init();
    acars_reset(a);
    am_cfg_t c = {.carrier = carrier, .noise = 0.1, .gap_s = 60.0};
    int n;
    float *x = synth(&c, NULL, 0, &n);
    run(a, x, n);
    check("no messages", g_msg_count == 0);
    report(name, f0);
    free(x);
}

int main(void)
{
    srand(42);
    acars_t *a = acars_create();
    if (!a) {
        printf("create failed\n");
        return 1;
    }
    test_single(a, 100, 0.03, 0.0, 0.0, "downlink, +100 ppm, noise 0.03");
    test_single(a, -100, 0.03, 0.37e-3, 1.3, "downlink, -100 ppm, timing offset 0.37 ms");
    test_single(a, 100, 0.03, 0.1e-3, 4.0, "downlink, +100 ppm, timing offset 0.1 ms");
    test_single(a, 0, 0.08, 0.21e-3, 2.5, "downlink, noise 0.08 (carrier 0.4, depth 0.6)");
    test_multi(a);
    test_acquisition(a);
    test_errors(a);
    test_noise(a, 0.0, "negative: 60 s noise, no carrier");
    test_noise(a, 0.4, "negative: 60 s carrier + noise");
    acars_destroy(a);

    printf("throughput: %.1f Msample/s (%.0fx real time at 48 kS/s, %.1f ns/sample)\n",
           g_proc_samples / g_proc_s / 1e6, g_proc_samples / g_proc_s / FS, g_proc_s / g_proc_samples * 1e9);
    if (g_fail) {
        printf("SOME TESTS FAILED (%d checks)\n", g_fail);
    } else {
        printf("ALL PASS\n");
    }
    return g_fail != 0;
}
