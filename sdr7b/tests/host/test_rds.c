/*
 * Host test for main/rds.c: synthesise a stereo FM multiplex (mono + L-R
 * DSB-SC + 19 kHz pilot + RDS biphase BPSK at 57 kHz) with real checkwords
 * and offset words, run it through the decoder in ~1000-sample chunks and
 * compare PI/PS/RT and the msglog lines.
 *
 *   cc -O2 -Wall -Wextra -I stubs -I ../../main test_rds.c ../../main/rds.c \
 *      ../../main/dsp_util.c stubs/msglog_stub.c -lm -o test_rds && ./test_rds
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <time.h>

#include "rds.h"
#include "msglog.h"

extern msg_entry_t g_msgs[512];
extern size_t g_msg_count;

#define FS 240000.0
#define TBIT (1.0 / 1187.5)

static int g_fail;
static double g_proc_s, g_proc_samples;

/* ---------------- RDS encoder ---------------- */

static uint16_t crc10(uint16_t m)
{
    uint32_t r = (uint32_t)m << 10;
    for (int i = 25; i >= 10; i--) {
        if (r & (1u << i)) {
            r ^= 0x5B9u << (i - 10);
        }
    }
    return (uint16_t)(r & 0x3FF);
}

enum { OFF_A = 0x0FC, OFF_B = 0x198, OFF_C = 0x168, OFF_CP = 0x350, OFF_D = 0x1B4 };

typedef struct {
    uint8_t *bits;
    int n, cap;
} bitbuf_t;

static void put_block(bitbuf_t *b, uint16_t m, uint16_t off)
{
    uint32_t w = ((uint32_t)m << 10) | (uint32_t)(crc10(m) ^ off);
    for (int i = 25; i >= 0; i--) {
        if (b->n == b->cap) {
            b->cap = b->cap ? b->cap * 2 : 4096;
            b->bits = realloc(b->bits, (size_t)b->cap);
        }
        b->bits[b->n++] = (w >> i) & 1;
    }
}

typedef struct {
    uint16_t pi;
    int pty, tp, ta, ms;
    const uint8_t *ps;       /* 8 bytes */
    const uint8_t *rt;       /* NUL-terminated; 0x0D appended */
    int ab;
    int use_0b, use_2b;
} station_t;

static void group_0(bitbuf_t *b, const station_t *s, int seg)
{
    const uint16_t bb = (uint16_t)((0 << 12) | (s->use_0b << 11) | (s->tp << 10) | (s->pty << 5) | (s->ta << 4) |
                                   (s->ms << 3) | ((seg == 3) << 2) | seg);
    put_block(b, s->pi, OFF_A);
    put_block(b, bb, OFF_B);
    if (s->use_0b) {
        put_block(b, s->pi, OFF_CP);
    } else {
        put_block(b, 0xE0CD, OFF_C); /* AF: 2 frequencies */
    }
    put_block(b, (uint16_t)((s->ps[2 * seg] << 8) | s->ps[2 * seg + 1]), OFF_D);
}

static int rt_segments(const station_t *s)
{
    const int per = s->use_2b ? 2 : 4;
    const int len = (int)strlen((const char *)s->rt) + 1;
    int n = (len + per - 1) / per;
    return n > 16 ? 16 : n;
}

static uint8_t rt_byte(const station_t *s, int i)
{
    const int len = (int)strlen((const char *)s->rt);
    if (i < len) {
        return s->rt[i];
    }
    return i == len ? 0x0D : ' ';
}

static void group_2(bitbuf_t *b, const station_t *s, int seg)
{
    const uint16_t bb =
        (uint16_t)((2 << 12) | (s->use_2b << 11) | (s->tp << 10) | (s->pty << 5) | (s->ab << 4) | seg);
    put_block(b, s->pi, OFF_A);
    put_block(b, bb, OFF_B);
    if (s->use_2b) {
        put_block(b, s->pi, OFF_CP);
        put_block(b, (uint16_t)((rt_byte(s, 2 * seg) << 8) | rt_byte(s, 2 * seg + 1)), OFF_D);
    } else {
        put_block(b, (uint16_t)((rt_byte(s, 4 * seg) << 8) | rt_byte(s, 4 * seg + 1)), OFF_C);
        put_block(b, (uint16_t)((rt_byte(s, 4 * seg + 2) << 8) | rt_byte(s, 4 * seg + 3)), OFF_D);
    }
}

/* interleave 0A/0B and 2A/2B groups */
static void add_groups(bitbuf_t *b, const station_t *s, int ngroups)
{
    const int nseg = rt_segments(s);
    for (int g = 0; g < ngroups; g++) {
        if (g % 2 == 0) {
            group_0(b, s, (g / 2) % 4);
        } else {
            group_2(b, s, (g / 2) % nseg);
        }
    }
}

/* ---------------- signal synthesis ---------------- */

static double gauss(void)
{
    double u1 = (rand() + 1.0) / (RAND_MAX + 2.0), u2 = (rand() + 1.0) / (RAND_MAX + 2.0);
    return sqrt(-2 * log(u1)) * cos(2 * M_PI * u2);
}

/* impulse response of the EN 50067 shaping filter cos(pi f T/4), |f| < 2/T */
static double shape_p(double t)
{
    const double a = M_PI * TBIT / 4, bw = 2 / TBIT, be = 2 * M_PI * t;
    double r = 0;
    r += fabs(a - be) < 1e-9 ? bw : sin((a - be) * bw) / (a - be);
    r += fabs(a + be) < 1e-9 ? bw : sin((a + be) * bw) / (a + be);
    return r;
}

#define QRES 2000
#define QSPAN 5
static double *g_q; /* biphase pulse p(u) - p(u - T/2), u in [-QSPAN T, QSPAN T] */

static void init_pulse(void)
{
    const int n = 2 * QSPAN * QRES + 1;
    g_q = malloc(sizeof(double) * n);
    for (int i = 0; i < n; i++) {
        const double u = (i - QSPAN * QRES) * TBIT / QRES;
        g_q[i] = shape_p(u) - shape_p(u - TBIT / 2);
    }
}

static double pulse(double u)
{
    const double x = u / TBIT * QRES + QSPAN * QRES;
    if (x < 0 || x >= 2 * QSPAN * QRES) {
        return 0;
    }
    const int i = (int)x;
    const double f = x - i;
    return g_q[i] * (1 - f) + g_q[i + 1] * f;
}

typedef struct {
    double ppm;       /* receiver sample clock error */
    int pilot;        /* 19 kHz pilot + stereo */
    double noise;     /* white noise rms */
    double inj;       /* RDS subcarrier peak amplitude, 0 = none */
    double rds_phase; /* relative to 3x pilot */
    double foff;      /* subcarrier offset (Hz), no-pilot case only */
    double lead_s;    /* seconds of programme before RDS starts */
} sig_cfg_t;

static float *synth(const sig_cfg_t *c, const bitbuf_t *b, int *nout)
{
    const double t_bits = b ? b->n * TBIT : 0;
    const double dur = c->lead_s + t_bits + 0.05;
    const int n = (int)(dur * FS);
    float *x = malloc(sizeof(float) * n);
    double *rb = calloc((size_t)n, sizeof(double));
    int *a = NULL;
    if (b && c->inj > 0) {
        a = malloc(sizeof(int) * b->n);
        int d = 0;
        for (int k = 0; k < b->n; k++) {
            d ^= b->bits[k]; /* differential encoding */
            a[k] = d ? 1 : -1;
        }
        double peak = 1e-9;
        for (int i = 0; i < n; i++) {
            const double t = i / FS * (1 + c->ppm * 1e-6) - c->lead_s;
            const int k0 = (int)floor(t / TBIT);
            double v = 0;
            for (int k = k0 - QSPAN; k <= k0 + QSPAN; k++) {
                if (k >= 0 && k < b->n) {
                    v += a[k] * pulse(t - k * TBIT);
                }
            }
            rb[i] = v;
            if (fabs(v) > peak) {
                peak = fabs(v);
            }
        }
        for (int i = 0; i < n; i++) {
            rb[i] *= c->inj / peak;
        }
    }
    for (int i = 0; i < n; i++) {
        const double t = i / FS * (1 + c->ppm * 1e-6);
        const double L = 0.5 * sin(2 * M_PI * 440 * t) + 0.3 * sin(2 * M_PI * 3150 * t);
        const double R = 0.4 * sin(2 * M_PI * 1000 * t + 1) + 0.2 * sin(2 * M_PI * 7500 * t);
        double v;
        if (c->pilot) {
            const double th = 2 * M_PI * 19000 * t + 0.3;
            v = 0.8 * ((L + R) / 2 + (L - R) / 2 * sin(2 * th)) + 0.09 * sin(th) + rb[i] * cos(3 * th + c->rds_phase);
        } else {
            v = 0.8 * (L + R) / 2 + rb[i] * cos(2 * M_PI * (57000 + c->foff) * t + c->rds_phase);
        }
        x[i] = (float)(v + c->noise * gauss());
    }
    free(rb);
    free(a);
    *nout = n;
    return x;
}

static void run_decoder(rds_t *r, const float *x, int n)
{
    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    int off = 0, i = 0;
    while (off < n) {
        int len = 1000 + (i % 7) * 13 - 40; /* ~1000, with an occasional odd size */
        if (i % 29 == 5) {
            len = 1;
        } else if (i % 31 == 7) {
            len = 2500; /* larger than the decoder's internal chunk */
        }
        i++;
        if (len > n - off) {
            len = n - off;
        }
        rds_process(r, x + off, (size_t)len);
        off += len;
    }
    clock_gettime(CLOCK_MONOTONIC, &t1);
    g_proc_s += (t1.tv_sec - t0.tv_sec) + (t1.tv_nsec - t0.tv_nsec) * 1e-9;
    g_proc_samples += n;
}

/* ---------------- checks ---------------- */

static int check(const char *what, int ok)
{
    if (!ok) {
        printf("    check failed: %s\n", what);
        g_fail++;
    }
    return ok;
}

static int ascii_only(void)
{
    for (size_t i = 0; i < g_msg_count; i++) {
        for (const char *p = g_msgs[i].text; *p; p++) {
            if ((unsigned char)*p < 0x20 || (unsigned char)*p > 0x7E) {
                return 0;
            }
        }
    }
    return 1;
}

static void report(const char *name, int fails_before, const rds_info_t *in)
{
    printf("%-44s PI=%04X PS='%s' valid=%d groups=%u bad=%u  %s\n", name, in->pi, in->ps, in->valid,
           (unsigned)in->groups_ok, (unsigned)in->blocks_bad, g_fail == fails_before ? "PASS" : "FAIL");
}

static void test_stereo(rds_t *r)
{
    const int f0 = g_fail;
    msglog_init();
    rds_reset(r);
    static const uint8_t ps[] = "TRT FM  ";
    station_t s1 = {.pi = 0x7201, .pty = 10, .tp = 1, .ta = 0, .ms = 1, .ps = ps,
                    .rt = (const uint8_t *)"TRT FM - Turkiye'nin Sesi 103.4", .ab = 0};
    station_t s2 = s1;
    s2.rt = (const uint8_t *)"Simdi: Haber Bulteni";
    s2.ab = 1;
    bitbuf_t b = {0};
    add_groups(&b, &s1, 70);
    add_groups(&b, &s2, 50);
    sig_cfg_t c = {.ppm = 50, .pilot = 1, .noise = 0.05, .inj = 0.027, .rds_phase = 0.7, .lead_s = 0.5};
    int n;
    float *x = synth(&c, &b, &n);
    run_decoder(r, x, n);
    rds_info_t in;
    rds_get(r, &in);
    check("PI", in.pi == 0x7201);
    check("PS", strcmp(in.ps, "TRT FM  ") == 0);
    check("RT", strcmp(in.rt, "Simdi: Haber Bulteni") == 0);
    check("PTY/TP/TA/MS", in.pty == 10 && in.tp && !in.ta && in.ms);
    check("valid", in.valid);
    check("3 messages", g_msg_count == 3);
    if (g_msg_count == 3) {
        check("msg PS", strcmp(g_msgs[0].text, "PI 7201 PS 'TRT FM' PTY 10") == 0);
        check("msg RT1", strcmp(g_msgs[1].text, "PI 7201 RT: TRT FM - Turkiye'nin Sesi 103.4") == 0);
        check("msg RT2", strcmp(g_msgs[2].text, "PI 7201 RT: Simdi: Haber Bulteni") == 0);
        check("msg src", g_msgs[0].src == MSG_RDS);
    }
    check("groups_ok", in.groups_ok > 100);
    report("stereo+pilot 0A/2A, A/B toggle, 50 ppm", f0, &in);

    /* reset clears everything */
    const int f1 = g_fail;
    rds_reset(r);
    rds_get(r, &in);
    check("reset", !in.valid && in.pi == 0 && in.ps[0] == 0 && in.rt[0] == 0 && in.groups_ok == 0);
    printf("%-44s %s\n", "reset clears state", g_fail == f1 ? "PASS" : "FAIL");
    free(x);
    free(b.bits);
}

static void test_turkish(rds_t *r)
{
    const int f0 = g_fail;
    msglog_init();
    rds_reset(r);
    /* "IZMiR Sg" with I-dot, dotless i, S-cedilla, g-breve */
    static const uint8_t ps[] = {0xB5, 'Z', 'M', 0x9E, 'R', ' ', 0x8C, 0x9D, 0};
    /* "Gunaydin Turkiye! cok guzel sarkilar GUSIOC" in the EBU table */
    static const uint8_t rt[] = "G\x99nayd\x9En T\x99rkiye! \x9Bok g\x99zel \x9C" "ark\x9El\x91r "
                                "\xA4\xD9\x8C\xB5\xD7\x8B \x82\x80\xD0\xC1";
    station_t s = {.pi = 0x7202, .pty = 5, .tp = 0, .ps = ps, .rt = rt, .use_0b = 1, .use_2b = 0};
    bitbuf_t b = {0};
    add_groups(&b, &s, 60);
    sig_cfg_t c = {.ppm = -50, .pilot = 1, .noise = 0.05, .inj = 0.027, .rds_phase = 2.0, .lead_s = 0.2};
    int n;
    float *x = synth(&c, &b, &n);
    run_decoder(r, x, n);
    rds_info_t in;
    rds_get(r, &in);
    check("PI (0B)", in.pi == 0x7202);
    check("PS", strcmp(in.ps, "IZMiR Sg") == 0);
    check("RT", strcmp(in.rt, "Gunaydin Turkiye! cok guzel sarkilar GUSIOC eaAA") == 0);
    check("2 messages", g_msg_count == 2);
    check("ASCII only", ascii_only());
    if (g_msg_count == 2) {
        check("msg PS", strcmp(g_msgs[0].text, "PI 7202 PS 'IZMiR Sg' PTY 5") == 0);
    }
    report("Turkish chars, 0B (C'), -50 ppm", f0, &in);
    free(x);
    free(b.bits);
}

static void test_nopilot(rds_t *r, double foff, double ppm, int use_2b)
{
    const int f0 = g_fail;
    msglog_init();
    rds_reset(r);
    static const uint8_t ps[] = "RADYO 1 ";
    station_t s = {.pi = 0x7230, .pty = 1, .tp = 1, .ps = ps,
                   .rt = (const uint8_t *)"Mono station, no pilot", .use_2b = use_2b};
    bitbuf_t b = {0};
    add_groups(&b, &s, 70);
    sig_cfg_t c = {.ppm = ppm, .pilot = 0, .noise = 0.05, .inj = 0.027, .rds_phase = 4.0, .foff = foff, .lead_s = 0.3};
    int n;
    float *x = synth(&c, &b, &n);
    run_decoder(r, x, n);
    rds_info_t in;
    rds_get(r, &in);
    check("PI", in.pi == 0x7230);
    check("PS", strcmp(in.ps, "RADYO 1 ") == 0);
    check("RT", strcmp(in.rt, "Mono station, no pilot") == 0);
    check("2 messages", g_msg_count == 2);
    char name[64];
    snprintf(name, sizeof(name), "no pilot, %+.0f Hz, %+.0f ppm%s", foff, ppm, use_2b ? ", 2B RT" : "");
    report(name, f0, &in);
    free(x);
    free(b.bits);
}

static void test_negative(rds_t *r, const char *name, int pilot, double noise, double seconds)
{
    const int f0 = g_fail;
    msglog_init();
    rds_reset(r);
    sig_cfg_t c = {.pilot = pilot, .noise = noise, .inj = 0, .lead_s = seconds};
    int n;
    float *x = synth(&c, NULL, &n);
    run_decoder(r, x, n);
    rds_info_t in;
    rds_get(r, &in);
    check("not valid", !in.valid);
    check("no messages", g_msg_count == 0);
    check("no PS/RT", in.ps[0] == 0 && in.rt[0] == 0);
    report(name, f0, &in);
    free(x);
}

static void test_weak(rds_t *r, double noise, double inj)
{
    const int f0 = g_fail;
    msglog_init();
    rds_reset(r);
    static const uint8_t ps[] = "TRT FM  ";
    station_t s = {.pi = 0x7201, .pty = 10, .ps = ps, .rt = (const uint8_t *)"Weak signal test"};
    bitbuf_t b = {0};
    add_groups(&b, &s, 120);
    sig_cfg_t c = {.ppm = 50, .pilot = 1, .noise = noise, .inj = inj, .rds_phase = 1.0, .lead_s = 0.2};
    int n;
    float *x = synth(&c, &b, &n);
    run_decoder(r, x, n);
    rds_info_t in;
    rds_get(r, &in);
    check("PI", in.pi == 0x7201);
    check("PS", strcmp(in.ps, "TRT FM  ") == 0);
    check("RT", strcmp(in.rt, "Weak signal test") == 0);
    check("2 messages", g_msg_count == 2);
    char name[64];
    snprintf(name, sizeof(name), "weak: inj %.3f, noise %.2f rms", inj, noise);
    report(name, f0, &in);
    free(x);
    free(b.bits);
}

int main(void)
{
    srand(1234);
    init_pulse();
    rds_t *r = rds_create();
    if (!r) {
        printf("create failed\n");
        return 1;
    }
    test_stereo(r);
    test_turkish(r);
    test_nopilot(r, 0.0, 50, 0);
    test_nopilot(r, 4.0, -100, 1);
    test_nopilot(r, -12.0, 100, 0);
    test_weak(r, 0.07, 0.027);
    test_weak(r, 0.09, 0.027);
    test_negative(r, "negative: white noise 0.3 rms, 6 s", 0, 0.3, 6.0);
    test_negative(r, "negative: stereo programme, no RDS, 6 s", 1, 0.02, 6.0);
    rds_destroy(r);
    free(g_q);

    printf("throughput: %.1f Msample/s (%.0fx real time at 240 kS/s, %.1f ns/sample)\n",
           g_proc_samples / g_proc_s / 1e6, g_proc_samples / g_proc_s / FS, g_proc_s / g_proc_samples * 1e9);
    if (g_fail) {
        printf("SOME TESTS FAILED (%d checks)\n", g_fail);
    } else {
        printf("ALL PASS\n");
    }
    return g_fail != 0;
}
