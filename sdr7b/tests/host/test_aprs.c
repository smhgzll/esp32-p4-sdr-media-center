/*
 * Host test for main/aprs.c: synthesise AX.25 UI frames (FCS, bit stuffing,
 * NRZI, flag preamble) as Bell 202 AFSK, frequency-modulate a carrier at
 * 48 kS/s complex baseband, add channel noise, channel filter (+-8 kHz),
 * FM-discriminate (+-5 kHz = +-1.0) and feed the decoder in random chunks.
 *
 *   cc -O2 -Wall -Wextra -I stubs -I ../../main test_aprs.c ../../main/aprs.c \
 *      ../../main/dsp_util.c stubs/msglog_stub.c -lm -o test_aprs && ./test_aprs
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <time.h>
#include "aprs.h"
#include "msglog.h"

extern msg_entry_t g_msgs[512];
extern size_t g_msg_count;

#define FS 48000.0
#define MAXS (FS * 70)

static int g_fail;

/* ---------------------------------------------------------- frame build */

static int put_addr(uint8_t *p, const char *call, int ssid, int h_or_c, int last)
{
    int i = 0;
    for (; i < 6 && call[i]; i++) p[i] = (uint8_t)(call[i] << 1);
    for (; i < 6; i++) p[i] = ' ' << 1;
    p[6] = (uint8_t)(0x60 | (ssid << 1) | (h_or_c ? 0x80 : 0) | (last ? 1 : 0));
    return 7;
}

typedef struct { const char *call; int ssid, h; } addr_t;

static int build_frame(uint8_t *f, addr_t dst, addr_t src, const addr_t *digi, int nd, const char *info)
{
    int n = 0;
    n += put_addr(f + n, dst.call, dst.ssid, 1, 0);
    n += put_addr(f + n, src.call, src.ssid, 0, nd == 0);
    for (int i = 0; i < nd; i++) n += put_addr(f + n, digi[i].call, digi[i].ssid, digi[i].h, i == nd - 1);
    f[n++] = 0x03;
    f[n++] = 0xF0;
    memcpy(f + n, info, strlen(info));
    n += (int)strlen(info);
    uint16_t crc = 0xFFFF;
    for (int i = 0; i < n; i++) {
        crc ^= f[i];
        for (int b = 0; b < 8; b++) crc = (crc & 1) ? (crc >> 1) ^ 0x8408 : crc >> 1;
    }
    crc ^= 0xFFFF;
    f[n++] = crc & 0xFF;
    f[n++] = crc >> 8;
    return n;
}

/* HDLC bits (flags + stuffed data), before NRZI */
static int hdlc_bits(const uint8_t *f, int n, int pre_flags, uint8_t *bits)
{
    int nb = 0, ones = 0;
    for (int i = 0; i < pre_flags; i++)
        for (int b = 0; b < 8; b++) bits[nb++] = (0x7E >> b) & 1;
    for (int i = 0; i < n; i++) {
        for (int b = 0; b < 8; b++) {
            int v = (f[i] >> b) & 1;
            bits[nb++] = (uint8_t)v;
            ones = v ? ones + 1 : 0;
            if (ones == 5) { bits[nb++] = 0; ones = 0; }
        }
    }
    for (int i = 0; i < 3; i++)
        for (int b = 0; b < 8; b++) bits[nb++] = (0x7E >> b) & 1;
    return nb;
}

/* ------------------------------------------------------------ signal */

typedef struct {
    double *audio; /* modulating signal in Hz of deviation */
    int n;
    double tone_ph;
    int level;     /* NRZI tone: 1 = mark */
} afsk_t;

static void sig_gap(afsk_t *s, double sec)
{
    int k = (int)(sec * FS);
    for (int i = 0; i < k && s->n < MAXS; i++) s->audio[s->n++] = 0.0;
}

static void sig_frame(afsk_t *s, const uint8_t *f, int n, double mark_hz_dev, double space_hz_dev)
{
    static uint8_t bits[8 * 400 * 2];
    int nb = hdlc_bits(f, n, 40, bits);
    for (int i = 0; i < nb; i++) {
        if (!bits[i]) s->level = !s->level;
        for (int k = 0; k < 40 && s->n < MAXS; k++) {
            double ft = s->level ? 1200.0 : 2200.0;
            double a = s->level ? mark_hz_dev : space_hz_dev;
            s->tone_ph += 2 * M_PI * ft / FS;
            s->audio[s->n++] = a * sin(s->tone_ph);
        }
    }
}

static double gauss(void)
{
    double u1 = (rand() + 1.0) / (RAND_MAX + 2.0), u2 = (rand() + 1.0) / (RAND_MAX + 2.0);
    return sqrt(-2 * log(u1)) * cos(2 * M_PI * u2);
}

/* FM modulate, AWGN at cnr_db in a 16 kHz channel, +-8 kHz channel filter,
 * discriminate. carrier=0 => noise only. */
static float *fm_chain(const afsk_t *s, double foff, double cnr_db, int carrier)
{
    enum { NT = 63 };
    double h[NT], hs = 0;
    for (int i = 0; i < NT; i++) {
        double x = i - (NT - 1) / 2.0, fc = 8000.0 / FS;
        double v = fabs(x) < 1e-9 ? 2 * fc : sin(2 * M_PI * fc * x) / (M_PI * x);
        h[i] = v * (0.42 - 0.5 * cos(2 * M_PI * i / (NT - 1)) + 0.08 * cos(4 * M_PI * i / (NT - 1)));
        hs += h[i];
    }
    for (int i = 0; i < NT; i++) h[i] /= hs;
    double sigma = sqrt(pow(10, -cnr_db / 10) * (FS / 16000.0) / 2);
    double *re = malloc(sizeof(double) * s->n), *im = malloc(sizeof(double) * s->n);
    double ph = 0;
    for (int i = 0; i < s->n; i++) {
        ph += 2 * M_PI * (foff + s->audio[i]) / FS;
        re[i] = (carrier ? cos(ph) : 0) + sigma * gauss();
        im[i] = (carrier ? sin(ph) : 0) + sigma * gauss();
    }
    float *out = malloc(sizeof(float) * s->n);
    double pr = 1, pi = 0;
    for (int i = 0; i < s->n; i++) {
        double yr = 0, yi = 0;
        for (int k = 0; k < NT && k <= i; k++) { yr += h[k] * re[i - k]; yi += h[k] * im[i - k]; }
        double dr = yr * pr + yi * pi, di = yi * pr - yr * pi;
        out[i] = (float)(atan2(di, dr) * FS / (2 * M_PI * 5000.0));
        pr = yr; pi = yi;
    }
    free(re); free(im);
    return out;
}

static void feed(aprs_t *a, const float *x, int n)
{
    int off = 0;
    while (off < n) {
        int c = 1 + rand() % 900;
        if (c > n - off) c = n - off;
        aprs_process(a, x + off, (size_t)c);
        off += c;
    }
}

static int has_msg(const char *want)
{
    for (size_t i = 0; i < g_msg_count; i++)
        if (strcmp(g_msgs[i].text, want) == 0 && g_msgs[i].src == MSG_APRS) return 1;
    return 0;
}

static void check(const char *name, int ok)
{
    printf("%-58s %s\n", name, ok ? "PASS" : "FAIL");
    if (!ok) g_fail++;
}

/* ------------------------------------------------------------- frames */

static const addr_t DIGI[2] = {{"WIDE1", 1, 1}, {"WIDE2", 1, 0}};
static const char *INFO_UNC = "!4101.23N/02858.12E>comment";
static const char *WANT_UNC = "TA1ABC-9>APRS,WIDE1-1*,WIDE2-1: !4101.23N/02858.12E>comment [41.0205,28.9687]";
/* Mic-E: lat 41 01.23 N, lon 28 58.12 E -> dest TQPQ23 */
static const char *INFO_MICE = "`8V(l#)>/Mic-E test";
static const char *WANT_MICE = "TA2XYZ-7>TQPQ23,WIDE2-2: `8V(l#)>/Mic-E test [41.0205,28.9687]";

static void compressed_info(char *out, double lat, double lon, const char *cmt)
{
    unsigned y = (unsigned)lround(380926.0 * (90 - lat)), x = (unsigned)lround(190463.0 * (180 + lon));
    char ys[5], xs[5];
    for (int i = 3; i >= 0; i--) { ys[i] = (char)(33 + y % 91); y /= 91; xs[i] = (char)(33 + x % 91); x /= 91; }
    ys[4] = xs[4] = 0;
    sprintf(out, "=/%s%s>  T%s", ys, xs, cmt);
}

static int add_frame(afsk_t *s, const char *info, int which, double twist_db)
{
    uint8_t f[400];
    int n;
    if (which == 0)
        n = build_frame(f, (addr_t){"APRS", 0, 0}, (addr_t){"TA1ABC", 9, 0}, DIGI, 2, info);
    else if (which == 1) {
        addr_t d = {"WIDE2", 2, 0};
        n = build_frame(f, (addr_t){"TQPQ23", 0, 0}, (addr_t){"TA2XYZ", 7, 0}, &d, 1, info);
    } else
        n = build_frame(f, (addr_t){"APDR16", 0, 0}, (addr_t){"N0CALL", 0, 0}, NULL, 0, info);
    /* peak deviation 3 kHz on the louder tone */
    double mark = 3000, space = 3000;
    if (twist_db > 0) mark = 3000 * pow(10, -twist_db / 20);
    if (twist_db < 0) space = 3000 * pow(10, twist_db / 20);
    sig_frame(s, f, n, mark, space);
    return n;
}

static void run_case(const char *name, int which, const char *info, const char *want, double twist,
                     double cnr, double foff)
{
    afsk_t s = {.audio = malloc(sizeof(double) * MAXS)};
    sig_gap(&s, 0.3);
    add_frame(&s, info, which, twist);
    sig_gap(&s, 0.3);
    float *x = fm_chain(&s, foff, cnr, 1);
    aprs_t *a = aprs_create();
    msglog_init();
    feed(a, x, s.n);
    char nm[96];
    snprintf(nm, sizeof nm, "%s twist %+.0f dB CNR %.0f dB off %+.0f Hz", name, twist, cnr, foff);
    check(nm, aprs_frames_ok(a) == 1 && g_msg_count == 1 && has_msg(want));
    aprs_destroy(a);
    free(x);
    free(s.audio);
}

int main(void)
{
    srand(1234);
    char cinfo[64], cwant[160];

    /* uncompressed position, all twists, noise, frequency offset */
    const double twists[3] = {0, 6, -6};
    for (int t = 0; t < 3; t++) {
        run_case("uncompressed", 0, INFO_UNC, WANT_UNC, twists[t], 20, 0);
        run_case("uncompressed", 0, INFO_UNC, WANT_UNC, twists[t], 15, 1500);
        run_case("uncompressed", 0, INFO_UNC, WANT_UNC, twists[t], 13, -1000);
    }
    run_case("Mic-E", 1, INFO_MICE, WANT_MICE, 6, 15, 700);
    run_case("Mic-E", 1, INFO_MICE, WANT_MICE, -6, 15, -700);
    compressed_info(cinfo, -33.8688, 151.2093, "compressed");
    snprintf(cwant, sizeof cwant, "N0CALL>APDR16: %s [-33.8688,151.2093]", cinfo);
    run_case("compressed", 2, cinfo, cwant, 0, 15, 300);
    run_case("compressed", 2, cinfo, cwant, 6, 15, -300);

    /* sensitivity sweep (informational) */
    printf("sensitivity (frames decoded of 10, twist +6 dB):\n");
    for (double cnr = 6; cnr <= 14; cnr += 2) {
        afsk_t s = {.audio = malloc(sizeof(double) * MAXS)};
        sig_gap(&s, 0.2);
        for (int i = 0; i < 10; i++) {
            char info[64];
            snprintf(info, sizeof info, "!4101.23N/02858.12E>sweep %d", i);
            add_frame(&s, info, 0, 6);
            sig_gap(&s, 0.1);
        }
        float *x = fm_chain(&s, 500, cnr, 1);
        aprs_t *a = aprs_create();
        msglog_init();
        feed(a, x, s.n);
        printf("  CNR %4.1f dB: %u/10\n", cnr, (unsigned)aprs_frames_ok(a));
        aprs_destroy(a); free(x); free(s.audio);
    }

    /* dedupe: same frame twice within 5 s -> once; again after > 5 s -> twice */
    {
        afsk_t s = {.audio = malloc(sizeof(double) * MAXS)};
        sig_gap(&s, 0.2);
        add_frame(&s, INFO_UNC, 0, 0);
        sig_gap(&s, 1.0);
        add_frame(&s, INFO_UNC, 0, 0);
        sig_gap(&s, 6.0);
        add_frame(&s, INFO_UNC, 0, 0);
        sig_gap(&s, 0.2);
        float *x = fm_chain(&s, 0, 20, 1);
        aprs_t *a = aprs_create();
        msglog_init();
        feed(a, x, s.n);
        check("dedupe (3 tx: 0 s, 1.6 s, 8 s) -> 2 lines", aprs_frames_ok(a) == 2 && g_msg_count == 2);
        /* reset clears state */
        aprs_reset(a);
        msglog_init();
        feed(a, x, s.n);
        check("reset then same input -> 2 lines", aprs_frames_ok(a) == 2 && g_msg_count == 2);
        aprs_destroy(a); free(x); free(s.audio);
    }

    /* negative: no carrier (discriminator of pure noise), and carrier + noise */
    {
        afsk_t s = {.audio = malloc(sizeof(double) * MAXS)};
        sig_gap(&s, 60.0);
        float *x = fm_chain(&s, 0, 0, 0);
        aprs_t *a = aprs_create();
        msglog_init();
        clock_t c0 = clock();
        feed(a, x, s.n);
        double sec = (double)(clock() - c0) / CLOCKS_PER_SEC;
        check("noise only (60 s, no carrier) -> no frames", aprs_frames_ok(a) == 0 && g_msg_count == 0);
        printf("throughput: %.1f s of audio in %.3f s = %.0fx realtime (%.1f Msamples/s)\n",
               s.n / FS, sec, s.n / FS / sec, s.n / sec / 1e6);
        aprs_destroy(a); free(x);
        x = fm_chain(&s, 800, 6, 1);
        a = aprs_create();
        msglog_init();
        feed(a, x, s.n);
        check("weak unmodulated carrier (60 s, CNR 6 dB) -> no frames", aprs_frames_ok(a) == 0 && g_msg_count == 0);
        aprs_destroy(a); free(x); free(s.audio);
    }

    printf(g_fail ? "%d FAILED\n" : "ALL PASS\n", g_fail);
    return g_fail != 0;
}
