/*
 * Host test for main/pocsag.c: build POCSAG transmissions (preamble, sync,
 * batches with address / numeric / alphanumeric codewords, BCH + parity),
 * NRZ-FSK modulate (+-4.5 kHz) a 48 kS/s complex baseband carrier with a
 * frequency offset, add noise, channel filter (+-8 kHz), FM-discriminate
 * (+-5 kHz = +-1.0) and feed the decoder in random chunks.
 *
 *   cc -O2 -Wall -Wextra -I stubs -I ../../main test_pocsag.c ../../main/pocsag.c \
 *      ../../main/dsp_util.c stubs/msglog_stub.c -lm -o test_pocsag && ./test_pocsag
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <time.h>
#include "pocsag.h"
#include "msglog.h"

extern msg_entry_t g_msgs[512];
extern size_t g_msg_count;

#define FS 48000.0
#define MAXS ((int)(FS * 70))
#define SYNC 0x7CD215D8u
#define IDLE 0x7A89C197u

static int g_fail;

/* ------------------------------------------------------------ encoder */

static uint32_t cw_make(uint32_t flag, uint32_t payload20)
{
    uint32_t w = ((flag << 20) | (payload20 & 0xFFFFF)) << 10;
    uint32_t r = w;
    for (int i = 30; i >= 10; i--)
        if (r & (1u << i)) r ^= 0x769u << (i - 10);
    w |= r & 0x3FF;
    uint32_t cw = w << 1;
    if (__builtin_popcount(cw) & 1) cw |= 1;
    return cw;
}

typedef struct {
    uint32_t cw[2048];
    int n;
} slots_t;

static int add_msg(slots_t *s, uint32_t ric, int func, const uint32_t *words, int nw)
{
    while ((s->n % 16) / 2 != (int)(ric & 7)) s->cw[s->n++] = IDLE;
    s->cw[s->n++] = cw_make(0, ((ric >> 3) << 2) | (uint32_t)func);
    int first = s->n;
    for (int i = 0; i < nw; i++) s->cw[s->n++] = cw_make(1, words[i]);
    return first; /* slot of the first message codeword */
}

static int enc_numeric(const char *txt, uint32_t *w)
{
    static const char tab[] = "0123456789*U -)(";
    int nd = (int)strlen(txt), nw = (nd + 4) / 5;
    for (int i = 0; i < nw; i++) {
        uint32_t v = 0;
        for (int j = 0; j < 5; j++) {
            int k = i * 5 + j;
            uint32_t nib = 0xC;
            if (k < nd) nib = (uint32_t)(strchr(tab, txt[k]) - tab);
            uint32_t rev = ((nib & 1) << 3) | ((nib & 2) << 1) | ((nib & 4) >> 1) | ((nib & 8) >> 3);
            v = (v << 4) | rev;
        }
        w[i] = v;
    }
    return nw;
}

static int enc_alpha(const char *txt, uint32_t *w)
{
    int nbits = 0;
    uint8_t bits[4096];
    int len = (int)strlen(txt);
    for (int i = 0; i <= len; i++) {
        unsigned c = i < len ? (unsigned char)txt[i] : 0x04; /* EOT */
        for (int b = 0; b < 7; b++) bits[nbits++] = (c >> b) & 1;
    }
    int nw = (nbits + 19) / 20;
    for (int i = 0; i < nw; i++) {
        uint32_t v = 0;
        for (int b = 0; b < 20; b++) {
            int k = i * 20 + b;
            v = (v << 1) | (k < nbits ? bits[k] : 0);
        }
        w[i] = v;
    }
    return nw;
}

/* --------------------------------------------------------------- signal */

typedef struct {
    double *dev; /* deviation in Hz */
    int n;
} fsk_t;

static void sig_gap(fsk_t *s, double sec)
{
    for (int k = (int)(sec * FS); k > 0 && s->n < MAXS; k--) s->dev[s->n++] = 0;
}

/* preamble + batches, NRZ, one-pole shaping at ~0.7 x baud */
static void sig_tx(fsk_t *s, const slots_t *sl, int baud, int inverted)
{
    static uint8_t bits[80000];
    int nb = 0;
    for (int i = 0; i < 576; i++) bits[nb++] = (uint8_t)!(i & 1);
    int nbatch = (sl->n + 15) / 16;
    for (int b = 0; b < nbatch; b++) {
        for (int k = 31; k >= 0; k--) bits[nb++] = (SYNC >> k) & 1;
        for (int c = 0; c < 16; c++) {
            uint32_t cw = b * 16 + c < sl->n ? sl->cw[b * 16 + c] : IDLE;
            for (int k = 31; k >= 0; k--) bits[nb++] = (cw >> k) & 1;
        }
    }
    double a = 1 - exp(-2 * M_PI * 0.7 * baud / FS), y = 0;
    int ns = (int)ceil(nb * FS / baud);
    for (int i = 0; i < ns && s->n < MAXS; i++) {
        int bi = (int)floor(i * (double)baud / FS);
        if (bi >= nb) bi = nb - 1;
        double v = (bits[bi] ^ inverted) ? -4500.0 : 4500.0; /* "1" = lower frequency */
        y += (v - y) * a;
        s->dev[s->n++] = y;
    }
}

static double gauss(void)
{
    double u1 = (rand() + 1.0) / (RAND_MAX + 2.0), u2 = (rand() + 1.0) / (RAND_MAX + 2.0);
    return sqrt(-2 * log(u1)) * cos(2 * M_PI * u2);
}

static float *fm_chain(const fsk_t *s, double foff, double cnr_db, int carrier)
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
        ph += 2 * M_PI * (foff + s->dev[i]) / FS;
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

static void feed(pocsag_t *p, const float *x, int n)
{
    for (int off = 0; off < n;) {
        int c = 1 + rand() % 900;
        if (c > n - off) c = n - off;
        pocsag_process(p, x + off, (size_t)c);
        off += c;
    }
}

static void check(const char *name, int ok)
{
    printf("%-62s %s\n", name, ok ? "PASS" : "FAIL");
    if (!ok) g_fail++;
}

/* expected lines must appear in order and be the only ones */
static int msgs_are(const char *const *want, int nw)
{
    if ((int)g_msg_count != nw) return 0;
    for (int i = 0; i < nw; i++)
        if (strcmp(g_msgs[i].text, want[i]) != 0 || g_msgs[i].src != MSG_POCSAG) return 0;
    return 1;
}

static const char *ALPHA_LONG =
    "The quick brown fox jumps over the lazy dog. 0123456789 !@#$%^&*()_+-=[]{};':,./<>? Batch spanning text.";

static void run_rate(int baud, int inverted, double cnr, double foff)
{
    slots_t sl = {.n = 0};
    uint32_t w[64];
    int nw, first;
    char want[4][200];

    nw = enc_numeric("0123 456", w);
    first = add_msg(&sl, 1234568, 0, w, nw);
    sl.cw[first] ^= 1u << 17;                       /* 1-bit error */
    snprintf(want[0], 200, "1234568/0 NUM %d: 0123 456", baud);

    nw = enc_alpha("Hello World 123", w);
    first = add_msg(&sl, 1234567, 3, w, nw);
    sl.cw[first + 1] ^= (1u << 3) | (1u << 25);     /* 2-bit error */
    snprintf(want[1], 200, "1234567/3 ALPHA %d: Hello World 123", baud);

    add_msg(&sl, 200001, 1, NULL, 0);               /* tone only */
    snprintf(want[2], 200, "200001/1 TONE %d", baud);

    nw = enc_alpha(ALPHA_LONG, w);
    first = add_msg(&sl, 2097151, 3, w, nw);
    sl.cw[first + 5] ^= 1u;                          /* parity bit error */
    snprintf(want[3], 200, "2097151/3 ALPHA %d: %s", baud, ALPHA_LONG);

    fsk_t s = {.dev = malloc(sizeof(double) * MAXS)};
    sig_gap(&s, 0.25);
    sig_tx(&s, &sl, baud, inverted);
    sig_gap(&s, 0.25);
    float *x = fm_chain(&s, foff, cnr, 1);
    pocsag_t *p = pocsag_create();
    msglog_init();
    feed(p, x, s.n);
    const char *const wp[4] = {want[0], want[1], want[2], want[3]};
    char name[100];
    snprintf(name, sizeof name, "%4d baud %s CNR %.0f dB off %+.0f Hz (4 msgs)", baud,
             inverted ? "inverted" : "normal  ", cnr, foff);
    check(name, msgs_are(wp, 4) && pocsag_msgs_ok(p) == 4);
    pocsag_destroy(p);
    free(x);
    free(s.dev);
}

int main(void)
{
    srand(4321);
    const int rates[3] = {512, 1200, 2400};
    for (int r = 0; r < 3; r++) {
        run_rate(rates[r], 0, 20, 0);
        run_rate(rates[r], 1, 15, 2000);
        run_rate(rates[r], 0, 12, -2000);
        run_rate(rates[r], 1, 12, -1200);
    }

    /* sensitivity (informational): messages decoded of 20 */
    printf("sensitivity (numeric msgs decoded of 20, offset +1 kHz):\n");
    for (int r = 0; r < 3; r++) {
        for (double cnr = -2; cnr <= 4; cnr += 2) {
            slots_t sl = {.n = 0};
            uint32_t w[8];
            for (int i = 0; i < 20; i++) {
                char t[16];
                snprintf(t, sizeof t, "555-%04d", i);
                int nw = enc_numeric(t, w);
                add_msg(&sl, 100000 + (uint32_t)i, 0, w, nw);
            }
            fsk_t s = {.dev = malloc(sizeof(double) * MAXS)};
            sig_gap(&s, 0.2);
            sig_tx(&s, &sl, rates[r], 0);
            sig_gap(&s, 0.2);
            float *x = fm_chain(&s, 1000, cnr, 1);
            pocsag_t *p = pocsag_create();
            msglog_init();
            feed(p, x, s.n);
            int good = 0;
            for (int i = 0; i < 20; i++) {
                char t[64];
                snprintf(t, sizeof t, "%u/0 NUM %d: 555-%04d", 100000u + (unsigned)i, rates[r], i);
                for (size_t k = 0; k < g_msg_count; k++)
                    if (strcmp(g_msgs[k].text, t) == 0) { good++; break; }
            }
            printf("  %4d baud CNR %4.1f dB: %d/20 (%zu lines)\n", rates[r], cnr, good, g_msg_count);
            pocsag_destroy(p); free(x); free(s.dev);
        }
    }

    /* negative */
    {
        fsk_t s = {.dev = malloc(sizeof(double) * MAXS)};
        sig_gap(&s, 60.0);
        float *x = fm_chain(&s, 0, 0, 0);
        pocsag_t *p = pocsag_create();
        msglog_init();
        clock_t c0 = clock();
        feed(p, x, s.n);
        double sec = (double)(clock() - c0) / CLOCKS_PER_SEC;
        check("noise only (60 s, no carrier) -> nothing", pocsag_msgs_ok(p) == 0 && g_msg_count == 0);
        printf("throughput: %.1f s of audio in %.3f s = %.0fx realtime (%.1f Msamples/s)\n",
               s.n / FS, sec, s.n / FS / sec, s.n / sec / 1e6);
        pocsag_destroy(p); free(x);
        x = fm_chain(&s, -1500, 6, 1);
        p = pocsag_create();
        msglog_init();
        feed(p, x, s.n);
        check("weak unmodulated carrier (60 s, CNR 6 dB) -> nothing", pocsag_msgs_ok(p) == 0 && g_msg_count == 0);
        pocsag_destroy(p); free(x); free(s.dev);
    }

    /* type heuristic for function bits 1/2 */
    {
        slots_t sl = {.n = 0};
        uint32_t w[16];
        int nw = enc_alpha("Call me back", w);
        add_msg(&sl, 4242, 2, w, nw);
        nw = enc_numeric("5550199", w);
        add_msg(&sl, 4243, 1, w, nw);
        fsk_t s = {.dev = malloc(sizeof(double) * MAXS)};
        sig_gap(&s, 0.1);
        sig_tx(&s, &sl, 2400, 1);
        sig_gap(&s, 0.1);
        float *x = fm_chain(&s, 500, 15, 1);
        pocsag_t *p = pocsag_create();
        msglog_init();
        feed(p, x, s.n);
        const char *const want[2] = {"4242/2 ALPHA 2400: Call me back", "4243/1 NUM 2400: 5550199"};
        check("func 1/2: alpha vs numeric heuristic", msgs_are(want, 2));
        pocsag_destroy(p); free(x); free(s.dev);
    }

    /* reset mid-stream then a clean transmission */
    {
        slots_t sl = {.n = 0};
        uint32_t w[8];
        int nw = enc_numeric("911", w);
        add_msg(&sl, 7, 0, w, nw);
        fsk_t s = {.dev = malloc(sizeof(double) * MAXS)};
        sig_gap(&s, 0.1);
        sig_tx(&s, &sl, 1200, 0);
        sig_gap(&s, 0.1);
        float *x = fm_chain(&s, 0, 20, 1);
        pocsag_t *p = pocsag_create();
        feed(p, x, s.n / 2);
        pocsag_reset(p);
        msglog_init();
        feed(p, x, s.n);
        const char *const want[1] = {"7/0 NUM 1200: 911"};
        check("reset mid-stream, then full transmission", msgs_are(want, 1) && pocsag_msgs_ok(p) == 1);
        pocsag_destroy(p); free(x); free(s.dev);
    }

    printf(g_fail ? "%d FAILED\n" : "ALL PASS\n", g_fail);
    return g_fail != 0;
}
