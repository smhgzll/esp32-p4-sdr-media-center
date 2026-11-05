/*
 * Host test for main/dabplus.c: synthesise DAB+ audio superframes (random
 * AUs with CRCs, header, firecode, RS parity with virtual interleaving),
 * split them into logical frames, prepend junk frames (unaligned start),
 * inject byte errors and check AU delivery, counters, header fields, ASC,
 * frame-slip recovery, false-lock immunity and DLS (PAD) decoding.
 *
 *   cc -O2 -Wall -Wextra -I stubs -I ../../main test_dabplus.c ../../main/dabplus.c \
 *      ../../main/dsp_util.c stubs/msglog_stub.c -lm -o test_dabplus && ./test_dabplus
 */
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <time.h>
#include "dabplus.h"
#include "dabplus_enc.h"
#include "msglog.h"

extern msg_entry_t g_msgs[512];
extern size_t g_msg_count;

static int g_fail;
static enc_rs_t g_rs;

#define CHECK(cond, ...) do { \
    if (cond) { printf("PASS "); } else { printf("FAIL "); g_fail++; } \
    printf(__VA_ARGS__); printf("\n"); } while (0)

static uint32_t g_seed = 12345;
static uint32_t rnd(void)
{
    g_seed ^= g_seed << 13;
    g_seed ^= g_seed >> 17;
    g_seed ^= g_seed << 5;
    return g_seed;
}

/* ------------------------------------------------------------ AU sink */

#define MAX_EXP 4096
typedef struct {
    uint8_t *data[MAX_EXP];
    size_t len[MAX_EXP];
    int n;
} aulist_t;

static aulist_t g_exp, g_got;
static dabplus_info_t g_last_info;

static void list_add(aulist_t *l, const uint8_t *p, size_t n)
{
    if (l->n >= MAX_EXP) return;
    l->data[l->n] = malloc(n ? n : 1);
    memcpy(l->data[l->n], p, n);
    l->len[l->n++] = n;
}

static void list_clear(aulist_t *l)
{
    for (int i = 0; i < l->n; i++) free(l->data[i]);
    l->n = 0;
}

static void on_au(void *ctx, const uint8_t *au, size_t len, const dabplus_info_t *info)
{
    (void)ctx;
    list_add(&g_got, au, len);
    g_last_info = *info;
}

/* is got[] a subsequence of exp[] (every delivered AU genuine, in order)? */
static int count_matching_subseq(const aulist_t *exp, const aulist_t *got, int *bad)
{
    int j = 0, m = 0;
    *bad = 0;
    for (int i = 0; i < got->n; i++) {
        int k = j;
        while (k < exp->n && !(exp->len[k] == got->len[i] && !memcmp(exp->data[k], got->data[i], got->len[i]))) k++;
        if (k == exp->n) {
            (*bad)++;
        } else {
            m++;
            j = k + 1;
        }
    }
    return m;
}

/* ------------------------------------------------------------ generator */

typedef struct {
    int bitrate, dac, sbr, chm, ps;
} cfg_t;

static int num_aus(const cfg_t *c) { return c->dac ? (c->sbr ? 3 : 6) : (c->sbr ? 2 : 4); }

/* random AU lengths exactly filling the superframe (prefix bytes per AU optional) */
static void random_superframe(const cfg_t *c, uint8_t *sf, enc_pad_t *pad)
{
    const int s = c->bitrate / 8, n = num_aus(c);
    const int start0 = n == 2 ? 5 : n == 3 ? 6 : n == 4 ? 8 : 11;
    const int avail = 110 * s - start0 - 2 * n;
    size_t lens[6];
    int rest = avail;
    for (int i = 0; i < n - 1; i++) {
        const int share = rest / (n - i);
        lens[i] = (size_t)(share / 2 + (int)(rnd() % (unsigned)share));
        if ((int)lens[i] > rest - (n - 1 - i) * 8) lens[i] = (size_t)(rest - (n - 1 - i) * 8);
        rest -= (int)lens[i];
    }
    lens[n - 1] = (size_t)rest;
    static uint8_t aub[6][4096];
    const uint8_t *aus[6];
    for (int i = 0; i < n; i++) {
        size_t o = 0;
        if (pad) {
            o = enc_pad_dse(pad, aub[i]);
        } else {
            aub[i][0] = (uint8_t)(rnd() & 0x7F); /* not a DSE (id 4) */
            o = 1;
        }
        for (size_t k = o; k < lens[i]; k++) aub[i][k] = (uint8_t)rnd();
        aus[i] = aub[i];
        list_add(&g_exp, aub[i], lens[i]);
    }
    if (!enc_superframe(&g_rs, sf, s, c->dac, c->sbr, c->chm, c->ps, 0, aus, lens)) {
        printf("FAIL encoder overflow\n");
        g_fail++;
    }
}

/* inject nerr distinct byte errors into codeword cw of a superframe */
static void corrupt_codeword_x(uint8_t *sf, int s, int cw, int nerr, bool spare_header)
{
    int used[120] = {0};
    for (int e = 0; e < nerr; e++) {
        int k;
        do k = (int)(rnd() % 120); while (used[k] || (spare_header && cw + k * s < 11));
        used[k] = 1;
        sf[cw + k * s] ^= (uint8_t)(1 + rnd() % 255);
    }
}

static void corrupt_codeword(uint8_t *sf, int s, int cw, int nerr)
{
    corrupt_codeword_x(sf, s, cw, nerr, false);
}

static void feed(dabplus_t *d, const uint8_t *sf, int flen)
{
    for (int f = 0; f < 5; f++) dabplus_process(d, sf + f * flen, (size_t)flen);
}

static void feed_junk(dabplus_t *d, int flen, int nframes)
{
    uint8_t fr[1152];
    for (int f = 0; f < nframes; f++) {
        for (int i = 0; i < flen; i++) fr[i] = (uint8_t)rnd();
        dabplus_process(d, fr, (size_t)flen);
    }
}

/* ------------------------------------------------------------ tests */

static void test_config(const cfg_t *c)
{
    const int s = c->bitrate / 8, flen = c->bitrate * 3, n = num_aus(c);
    const int NSF = 40;
    dabplus_t *d = dabplus_create(on_au, NULL);
    list_clear(&g_exp);
    list_clear(&g_got);
    static uint8_t sf[5 * 1152];

    const int junk = 1 + (int)(rnd() % 9);
    feed_junk(d, flen, junk);
    uint32_t injected = 0;
    for (int k = 0; k < NSF; k++) {
        random_superframe(c, sf, NULL);
        if (k >= 2) { /* first two clean, then <= 5 errors in random codewords */
            for (int cw = 0; cw < s; cw++) {
                if (rnd() % 2) {
                    const int e = 1 + (int)(rnd() % 5);
                    corrupt_codeword(sf, s, cw, e);
                    injected += (uint32_t)e;
                }
            }
        }
        feed(d, sf, flen);
    }
    dabplus_info_t in;
    dabplus_get_info(d, &in);
    int bad = 0;
    const int match = count_matching_subseq(&g_exp, &g_got, &bad);
    char tag[64];
    snprintf(tag, sizeof(tag), "%3d kbit/s dac=%d sbr=%d ch=%d ps=%d junk=%d", c->bitrate, c->dac, c->sbr, c->chm,
             c->ps, junk);
    CHECK(in.sync && in.superframes_ok == (uint32_t)NSF, "%s: sync, %u/%d superframes", tag, in.superframes_ok, NSF);
    CHECK(g_got.n == g_exp.n && match == g_exp.n && bad == 0, "%s: %d/%d AUs exact (bad %d)", tag, match, g_exp.n,
          bad);
    CHECK(in.rs_corrected == injected && in.rs_uncorrectable == 0 && in.au_crc_fail == 0 && in.firecode_fail == 0,
          "%s: RS corrected %u/%u bytes, uncorrectable %u, AU CRC fail %u", tag, in.rs_corrected, injected,
          in.rs_uncorrectable, in.au_crc_fail);
    const uint32_t core = c->dac ? (c->sbr ? 24000 : 48000) : (c->sbr ? 16000 : 32000);
    CHECK(in.num_aus == n && in.dac_rate == c->dac && in.sbr == c->sbr && in.ps == c->ps &&
              in.stereo == (c->chm || c->ps) && in.core_sample_rate == core &&
              in.output_sample_rate == (c->dac ? 48000u : 32000u) && in.bitrate == c->bitrate,
          "%s: header fields (num_aus %d, core %u, out %u)", tag, in.num_aus, in.core_sample_rate,
          in.output_sample_rate);
    /* ASC: AOT 2, rate index, channel config, frameLengthFlag=1 (+SBR/PS) */
    const int idx = core == 48000 ? 3 : core == 32000 ? 5 : core == 24000 ? 6 : 8;
    const int ch = c->chm ? 2 : 1;
    const uint8_t a0 = (uint8_t)(0x10 | (idx >> 1)), a1 = (uint8_t)(((idx & 1) << 7) | (ch << 3) | 4);
    bool asc_ok = in.asc[0] == a0 && in.asc[1] == a1;
    if (c->sbr) {
        const int eidx = c->dac ? 3 : 5;
        asc_ok = asc_ok && in.asc[2] == 0x56 && in.asc[3] == 0xE5 && (in.asc[4] & 0xF8) == (0x80 | (eidx << 3));
        asc_ok = asc_ok && in.asc_len == (size_t)(c->ps ? 7 : 5);
        if (c->ps) asc_ok = asc_ok && (in.asc[4] & 7) == 5 && in.asc[5] == 0x48 && in.asc[6] == 0x80;
    } else {
        asc_ok = asc_ok && in.asc_len == 2;
    }
    CHECK(asc_ok && in.config_seq == 1, "%s: ASC %02X %02X %02X %02X %02X %02X %02X (len %zu)", tag, in.asc[0],
          in.asc[1], in.asc[2], in.asc[3], in.asc[4], in.asc[5], in.asc[6], in.asc_len);

    /* uncorrectable: 6..12 errors in some codewords -> detected, never a wrong AU */
    list_clear(&g_exp);
    list_clear(&g_got);
    const uint32_t unc0 = in.rs_uncorrectable;
    int heavy = 0;
    for (int k = 0; k < 20; k++) {
        random_superframe(c, sf, NULL);
        /* header bytes 0..10 spared so that the superframe itself survives */
        corrupt_codeword_x(sf, s, (int)(rnd() % (unsigned)s), 6 + (int)(rnd() % 7), true);
        heavy++;
        feed(d, sf, flen);
    }
    dabplus_get_info(d, &in);
    count_matching_subseq(&g_exp, &g_got, &bad);
    /* miscorrection (decoding to a wrong codeword) has p ~ 2e-4 per codeword */
    CHECK(in.rs_uncorrectable - unc0 + 1 >= (uint32_t)heavy && in.superframes_ok == (uint32_t)(NSF + heavy) && bad == 0,
          "%s: >5 errors: %u/%d codewords flagged uncorrectable, %d AUs delivered, %u CRC fails, bad %d", tag,
          in.rs_uncorrectable - unc0, heavy, g_got.n, in.au_crc_fail, bad);
    dabplus_destroy(d);
}

static void test_slip_and_noise(void)
{
    const cfg_t c = {96, 1, 1, 0, 1};
    const int flen = 288;
    dabplus_t *d = dabplus_create(on_au, NULL);
    list_clear(&g_exp);
    list_clear(&g_got);
    static uint8_t sf[5 * 1152];
    feed_junk(d, flen, 3);
    for (int k = 0; k < 10; k++) {
        random_superframe(&c, sf, NULL);
        feed(d, sf, flen);
    }
    /* drop one frame (slip) */
    random_superframe(&c, sf, NULL);
    for (int f = 1; f < 5; f++) dabplus_process(d, sf + f * flen, flen);
    const int lost = 3;
    for (int k = 0; k < 10; k++) {
        random_superframe(&c, sf, NULL);
        feed(d, sf, flen);
    }
    dabplus_info_t in;
    dabplus_get_info(d, &in);
    int bad;
    int m = count_matching_subseq(&g_exp, &g_got, &bad);
    CHECK(in.sync && m == g_exp.n - lost && bad == 0 && in.superframes_ok == 20,
          "frame slip: resync, %d/%d AUs (1 superframe lost), firecode_fail %u", m, g_exp.n, in.firecode_fail);

    /* loss of signal: noise -> sync dropped, nothing delivered */
    const int before = g_got.n;
    feed_junk(d, flen, 100);
    dabplus_get_info(d, &in);
    CHECK(!in.sync && g_got.n == before, "noise after lock: sync lost (fails %u), no AUs", in.firecode_fail);
    dabplus_destroy(d);

    /* long noise run: no false lock */
    d = dabplus_create(on_au, NULL);
    list_clear(&g_got);
    feed_junk(d, 72 * 3, 50000);
    dabplus_get_info(d, &in);
    CHECK(in.superframes_ok == 0 && g_got.n == 0, "50000 noise frames (20 min): no false lock (%u)",
          in.superframes_ok);
    /* zero frames */
    uint8_t z[216] = {0};
    for (int i = 0; i < 100; i++) dabplus_process(d, z, sizeof(z));
    dabplus_get_info(d, &in);
    CHECK(in.superframes_ok == 0 && !in.sync, "all-zero frames: no lock");
    dabplus_destroy(d);
}

static int find_msg(const char *text)
{
    int n = 0;
    for (size_t i = 0; i < g_msg_count; i++)
        if (!strcmp(g_msgs[i].text, text)) n++;
    return n;
}

static void test_dls(bool continuation)
{
    const cfg_t c = {72, 1, 1, 0, 1};
    const int flen = 216;
    msglog_init();
    dabplus_t *d = dabplus_create(on_au, NULL);
    list_clear(&g_exp);
    list_clear(&g_got);
    static uint8_t sf[5 * 1152];
    static enc_pad_t pad;
    memset(&pad, 0, sizeof(pad));
    pad.use_continuation = continuation;

    /* UTF-8 (charset 15), Turkish letters, 3 segments */
    const char *utf = "Merhaba D\xC3\xBCnya: \xC5\x9E" "ark\xC4\xB1 \xC3\x87" "al\xC4\xB1yor - \xC4\xB0yi G\xC3\xBCnler "
                      "\xC4\x9F\xC3\xBC\xC5\x9F\xC4\xB1\xC3\xB6\xC3\xA7 \xC4\x9E\xC3\x9C\xC5\x9E\xC3\x96\xC3\x87 \xE2\x82\xAC";
    const char *exp1 = "Merhaba Dunya: Sarki Caliyor - Iyi Gunler gusioc GUSOC ?";
    enc_pad_queue_dls(&pad, (const uint8_t *)utf, strlen(utf), 15, true);
    feed_junk(d, flen, 2);
    for (int k = 0; k < 8; k++) {
        random_superframe(&c, sf, &pad);
        if (k % 2) corrupt_codeword(sf, 9, (int)(rnd() % 9), 5);
        feed(d, sf, flen);
    }
    dabplus_info_t in;
    dabplus_get_info(d, &in);
    CHECK(!strcmp(in.dls, exp1) && find_msg("DAB+ DLS: Merhaba Dunya: Sarki Caliyor - Iyi Gunler gusioc GUSOC ?") == 1,
          "DLS UTF-8%s: \"%s\"", continuation ? " (CI-less continuation)" : "", in.dls);

    /* repeated label -> no new log line */
    enc_pad_queue_dls(&pad, (const uint8_t *)utf, strlen(utf), 15, false);
    /* EBU Latin label with Turkish chars, toggle flipped; 128 chars long */
    uint8_t ebu[128];
    const uint8_t tr[] = {'I', 'S', 'T', 'A', 'N', 'B', 'U', 'L', ' ', 0x8C, 0x9C, 0x9D, 0xA4, 0x9E, 0xB5, 0x8B,
                          0x9B, 0x97, 0xD7, 0x99, 0xD9, 0x82, ' ', '$', 0xAB};
    memset(ebu, 'x', sizeof(ebu));
    memcpy(ebu, tr, sizeof(tr));
    ebu[127] = 'Z';
    char exp2[129];
    memset(exp2, 'x', 128);
    memcpy(exp2, "ISTANBUL SsgGiICcoOuU? ?$", 25);
    exp2[127] = 'Z';
    exp2[128] = 0;
    enc_pad_queue_dls(&pad, ebu, sizeof(ebu), 0, true);
    for (int k = 0; k < 14; k++) {
        random_superframe(&c, sf, &pad);
        feed(d, sf, flen);
    }
    dabplus_get_info(d, &in);
    char log2[160];
    snprintf(log2, sizeof(log2), "DAB+ DLS: %s", exp2);
    CHECK(!strcmp(in.dls, exp2) && find_msg(log2) == 1 &&
              find_msg("DAB+ DLS: Merhaba Dunya: Sarki Caliyor - Iyi Gunler gusioc GUSOC ?") == 1,
          "DLS EBU Latin 8 segments, toggle: \"%.40s...\" (len %zu)", in.dls, strlen(in.dls));

    /* corrupted data group (bad CRC) must not change the label; remove-label command clears it */
    enc_pad_t p2 = pad;
    uint8_t dg[20] = {(uint8_t)(((pad.toggle ^ 1) << 7) | 0x60 | 3), 15 << 4, 'B', 'A', 'D', '!'};
    enc_put_ccitt(dg, 6);
    dg[3] ^= 1;
    enc_pad_queue_dg(&p2, dg, 8);
    for (int k = 0; k < 2; k++) {
        random_superframe(&c, sf, &p2);
        feed(d, sf, flen);
    }
    dabplus_get_info(d, &in);
    const bool kept = !strcmp(in.dls, exp2);
    uint8_t cmd[4] = {(uint8_t)((p2.toggle << 7) | 0x10 | 0x01), 0};
    enc_put_ccitt(cmd, 2);
    enc_pad_queue_dg(&p2, cmd, 4);
    for (int k = 0; k < 2; k++) {
        random_superframe(&c, sf, &p2);
        feed(d, sf, flen);
    }
    dabplus_get_info(d, &in);
    CHECK(kept && in.dls[0] == 0, "DLS bad CRC ignored, remove-label command clears");

    int bad;
    int m = count_matching_subseq(&g_exp, &g_got, &bad);
    CHECK(m == g_exp.n && bad == 0, "AUs with DSE/PAD delivered intact (%d)", m);
    dabplus_destroy(d);
}

static void bench(void)
{
    const cfg_t c = {128, 1, 0, 1, 0};
    const int s = 16, flen = 384;
    dabplus_t *d = dabplus_create(NULL, NULL);
    static uint8_t sf[5 * 1152];
    random_superframe(&c, sf, NULL);
    const int N = 2000;
    clock_t t0 = clock();
    for (int k = 0; k < N; k++) feed(d, sf, flen);
    const double clean = (double)(clock() - t0) / CLOCKS_PER_SEC / N * 1e6;
    for (int cw = 0; cw < s; cw++) corrupt_codeword(sf, s, cw, 5);
    t0 = clock();
    for (int k = 0; k < N; k++) feed(d, sf, flen);
    const double err = (double)(clock() - t0) / CLOCKS_PER_SEC / N * 1e6;
    dabplus_destroy(d);
    d = dabplus_create(NULL, NULL);
    t0 = clock();
    feed_junk(d, flen, N * 5);
    const double noise = (double)(clock() - t0) / CLOCKS_PER_SEC / N * 1e6;
    dabplus_destroy(d);
    list_clear(&g_exp);
    printf("INFO host time per 120 ms superframe @128 kbit/s: clean %.1f us, 5 err/codeword %.1f us, "
           "searching in noise %.1f us (incl. noise generation)\n", clean, err, noise);
}

int main(void)
{
    enc_rs_init(&g_rs);
    msglog_init();
    g_seed = (uint32_t)time(NULL) | 1;
    printf("seed %u\n", g_seed);
    const cfg_t cfgs[] = {
        {48, 0, 1, 0, 1}, {48, 1, 1, 0, 0}, {72, 1, 1, 1, 0}, {72, 0, 0, 0, 0}, {96, 1, 0, 1, 0},
        {96, 1, 1, 0, 1}, {128, 1, 0, 1, 0}, {128, 0, 1, 1, 0}, {32, 0, 1, 0, 1}, {192, 1, 0, 1, 0},
        {256, 1, 0, 1, 0}, {88, 0, 0, 1, 0},
    };
    for (size_t i = 0; i < sizeof(cfgs) / sizeof(cfgs[0]); i++) test_config(&cfgs[i]);
    test_slip_and_noise();
    test_dls(false);
    test_dls(true);
    bench();
    list_clear(&g_exp);
    list_clear(&g_got);
    printf(g_fail ? "SOME FAILED (%d)\n" : "ALL PASS\n", g_fail);
    return g_fail ? 1 : 0;
}
