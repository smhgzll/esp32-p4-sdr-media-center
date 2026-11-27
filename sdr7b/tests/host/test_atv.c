/*
 * Host tests for the analog TV decoder (main/atv*.c).
 *
 *   cc -O2 -Wall -Wextra -I stubs -I ../../main test_atv.c atv_sim.c ../../main/atv.c \
 *      ../../main/atv_sync.c ../../main/atv_channels.c ../../main/dsp_util.c -lm -o test_atv
 *   ./test_atv [hacktv_capture.cu8]
 *
 * Synthetic signals come from atv_sim.c (generator + RTL-SDR model). The
 * optional argument is an independent reference: a HackTV PAL B/G test card
 * passed through the same RTL model, e.g.
 *   hacktv -o file.iq -t int16 -m b -s 16000000 --filter test   (stop after ~0.4 s)
 *   atv_tool rtl file.iq int16 16000000 hacktv_bg.cu8 --offset -300000 --snr 40
 * Results of the three kinds of input are reported separately.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "atv.h"
#include "atv_sim.h"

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

/* ------------------------------------------------------------------ harness */

typedef struct {
    uint32_t fields, real_vsync, parity_errors;
    int last_parity;
    double t_hlock, t_vlock; /* first time (s) seen locked */
    uint8_t *frame;
    int w, h;
} run_t;

static void on_field(void *ctx, const atv_field_t *f)
{
    run_t *r = ctx;
    /* the first fields after start-up carry the initial (unknown) parity */
    if (r->fields > 2 && f->interlaced && f->parity == r->last_parity) {
        r->parity_errors++;
    }
    r->last_parity = f->parity;
    r->fields++;
    r->real_vsync += f->real_vsync;
    if (!r->frame) {
        r->frame = malloc((size_t)f->w * f->h);
        r->w = f->w;
        r->h = f->h;
    }
    memcpy(r->frame, f->frame, (size_t)f->w * f->h);
}

static uint32_t g_rng = 12345;
static uint32_t rnd(void)
{
    g_rng ^= g_rng << 13;
    g_rng ^= g_rng >> 17;
    g_rng ^= g_rng << 5;
    return g_rng;
}

/* block = 0: random sizes 2..40000 bytes */
static void run_decoder(atv_t *tv, run_t *r, const uint8_t *cu8, size_t n, uint32_t rate, size_t block)
{
    size_t off = 0;
    const size_t bytes = 2 * n;
    while (off < bytes) {
        size_t b = block ? block : 2 * (1 + rnd() % 20000);
        if (b > bytes - off) {
            b = bytes - off;
        }
        atv_process(tv, cu8 + off, b);
        off += b;
        atv_stats_t s;
        atv_get_stats(tv, &s);
        const double t = (double)(off / 2) / rate;
        if (s.h_lock && r->t_hlock == 0.0) {
            r->t_hlock = t;
        }
        if (s.v_lock && r->t_vlock == 0.0) {
            r->t_vlock = t;
        }
    }
}

static atv_t *make_dec(atv_std_id_t std, uint32_t rate, int32_t off, atv_demod_t dm, run_t *r)
{
    atv_config_t c;
    atv_config_default(&c);
    c.std = std;
    c.sample_rate = rate;
    c.carrier_offset_hz = off;
    c.demod = dm;
    c.dc_block = off > 20000 || off < -20000;
    memset(r, 0, sizeof(*r));
    r->last_parity = -1;
    return atv_create(&c, on_field, r);
}

static uint8_t *capture(const atv_standard_t *sd, sim_pattern_t pat, double rate, double off, double snr,
                        double secs, size_t *n, void (*tweak)(sim_gen_cfg_t *, sim_rtl_cfg_t *))
{
    int k = (int)(14.0e6 / rate) + 1;
    if (k < 6) {
        k = 6;
    }
    sim_gen_cfg_t g;
    sim_gen_default(&g, sd, rate * k);
    g.pattern = pat;
    sim_rtl_cfg_t rc;
    sim_rtl_default(&rc, g.fh, rate);
    rc.offset_hz = off;
    rc.snr_db = snr;
    if (tweak) {
        tweak(&g, &rc);
    }
    return sim_capture(&g, &rc, secs, n);
}

/* mean of a frame region */
static double region(const run_t *r, int x0, int x1, int y0, int y1)
{
    double s = 0.0;
    int n = 0;
    for (int y = y0; y < y1; y++) {
        for (int x = x0; x < x1; x++) {
            s += r->frame[y * r->w + x];
            n++;
        }
    }
    return n ? s / n : 0.0;
}

/* rms error of the 8 bars against 255 * (1 - k/7) */
static double bars_error(const run_t *r, double *levels)
{
    double e2 = 0.0;
    for (int k = 0; k < 8; k++) {
        const int x0 = (int)((k + 0.2) * r->w / 8.0), x1 = (int)((k + 0.8) * r->w / 8.0);
        const double m = region(r, x0, x1, 40, r->h - 40);
        if (levels) {
            levels[k] = m;
        }
        const double d = m - 255.0 * (1.0 - k / 7.0);
        e2 += d * d;
    }
    return sqrt(e2 / 8.0);
}

/* fraction of rows whose level matches PAT_LINEID at row shift `shift` */
static double lineid_score(const run_t *r, int shift)
{
    int good = 0, total = 0;
    for (int y = 4; y < r->h - 4; y++) {
        const int sy = y + shift;
        const double m = region(r, r->w / 10, r->w * 9 / 10, y, y + 1);
        const double want = 255.0 * ((sy * 37) % 61) / 60.0;
        total++;
        good += fabs(m - want) < 20.0;
    }
    return (double)good / total;
}

static void print_stats(const char *tag, const atv_stats_t *s, const run_t *r)
{
    printf("  %-26s H %s %3.0f%% V %s F %s line %+5.0f ppm carrier %+7.1f kHz SNR %5.1f dB conf %3d "
           "fields %u (vsync %u) lock %.3f/%.3f s\n",
           tag, s->h_lock ? "LOCK" : "----", s->h_match * 100, s->v_lock ? "LOCK" : "----",
           s->field_lock ? "OK" : "--", s->line_ppm, s->carrier_hz / 1e3, s->snr_db, atv_confidence(s), r->fields,
           r->real_vsync, r->t_hlock, r->t_vlock);
}

/* decode a capture, return stats; frame stays in r */
static atv_stats_t decode(atv_std_id_t std, uint32_t rate, int32_t off, atv_demod_t dm, const uint8_t *cu8,
                          size_t n, size_t block, run_t *r)
{
    atv_t *tv = make_dec(std, rate, off, dm, r);
    run_decoder(tv, r, cu8, n, rate, block);
    atv_stats_t s;
    atv_get_stats(tv, &s);
    atv_destroy(tv);
    return s;
}

/* ------------------------------------------------------------------ tests */

static const atv_standard_t *PAL;

static void test_clean(void)
{
    printf("[synthetic] PAL B/G clean, bars + line order + parity\n");
    size_t n;
    uint8_t *cu8 = capture(PAL, PAT_BARS, 2400000, -300000, 40, 0.5, &n, NULL);
    run_t r;
    atv_stats_t s = decode(ATV_STD_PAL_BG, 2400000, -300000, ATV_DEMOD_ENVELOPE, cu8, n, 16384, &r);
    print_stats("bars, 40 dB", &s, &r);
    double lv[8];
    const double e = bars_error(&r, lv);
    printf("  bars: %.0f %.0f %.0f %.0f %.0f %.0f %.0f %.0f (rms error %.1f)\n", lv[0], lv[1], lv[2], lv[3], lv[4],
           lv[5], lv[6], lv[7], e);
    CHECK(s.h_lock && s.v_lock && s.field_lock, "lock");
    CHECK(r.t_hlock > 0 && r.t_hlock < 0.01, "H lock time %.4f s", r.t_hlock);
    CHECK(r.t_vlock > 0 && r.t_vlock < 0.1, "V lock time %.3f s", r.t_vlock);
    CHECK(fabsf(s.line_ppm) < 20.0f, "line period %+.0f ppm", s.line_ppm);
    CHECK(fabsf(s.field_lines - 312.5f) < 0.6f, "field lines %.1f", s.field_lines);
    CHECK(fabsf(s.carrier_hz + 300000.0f) < 1000.0f, "carrier %.0f Hz", s.carrier_hz);
    CHECK(e < 10.0, "bars rms error %.1f", e);
    CHECK(r.parity_errors == 0, "parity errors %u", r.parity_errors);
    CHECK(s.out_w == 192 && s.out_h == 576 && fabsf(s.native_px - 124.8f) < 0.1f, "geometry");
    free(cu8);
    free(r.frame);

    cu8 = capture(PAL, PAT_LINEID, 2400000, -300000, 40, 0.3, &n, NULL);
    s = decode(ATV_STD_PAL_BG, 2400000, -300000, ATV_DEMOD_ENVELOPE, cu8, n, 16384, &r);
    const double s0 = lineid_score(&r, 0), sm1 = lineid_score(&r, -1), sp1 = lineid_score(&r, 1);
    printf("  line-id rows matching: shift 0 %.1f%%, -1 %.1f%%, +1 %.1f%%\n", 100 * s0, 100 * sm1, 100 * sp1);
    CHECK(s0 > 0.95 && sm1 < 0.2 && sp1 < 0.2, "line order / field parity");
    free(cu8);
    free(r.frame);
}

static double g_off;
static void tw_none(sim_gen_cfg_t *g, sim_rtl_cfg_t *r)
{
    (void)g;
    (void)r;
}

static void test_offsets(void)
{
    printf("[synthetic] carrier position vs. tuner centre (envelope / coherent), multiburst response\n");
    static const double offs[] = {-600000, -450000, -300000, -150000, 0, 150000, 300000};
    for (size_t i = 0; i < sizeof(offs) / sizeof(offs[0]); i++) {
        g_off = offs[i];
        size_t n;
        uint8_t *cu8 = capture(PAL, PAT_BARS, 2400000, offs[i], 40, 0.25, &n, tw_none);
        uint8_t *mb = capture(PAL, PAT_MULTIBURST, 2400000, offs[i], 40, 0.25, &n, tw_none);
        for (int dm = 0; dm < 2; dm++) {
            run_t r;
            atv_stats_t s = decode(ATV_STD_PAL_BG, 2400000, (int32_t)offs[i], (atv_demod_t)dm, cu8, n, 16384, &r);
            const double e = bars_error(&r, NULL);
            free(r.frame);
            atv_stats_t s2 = decode(ATV_STD_PAL_BG, 2400000, (int32_t)offs[i], (atv_demod_t)dm, mb, n, 16384, &r);
            /* burst amplitude per band: (p95 - p5) / 2 of a middle row band, vs 0.35 * 255 */
            double resp[5];
            for (int b = 0; b < 5; b++) {
                const int x0 = (int)((b + 0.25) * r.w / 5.0), x1 = (int)((b + 0.75) * r.w / 5.0);
                double mx = 0.0, mn = 1e9;
                for (int y = 100; y < 400; y += 2) {
                    double lo = 255, hi = 0;
                    for (int x = x0; x < x1; x++) {
                        const double v = r.frame[y * r.w + x];
                        lo = v < lo ? v : lo;
                        hi = v > hi ? v : hi;
                    }
                    mx += hi;
                    mn += lo;
                }
                mx /= 150.0;
                mn = (mn - 1e9) / 150.0;
                resp[b] = 20.0 * log10(fmax((mx - mn) / 2.0, 0.5) / (0.35 * 255.0));
            }
            free(r.frame);
            printf("  carrier %+5.0f kHz %-8s H %s V %s bars err %5.1f | response 0.5/1/1.5/2/2.5 MHz: "
                   "%+5.1f %+5.1f %+5.1f %+5.1f %+5.1f dB\n",
                   offs[i] / 1e3, atv_demod_name((atv_demod_t)dm), s.h_lock ? "LOCK" : "----",
                   s.v_lock ? "LOCK" : "----", e, resp[0], resp[1], resp[2], resp[3], resp[4]);
            if (fabs(offs[i]) <= 450000 && offs[i] != 0) {
                CHECK(s.h_lock && s.v_lock && s2.h_lock, "lock at %+.0f kHz (%s)", offs[i] / 1e3,
                      atv_demod_name((atv_demod_t)dm));
                CHECK(e < 25.0, "bars error %.1f at %+.0f kHz (%s)", e, offs[i] / 1e3, atv_demod_name((atv_demod_t)dm));
            }
        }
        free(cu8);
        free(mb);
    }
}

static void test_noise(void)
{
    printf("[synthetic] noise (carrier-to-noise in the 2.4 MHz capture bandwidth)\n");
    static const double snr[] = {30, 25, 20, 17, 15, 12, 10, 8};
    for (size_t i = 0; i < sizeof(snr) / sizeof(snr[0]); i++) {
        size_t n;
        uint8_t *cu8 = capture(PAL, PAT_BARS, 2400000, -300000, snr[i], 0.4, &n, NULL);
        for (int nr = 0; nr <= 2; nr += 2) {
            atv_config_t c;
            atv_config_default(&c);
            c.noise_reduction = nr;
            run_t r;
            memset(&r, 0, sizeof(r));
            r.last_parity = -1;
            atv_t *tv = atv_create(&c, on_field, &r);
            run_decoder(tv, &r, cu8, n, 2400000, 16384);
            atv_stats_t s;
            atv_get_stats(tv, &s);
            atv_destroy(tv);
            char tag[48];
            snprintf(tag, sizeof(tag), "CNR %2.0f dB, NR %d, bars %4.1f", snr[i], nr, bars_error(&r, NULL));
            print_stats(tag, &s, &r);
            if (snr[i] >= 15.0) {
                CHECK(s.h_lock && s.v_lock, "lock at %.0f dB (NR %d)", snr[i], nr);
            }
            free(r.frame);
        }
        free(cu8);
    }
}

static double g_ppm;
static void tw_ppm(sim_gen_cfg_t *g, sim_rtl_cfg_t *r)
{
    (void)r;
    g->clock_ppm = g_ppm;
}
static void tw_impair(sim_gen_cfg_t *g, sim_rtl_cfg_t *r)
{
    (void)g;
    r->dc_i = 0.05;
    r->dc_q = -0.03;
    r->iq_gain_db = 1.0;
    r->iq_phase_deg = 3.0;
}
static void tw_fade(sim_gen_cfg_t *g, sim_rtl_cfg_t *r)
{
    (void)g;
    r->fade_db = 6.0;
    r->fade_hz = 3.0;
}
static void tw_echo(sim_gen_cfg_t *g, sim_rtl_cfg_t *r)
{
    (void)g;
    r->echo_db = -12.0;
    r->echo_us = 1.2;
}

static void test_impairments(void)
{
    printf("[synthetic] clock error, DC / IQ imbalance, fading, multipath\n");
    static const double ppm[] = {-150, -50, 50, 150};
    for (size_t i = 0; i < 4; i++) {
        g_ppm = ppm[i];
        size_t n;
        uint8_t *cu8 = capture(PAL, PAT_BARS, 2400000, -300000, 35, 0.3, &n, tw_ppm);
        run_t r;
        atv_stats_t s = decode(ATV_STD_PAL_BG, 2400000, -300000, ATV_DEMOD_ENVELOPE, cu8, n, 16384, &r);
        char tag[40];
        snprintf(tag, sizeof(tag), "timing %+.0f ppm", ppm[i]);
        print_stats(tag, &s, &r);
        /* transmitter clock fast by p -> lines shorter in samples */
        CHECK(s.h_lock && s.v_lock && fabsf(s.line_ppm + (float)ppm[i]) < 25.0f, "ppm %.0f measured %+.0f", ppm[i],
              s.line_ppm);
        free(cu8);
        free(r.frame);
    }
    struct {
        const char *name;
        void (*fn)(sim_gen_cfg_t *, sim_rtl_cfg_t *);
        double max_err;
    } cases[] = {{"DC + IQ imbalance", tw_impair, 20.0}, {"fading 6 dB @ 3 Hz", tw_fade, 20.0},
                 {"echo -12 dB @ 1.2 us", tw_echo, 40.0}};
    for (size_t i = 0; i < 3; i++) {
        size_t n;
        uint8_t *cu8 = capture(PAL, PAT_BARS, 2400000, -300000, 35, 0.4, &n, cases[i].fn);
        run_t r;
        atv_stats_t s = decode(ATV_STD_PAL_BG, 2400000, -300000, ATV_DEMOD_ENVELOPE, cu8, n, 16384, &r);
        const double e = bars_error(&r, NULL);
        char tag[48];
        snprintf(tag, sizeof(tag), "%s, bars %.1f", cases[i].name, e);
        print_stats(tag, &s, &r);
        CHECK(s.h_lock && s.v_lock && s.field_lock && e < cases[i].max_err, "%s", cases[i].name);
        free(cu8);
        free(r.frame);
    }
}

static void tw_cw(sim_gen_cfg_t *g, sim_rtl_cfg_t *r)
{
    (void)g;
    r->cw_db = -7.0;
    r->cw_hz = 26000.0; /* 326 kHz above the picture carrier (as seen on UHF 48) */
}

static void test_notch(void)
{
    printf("[synthetic] steady interfering tone -7 dB, 326 kHz above the picture carrier\n");
    size_t n;
    uint8_t *cu8 = capture(PAL, PAT_BARS, 2400000, -300000, 35, 0.5, &n, tw_cw);
    for (int on = 0; on < 2; on++) {
        run_t r;
        atv_t *tv = make_dec(ATV_STD_PAL_BG, 2400000, -300000, ATV_DEMOD_ENVELOPE, &r);
        atv_set_notch(tv, on, 29500.0f); /* start 3.5 kHz off: the follower must pull in */
        run_decoder(tv, &r, cu8, n, 2400000, 16384);
        atv_stats_t s;
        atv_get_stats(tv, &s);
        const double e = bars_error(&r, NULL);
        char tag[64];
        snprintf(tag, sizeof(tag), "notch %s, bars %.1f", on ? "on " : "off", e);
        print_stats(tag, &s, &r);
        if (on) {
            printf("  notch tracked %.0f Hz, tone %.1f dB vs sync tip\n", s.notch_hz, s.notch_db);
            CHECK(e < 12.0 && fabsf(s.notch_hz - 26000.0f) < 300.0f && s.h_lock && s.v_lock, "notch removes the tone");
            CHECK(fabsf(s.carrier_hz + 300000.0f) < 2000.0f, "carrier measurement with the notch: %.0f Hz", s.carrier_hz);
        }
        atv_destroy(tv);
        free(r.frame);
    }
    free(cu8);
}

/* the two tones measured on UHF 48: 687.601 MHz (-9 dB, steady) and a weaker
 * one near 687.85 MHz (-17 dB) - with one canceller the other still stripes */
static void tw_cw2(sim_gen_cfg_t *g, sim_rtl_cfg_t *r)
{
    (void)g;
    r->cw_db = -8.0;
    r->cw_hz = 26000.0;   /* 326 kHz above the picture carrier */
    r->cw2_db = -15.0;
    r->cw2_hz = 283000.0; /* 583 kHz above */
}

static void test_notch2(void)
{
    printf("[synthetic] two interfering tones: -8 dB at +326 kHz and -15 dB at +583 kHz from the picture carrier\n");
    size_t n;
    uint8_t *cu8 = capture(PAL, PAT_BARS, 2400000, -300000, 35, 0.5, &n, tw_cw2);
    double err[3];
    for (int k = 0; k < 3; k++) {
        run_t r;
        atv_t *tv = make_dec(ATV_STD_PAL_BG, 2400000, -300000, ATV_DEMOD_ENVELOPE, &r);
        if (k >= 1) {
            atv_set_notch_slot(tv, 0, true, 28000.0f); /* both start a few kHz off: pull-in */
        }
        if (k >= 2) {
            atv_set_notch_slot(tv, 1, true, 280000.0f);
        }
        run_decoder(tv, &r, cu8, n, 2400000, 16384);
        atv_stats_t s;
        atv_get_stats(tv, &s);
        err[k] = bars_error(&r, NULL);
        char tag[64];
        snprintf(tag, sizeof(tag), "%s, bars %.1f", k == 0 ? "no canceller" : k == 1 ? "one tone   " : "both tones ", err[k]);
        print_stats(tag, &s, &r);
        if (k == 2) {
            printf("  tracked %.0f Hz (%.1f dB) and %.0f Hz (%.1f dB)\n", s.notch_hz, s.notch_db, s.notch2_hz, s.notch2_db);
            CHECK(fabsf(s.notch_hz - 26000.0f) < 300.0f && fabsf(s.notch2_hz - 283000.0f) < 300.0f,
                  "both tones tracked: %.0f / %.0f Hz", s.notch_hz, s.notch2_hz);
            CHECK(s.h_lock && s.v_lock && err[2] < 12.0, "two cancellers: bars error %.1f", err[2]);
            CHECK(err[2] < err[1] - 2.0, "the second canceller helps: %.1f -> %.1f", err[1], err[2]);
            CHECK(fabsf(s.carrier_hz + 300000.0f) < 2000.0f, "carrier measurement with two tones removed: %.0f Hz",
                  s.carrier_hz);
        }
        atv_destroy(tv);
        free(r.frame);
    }
    free(cu8);
}

static void test_stream(void)
{
    printf("[synthetic] block boundaries, dropped samples, signal loss\n");
    size_t n;
    uint8_t *cu8 = capture(PAL, PAT_MOVING, 2400000, -300000, 30, 0.6, &n, NULL);
    run_t a, b;
    atv_stats_t sa = decode(ATV_STD_PAL_BG, 2400000, -300000, ATV_DEMOD_ENVELOPE, cu8, n, 16384, &a);
    atv_stats_t sb = decode(ATV_STD_PAL_BG, 2400000, -300000, ATV_DEMOD_ENVELOPE, cu8, n, 0, &b);
    CHECK(a.fields == b.fields && sa.lines == sb.lines && memcmp(a.frame, b.frame, (size_t)a.w * a.h) == 0,
          "random block sizes change the output (fields %u/%u lines %u/%u)", a.fields, b.fields, sa.lines, sb.lines);
    printf("  random block sizes: %s\n", memcmp(a.frame, b.frame, (size_t)a.w * a.h) == 0 ? "identical frames" : "DIFFERENT");
    free(a.frame);
    free(b.frame);

    /* drop 5000 samples (2 ms) in the middle, with and without telling the decoder */
    for (int tell = 0; tell < 2; tell++) {
        run_t r;
        atv_t *tv = make_dec(ATV_STD_PAL_BG, 2400000, -300000, ATV_DEMOD_ENVELOPE, &r);
        const size_t cut = n / 2;
        atv_process(tv, cu8, 2 * cut);
        if (tell) {
            atv_reset(tv);
        }
        const uint32_t fields_before = r.fields;
        atv_process(tv, cu8 + 2 * (cut + 5000), 2 * (n - cut - 5000) / 2 * 2);
        atv_stats_t s;
        atv_get_stats(tv, &s);
        char tag[48];
        snprintf(tag, sizeof(tag), "2 ms gap %s", tell ? "+ atv_reset" : "unannounced");
        print_stats(tag, &s, &r);
        CHECK(s.h_lock && s.v_lock && r.fields - fields_before >= 10, "recovery after a gap (%s)", tag);
        atv_destroy(tv);
        free(r.frame);
    }

    /* signal disappears for 150 ms (noise only), then returns */
    sim_gen_cfg_t g;
    sim_gen_default(&g, PAL, 14.4e6);
    g.pattern = PAT_BARS;
    sim_rtl_cfg_t rc;
    sim_rtl_default(&rc, g.fh, 2400000);
    rc.snr_db = 30;
    sim_gen_t *gen = sim_gen_create(&g);
    sim_rtl_t *rt = sim_rtl_create(&rc);
    run_t r;
    atv_t *tv = make_dec(ATV_STD_PAL_BG, 2400000, -300000, ATV_DEMOD_ENVELOPE, &r);
    sim_cf_t *x = malloc(sizeof(sim_cf_t) * 14400);
    uint8_t *o = malloc(2 * 4096);
    int lost_seen = 0, conf_during = 0;
    double relock_t = -1;
    for (int ms = 0; ms < 600; ms++) {
        sim_rtl_set_gain(rt, (ms >= 200 && ms < 350) ? 0.0 : 1.0);
        sim_gen_run(gen, x, 14400);
        const size_t m = sim_rtl_run(rt, x, 14400, o, 4096);
        atv_process(tv, o, 2 * m);
        atv_stats_t s;
        atv_get_stats(tv, &s);
        if (ms >= 250 && ms < 350) {
            lost_seen |= !s.h_lock;
            conf_during = atv_confidence(&s) > conf_during ? atv_confidence(&s) : conf_during;
        }
        if (ms >= 350 && relock_t < 0 && s.h_lock && s.v_lock) {
            relock_t = (ms - 350) / 1000.0;
        }
    }
    printf("  signal loss 150 ms: lock dropped %s, max confidence while lost %d, re-lock after %.3f s\n",
           lost_seen ? "yes" : "NO", conf_during, relock_t);
    CHECK(lost_seen && relock_t >= 0 && relock_t < 0.15, "signal loss / recovery");
    free(x);
    free(o);
    atv_destroy(tv);
    sim_gen_destroy(gen);
    sim_rtl_destroy(rt);
    free(r.frame);
    free(cu8);
}

/* ---- non-TV signals: must not look like TV ---- */

static uint8_t qb(double v)
{
    const long x = lround(127.5 + 128.0 * v);
    return (uint8_t)(x < 0 ? 0 : x > 255 ? 255 : x);
}

static double gauss(uint32_t *s)
{
    double u1, u2;
    do {
        *s ^= *s << 13;
        *s ^= *s >> 17;
        *s ^= *s << 5;
        u1 = (*s + 0.5) / 4294967296.0;
        *s ^= *s << 13;
        *s ^= *s >> 17;
        *s ^= *s << 5;
        u2 = (*s + 0.5) / 4294967296.0;
    } while (u1 <= 0.0);
    return sqrt(-2 * log(u1)) * cos(6.283185307 * u2);
}

static void test_false_positives(void)
{
    printf("[synthetic] non-TV inputs (must not be detected)\n");
    const uint32_t rate = 2400000;
    const size_t n = rate / 2;
    uint8_t *cu8 = malloc(2 * n);
    const char *names[] = {"noise", "CW carrier", "FM broadcast", "OFDM (DVB-T-like)", "DAB-like (OFDM + nulls)"};
    for (int kind = 0; kind < 5; kind++) {
        uint32_t s = 777 + kind;
        double ph = 0.0, tone = 0.0, li = 0.0, lq = 0.0;
        for (size_t k = 0; k < n; k++) {
            double i = 0.02 * gauss(&s), q = 0.02 * gauss(&s);
            const double t = (double)k / rate;
            if (kind == 1) {
                ph += 6.283185307 * -300000.0 / rate;
                i += 0.5 * cos(ph);
                q += 0.5 * sin(ph);
            } else if (kind == 2) {
                tone += 6.283185307 * 1000.0 / rate;
                ph += 6.283185307 * (-300000.0 + 75000.0 * sin(tone)) / rate;
                i += 0.5 * cos(ph);
                q += 0.5 * sin(ph);
            } else if (kind >= 3) {
                /* band-limited complex Gaussian ~ OFDM */
                li += 0.5 * (0.25 * gauss(&s) - li);
                lq += 0.5 * (0.25 * gauss(&s) - lq);
                double a = 1.0;
                if (kind == 4 && fmod(t, 0.096) < 0.001297) {
                    a = 0.0; /* DAB null symbol */
                }
                i += a * li;
                q += a * lq;
            }
            cu8[2 * k] = qb(i);
            cu8[2 * k + 1] = qb(q);
        }
        run_t r;
        atv_stats_t st = decode(ATV_STD_PAL_BG, rate, -300000, ATV_DEMOD_ENVELOPE, cu8, n, 16384, &r);
        print_stats(names[kind], &st, &r);
        CHECK(atv_confidence(&st) < 25 && !st.v_lock, "%s detected as TV (confidence %d)", names[kind],
              atv_confidence(&st));
        free(r.frame);
    }
    free(cu8);
}

static void test_other_standards(void)
{
    printf("[synthetic] other standards\n");
    size_t n;
    const atv_standard_t *ntsc = atv_standard(ATV_STD_NTSC_M);
    uint8_t *cu8 = capture(ntsc, PAT_LINEID, 2400000, -300000, 40, 0.3, &n, NULL);
    run_t r;
    atv_stats_t s = decode(ATV_STD_NTSC_M, 2400000, -300000, ATV_DEMOD_ENVELOPE, cu8, n, 16384, &r);
    print_stats("NTSC M line-id", &s, &r);
    const double sc = lineid_score(&r, 0);
    printf("  NTSC line-id rows matching %.1f%%, field lines %.1f\n", 100 * sc, s.field_lines);
    CHECK(s.h_lock && s.v_lock && s.field_lock && fabsf(s.field_lines - 262.5f) < 0.6f && sc > 0.9, "NTSC M");
    free(cu8);
    free(r.frame);

    /* the PAL decoder must not lock vertically on NTSC (and vice versa) */
    cu8 = capture(ntsc, PAT_BARS, 2400000, -300000, 40, 0.3, &n, NULL);
    s = decode(ATV_STD_PAL_BG, 2400000, -300000, ATV_DEMOD_ENVELOPE, cu8, n, 16384, &r);
    print_stats("NTSC input, PAL decoder", &s, &r);
    CHECK(!s.h_lock || fabsf(s.line_ppm) > 5000.0f || !s.v_lock, "PAL decoder locked on NTSC");
    free(cu8);
    free(r.frame);

    const atv_standard_t *secl = atv_standard(ATV_STD_SECAM_L);
    cu8 = capture(secl, PAT_BARS, 2400000, -300000, 40, 0.3, &n, NULL);
    s = decode(ATV_STD_SECAM_L, 2400000, -300000, ATV_DEMOD_ENVELOPE, cu8, n, 16384, &r);
    const double e = bars_error(&r, NULL);
    char tag[48];
    snprintf(tag, sizeof(tag), "SECAM L (positive), bars %.1f", e);
    print_stats(tag, &s, &r);
    CHECK(s.h_lock && s.v_lock && e < 25.0, "SECAM L positive modulation");
    free(cu8);
    free(r.frame);

    static const uint32_t rates[] = {1920000, 2048000, 2560000, 2880000, 3200000};
    for (int i = 0; i < 5; i++) {
        cu8 = capture(PAL, PAT_BARS, rates[i], -300000, 35, 0.25, &n, NULL);
        s = decode(ATV_STD_PAL_BG, rates[i], -300000, ATV_DEMOD_ENVELOPE, cu8, n, 16384, &r);
        const double eb = bars_error(&r, NULL);
        snprintf(tag, sizeof(tag), "PAL at %.3f MS/s, bars %.1f", rates[i] / 1e6, eb);
        print_stats(tag, &s, &r);
        CHECK(s.h_lock && s.v_lock && eb < 25.0, "rate %u", rates[i]);
        free(cu8);
        free(r.frame);
    }
}

/* Zero-copy field buffers with the picture switched on and off at arbitrary
 * block boundaries (what the firmware does under its CPU limit): a field that
 * says it was drawn must be drawn completely - a buffer that still holds rows
 * of an older picture shows old frames again (picture jumps back and forth). */
#define ZB_N 4
#define ZB_SENT 0xA5
typedef struct {
    atv_t *tv;
    uint8_t *buf[ZB_N];
    int cur;
    size_t size;
    uint32_t fields, drawn, skipped, stale_fields, max_stale;
} zb_t;

static void zb_fill(zb_t *z, int i)
{
    memset(z->buf[i], ZB_SENT, z->size);
}

static void zb_field(void *ctx, const atv_field_t *f)
{
    zb_t *z = ctx;
    z->fields++;
    if (z->fields > 12 && f->field_buf) {
        if (f->rendered) {
            const int rows = f->interlaced ? f->h / 2 : f->h;
            uint32_t stale = 0;
            for (int y = 0; y < rows; y++) {
                const uint8_t *p = f->frame + (size_t)y * f->w;
                int x = 0;
                while (x < f->w && p[x] == ZB_SENT) {
                    x++;
                }
                stale += x == f->w;
            }
            z->drawn++;
            z->stale_fields += stale > 2;
            z->max_stale = stale > z->max_stale ? stale : z->max_stale;
        } else {
            z->skipped++;
        }
    }
    if (f->rendered) {
        z->cur = (z->cur + 1) % ZB_N; /* publish, write the next field into a fresh buffer */
        zb_fill(z, z->cur);
        atv_set_field_buffer(z->tv, z->buf[z->cur]);
    }
}

static void test_render_gating(void)
{
    printf("[render gating, zero-copy field buffers]\n");
    size_t n;
    uint8_t *cu8 = capture(PAL, PAT_BARS, 2400000, -300000, 35, 1.0, &n, NULL);
    atv_config_t c;
    atv_config_default(&c);
    c.std = ATV_STD_PAL_BG;
    c.sample_rate = 2400000;
    c.carrier_offset_hz = -300000;
    c.dc_block = true;
    zb_t z = {0};
    z.size = 1024 * 640;
    for (int i = 0; i < ZB_N; i++) {
        z.buf[i] = malloc(z.size);
    }
    z.tv = atv_create(&c, zb_field, &z);
    zb_fill(&z, 0);
    atv_set_field_buffer(z.tv, z.buf[0]);
    for (size_t off = 0; off < 2 * n; off += 16384) {
        const size_t b = 2 * n - off < 16384 ? 2 * n - off : 16384;
        atv_set_render(z.tv, rnd() % 3 != 0); /* about 53 lines per block: changes inside fields */
        atv_process(z.tv, cu8 + off, b);
    }
    printf("  fields %u: drawn %u, skipped %u, drawn with stale rows %u (max %u rows)\n", z.fields, z.drawn,
           z.skipped, z.stale_fields, z.max_stale);
    CHECK(z.drawn > 10 && z.skipped > 3, "render on and off both happened (%u / %u)", z.drawn, z.skipped);
    CHECK(z.stale_fields == 0, "%u drawn fields kept rows of an older picture", z.stale_fields);
    atv_destroy(z.tv);
    for (int i = 0; i < ZB_N; i++) {
        free(z.buf[i]);
    }
    free(cu8);
}

static void test_hacktv(const char *path)
{
    printf("[independent: HackTV] %s\n", path);
    FILE *f = fopen(path, "rb");
    if (!f) {
        printf("  skipped (cannot open)\n");
        return;
    }
    fseek(f, 0, SEEK_END);
    const long bytes = ftell(f);
    fseek(f, 0, SEEK_SET);
    uint8_t *cu8 = malloc((size_t)bytes);
    const size_t got = fread(cu8, 1, (size_t)bytes, f);
    fclose(f);
    run_t r;
    atv_stats_t s = decode(ATV_STD_PAL_BG, 2400000, -300000, ATV_DEMOD_ENVELOPE, cu8, got / 2, 16384, &r);
    print_stats("HackTV PAL B/G test card", &s, &r);
    /* top 2/3: 100 % white bar then 75 % colour bars; luma must fall bar by bar */
    double lv[8];
    int mono = 1;
    for (int k = 0; k < 8; k++) {
        lv[k] = region(&r, (int)((k + 0.25) * r.w / 8), (int)((k + 0.75) * r.w / 8), 200, 340);
        if (k > 0 && lv[k] >= lv[k - 1]) {
            mono = 0;
        }
    }
    /* expected luma (BT.601, 75 % bars after the white bar), scaled to the decoded white bar */
    static const double want[8] = {1.0, 0.665, 0.525, 0.440, 0.310, 0.224, 0.086, 0.0};
    double e2 = 0.0;
    for (int k = 0; k < 8; k++) {
        const double d = lv[k] - 255.0 * want[k];
        e2 += d * d;
    }
    printf("  bars: %.0f %.0f %.0f %.0f %.0f %.0f %.0f %.0f (rms vs BT.601 75%% bars %.1f)\n", lv[0], lv[1], lv[2],
           lv[3], lv[4], lv[5], lv[6], lv[7], sqrt(e2 / 8));
    CHECK(s.h_lock && s.v_lock && s.field_lock && r.parity_errors == 0, "HackTV lock");
    CHECK(mono, "HackTV bar luma order");
    CHECK(sqrt(e2 / 8) < 30.0, "HackTV bar levels");
    free(r.frame);
    free(cu8);
}

static void test_alloc(void)
{
    printf("[api] configure / reconfigure / destroy\n");
    atv_config_t c;
    atv_config_default(&c);
    for (int i = 0; i < 50; i++) {
        c.std = (atv_std_id_t)(i % ATV_STD_COUNT);
        c.out_width = 64 + (i * 37) % 700;
        c.sample_rate = (i & 1) ? 2400000 : 1024000;
        c.demod = (atv_demod_t)(i & 1);
        atv_t *tv = atv_create(&c, NULL, NULL);
        CHECK(tv != NULL, "create %d", i);
        if (tv) {
            c.std = ATV_STD_NTSC_M;
            CHECK(atv_configure(tv, &c), "reconfigure");
            uint8_t z[4096];
            memset(z, 128, sizeof(z));
            atv_process(tv, z, sizeof(z));
            atv_destroy(tv);
        }
    }
    /* channel tables */
    atv_channel_t ch;
    CHECK(atv_plan_channel(ATV_PLAN_EU, atv_plan_find(ATV_PLAN_EU, "E2"), &ch) && ch.picture_hz == 48250000, "E2");
    CHECK(atv_plan_channel(ATV_PLAN_EU, atv_plan_find(ATV_PLAN_EU, "32"), &ch) && ch.picture_hz == 559250000, "ch 32");
    CHECK(atv_plan_channel(ATV_PLAN_EU, atv_plan_find(ATV_PLAN_EU, "E12"), &ch) && ch.picture_hz == 224250000, "E12");
    CHECK(atv_plan_channel(ATV_PLAN_EU, atv_plan_find(ATV_PLAN_EU, "69"), &ch) && ch.picture_hz == 855250000, "69");
    CHECK(atv_plan_count(ATV_PLAN_EU) == 60, "EU plan has %d channels", atv_plan_count(ATV_PLAN_EU));
    CHECK(atv_plan_find_hz(ATV_PLAN_EU, 559300000) == atv_plan_find(ATV_PLAN_EU, "32"), "find by frequency");
}

int main(int argc, char **argv)
{
    PAL = atv_standard(ATV_STD_PAL_BG);
    test_alloc();
    test_clean();
    test_offsets();
    test_noise();
    test_impairments();
    test_notch();
    test_notch2();
    test_stream();
    test_false_positives();
    test_other_standards();
    test_render_gating();
    if (argc > 1) {
        test_hacktv(argv[1]);
    }
    printf("\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
