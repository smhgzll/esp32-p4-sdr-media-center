/*
 * ATV host tool: make test captures and decode CU8 recordings.
 *
 *   cc -O2 -I stubs -I ../../main atv_tool.c atv_sim.c ../../main/atv.c ../../main/atv_sync.c \
 *      ../../main/atv_channels.c ../../main/dsp_util.c -lm -o atv_tool
 *
 *   ./atv_tool gen out.cu8 [--std pal-bg] [--rate 2400000] [--offset -300000]
 *                          [--pattern bars|checker|hgrad|vgrad|moving|lineid|burst]
 *                          [--snr 40] [--ppm 0] [--seconds 1]
 *   ./atv_tool rtl in.iq int16|uint8|float <in_rate> out.cu8 [--rate 2400000]
 *                          [--offset -300000] [--snr 40] [--seconds 1]
 *        RTL-SDR front-end model for an external complex IQ file whose vision
 *        carrier is at 0 Hz (e.g. HackTV: -o file -t int16 -m b --filter).
 *   ./atv_tool decode in.cu8 [--std pal-bg] [--rate 2400000] [--offset -300000]
 *                          [--demod env|coh] [--nr 0..3] [--width 320]
 *                          [--block 16384] [--out prefix] [--every N]
 *                          [--notch <Hz vs tuner centre>] [--notch2 <Hz>]
 *        Decodes a recording (rtl_sdr output, the board's `atv dump`, or the
 *        two commands above), prints statistics, writes prefix_NNNN.pgm.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <time.h>

#include "atv.h"
#include "atv_sim.h"

static const char *arg_str(int argc, char **argv, const char *name, const char *def)
{
    for (int i = 1; i + 1 < argc; i++) {
        if (!strcmp(argv[i], name)) {
            return argv[i + 1];
        }
    }
    return def;
}

static double arg_num(int argc, char **argv, const char *name, double def)
{
    const char *s = arg_str(argc, argv, name, NULL);
    return s ? atof(s) : def;
}

static sim_pattern_t pattern_by_name(const char *s)
{
    static const char *n[PAT_COUNT] = {"bars", "checker", "hgrad", "vgrad", "moving", "lineid", "burst"};
    for (int i = 0; i < PAT_COUNT; i++) {
        if (!strcasecmp(s, n[i])) {
            return (sim_pattern_t)i;
        }
    }
    return PAT_BARS;
}

static int write_pgm(const char *path, const uint8_t *px, int w, int h)
{
    FILE *f = fopen(path, "wb");
    if (!f) {
        return -1;
    }
    fprintf(f, "P5\n%d %d\n255\n", w, h);
    fwrite(px, 1, (size_t)w * h, f);
    fclose(f);
    return 0;
}

typedef struct {
    const char *prefix;
    int every;
    int n;
} dec_ctx_t;

static void field_cb(void *ctx, const atv_field_t *f)
{
    dec_ctx_t *d = ctx;
    if (d->prefix && f->parity == 1 && d->every > 0 && (f->seq / 2) % (uint32_t)d->every == 0) {
        char path[512];
        snprintf(path, sizeof(path), "%s_%04d.pgm", d->prefix, d->n++);
        write_pgm(path, f->frame, f->w, f->h);
    }
}

static int cmd_decode(int argc, char **argv)
{
    const char *in = argv[2];
    FILE *f = fopen(in, "rb");
    if (!f) {
        perror(in);
        return 1;
    }
    atv_config_t c;
    atv_config_default(&c);
    const atv_standard_t *sd = atv_standard_by_key(arg_str(argc, argv, "--std", "pal-bg"));
    c.std = sd ? sd->id : ATV_STD_PAL_BG;
    c.sample_rate = (uint32_t)arg_num(argc, argv, "--rate", 2400000);
    c.carrier_offset_hz = (int32_t)arg_num(argc, argv, "--offset", -300000);
    c.demod = !strcasecmp(arg_str(argc, argv, "--demod", "env"), "coh") ? ATV_DEMOD_COHERENT : ATV_DEMOD_ENVELOPE;
    c.noise_reduction = (int)arg_num(argc, argv, "--nr", 0);
    c.out_width = (int)arg_num(argc, argv, "--width", 320);
    c.pll = (atv_pll_t)(int)arg_num(argc, argv, "--pll", ATV_PLL_NORMAL);
    const size_t block = (size_t)arg_num(argc, argv, "--block", 16384);
    dec_ctx_t d = {arg_str(argc, argv, "--out", NULL), (int)arg_num(argc, argv, "--every", 10), 0};
    atv_t *tv = atv_create(&c, field_cb, &d);
    if (!tv) {
        fprintf(stderr, "atv_create failed\n");
        return 1;
    }
    if (arg_str(argc, argv, "--notch", NULL)) {
        atv_set_notch(tv, true, (float)arg_num(argc, argv, "--notch", 0)); /* Hz vs. the tuner centre */
    }
    if (arg_str(argc, argv, "--notch2", NULL)) {
        atv_set_notch_slot(tv, 1, true, (float)arg_num(argc, argv, "--notch2", 0));
    }
    uint8_t *buf = malloc(block);
    size_t n;
    uint64_t total = 0;
    uint32_t next_report = c.sample_rate / 4;
    const clock_t t0 = clock();
    while ((n = fread(buf, 1, block, f)) > 0) {
        atv_process(tv, buf, n & ~(size_t)1);
        total += n / 2;
        if (total >= next_report) {
            next_report += c.sample_rate / 4;
            atv_stats_t s;
            atv_get_stats(tv, &s);
            printf("t=%5.2fs H %s %3.0f%% V %s F %s line %.3f us (%+.0f ppm) field %.1f lines  carrier %+.1f kHz%s"
                   "  tip %.1f dBFS  SNR %.1f dB  conf %d\n",
                   (double)total / c.sample_rate, s.h_lock ? "LOCK" : "----", s.h_match * 100.0f,
                   s.v_lock ? "LOCK" : "----", s.field_lock ? "OK" : "--", s.line_us, s.line_ppm, s.field_lines,
                   s.carrier_hz / 1e3, s.carrier_valid ? "" : "?", s.tip_dbfs, s.snr_db, atv_confidence(&s));
        }
    }
    const double cpu = (double)(clock() - t0) / CLOCKS_PER_SEC;
    atv_stats_t s;
    atv_get_stats(tv, &s);
    printf("decoded %.2f s of signal in %.2f s CPU (%.1fx real time on this PC)\n", (double)total / c.sample_rate,
           cpu, cpu > 0 ? (double)total / c.sample_rate / cpu : 0.0);
    printf("lines %u matched %u fields %u frames %u vsync %u flywheel %u resyncs %u | pulses H %u eq %u broad %u noise %u\n",
           s.lines, s.lines_matched, s.fields, s.frames, s.vsyncs, s.vsync_flywheel, s.h_resyncs, s.pulses_h,
           s.pulses_eq, s.pulses_broad, s.pulses_noise);
    if (s.notch_on) {
        printf("notch tracked %.0f Hz, tone %.1f dB vs sync tip\n", s.notch_hz, s.notch_db);
    }
    if (s.notch2_on) {
        printf("notch 2 tracked %.0f Hz, tone %.1f dB vs sync tip\n", s.notch2_hz, s.notch2_db);
    }
    printf("levels tip %.3f blank %.3f white %.3f, sync width %.2f us, native %.0f px/line, out %dx%d\n", s.tip,
           s.blank, s.white, s.sync_width_us, s.native_px, s.out_w, s.out_h);
    if (d.prefix) {
        char path[512];
        int w, h;
        const uint8_t *px = atv_frame(tv, &w, &h);
        snprintf(path, sizeof(path), "%s_last.pgm", d.prefix);
        write_pgm(path, px, w, h);
        printf("wrote %s (%dx%d)\n", path, w, h);
    }
    free(buf);
    atv_destroy(tv);
    fclose(f);
    return 0;
}

static int cmd_gen(int argc, char **argv)
{
    const atv_standard_t *sd = atv_standard_by_key(arg_str(argc, argv, "--std", "pal-bg"));
    if (!sd) {
        sd = atv_standard(ATV_STD_PAL_BG);
    }
    const double rate = arg_num(argc, argv, "--rate", 2400000);
    int k = (int)(14.0e6 / rate) + 1;
    if (k < 6) {
        k = 6;
    }
    sim_gen_cfg_t g;
    sim_gen_default(&g, sd, rate * k);
    g.pattern = pattern_by_name(arg_str(argc, argv, "--pattern", "bars"));
    g.clock_ppm = arg_num(argc, argv, "--ppm", 0);
    sim_rtl_cfg_t r;
    sim_rtl_default(&r, g.fh, rate);
    r.offset_hz = arg_num(argc, argv, "--offset", -300000);
    r.snr_db = arg_num(argc, argv, "--snr", 40);
    size_t n;
    uint8_t *cu8 = sim_capture(&g, &r, arg_num(argc, argv, "--seconds", 1.0), &n);
    FILE *f = fopen(argv[2], "wb");
    if (!f) {
        perror(argv[2]);
        return 1;
    }
    fwrite(cu8, 2, n, f);
    fclose(f);
    printf("wrote %s: %zu samples at %.0f S/s (%s, carrier %+.0f Hz from LO, SNR %.0f dB)\n", argv[2], n, rate,
           sd->name, r.offset_hz, r.snr_db);
    free(cu8);
    return 0;
}

static int cmd_rtl(int argc, char **argv)
{
    if (argc < 6) {
        return 2;
    }
    FILE *f = fopen(argv[2], "rb");
    if (!f) {
        perror(argv[2]);
        return 1;
    }
    const char *fmt = argv[3];
    const double fin = atof(argv[4]);
    sim_rtl_cfg_t r;
    sim_rtl_default(&r, fin, arg_num(argc, argv, "--rate", 2400000));
    r.offset_hz = arg_num(argc, argv, "--offset", -300000);
    r.snr_db = arg_num(argc, argv, "--snr", 40);
    r.level = arg_num(argc, argv, "--level", 0.6);
    const double secs = arg_num(argc, argv, "--seconds", 1e9);
    sim_rtl_t *rt = sim_rtl_create(&r);
    FILE *o = fopen(argv[5], "wb");
    if (!o) {
        perror(argv[5]);
        return 1;
    }
    const size_t chunk = 65536;
    const int bps = !strcmp(fmt, "int16") ? 2 : !strcmp(fmt, "float") ? 4 : 1;
    uint8_t *raw = malloc(chunk * 2 * bps);
    sim_cf_t *x = malloc(sizeof(sim_cf_t) * chunk);
    uint8_t *out = malloc(chunk * 2);
    size_t n, total = 0, nout = 0;
    while ((n = fread(raw, 2 * bps, chunk, f)) > 0 && total < secs * fin) {
        for (size_t i = 0; i < n; i++) {
            if (bps == 2) {
                const int16_t *p = (const int16_t *)raw;
                x[i].re = p[2 * i] / 32767.0f;
                x[i].im = p[2 * i + 1] / 32767.0f;
            } else if (bps == 4) {
                const float *p = (const float *)raw;
                x[i].re = p[2 * i];
                x[i].im = p[2 * i + 1];
            } else {
                x[i].re = (raw[2 * i] - 128) / 127.0f;
                x[i].im = (raw[2 * i + 1] - 128) / 127.0f;
            }
        }
        const size_t m = sim_rtl_run(rt, x, n, out, chunk);
        fwrite(out, 2, m, o);
        nout += m;
        total += n;
    }
    printf("wrote %s: %zu samples at %.0f S/s from %zu at %.0f (carrier %+.0f Hz, SNR %.0f dB)\n", argv[5], nout,
           r.fout, total, fin, r.offset_hz, r.snr_db);
    fclose(o);
    fclose(f);
    free(raw);
    free(x);
    free(out);
    sim_rtl_destroy(rt);
    return 0;
}

int main(int argc, char **argv)
{
    if (argc >= 3 && !strcmp(argv[1], "decode")) {
        return cmd_decode(argc, argv);
    }
    if (argc >= 3 && !strcmp(argv[1], "gen")) {
        return cmd_gen(argc, argv);
    }
    if (argc >= 6 && !strcmp(argv[1], "rtl")) {
        return cmd_rtl(argc, argv);
    }
    fprintf(stderr, "usage: atv_tool gen|rtl|decode ... (see the comment at the top of atv_tool.c)\n");
    return 2;
}
