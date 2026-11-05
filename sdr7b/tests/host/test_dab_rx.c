/*
 * Host test for the DAB physical layer (main/dab_ofdm.c, dab_fic.c, dab_msc.c,
 * dab_viterbi.c, dab_rx.c):
 *  - self tests: FFT vs. DFT, CRC/PRBS vectors, puncturing tables (EEP, all
 *    64 UEP entries), mother code + puncturing + Viterbi with AWGN;
 *  - a real Mode I recording (CU8, 2.048 MS/s): sync, frequency offset,
 *    MER/SNR, FIB CRC rate, ensemble/service list, and every DAB+ sub-channel
 *    decoded and checked with the DAB+ superframe firecode.
 *
 *   cc -O2 -Wall -Wextra -I stubs -I ../../main test_dab_rx.c ../../main/dab_ofdm.c ../../main/dab_fic.c \
 *      ../../main/dab_msc.c ../../main/dab_viterbi.c ../../main/dab_rx.c \
 *      ../../main/dsp_util.c stubs/msglog_stub.c -lm -o test_dab_rx
 *   ./test_dab_rx [recording.iq [subch_out_dir]]
 */
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <time.h>

#include "dab_rx.h"
#include "dab_viterbi.h"

#define DEF_DIR "."  /* default: dab_12C.iq in the current directory */
#define CHUNK 16384

static int g_fail;

static void check(const char *name, int ok, const char *fmt, ...) __attribute__((format(printf, 3, 4)));
static void check(const char *name, int ok, const char *fmt, ...)
{
    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    printf("%-34s %-70s %s\n", name, buf, ok ? "PASS" : "FAIL");
    if (!ok) g_fail++;
}

static double now_s(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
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

/* ------------------------------------------------------------ self tests */

static void test_fft(void)
{
    const int n = 2048;
    dab_fft_t *f = dab_fft_create(n);
    cf32_t *x = malloc(sizeof(cf32_t) * n), *y = malloc(sizeof(cf32_t) * n);
    for (int i = 0; i < n; i++) {
        x[i].re = (float)(urand() - 0.5);
        x[i].im = (float)(urand() - 0.5);
        y[i] = x[i];
    }
    dab_fft_forward(f, y);
    double maxe = 0;
    for (int k = 0; k < n; k += 7) {
        double sr = 0, si = 0;
        for (int m = 0; m < n; m++) {
            const double a = -2 * M_PI * (double)k * m / n;
            sr += x[m].re * cos(a) - x[m].im * sin(a);
            si += x[m].re * sin(a) + x[m].im * cos(a);
        }
        const double e = hypot(sr - y[k].re, si - y[k].im);
        if (e > maxe) maxe = e;
    }
    check("fft 2048 vs DFT", maxe < 1e-3, "max abs error %.2e (|X| ~ 13)", maxe);
    free(x);
    free(y);
    dab_fft_destroy(f);
}

static void test_vectors(void)
{
    const uint16_t c = dab_crc16((const uint8_t *)"123456789", 9);
    check("FIB CRC-16 vector", c == 0xD64E, "~CRC-CCITT(\"123456789\") = %04X (exp D64E)", c);
    uint8_t p[2] = {0, 0};
    dab_prbs_xor(p, 2);
    check("energy dispersal PRBS", p[0] == 0x07 && p[1] == 0xBE, "first 16 bits %02X%02X (exp 07BE)", p[0], p[1]);
}

static void test_tables(void)
{
    int bad = 0, pad_max = 0;
    for (int i = 0; i < 64; i++) {
        dab_punct_t pu;
        int size, level;
        const int rate = dab_punct_uep(&pu, i, &size, &level);
        if (dab_punct_info_bits(&pu) != 24 * rate || (int16_t)pu.padding < 0 || pu.padding > 63) bad++;
        if (pu.padding > pad_max) pad_max = pu.padding;
    }
    check("UEP table (64 entries)", bad == 0, "inconsistent entries %d, max padding %d bits", bad, pad_max);
    bad = 0;
    int tested = 0;
    for (int opt = 0; opt < 2; opt++) {
        for (int lev = 1; lev <= 4; lev++) {
            for (int size = 1; size <= 864; size++) {
                dab_punct_t pu;
                const int rate = dab_punct_eep(&pu, opt, lev, size);
                if (!rate) continue;
                tested++;
                if (dab_punct_coded_bits(&pu) != size * 64 || dab_punct_info_bits(&pu) != 24 * rate) bad++;
            }
        }
    }
    check("EEP-A/B profiles", bad == 0 && tested > 300, "%d size/level combinations, %d inconsistent", tested, bad);
    dab_punct_t fic;
    dab_punct_fic(&fic);
    check("FIC puncturing", dab_punct_coded_bits(&fic) == 2304 && dab_punct_info_bits(&fic) == 768, "%d coded -> %d info bits",
          dab_punct_coded_bits(&fic), dab_punct_info_bits(&fic));
}

/* encode -> puncture -> BPSK + AWGN (Eb/N0 per info bit) -> int8 -> depuncture -> Viterbi */
static double run_coded(dab_viterbi_t *v, const dab_punct_t *pu, double ebn0_db, int blocks, double *raw_ber)
{
    const int info = dab_punct_info_bits(pu);
    const int coded = dab_punct_coded_bits(pu);
    uint8_t *bits = malloc(info), *mother = malloc(4 * (info + 6)), *tx = malloc(coded);
    int8_t *soft = malloc(coded), *dep = malloc(4 * (info + 6));
    uint8_t *out = malloc(info / 8);
    const double rate = (double)info / coded;
    const double sigma = sqrt(1.0 / (2.0 * rate * pow(10.0, ebn0_db / 10.0)));
    long errs = 0, raw = 0;
    for (int b = 0; b < blocks; b++) {
        for (int i = 0; i < info; i++) bits[i] = rnd() & 1;
        dab_conv_encode(bits, info, mother);
        dab_puncture(pu, mother, tx);
        for (int i = 0; i < coded; i++) {
            double s = (tx[i] ? -1.0 : 1.0) + (ebn0_db < 99 ? sigma * grand() : 0.0);
            double q = s * 40.0;
            q = q > 127 ? 127 : (q < -127 ? -127 : q);
            soft[i] = (int8_t)q;
            raw += (soft[i] < 0) != (tx[i] != 0);
        }
        dab_depuncture(pu, soft, dep);
        dab_viterbi_decode(v, dep, info, out);
        for (int i = 0; i < info; i++) errs += ((out[i >> 3] >> (7 - (i & 7))) & 1) != bits[i];
    }
    free(bits);
    free(mother);
    free(tx);
    free(soft);
    free(dep);
    free(out);
    *raw_ber = (double)raw / ((double)coded * blocks);
    return (double)errs / ((double)info * blocks);
}

static void test_viterbi(void)
{
    dab_viterbi_t *v = dab_viterbi_create(384 * 24);
    dab_punct_t pu;
    double raw, ber;
    /* noiseless: every EEP level and every UEP profile must decode exactly */
    int bad = 0;
    for (int i = 0; i < 64; i++) {
        dab_punct_uep(&pu, i, NULL, NULL);
        if (run_coded(v, &pu, 100, 1, &raw) != 0) bad++;
    }
    for (int lev = 1; lev <= 4; lev++) {
        dab_punct_eep(&pu, 0, lev, (int[]){144, 96, 72, 48}[lev - 1]); /* 96 kbit/s */
        if (run_coded(v, &pu, 100, 1, &raw) != 0) bad++;
        dab_punct_eep(&pu, 1, lev, (int[]){27, 21, 18, 15}[lev - 1] * 2); /* 64 kbit/s */
        if (run_coded(v, &pu, 100, 1, &raw) != 0) bad++;
    }
    check("viterbi noiseless (UEP+EEP)", bad == 0, "64 UEP + 8 EEP profiles, %d failed", bad);

    dab_punct_eep(&pu, 0, 3, 72); /* EEP-3A 96 kbit/s, rate 1/2 */
    ber = run_coded(v, &pu, 3.5, 60, &raw);
    check("EEP-3A, Eb/N0 3.5 dB", ber < 1e-3, "channel BER %.3f -> decoded BER %.1e", raw, ber);
    ber = run_coded(v, &pu, 2.0, 30, &raw);
    printf("%-34s channel BER %.3f -> decoded BER %.1e (info only)\n", "EEP-3A, Eb/N0 2.0 dB", raw, ber);
    dab_punct_fic(&pu); /* rate ~1/3 */
    ber = run_coded(v, &pu, 2.5, 200, &raw);
    check("FIC PI16/PI15, Eb/N0 2.5 dB", ber < 1e-3, "channel BER %.3f -> decoded BER %.1e", raw, ber);

    /* speed of the decoder alone */
    dab_punct_eep(&pu, 0, 3, 72);
    const double t0 = now_s();
    run_coded(v, &pu, 3.0, 100, &raw);
    const double dt = now_s() - t0;
    printf("    (Viterbi+encoder+noise: %.0f ns per info bit on this host)\n", dt / (100.0 * 2304) * 1e9);
    dab_viterbi_destroy(v);
}

/* --------------------------------------------------------- real signal */

static uint8_t *g_iq;
static size_t g_iq_len;

typedef struct {
    uint8_t *buf;
    size_t len, cap;
    size_t flen;
    int frames;
} frames_t;

static void frame_cb(void *ctx, const uint8_t *f, size_t len)
{
    frames_t *fr = ctx;
    if (fr->len + len > fr->cap) {
        fr->cap = (fr->cap + len) * 2;
        fr->buf = realloc(fr->buf, fr->cap);
    }
    memcpy(fr->buf + fr->len, f, len);
    fr->len += len;
    fr->flen = len;
    fr->frames++;
}

/* DAB+ superframe firecode: CRC-16 0x782F, init 0, over bytes 2..10 vs 0..1 */
static uint16_t firecode(const uint8_t *d)
{
    uint16_t c = 0;
    for (int i = 2; i < 11; i++) {
        c ^= (uint16_t)(d[i] << 8);
        for (int k = 0; k < 8; k++) c = (c & 0x8000) ? (uint16_t)((c << 1) ^ 0x782F) : (uint16_t)(c << 1);
    }
    return c;
}

static void firecode_rate(const frames_t *fr, int *pass, int *total, int *align)
{
    *pass = *total = *align = 0;
    for (int a = 0; a < 5; a++) {
        int p = 0, t = 0;
        for (int i = a; i < fr->frames; i += 5) {
            const uint8_t *d = fr->buf + (size_t)i * fr->flen;
            t++;
            p += firecode(d) == ((d[0] << 8) | d[1]);
        }
        if (p > *pass) {
            *pass = p;
            *total = t;
            *align = a;
        }
    }
}

/* P4 cost model (cycles), derived from the inner loops (RV32IMAFC, in-order,
 * ~1 instr/cycle, all buffers cache-resident; see report):
 *   per FFT'd symbol: CU8->float, DC removal and NCO mix ~25/sample, radix-2
 *   FFT ~22/butterfly (9 x 1024) + fused first stages + bit reversal,
 *   carrier extraction + CP correlation        -> ~330k
 *   per differential demod / soft-bit symbol   -> ~70k
 *   PRS impulse response (extra FFT + search)  -> ~270k
 *   Viterbi: 32 butterflies x ~14 instr + metrics/traceback -> ~500 per bit */
#define CYC_SYM 330000.0
#define CYC_DEMOD 70000.0
#define CYC_PRS 270000.0
#define CYC_VIT_BIT 500.0

static int run_rx(int subch, frames_t *fr, dab_rx_status_t *st, dab_ensemble_t *ens, double *secs, int verbose)
{
    dab_rx_t *rx = dab_rx_create();
    if (!rx) return -1;
    if (subch >= 0) dab_rx_select_subch(rx, subch, frame_cb, fr);
    uint32_t last_frames = 0;
    float mer_min = 99, mer_max = -99, f_min = 1e9f, f_max = -1e9f;
    const double t0 = now_s();
    for (size_t off = 0; off < g_iq_len; off += CHUNK) {
        const size_t n = g_iq_len - off < CHUNK ? g_iq_len - off : CHUNK;
        dab_rx_process(rx, g_iq + off, n);
        if (verbose) {
            dab_rx_get_status(rx, st);
            if (st->ofdm.frames != last_frames && st->ofdm.frames > 20) {
                last_frames = st->ofdm.frames;
                if (st->ofdm.mer_db < mer_min) mer_min = st->ofdm.mer_db;
                if (st->ofdm.mer_db > mer_max) mer_max = st->ofdm.mer_db;
                if (st->ofdm.freq_offset_hz < f_min) f_min = st->ofdm.freq_offset_hz;
                if (st->ofdm.freq_offset_hz > f_max) f_max = st->ofdm.freq_offset_hz;
            }
        }
    }
    *secs = now_s() - t0;
    dab_rx_get_status(rx, st);
    if (ens) dab_rx_get_ensemble(rx, ens);
    if (verbose) {
        printf("    MER range %.1f..%.1f dB, frequency %.1f..%.1f Hz over the recording\n", mer_min, mer_max, f_min, f_max);
    }
    dab_rx_destroy(rx);
    return 0;
}

static void test_recording(const char *path, const char *outdir)
{
    FILE *fp = fopen(path, "rb");
    if (!fp) {
        printf("recording %s not found - real-signal tests SKIPPED\n", path);
        return;
    }
    fseek(fp, 0, SEEK_END);
    g_iq_len = (size_t)ftell(fp);
    fseek(fp, 0, SEEK_SET);
    g_iq = malloc(g_iq_len);
    if (fread(g_iq, 1, g_iq_len, fp) != g_iq_len) {
        printf("read error\n");
        g_fail++;
        fclose(fp);
        return;
    }
    fclose(fp);
    const double dur = (double)g_iq_len / 2.0 / DAB_SAMPLE_RATE;
    printf("\nrecording %s: %.1f s, fed in %d-byte blocks\n", path, dur, CHUNK);

    /* pass 1: OFDM + FIC only */
    static dab_ensemble_t ens;
    dab_rx_status_t st;
    double secs;
    run_rx(-1, NULL, &st, &ens, &secs, 1);
    const dab_ofdm_status_t *o = &st.ofdm;
    const double acq_ms = o->first_lock_sample / (double)DAB_SAMPLE_RATE * 1e3;
    check("sync", o->sync == DAB_SYNC_LOCKED && o->first_lock_sample > 0 && o->sync_losses == 0,
          "locked after %.0f ms, %u frames, %u acquisitions, %u losses", acq_ms, o->frames, o->syncs, o->sync_losses);
    check("frequency / clock", fabsf(o->freq_offset_hz) < 50000, "offset %+.1f Hz (%.2f ppm @227.36 MHz), sample clock %+.2f ppm",
          o->freq_offset_hz, o->freq_offset_hz / 227.36, o->clock_ppm);
    printf("%-34s MER %.1f dB (differential QPSK, FIC symbols), SNR %.1f dB (PRS vs null), PRS peak/mean %.0f\n",
           "signal quality", o->mer_db, o->snr_db, o->prs_quality);
    const double fib_rate = st.fic.fibs ? 100.0 * st.fic.fibs_ok / st.fic.fibs : 0;
    check("FIB CRC", fib_rate > 90, "%u/%u FIBs OK (%.2f %%), %u FIGs", st.fic.fibs_ok, st.fic.fibs, fib_rate, st.fic.figs);
    const double frames_per_s = o->frames / dur;
    printf("    host: OFDM+FIC %.3f s for %.1f s of signal (%.0fx real time), %.1f FFT/frame\n", secs, dur, dur / secs,
           o->ffts / (double)(o->frames ? o->frames : 1));
    (void)frames_per_s;

    check("ensemble", ens.valid && ens.label[0] && ens.num_services > 0, "EId 0x%04X \"%s\", %d audio services, CIF count %u", ens.eid,
          ens.label, ens.num_services, ens.cif_count);
    printf("\n  SId    label             SubCh start size  protection  kbit/s  type\n");
    for (int i = 0; i < ens.num_services; i++) {
        const dab_service_t *s = &ens.services[i];
        char prot[16];
        if (!s->subch_known) snprintf(prot, sizeof(prot), "?");
        else if (s->subch.uep) snprintf(prot, sizeof(prot), "UEP %d (#%d)", s->subch.level, s->subch.uep_index);
        else snprintf(prot, sizeof(prot), "EEP %d-%c", s->subch.level, s->subch.eep_option ? 'B' : 'A');
        printf("  %04X   %-16s  %5d %5d %4d  %-11s %6d  %s\n", (unsigned)s->sid, s->label, s->subch.id, s->subch.start_cu,
               s->subch.size_cu, prot, s->subch.bitrate, s->is_dabplus ? "DAB+" : (s->ascty == 0 ? "DAB (MP2)" : "other"));
    }
    printf("\n");

    /* pass 2: every DAB+ service */
    int written = 0, tested = 0, sum_p = 0, sum_t = 0;
    double worst = 100;
    for (int i = 0; i < ens.num_services; i++) {
        const dab_service_t *s = &ens.services[i];
        if (!s->is_dabplus || !s->subch_known) continue;
        frames_t fr = {0};
        run_rx(s->subch.id, &fr, &st, NULL, &secs, 0);
        int p, t, a;
        firecode_rate(&fr, &p, &t, &a);
        const double rate = t ? 100.0 * p / t : 0;
        char name[64];
        snprintf(name, sizeof(name), "DAB+ %04X subch %d", (unsigned)s->sid, s->subch.id);
        check(name, rate > 90 && fr.flen == (size_t)s->subch.bitrate * 3,
              "%-16s %3d kbit/s: %d frames x %zu B, firecode %d/%d (%.1f %%)", s->label, s->subch.bitrate, fr.frames, fr.flen, p,
              t, rate);
        tested++;
        sum_p += p;
        sum_t += t;
        if (rate < worst) worst = rate;
        if (!written && fr.frames > 0) {
            char fn[512];
            snprintf(fn, sizeof(fn), "%s/subch_%d.bin", outdir, s->subch.id);
            FILE *of = fopen(fn, "wb");
            if (of) {
                fwrite(fr.buf, 1, fr.len, of);
                fclose(of);
                printf("    wrote %s: %d logical frames of %zu bytes (superframe alignment %d)\n", fn, fr.frames, fr.flen, a);
                written = 1;
            }
        }
        if (tested == 1) {
            /* throughput / CPU estimate for OFDM + FIC + this sub-channel */
            const dab_ofdm_status_t *so = &st.ofdm;
            const double fps = so->frames / dur;
            const double fft_per_frame = so->ffts / (double)so->frames; /* includes the PRS IFFT */
            const double demod_per_frame = 3 + 4.0 * ((s->subch.start_cu * 64 + s->subch.size_cu * 64 - 1) / 3072 -
                                                      (s->subch.start_cu * 64) / 3072 + 1);
            const double vit_bits = fps * (4 * 774 + 4.0 * (24 * s->subch.bitrate + 6));
            const double cyc = fps * ((fft_per_frame - 1) * CYC_SYM + CYC_PRS + demod_per_frame * CYC_DEMOD) + vit_bits * CYC_VIT_BIT;
            printf("    host: OFDM+FIC+MSC %.3f s for %.1f s (%.0fx real time); %.1f FFT/frame, %.0f Viterbi bits/s\n", secs, dur,
                   dur / secs, fft_per_frame, vit_bits);
            printf("    P4 estimate (400 MHz, model): %.0f Mcycles/s = %.0f %% of one core "
                   "(OFDM %.0f %%, Viterbi %.0f %%)\n",
                   cyc / 1e6, cyc / 4e6, (cyc - vit_bits * CYC_VIT_BIT) / 4e6, vit_bits * CYC_VIT_BIT / 4e6);
        }
        free(fr.buf);
    }
    check("DAB+ sub-channels", tested > 0 && sum_t > 0 && 100.0 * sum_p / sum_t > 90,
          "%d services, firecode %d/%d (%.2f %%), worst %.1f %%", tested, sum_p, sum_t, sum_t ? 100.0 * sum_p / sum_t : 0, worst);
    free(g_iq);
}

int main(int argc, char **argv)
{
    const char *path = argc > 1 ? argv[1] : DEF_DIR "/dab_12C.iq";
    const char *outdir = argc > 2 ? argv[2] : DEF_DIR;
    test_fft();
    test_vectors();
    test_tables();
    test_viterbi();
    test_recording(path, outdir);
    printf("%s\n", g_fail ? "SOME FAILED" : "ALL PASS");
    return g_fail ? 1 : 0;
}
