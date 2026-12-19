/*
 * Host test for main/dsp.c: synthesise CU8 IQ for each mode, demodulate,
 * and measure the recovered 1 kHz tone (frequency + SNR) and channel power.
 *
 *   cc -O2 -I stubs -I ../../main test_dsp.c ../../main/dsp.c ../../main/dsp_util.c -lm -o test_dsp && ./test_dsp
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include "dsp.h"

#define FS DSP_IQ_RATE
#define SECONDS 1.0
#define TONE 1000.0

static uint8_t q8(double v) {
    double x = v * 127.5 + 127.5 + ((rand() / (double)RAND_MAX) - 0.5); /* dither */
    return x < 0 ? 0 : x > 255 ? 255 : (uint8_t)x;
}

/* Least-squares fit of a sine at f; returns fitted power / residual power in dB */
static double tone_ratio_db(const float *a, int n, double f, double fs, double *dom) {
    double cc = 0, ss = 0, cs = 0, xc = 0, xs = 0;
    for (int i = 0; i < n; i++) {
        double c = cos(2 * M_PI * f * i / fs), s = sin(2 * M_PI * f * i / fs);
        cc += c * c; ss += s * s; cs += c * s; xc += a[i] * c; xs += a[i] * s;
    }
    double det = cc * ss - cs * cs;
    double A = (xc * ss - xs * cs) / det, B = (xs * cc - xc * cs) / det;
    double mean = 0; for (int i = 0; i < n; i++) mean += a[i]; mean /= n;
    double sig = 0, res = 0;
    for (int i = 0; i < n; i++) {
        double fit = A * cos(2 * M_PI * f * i / fs) + B * sin(2 * M_PI * f * i / fs);
        sig += fit * fit; double r = a[i] - mean - fit; res += r * r;
    }
    int zc = 0; for (int i = 1; i < n; i++) if ((a[i-1] < mean) != (a[i] < mean)) zc++;
    *dom = zc / 2.0 / (n / fs);
    if (res < 1e-20) res = 1e-20;
    return 10 * log10(sig / res);
}

typedef enum { SIG_FM_WIDE, SIG_FM_NARROW, SIG_AM, SIG_SSB_UPPER, SIG_SSB_LOWER } sig_t;

static int run(const char *name, demod_mode_t mode, sig_t sig, double carrier_off, double tune_off,
               double audio_hz, double min_snr) {
    const int n = (int)(FS * SECONDS);
    uint8_t *iq = malloc(2 * n);
    double ph = 0;
    for (int i = 0; i < n; i++) {
        double t = (double)i / FS, re, im;
        double m = sin(2 * M_PI * TONE * t);
        switch (sig) {
        case SIG_FM_WIDE:   ph += 2 * M_PI * (carrier_off + 75000 * 0.5 * m) / FS; re = cos(ph); im = sin(ph); break;
        case SIG_FM_NARROW: ph += 2 * M_PI * (carrier_off + 3000 * m) / FS; re = cos(ph); im = sin(ph); break;
        case SIG_AM: { double a = 0.5 * (1 + 0.6 * m); double p = 2 * M_PI * carrier_off * t;
                       re = a * cos(p); im = a * sin(p); break; }
        case SIG_SSB_UPPER: case SIG_SSB_LOWER: { double f = carrier_off + (sig == SIG_SSB_UPPER ? 1 : -1) * audio_hz;
                       double p = 2 * M_PI * f * t; re = 0.5 * cos(p); im = 0.5 * sin(p); break; }
        }
        re *= 0.8; im *= 0.8;
        iq[2*i] = q8(re); iq[2*i+1] = q8(im);
    }
    dsp_chain_t *d = dsp_chain_create();
    dsp_chain_set_mode(d, mode);
    dsp_chain_set_offset(d, (int32_t)tune_off);
    float *audio = malloc(sizeof(float) * DSP_AUDIO_RATE * 4);
    size_t na = 0;
    for (int off = 0; off < n * 2; off += 16384) {
        int len = (n * 2 - off) < 16384 ? (n * 2 - off) : 16384;
        na += dsp_chain_process(d, iq + off, len, audio + 2 * na, DSP_AUDIO_RATE * 2 - na);
    }
    for (size_t i = 0; i < na; i++) audio[i] = audio[2 * i]; /* left channel */
    /* skip filter/AGC settling */
    const int skip = DSP_AUDIO_RATE / 4;
    double dom;
    double snr = tone_ratio_db(audio + skip, (int)na - skip, audio_hz, DSP_AUDIO_RATE, &dom);
    double peak = 0; for (size_t i = skip; i < na; i++) peak = fmax(peak, fabs(audio[i]));
    int ok = snr >= min_snr && fabs(dom - audio_hz) < audio_hz * 0.05 && peak > 0.05 && peak <= 1.5;
    printf("%-34s audio=%5zu  tone=%6.0f Hz  SNR=%6.1f dB  peak=%.2f  ch=%6.1f dBFS  %s\n",
           name, na, dom, snr, peak, dsp_chain_channel_dbfs(d), ok ? "PASS" : "FAIL");
    dsp_chain_destroy(d); free(iq); free(audio);
    return ok;
}

/* FM stereo: MPX = 0.9*((L+R)/2 + (L-R)/2*sin(2wt)) + 0.09*sin(wt), 75 kHz
 * deviation. L = 1 kHz, R = 400 Hz (or no pilot = mono). Checks the pilot
 * lock and the channel separation. */
static double goertzel_db(const float *x, int n, int stride, double f)
{
    double w = 2 * M_PI * f / DSP_AUDIO_RATE, c = 2 * cos(w), s1 = 0, s2 = 0;
    for (int i = 0; i < n; i++) { double s0 = x[i * stride] + c * s1 - s2; s2 = s1; s1 = s0; }
    return 10 * log10((s1 * s1 + s2 * s2 - c * s1 * s2) / n / n + 1e-20);
}

/* mono: 0 stereo, 1 switched to mono, 2 mono for the first 0.5 s, then back to stereo */
static int run_fm_stereo(int pilot, int mono)
{
    const int n = FS * 1.5;
    uint8_t *iq = malloc(2 * (size_t)n);
    double ph = 0;
    for (int i = 0; i < n; i++) {
        double t = (double)i / FS;
        double L = 0.8 * sin(2 * M_PI * 1000 * t), R = 0.8 * sin(2 * M_PI * 400 * t);
        double wt = 2 * M_PI * 19000 * t;
        double mpx = 0.9 * ((L + R) / 2 + (pilot ? (L - R) / 2 * sin(2 * wt) : 0)) + (pilot ? 0.09 * sin(wt) : 0);
        ph += 2 * M_PI * (100000 + 75000 * mpx) / FS;
        iq[2 * i] = q8(0.8 * cos(ph));
        iq[2 * i + 1] = q8(0.8 * sin(ph));
    }
    dsp_chain_t *d = dsp_chain_create();
    dsp_chain_set_mode(d, DEMOD_WFM);
    dsp_chain_set_offset(d, 100000);
    dsp_chain_set_deemph(d, 0);
    float *a = malloc(sizeof(float) * 2 * 80000);
    size_t na = 0;
    for (int off = 0; off < n * 2; off += 16384) {
        int len = (n * 2 - off) < 16384 ? (n * 2 - off) : 16384;
        dsp_chain_set_mono(d, mono == 1 || (mono == 2 && off < FS));
        na += dsp_chain_process(d, iq + off, len, a + 2 * na, 80000 - na);
    }
    const int skip = DSP_AUDIO_RATE, m = (int)na - skip; /* after 1 s */
    const float *x = a + 2 * skip;
    double l1k = goertzel_db(x, m, 2, 1000), l400 = goertzel_db(x, m, 2, 400);
    double r1k = goertzel_db(x + 1, m, 2, 1000), r400 = goertzel_db(x + 1, m, 2, 400);
    int ok;
    if (pilot && mono != 1) {
        ok = dsp_chain_stereo(d) && (l1k - r1k) > 25 && (r400 - l400) > 25;
        printf("%-34s pilot %.3f stereo %d  sep L %.1f dB R %.1f dB  %s\n", mono ? "WFM stereo again after mono" : "WFM stereo separation",
               dsp_chain_pilot_level(d), dsp_chain_stereo(d), l1k - r1k, r400 - l400, ok ? "PASS" : "FAIL");
    } else {
        ok = !dsp_chain_stereo(d) && fabs(l1k - r1k) < 0.5 && fabs(l400 - r400) < 0.5;
        printf("%-34s stereo %d  L-R diff %.2f / %.2f dB  %s\n", mono ? "WFM switched to mono" : "WFM without pilot -> mono",
               dsp_chain_stereo(d), l1k - r1k, l400 - r400, ok ? "PASS" : "FAIL");
    }
    dsp_chain_destroy(d); free(iq); free(a);
    return ok;
}

/* Opposite-sideband rejection: channel power (after the sideband filter)
 * for a tone in the wanted vs. the unwanted sideband, both 1.5 kHz off. */
static int run_ssb_rejection(void) {
    const int n = FS / 2;
    uint8_t *iq = malloc(2 * n);
    float *a = malloc(sizeof(float) * 96000);
    double pw[2];
    for (int pass = 0; pass < 2; pass++) {
        for (int i = 0; i < n; i++) {
            double f = 240000 + (pass ? -1500 : 1500), p = 2 * M_PI * f * i / FS;
            iq[2*i] = q8(0.4 * cos(p)); iq[2*i+1] = q8(0.4 * sin(p));
        }
        dsp_chain_t *d = dsp_chain_create();
        dsp_chain_set_mode(d, DEMOD_USB);
        dsp_chain_set_offset(d, 240000);
        size_t na = 0;
        for (int off = 0; off < n * 2; off += 16384) {
            int len = (n * 2 - off) < 16384 ? (n * 2 - off) : 16384;
            na += dsp_chain_process(d, iq + off, len, a + 2 * na, 48000 - na);
        }
        pw[pass] = dsp_chain_channel_dbfs(d);
        dsp_chain_destroy(d);
    }
    double rej = pw[0] - pw[1];
    int ok = rej > 30;
    printf("%-34s wanted %.1f dBFS, opposite %.1f dBFS -> %.1f dB  %s\n", "USB opposite-sideband rejection",
           pw[0], pw[1], rej, ok ? "PASS" : "FAIL");
    free(iq); free(a);
    return ok;
}

static int run_spectrum(void) {
    spectrum_t *s = spectrum_create();
    const int n = 8192;
    uint8_t *iq = malloc(2 * n);
    const double f = 120000; /* +120 kHz -> bin 512 + 128 */
    for (int i = 0; i < n; i++) { double p = 2 * M_PI * f * i / FS; iq[2*i] = q8(0.5 * cos(p)); iq[2*i+1] = q8(0.5 * sin(p)); }
    int got = spectrum_feed(s, iq, 2 * n, 1);
    float db[DSP_FFT_SIZE]; spectrum_get_db(s, db);
    int pk = 0; for (int k = 0; k < DSP_FFT_SIZE; k++) if (db[k] > db[pk]) pk = k;
    int expect = DSP_FFT_SIZE / 2 + (int)lround(f / ((double)FS / DSP_FFT_SIZE));
    int ok = got && abs(pk - expect) <= 1 && db[pk] > -12 && db[pk] < 3;
    printf("%-34s peak bin %d (expect %d) at %.1f dBFS, floor %.1f dB  %s\n", "spectrum +120 kHz tone",
           pk, expect, db[pk], db[100], ok ? "PASS" : "FAIL");
    free(iq);
    return ok;
}

/* Zoomed view: two tones 200 Hz apart near the view centre are separate peaks at the right place and level, and a
 * strong signal outside the view leaves no image in it. */
static void zoom_tap(void *ctx, const cf32_t *x, uint32_t n) { spectrum_zoom_push(ctx, x, n); }

/* chain: fed from the receive chain (240 kHz around a channel 3 kHz below the view centre) instead of the raw IQ */
static int run_zoom(int zoom, int chain) {
    spectrum_zoom_t *z = spectrum_zoom_create();
    const int32_t view = 240000;
    const double span = (double)FS / zoom, bin = span / DSP_FFT_SIZE;
    const double f1 = view + 0.2 * span, f2 = f1 + 8 * bin; /* in view */
    const double fo = view + 0.8 * span;                    /* out of view; folds to -0.2 span (+ 1 span) if not filtered */
    const int n = 8192, blocks = 12;
    uint8_t *iq = malloc(2 * n);
    double p1 = 0, p2 = 0, po = 0;
    int frames = 0;
    const int32_t vfo = view - 3000;
    dsp_chain_t *d = dsp_chain_create();
    dsp_chain_set_mode(d, zoom == 8 ? DEMOD_WFM : DEMOD_USB);
    dsp_chain_set_offset(d, vfo);
    float *audio = malloc(sizeof(float) * 2 * 2048);
    spectrum_zoom_set(z, zoom, chain ? DSP_MID_RATE : FS, chain ? view - vfo : view);
    const int has_out = fo < FS / 2;
    for (int b = 0; b < blocks; b++) {
        for (int i = 0; i < n; i++) {
            const double re = 0.2 * cos(p1) + 0.02 * cos(p2) + (has_out ? 0.5 * cos(po) : 0);
            const double im = 0.2 * sin(p1) + 0.02 * sin(p2) + (has_out ? 0.5 * sin(po) : 0);
            iq[2 * i] = q8(re);
            iq[2 * i + 1] = q8(im);
            p1 += 2 * M_PI * f1 / FS; p2 += 2 * M_PI * f2 / FS; po += 2 * M_PI * fo / FS;
        }
        const int div = chain ? 4 : 1;
        const int wanted = spectrum_zoom_begin(z, n / div, FS / 25 / div);
        if (chain) {
            if (b == blocks / 2) { /* retuned while running: must not be visible */
                dsp_chain_set_offset(d, vfo + 1000);
                spectrum_zoom_shift(z, view - vfo - 1000);
            }
            dsp_chain_set_mid_tap(d, wanted ? zoom_tap : NULL, z);
            dsp_chain_process(d, iq, 2 * n, audio, 2048);
        } else if (wanted) {
            spectrum_zoom_push_iq(z, iq, n);
        }
        frames += spectrum_zoom_finish(z);
    }
    float db[DSP_FFT_SIZE];
    spectrum_zoom_get_db(z, db);
    const int e1 = DSP_FFT_SIZE / 2 + (int)lround(0.2 * DSP_FFT_SIZE), e2 = e1 + 8;
    int pk = 0;
    for (int k = 0; k < DSP_FFT_SIZE; k++) if (db[k] > db[pk]) pk = k;
    float other = -200; /* strongest thing in the visible part away from the two tones */
    for (int k = 40; k < DSP_FFT_SIZE - 40; k++) if (abs(k - e1) > 14 && db[k] > other) other = db[k];
    int ok = frames == 2 && abs(pk - e1) <= 1 && fabs(db[pk] + 14.0) < 1.5 && db[e2] > -35.5 && db[e2] < -32 &&
             db[e1 + 4] < db[e2] - 10 && other < (chain ? -60 : -65);
    char name[64];
    snprintf(name, sizeof(name), "zoom x%d (%.0f kHz)%s", zoom, span / 1000, chain ? " from the chain" : "");
    printf("%-34s peaks %.1f / %.1f dBFS, rest %.1f dB, %d frames  %s\n", name, db[pk], db[e2], other, frames, ok ? "PASS" : "FAIL");
    free(iq);
    free(audio);
    dsp_chain_destroy(d);
    return ok;
}

int main(void) {
    int ok = 1;
    ok &= run("WFM  +240k offset, 1 kHz",  DEMOD_WFM, SIG_FM_WIDE,   240000, 240000, TONE, 20);
    ok &= run("WFM  -300k offset, 1 kHz",  DEMOD_WFM, SIG_FM_WIDE,  -300000,-300000, TONE, 20);
    ok &= run("NFM  +240k, 3 kHz dev",     DEMOD_NFM, SIG_FM_NARROW, 240000, 240000, TONE, 15);
    ok &= run("AM   +240k, 60% mod",       DEMOD_AM,  SIG_AM,        240000, 240000, TONE, 20);
    ok &= run("USB  +240k, 1.2 kHz tone",  DEMOD_USB, SIG_SSB_UPPER, 240000, 240000, 1200, 20);
    ok &= run("LSB  +240k, 1.2 kHz tone",  DEMOD_LSB, SIG_SSB_LOWER, 240000, 240000, 1200, 20);
    ok &= run("NFM  mistuned 2 kHz",       DEMOD_NFM, SIG_FM_NARROW, 242000, 240000, TONE, 10);
    ok &= run_fm_stereo(1, 0);
    ok &= run_fm_stereo(0, 0);
    ok &= run_fm_stereo(1, 1);
    ok &= run_fm_stereo(1, 2);
    ok &= run_ssb_rejection();
    ok &= run_spectrum();
    for (int z = 2; z <= DSP_ZOOM_MAX; z *= 2) {
        ok &= run_zoom(z, 0);
        if (z >= 8) {
            ok &= run_zoom(z, 1);
        }
    }
    printf("%s\n", ok ? "ALL PASS" : "SOME FAILED");
    return ok ? 0 : 1;
}
