/*
 * Host tests of the audio equaliser (main/audio_eq.c): band gains measured with sines, response function vs.
 * measurement, auto preamp, limiter ceiling, mono == stereo, settings changed while audio flows, extremes.
 *
 * cc -O2 -Wall -I ../../main test_audio_eq.c ../../main/audio_eq.c -lm -o test_audio_eq && ./test_audio_eq
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "audio_eq.h"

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

#define FS 48000
#define N (FS / 2)

static float buf[2 * N];

/* gain in dB of the EQ for a sine at f (steady state, second half) */
static float measure(const aeq_settings_t *s, float f, float amp, float *peak_out)
{
    aeq_t e;
    aeq_init(&e, FS);
    aeq_set(&e, s);
    for (int i = 0; i < N; i++) {
        buf[2 * i] = buf[2 * i + 1] = amp * sinf(2.0f * (float)M_PI * f * i / FS);
    }
    for (int off = 0; off < N; off += 128) {
        aeq_process(&e, &buf[2 * off], N - off < 128 ? (uint32_t)(N - off) : 128);
    }
    double pin = 0, pout = 0;
    float pk = 0;
    for (int i = N / 2; i < N; i++) {
        const double x = amp * sin(2.0 * M_PI * f * i / FS);
        pin += x * x;
        pout += (double)buf[2 * i] * buf[2 * i];
        pk = fabsf(buf[2 * i]) > pk ? fabsf(buf[2 * i]) : pk;
    }
    if (peak_out) {
        *peak_out = pk;
    }
    return (float)(10.0 * log10(pout / pin));
}

static void test_identity(void)
{
    printf("identity\n");
    aeq_t e;
    aeq_init(&e, FS);
    float x[256], y[256];
    for (int i = 0; i < 256; i++) {
        x[i] = y[i] = 0.7f * sinf(i * 0.37f);
    }
    aeq_process(&e, y, 128);
    CHECK(memcmp(x, y, sizeof(x)) == 0, "disabled: bit exact");
    aeq_settings_t s;
    aeq_default(&s);
    s.enabled = true;
    aeq_set(&e, &s);
    aeq_process(&e, y, 128);
    float d = 0;
    for (int i = 0; i < 256; i++) {
        d = fmaxf(d, fabsf(x[i] - y[i]));
    }
    CHECK(d < 1e-6f, "enabled, flat, below the ceiling: unchanged (max diff %g)", d);
}

static void test_bands(void)
{
    printf("bands\n");
    for (int b = 0; b < AEQ_BANDS; b++) {
        aeq_settings_t s;
        aeq_default(&s);
        s.enabled = true;
        s.auto_preamp = false;
        s.limiter = false;
        s.gain_db[b] = 6.0f;
        const float fc = aeq_band_hz[b];
        const float g = measure(&s, fc, 0.25f, NULL);
        const float far = b >= 2 ? measure(&s, fc / 4.0f, 0.25f, NULL) : measure(&s, fc * 4.0f, 0.25f, NULL);
        const float nb = b >= 1 ? aeq_response_db(&s, FS, aeq_band_hz[b - 1]) : aeq_response_db(&s, FS, aeq_band_hz[1]);
        CHECK(fabsf(nb) < 0.3f, "band %d: neighbour centre %.2f dB (compensated)", b, nb);
        const float model = aeq_response_db(&s, FS, fc);
        printf("  %6.0f Hz +6 dB: measured %+.2f dB at the centre (model %+.2f), %+.2f dB two octaves away\n", fc, g,
               model, far);
        CHECK(fabsf(g - 6.0f) < 0.3f, "band %d centre gain %.2f", b, g);
        CHECK(fabsf(g - model) < 0.2f, "band %d model %.2f vs measured %.2f", b, model, g);
        CHECK(far < 1.0f, "band %d leaks %.2f dB two octaves away", b, far);
    }
    /* cut */
    aeq_settings_t s;
    aeq_default(&s);
    s.enabled = true;
    s.auto_preamp = false;
    s.limiter = false;
    s.gain_db[5] = -12.0f;
    const float g = measure(&s, 1000.0f, 0.5f, NULL);
    CHECK(fabsf(g + 12.0f) < 0.4f, "-12 dB cut at 1 kHz: %.2f", g);
    /* all bands +6: overall lift with little ripple */
    for (int b = 0; b < AEQ_BANDS; b++) {
        s.gain_db[b] = 6.0f;
    }
    float lo = 99, hi = -99;
    for (int i = 0; i <= 60; i++) {
        const float f = 40.0f * powf(300.0f, i / 60.0f); /* 40 Hz .. 12 kHz */
        const float r = aeq_response_db(&s, FS, f);
        lo = fminf(lo, r);
        hi = fmaxf(hi, r);
    }
    printf("  all bands +6 dB: %.2f .. %.2f dB from 40 Hz to 12 kHz\n", lo, hi);
    CHECK(hi - lo < 1.0f && fabsf(lo - 6.0f) < 1.0f, "all +6: ripple %.2f dB", hi - lo);
    /* slider values reached at every centre for a preset */
    aeq_apply_preset(&s, 3);
    float worst = 0;
    for (int b = 0; b < AEQ_BANDS; b++) {
        worst = fmaxf(worst, fabsf(aeq_response_db(&s, FS, aeq_band_hz[b]) - s.gain_db[b]));
    }
    printf("  Loudness preset: curve within %.2f dB of the sliders at the band centres\n", worst);
    CHECK(worst < 0.25f, "preset curve error %.2f dB", worst);
}

static void test_presets_preamp_limiter(void)
{
    printf("presets, preamp, limiter\n");
    CHECK(aeq_preset_count >= 8 && strcmp(aeq_presets[0].name, "Flat") == 0, "presets");
    for (int p = 0; p < aeq_preset_count; p++) {
        int ok = 1;
        for (int b = 0; b < AEQ_BANDS; b++) {
            ok &= fabsf(aeq_presets[p].gain_db[b]) <= AEQ_GAIN_MAX;
        }
        CHECK(ok, "preset %s in range", aeq_presets[p].name);
    }
    aeq_settings_t s;
    aeq_default(&s);
    s.enabled = true;
    aeq_apply_preset(&s, 1); /* bass boost */
    CHECK(s.preset == 1 && s.gain_db[0] == 6.0f, "apply preset");
    const float ap = aeq_auto_preamp_db(&s, FS);
    float mx = 0;
    for (int i = 0; i <= 200; i++) {
        mx = fmaxf(mx, aeq_response_db(&s, FS, 20.0f * powf(1000.0f, i / 200.0f)));
    }
    printf("  bass boost: curve peak %+.2f dB, auto preamp %+.2f dB\n", mx, ap);
    CHECK(fabsf(ap + mx) < 0.3f, "auto preamp cancels the peak");
    float pk;
    s.limiter = false;
    measure(&s, 45.0f, 1.0f, &pk);
    CHECK(pk < 1.03f, "auto preamp: a full-scale bass tone stays at full scale (peak %.3f)", pk);

    /* limiter: +12 dB on a loud tone without preamp */
    aeq_default(&s);
    s.enabled = true;
    s.auto_preamp = false;
    s.preamp_db = 0;
    s.limiter = true;
    s.gain_db[5] = 12.0f;
    measure(&s, 1000.0f, 0.9f, &pk);
    printf("  +12 dB on a 0.9 tone: peak %.4f with the limiter\n", pk);
    CHECK(pk <= 0.9771f, "limiter ceiling (peak %.4f)", pk);
    s.limiter = false;
    measure(&s, 1000.0f, 0.9f, &pk);
    CHECK(pk > 3.0f, "without the limiter it would be %.2f x full scale", pk);
}

static void test_mono_and_changes(void)
{
    printf("mono path, live changes, extremes\n");
    aeq_settings_t s;
    aeq_default(&s);
    s.enabled = true;
    aeq_apply_preset(&s, 3);
    aeq_t a, b;
    aeq_init(&a, FS);
    aeq_init(&b, FS);
    aeq_set(&a, &s);
    aeq_set(&b, &s);
    static float st[2 * 4096], mo[4096];
    for (int i = 0; i < 4096; i++) {
        const float v = 0.4f * sinf(i * 0.05f) + 0.2f * sinf(i * 0.9f);
        st[2 * i] = st[2 * i + 1] = mo[i] = v;
    }
    for (int off = 0; off < 4096; off += 128) {
        aeq_process(&a, &st[2 * off], 128);
        aeq_process_mono(&b, &mo[off], 128);
    }
    float d = 0;
    for (int i = 0; i < 4096; i++) {
        d = fmaxf(d, fabsf(st[2 * i] - mo[i]));
    }
    CHECK(d < 1e-5f, "mono path == stereo left (max diff %g)", d);

    /* change the settings every block while a tone plays: no NaN, no click larger than the signal's own steps */
    aeq_init(&a, FS);
    aeq_set(&a, &s);
    float prev = 0, maxstep = 0, maxpk = 0;
    int nan = 0;
    for (int blk = 0; blk < 400; blk++) {
        float x[256];
        for (int i = 0; i < 128; i++) {
            const int n = blk * 128 + i;
            x[2 * i] = x[2 * i + 1] = 0.3f * sinf(2.0f * (float)M_PI * 440.0f * n / FS);
        }
        s.gain_db[blk % AEQ_BANDS] = (float)((blk * 7) % 25) - 12.0f;
        aeq_set(&a, &s);
        aeq_process(&a, x, 128);
        for (int i = 0; i < 128; i++) {
            nan |= isnan(x[2 * i]) || isinf(x[2 * i]);
            maxstep = fmaxf(maxstep, fabsf(x[2 * i] - prev));
            maxpk = fmaxf(maxpk, fabsf(x[2 * i]));
            prev = x[2 * i];
        }
    }
    printf("  400 setting changes during a 440 Hz tone: largest sample step %.3f, peak %.3f\n", maxstep, maxpk);
    CHECK(!nan, "no NaN/Inf");
    CHECK(maxpk <= 0.9771f, "limited");
    CHECK(maxstep < 0.35f, "no click (step %.3f)", maxstep);

    /* extremes: every band at +12 and at -12, white noise, long run */
    for (int sign = -1; sign <= 1; sign += 2) {
        aeq_default(&s);
        s.enabled = true;
        for (int k = 0; k < AEQ_BANDS; k++) {
            s.gain_db[k] = sign * 12.0f;
        }
        aeq_init(&a, FS);
        aeq_set(&a, &s);
        unsigned r = 1;
        float pk = 0;
        int bad = 0;
        for (int blk = 0; blk < 2000; blk++) {
            float x[256];
            for (int i = 0; i < 256; i++) {
                r = r * 1103515245u + 12345u;
                x[i] = ((r >> 9) / 4194304.0f - 1.0f) * 0.5f;
            }
            aeq_process(&a, x, 128);
            for (int i = 0; i < 256; i++) {
                bad |= !isfinite(x[i]);
                pk = fmaxf(pk, fabsf(x[i]));
            }
        }
        CHECK(!bad && pk <= 0.9771f, "all bands %+d dB on noise: stable, peak %.3f", sign * 12, pk);
    }
}

static void test_speed(void)
{
    aeq_settings_t s;
    aeq_default(&s);
    s.enabled = true;
    for (int k = 0; k < AEQ_BANDS; k++) {
        s.gain_db[k] = (k & 1) ? 3.0f : -3.0f;
    }
    aeq_t a;
    aeq_init(&a, FS);
    aeq_set(&a, &s);
    static float x[2 * 48000];
    for (int i = 0; i < 2 * 48000; i++) {
        x[i] = 0.1f * sinf(i * 0.01f);
    }
    const clock_t t0 = clock();
    for (int rep = 0; rep < 20; rep++) {
        for (int off = 0; off < 48000; off += 128) {
            aeq_process(&a, &x[2 * off], 128);
        }
    }
    const double sec = (double)(clock() - t0) / CLOCKS_PER_SEC;
    printf("  PC speed: 10 bands stereo + limiter, %.1f x real time\n", 20.0 / sec);
}

int main(void)
{
    test_identity();
    test_bands();
    test_presets_preamp_limiter();
    test_mono_and_changes();
    test_speed();
    printf("\n%d checks, %d failed\n", g_pass + g_fail, g_fail);
    return g_fail ? 1 : 0;
}
