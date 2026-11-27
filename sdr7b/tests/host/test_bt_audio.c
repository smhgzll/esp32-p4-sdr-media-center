/*
 * Host tests of the Bluetooth audio plumbing (no Bluetooth hardware involved):
 *   ring buffer, adaptive resampler, sink core against drifting clocks (backpressure, stalls, underruns,
 *   stale audio), output routing and fallback, the connection state machine (transitions, reconnect, backoff,
 *   transport arbitration rules), C6 firmware image / compatibility checks and the bond cache.
 *
 * cc -O2 -Wall -I stubs -I ../../main test_bt_audio.c ../../main/bt_pcm_ring.c ../../main/bt_asrc.c \
 *    ../../main/bt_sink_core.c ../../main/audio_route.c ../../main/bt_sm.c ../../main/bt_fwcheck.c \
 *    ../../main/bt_kvcache.c -lm -o test_bt_audio && ./test_bt_audio [../../bt_c6/network_adapter_1.5.4.bin]
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "audio_route.h"
#include "bt_asrc.h"
#include "bt_fwcheck.h"
#include "bt_kvcache.h"
#include "bt_pcm_ring.h"
#include "bt_sink_core.h"
#include "bt_sm.h"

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

/* ------------------------------------------------------------------ SHA-256 (FIPS 180-4 reference) */

static const uint32_t K256[64] = {
    0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
    0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
    0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
    0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
    0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
    0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
    0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
    0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2};

#define ROR(x, n) (((x) >> (n)) | ((x) << (32 - (n))))

static void sha_block(uint32_t h[8], const uint8_t *p)
{
    uint32_t w[64];
    for (int i = 0; i < 16; i++) {
        w[i] = (uint32_t)p[4 * i] << 24 | (uint32_t)p[4 * i + 1] << 16 | (uint32_t)p[4 * i + 2] << 8 | p[4 * i + 3];
    }
    for (int i = 16; i < 64; i++) {
        const uint32_t s0 = ROR(w[i - 15], 7) ^ ROR(w[i - 15], 18) ^ (w[i - 15] >> 3);
        const uint32_t s1 = ROR(w[i - 2], 17) ^ ROR(w[i - 2], 19) ^ (w[i - 2] >> 10);
        w[i] = w[i - 16] + s0 + w[i - 7] + s1;
    }
    uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4], f = h[5], g = h[6], hh = h[7];
    for (int i = 0; i < 64; i++) {
        const uint32_t t1 = hh + (ROR(e, 6) ^ ROR(e, 11) ^ ROR(e, 25)) + ((e & f) ^ (~e & g)) + K256[i] + w[i];
        const uint32_t t2 = (ROR(a, 2) ^ ROR(a, 13) ^ ROR(a, 22)) + ((a & b) ^ (a & c) ^ (b & c));
        hh = g;
        g = f;
        f = e;
        e = d + t1;
        d = c;
        c = b;
        b = a;
        a = t1 + t2;
    }
    h[0] += a, h[1] += b, h[2] += c, h[3] += d, h[4] += e, h[5] += f, h[6] += g, h[7] += hh;
}

static void sha256(const uint8_t *data, size_t len, uint8_t out[32])
{
    uint32_t h[8] = {0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19};
    size_t i = 0;
    for (; i + 64 <= len; i += 64) {
        sha_block(h, data + i);
    }
    uint8_t tail[128] = {0};
    const size_t rem = len - i;
    memcpy(tail, data + i, rem);
    tail[rem] = 0x80;
    const size_t tl = rem + 9 <= 64 ? 64 : 128;
    const uint64_t bits = (uint64_t)len * 8;
    for (int k = 0; k < 8; k++) {
        tail[tl - 1 - k] = (uint8_t)(bits >> (8 * k));
    }
    sha_block(h, tail);
    if (tl == 128) {
        sha_block(h, tail + 64);
    }
    for (int k = 0; k < 8; k++) {
        out[4 * k] = (uint8_t)(h[k] >> 24);
        out[4 * k + 1] = (uint8_t)(h[k] >> 16);
        out[4 * k + 2] = (uint8_t)(h[k] >> 8);
        out[4 * k + 3] = (uint8_t)h[k];
    }
}

static void test_sha(void)
{
    uint8_t h[32];
    sha256((const uint8_t *)"abc", 3, h);
    CHECK(h[0] == 0xba && h[1] == 0x78 && h[31] == 0xad, "sha256(abc)");
    static uint8_t big[1000];
    memset(big, 'a', sizeof(big));
    sha256(big, 56, h); /* 2-block padding path */
    CHECK(h[0] == 0xb3 && h[1] == 0x54, "sha256 56 bytes");
}

/* ------------------------------------------------------------------ ring */

static void test_ring(void)
{
    printf("ring buffer\n");
    static int16_t st[2 * 256];
    bt_pcm_ring_t r;
    CHECK(!bt_pcm_ring_init(&r, st, 100), "non power of two rejected");
    CHECK(!bt_pcm_ring_init(&r, st, 32), "too small rejected");
    CHECK(bt_pcm_ring_init(&r, st, 256), "init");
    int16_t in[2 * 300], out[2 * 300];
    for (int i = 0; i < 600; i++) {
        in[i] = (int16_t)(i * 7 - 1000);
    }
    CHECK(bt_pcm_ring_write(&r, in, 200), "write 200");
    CHECK(!bt_pcm_ring_write(&r, in, 100), "all-or-nothing: 100 more do not fit");
    CHECK(r.overrun_blocks == 1 && r.overrun_frames == 100, "overrun counted");
    CHECK(bt_pcm_ring_fill(&r) == 200, "fill unchanged by the dropped block");
    CHECK(bt_pcm_ring_read(&r, out, 150) == 150 && memcmp(out, in, 150 * 4) == 0, "read 150");
    CHECK(bt_pcm_ring_write(&r, in, 180), "write across the wrap");
    CHECK(bt_pcm_ring_read(&r, out, 300) == 230, "read the rest");
    CHECK(memcmp(out, &in[300], 50 * 4) == 0 && memcmp(&out[100], in, 180 * 4) == 0, "data across the wrap");
    CHECK(bt_pcm_ring_skip(&r, 10) == 0, "skip on empty");
    bt_pcm_ring_write(&r, in, 100);
    CHECK(bt_pcm_ring_skip(&r, 30) == 30 && r.stale_frames == 30 && bt_pcm_ring_fill(&r) == 70, "skip stale");
    bt_pcm_ring_flush(&r);
    CHECK(bt_pcm_ring_fill(&r) == 0, "flush");
    /* free-running counters wrapping at 2^32 */
    r.wr = r.rd = 0xFFFFFF80u;
    CHECK(bt_pcm_ring_write(&r, in, 200), "write at counter wrap");
    CHECK(bt_pcm_ring_fill(&r) == 200 && bt_pcm_ring_space(&r) == 56, "fill/space at counter wrap");
    CHECK(bt_pcm_ring_read(&r, out, 200) == 200 && memcmp(out, in, 800) == 0, "read at counter wrap");
}

/* ------------------------------------------------------------------ resampler */

static double sine_snr(double ratio, double f, int correct_drift)
{
    /* input: sine at 48 kHz; output sample k corresponds to input time k*ratio - BT_ASRC_DELAY frames */
    bt_asrc_t a;
    bt_asrc_init(&a, 48000, 48000, 1000);
    a.ratio = ratio;
    (void)correct_drift;
    const int N = 48000;
    int16_t *in = malloc(sizeof(int16_t) * 2 * (N * 2 + 16));
    int16_t *out = malloc(sizeof(int16_t) * 2 * N);
    const double amp = 20000.0;
    for (int i = 0; i < 2 * N + 16; i++) {
        const double v = amp * sin(2 * M_PI * f * i / 48000.0);
        in[2 * i] = (int16_t)lrint(v);
        in[2 * i + 1] = (int16_t)lrint(-v);
    }
    uint32_t need = bt_asrc_needed(&a, N);
    uint32_t used = 0;
    const uint32_t made = bt_asrc_process(&a, in, need, out, N, &used);
    double sig = 0, err = 0;
    for (int k = 1000; k < (int)made; k++) {
        const double t = k * ratio - BT_ASRC_DELAY;
        const double ref = amp * sin(2 * M_PI * f * t / 48000.0);
        const double e = out[2 * k] - ref;
        sig += ref * ref;
        err += e * e;
        const double e2 = out[2 * k + 1] + ref;
        err += e2 * e2;
        sig += ref * ref;
    }
    free(in);
    free(out);
    return 10 * log10(sig / (err + 1e-9));
}

static void test_asrc(void)
{
    printf("adaptive resampler\n");
    bt_asrc_t a;
    bt_asrc_init(&a, 48000, 48000, 1000);
    int16_t in[2 * 600], out[2 * 600];
    for (int i = 0; i < 1200; i++) {
        in[i] = (int16_t)((i * 37) % 2000 - 1000);
    }
    uint32_t need = bt_asrc_needed(&a, 480);
    uint32_t used = 0;
    uint32_t made = bt_asrc_process(&a, in, need, out, 480, &used);
    CHECK(made == 480 && used == need, "ratio 1: needed %u used %u made %u", need, used, made);
    int exact = 1;
    for (int k = BT_ASRC_DELAY + 2 * BT_ASRC_TAPS; k < 480; k++) {
        exact &= abs(out[2 * k] - in[2 * (k - BT_ASRC_DELAY)]) <= 400; /* 0.42 fs low-pass on a sawtooth */
    }
    CHECK(exact, "ratio 1 is a %d-frame delay", BT_ASRC_DELAY);

    /* needed() and process() agree for arbitrary ratios and phases */
    int agree = 1;
    for (int trial = 0; trial < 200; trial++) {
        a.ratio = 1.0 + (trial - 100) * 37e-6 + (trial % 7) * 0.01;
        uint32_t n = 100 + trial * 3 % 400;
        need = bt_asrc_needed(&a, n);
        if (need > 600) {
            continue;
        }
        made = bt_asrc_process(&a, in, need, out, n, &used);
        agree &= made == n && used == need;
    }
    CHECK(agree, "needed() matches process() for 200 ratio/phase cases");

    /* a short input stops cleanly */
    bt_asrc_reset(&a);
    a.ratio = 1.0;
    made = bt_asrc_process(&a, in, 100, out, 480, &used);
    CHECK(used == 100 && made >= 100 && made <= 102, "short input: used %u made %u", used, made);

    const double s1 = sine_snr(1.0002, 1000, 0);
    const double s5 = sine_snr(0.9997, 5000, 0);
    const double s12 = sine_snr(1.0005, 12000, 0);
    const double s15 = sine_snr(1.0030, 15000, 0);
    printf("  sine SNR through the resampler: 1 kHz %.1f dB, 5 kHz %.1f dB, 12 kHz %.1f dB, 15 kHz %.1f dB\n", s1,
           s5, s12, s15);
    CHECK(s1 > 75 && s5 > 75 && s12 > 70, "SNR 1/5/12 kHz %.1f / %.1f / %.1f dB", s1, s5, s12);
    CHECK(s15 > 50, "15 kHz (FM audio limit) at +3000 ppm: %.1f dB", s15);

    /* the PI loop: fill above target -> consume faster, below -> slower, bounded */
    bt_asrc_init(&a, 48000, 48000, 4800);
    for (int i = 0; i < 100; i++) {
        bt_asrc_update(&a, 9600, 0.01f);
    }
    CHECK(bt_asrc_ppm(&a) > 0, "fill above target speeds up (%.0f ppm)", bt_asrc_ppm(&a));
    for (int i = 0; i < 100000; i++) {
        bt_asrc_update(&a, 16000, 0.01f);
    }
    CHECK(bt_asrc_ppm(&a) <= BT_ASRC_MAX_PPM + 0.5f, "correction bounded (%.0f ppm)", bt_asrc_ppm(&a));
    bt_asrc_init(&a, 44100, 48000, 4800);
    CHECK(fabs(a.ratio - 0.91875) < 1e-9, "nominal ratio for a 44.1 kHz producer");
}

/* ------------------------------------------------------------------ sink core vs. drifting clocks */

#define RING_FR 16384
#define TARGET_FR 4800 /* 100 ms */
#define MAXF_FR 12000  /* 250 ms */

typedef struct {
    uint32_t underruns, stale, overruns, max_fill, min_fill;
    float ppm;
} sim_result_t;

static uint32_t rng_state = 12345;
static uint32_t rnd(void)
{
    rng_state = rng_state * 1664525u + 1013904223u;
    return rng_state >> 8;
}

/* producer: `drift_ppm` fast, blocks of `block` frames (DAB: `burst` frames every 120 ms instead);
 * consumer: 480 frames every 10 ms of its own clock. stall_at/stall_s: the consumer stops (link stall);
 * gap_at/gap_s: the producer stops (retune). */
static sim_result_t simulate(double drift_ppm, double seconds, int burst, double stall_at, double stall_s,
                             double gap_at, double gap_s)
{
    static int16_t ring[2 * RING_FR], scratch[2 * 640], blk[2 * 8192], out[2 * 480];
    bt_sink_core_t s;
    bt_sink_core_init(&s, ring, RING_FR, scratch, 640, 48000, 48000, TARGET_FR, MAXF_FR);
    for (int i = 0; i < 8192; i++) {
        blk[2 * i] = (int16_t)(i & 0x3FF);
        blk[2 * i + 1] = (int16_t)-(i & 0x3FF);
    }
    const double prod_rate = 48000.0 * (1.0 + drift_ppm * 1e-6);
    double t_prod = 0, t_cons = 0, produced = 0;
    sim_result_t r = {0, 0, 0, 0, 0xFFFFFFFF, 0};
    const double settle = 300.0;
    while (t_cons < seconds) {
        /* advance whichever comes next */
        const double next_cons = t_cons + 0.010;
        while (t_prod <= next_cons) {
            const int nb = burst ? burst : 256;
            const double jitter = burst ? 0 : ((rnd() % 1000) / 1000.0 - 0.5) * 0.002;
            if (!(t_prod >= gap_at && t_prod < gap_at + gap_s)) {
                if (!bt_sink_core_push(&s, blk, (uint32_t)nb)) {
                    if (t_prod > 5.0) {
                        r.overruns++;
                    }
                }
            }
            produced += nb;
            t_prod = produced / prod_rate + jitter;
        }
        t_cons = next_cons;
        if (t_cons >= stall_at && t_cons < stall_at + stall_s) {
            continue; /* link stalled: nobody pulls */
        }
        const uint32_t u0 = s.underruns;
        bt_sink_core_pull(&s, out, 480, 0.010f);
        if (t_cons > 5.0 && s.underruns != u0) {
            r.underruns++;
        }
        if (t_cons > settle) {
            const uint32_t f = bt_sink_core_fill(&s);
            r.max_fill = f > r.max_fill ? f : r.max_fill;
            r.min_fill = f < r.min_fill ? f : r.min_fill;
        }
    }
    r.stale = s.stale_events;
    r.ppm = bt_asrc_ppm(&s.asrc);
    return r;
}

static void test_sink(void)
{
    printf("sink core vs. drifting clocks\n");
    const double drifts[] = {0, 150, -150, 400, -400};
    for (unsigned i = 0; i < sizeof(drifts) / sizeof(drifts[0]); i++) {
        const sim_result_t r = simulate(drifts[i], 7200, 0, 1e9, 0, 1e9, 0);
        printf("  %+5.0f ppm, 2 h: ASRC %+6.1f ppm, fill %u..%u frames, underruns %u, overruns %u, stale %u\n",
               drifts[i], r.ppm, r.min_fill, r.max_fill, r.underruns, r.overruns, r.stale);
        CHECK(r.underruns == 0 && r.overruns == 0 && r.stale == 0, "drift %.0f: no glitch", drifts[i]);
        CHECK(fabsf(r.ppm - (float)drifts[i]) < 25.0f, "drift %.0f tracked (%.1f)", drifts[i], r.ppm);
        CHECK(r.min_fill > TARGET_FR / 4 && r.max_fill < MAXF_FR, "drift %.0f fill bounded", drifts[i]);
    }
    /* DAB+: a whole superframe (120 ms = 5760 frames) arrives at once */
    sim_result_t r = simulate(80, 3600, 5760, 1e9, 0, 1e9, 0);
    printf("  DAB bursts +80 ppm, 1 h: ASRC %+6.1f ppm, fill %u..%u, underruns %u, overruns %u, stale %u\n", r.ppm,
           r.min_fill, r.max_fill, r.underruns, r.overruns, r.stale);
    CHECK(r.underruns == 0 && r.overruns == 0 && r.stale == 0, "DAB bursts: no glitch");
    /* the Bluetooth link stalls for 2 s: the producer is never blocked (drops are counted), then the latency
     * comes back to the target instead of staying 341 ms behind */
    r = simulate(0, 600, 0, 400, 2.0, 1e9, 0);
    printf("  link stall 2 s: overruns %u (dropped, producer never blocked), stale drops %u, fill after %u..%u\n",
           r.overruns, r.stale, r.min_fill, r.max_fill);
    CHECK(r.overruns > 0 && r.stale == 1, "stall: drops counted, one stale cut");
    CHECK(r.max_fill < MAXF_FR, "stall: latency back under the limit");
    /* the producer stops for 1 s (retune): one underrun, silence, prefill, then clean again */
    r = simulate(0, 600, 0, 1e9, 0, 400, 1.0);
    printf("  producer gap 1 s: underruns %u, stale %u\n", r.underruns, r.stale);
    CHECK(r.underruns == 1, "gap: exactly one underrun (%u)", r.underruns);
}

/* ------------------------------------------------------------------ routing */

static void test_route(void)
{
    printf("output routing\n");
    audio_route_in_t in = {AUDIO_OUT_SPEAKER, false, false, false, AUDIO_FB_WAIT};
    audio_route_out_t o = audio_route_resolve(&in);
    CHECK(o.active == AUDIO_OUT_SPEAKER && !o.fallback, "speaker");
    in.selected = AUDIO_OUT_DAC;
    o = audio_route_resolve(&in);
    CHECK(o.active == AUDIO_OUT_SPEAKER, "DAC chosen, unplugged -> speaker (old rule)");
    in.dac_present = true;
    o = audio_route_resolve(&in);
    CHECK(o.active == AUDIO_OUT_DAC, "DAC");
    in.selected = AUDIO_OUT_SPEAKER | AUDIO_OUT_DAC;
    CHECK(audio_route_resolve(&in).active == (AUDIO_OUT_SPEAKER | AUDIO_OUT_DAC), "speaker + DAC");
    in.selected = 0;
    CHECK(audio_route_resolve(&in).active == AUDIO_OUT_SPEAKER, "nothing selected -> speaker");

    /* Bluetooth */
    in = (audio_route_in_t){AUDIO_OUT_BT, false, true, true, AUDIO_FB_WAIT};
    o = audio_route_resolve(&in);
    CHECK(o.active == AUDIO_OUT_BT && !o.fallback, "BT streaming");
    in.bt_streaming = false;
    o = audio_route_resolve(&in);
    CHECK(o.active == 0 && o.fallback && o.want_reconnect, "BT away, WAIT: silence + reconnect (private)");
    in.fallback = AUDIO_FB_MUTE;
    o = audio_route_resolve(&in);
    CHECK(o.active == 0 && o.fallback && !o.want_reconnect, "BT away, MUTE");
    in.fallback = AUDIO_FB_SPEAKER;
    o = audio_route_resolve(&in);
    CHECK(o.active == AUDIO_OUT_SPEAKER && o.fallback, "BT away, speaker fallback only when chosen");
    in.fallback = AUDIO_FB_DAC;
    o = audio_route_resolve(&in);
    CHECK(o.active == 0, "BT away, DAC fallback without DAC -> silence, never the speaker");
    in.dac_present = true;
    CHECK(audio_route_resolve(&in).active == AUDIO_OUT_DAC, "BT away, DAC fallback");
    in = (audio_route_in_t){AUDIO_OUT_SPEAKER | AUDIO_OUT_BT, false, true, false, AUDIO_FB_WAIT};
    o = audio_route_resolve(&in);
    CHECK(o.active == AUDIO_OUT_SPEAKER && !o.fallback, "speaker + BT, BT away: speaker keeps playing");
    in.bt_streaming = true;
    CHECK(audio_route_resolve(&in).active == (AUDIO_OUT_SPEAKER | AUDIO_OUT_BT), "speaker + BT");
    in = (audio_route_in_t){AUDIO_OUT_ALL, true, true, true, AUDIO_FB_WAIT};
    CHECK(audio_route_resolve(&in).active == AUDIO_OUT_ALL, "all outputs");
    in = (audio_route_in_t){AUDIO_OUT_BT, false, false, false, AUDIO_FB_WAIT};
    o = audio_route_resolve(&in);
    CHECK(o.active == AUDIO_OUT_SPEAKER && !o.fallback, "BT switched off by the user -> speaker");
    char b[64];
    audio_outputs_text(AUDIO_OUT_SPEAKER | AUDIO_OUT_BT, b, sizeof(b));
    CHECK(strcmp(b, "speaker + Bluetooth") == 0, "text '%s'", b);
    audio_outputs_text(0, b, sizeof(b));
    CHECK(strcmp(b, "silence") == 0, "text '%s'", b);
}

/* ------------------------------------------------------------------ state machine */

static void test_sm(void)
{
    printf("connection state machine\n");
    bt_sm_t m;
    bt_sm_init(&m, true);
    CHECK(m.st == BT_ST_DISABLED, "starts disabled");
    CHECK(!bt_sm_event(&m, BT_EV_SCAN, 0), "no scan while disabled");
    CHECK(bt_sm_event(&m, BT_EV_ENABLE, 0) && m.st == BT_ST_INITIALIZING, "enable");
    CHECK(bt_sm_event(&m, BT_EV_INIT_OK, 0) && m.st == BT_ST_READY, "ready (nothing remembered)");
    CHECK(!bt_sm_event(&m, BT_EV_RETRY, 0), "no reconnect without a remembered device");
    {
        bt_sm_t h = m;
        CHECK(bt_sm_event(&h, BT_EV_CONNECTED, 0) && h.st == BT_ST_CONNECTED && h.have_target,
              "host reconnected saved earbuds by itself -> connected");
    }
    CHECK(bt_sm_event(&m, BT_EV_SCAN, 0) && m.st == BT_ST_SCANNING, "scan");
    CHECK(!bt_sm_event(&m, BT_EV_CONNECT, 0), "no connect during a scan (one radio action at a time)");
    CHECK(bt_sm_event(&m, BT_EV_SCAN_DONE, 0) && m.st == BT_ST_READY, "scan done");
    CHECK(bt_sm_event(&m, BT_EV_CONNECT, 0) && m.st == BT_ST_CONNECTING, "connect");
    CHECK(bt_sm_event(&m, BT_EV_PAIRING, 0) && m.st == BT_ST_PAIRING, "pairing");
    CHECK(bt_sm_event(&m, BT_EV_CONNECTED, 0) && m.st == BT_ST_CONNECTED && m.have_target, "connected");
    CHECK(bt_sm_event(&m, BT_EV_STREAM_UP, 0) && m.st == BT_ST_STREAMING, "streaming");
    /* the device goes away -> reconnect with backoff */
    CHECK(bt_sm_event(&m, BT_EV_LINK_LOST, 1000) && m.st == BT_ST_RECONNECTING, "link lost -> reconnecting");
    CHECK(!bt_sm_retry_due(&m, 1000 + 1999) && bt_sm_retry_due(&m, 1000 + 2000), "first retry after 2 s");
    bt_sm_event(&m, BT_EV_CONNECT_FAIL, 3000);
    CHECK(m.st == BT_ST_RECONNECTING && m.attempts == 1 && !bt_sm_retry_due(&m, 3000 + 3999) &&
              bt_sm_retry_due(&m, 3000 + 4000),
          "second retry after 4 s");
    uint32_t t = 7000;
    for (int i = 0; i < 10; i++) {
        bt_sm_event(&m, BT_EV_CONNECT_FAIL, t);
    }
    CHECK(m.next_retry_ms - t == BT_SM_BACKOFF_MAX_MS, "backoff capped at 60 s");
    CHECK(bt_sm_backoff_ms(0) == 2000 && bt_sm_backoff_ms(3) == 16000 && bt_sm_backoff_ms(40) == 60000,
          "backoff sequence");
    CHECK(bt_sm_event(&m, BT_EV_CONNECTED, t) && m.st == BT_ST_CONNECTED && m.attempts == 0, "reconnected");
    /* a user disconnect is never undone by the reconnect logic */
    CHECK(bt_sm_event(&m, BT_EV_DISCONNECT, t) && m.st == BT_ST_DISCONNECTING, "user disconnect");
    CHECK(bt_sm_event(&m, BT_EV_DISCONNECTED, t) && m.st == BT_ST_READY && m.user_disconnected, "disconnected");
    CHECK(!bt_sm_retry_due(&m, t + 600000), "no automatic reconnect after a user disconnect");
    CHECK(bt_sm_event(&m, BT_EV_RETRY, t) && m.st == BT_ST_RECONNECTING, "explicit reconnect request");
    CHECK(bt_sm_event(&m, BT_EV_CONNECTED, t), "connected again");
    /* auto-reconnect off: a lost link just goes to READY */
    m.auto_reconnect = false;
    CHECK(bt_sm_event(&m, BT_EV_LINK_LOST, t) && m.st == BT_ST_READY, "auto-reconnect off");
    /* firmware update cannot be interrupted by disable */
    CHECK(bt_sm_event(&m, BT_EV_FW_BEGIN, t) && m.st == BT_ST_FW_UPDATE, "firmware update");
    CHECK(!bt_sm_event(&m, BT_EV_DISABLE, t) && m.st == BT_ST_FW_UPDATE, "disable refused during the update");
    CHECK(bt_sm_event(&m, BT_EV_FW_END, t) && m.st == BT_ST_READY, "update finished");
    /* init failure (C6 without the experimental firmware) -> error, retry possible */
    bt_sm_init(&m, true);
    bt_sm_event(&m, BT_EV_ENABLE, 0);
    CHECK(bt_sm_event(&m, BT_EV_INIT_FAIL, 0) && m.st == BT_ST_ERROR, "init failure -> error");
    CHECK(bt_sm_event(&m, BT_EV_ENABLE, 0) && m.st == BT_ST_INITIALIZING, "retry init");
    /* start with a remembered device: reconnect right away */
    m.have_target = true;
    CHECK(bt_sm_event(&m, BT_EV_INIT_OK, 500) && m.st == BT_ST_RECONNECTING && bt_sm_retry_due(&m, 500),
          "remembered device: reconnect at start");
    CHECK(bt_sm_event(&m, BT_EV_SCAN, 600) && m.st == BT_ST_SCANNING, "scan interrupts reconnecting");
    CHECK(bt_state_busy(BT_ST_SCANNING) && !bt_state_busy(BT_ST_STREAMING) && bt_state_linked(BT_ST_STREAMING),
          "busy / linked");
    CHECK(strcmp(bt_state_name(BT_ST_FW_UPDATE), "firmware update") == 0, "names");
    /* transport arbitration: who may take the HCI channel, and when */
    CHECK(bt_sm_mode_change(BT_ST_READY, false) == BT_MODE_CHANGE_OK, "mode change when idle");
    CHECK(bt_sm_mode_change(BT_ST_DISABLED, false) == BT_MODE_CHANGE_OK, "mode change while off");
    CHECK(bt_sm_mode_change(BT_ST_ERROR, false) == BT_MODE_CHANGE_OK, "mode change after an error");
    CHECK(bt_sm_mode_change(BT_ST_STREAMING, false) == BT_MODE_CHANGE_BUSY,
          "a connected device is never dropped silently by a mode change");
    CHECK(bt_sm_mode_change(BT_ST_STREAMING, true) == BT_MODE_CHANGE_DISCONNECT, "confirmed: disconnect first");
    CHECK(bt_sm_mode_change(BT_ST_RECONNECTING, false) == BT_MODE_CHANGE_BUSY, "reconnecting counts as connected");
    CHECK(bt_sm_mode_change(BT_ST_SCANNING, true) == BT_MODE_CHANGE_BUSY, "no change during a scan, even forced");
    CHECK(bt_sm_mode_change(BT_ST_PAIRING, true) == BT_MODE_CHANGE_BUSY, "no change during pairing");
    CHECK(bt_sm_mode_change(BT_ST_FW_UPDATE, true) == BT_MODE_CHANGE_BUSY, "no change during a C6 update");
}

/* ------------------------------------------------------------------ C6 firmware checks */

static size_t make_image(uint8_t *img, size_t len, const char *ver, uint16_t chip)
{
    memset(img, 0x5A, len);
    img[0] = 0xE9;
    img[12] = (uint8_t)chip;
    img[13] = (uint8_t)(chip >> 8);
    img[23] = 1;
    const uint32_t magic = 0xABCD5432u;
    memcpy(img + 32, &magic, 4);
    memset(img + 48, 0, 32);
    memcpy(img + 48, ver, strlen(ver));
    memset(img + 80, 0, 32);
    memcpy(img + 80, "network_adapter", 15);
    memset(img + 144, 0, 32);
    memcpy(img + 144, "v5.5.5", 6);
    sha256(img, len - 32, img + len - 32);
    return len;
}

static void test_fw(const char *real)
{
    printf("C6 firmware checks\n");
    static uint8_t img[4096];
    make_image(img, sizeof(img), "1.5.4", C6_CHIP_ID);
    c6_image_info_t ii;
    c6_image_check(img, sizeof(img), sha256, &ii);
    CHECK(ii.header_ok && ii.hash_ok && strcmp(ii.version, "1.5.4") == 0 && strcmp(ii.idf, "v5.5.5") == 0,
          "valid image (%s)", ii.error ? ii.error : "ok");
    img[2000] ^= 1;
    c6_image_check(img, sizeof(img), sha256, &ii);
    CHECK(ii.header_ok && !ii.hash_ok, "one flipped bit -> SHA-256 mismatch");
    make_image(img, sizeof(img), "1.5.4", 0x0009);
    c6_image_check(img, sizeof(img), sha256, &ii);
    CHECK(!ii.header_ok, "ESP32-S3 image rejected");
    make_image(img, sizeof(img), "1.5.4", C6_CHIP_ID);
    img[23] = 0;
    c6_image_check(img, sizeof(img), sha256, &ii);
    CHECK(!ii.header_ok, "image without appended hash rejected");
    c6_image_check(NULL, 0, sha256, &ii);
    CHECK(!ii.present, "no image");

    int a, b, c;
    CHECK(c6_parse_version("release/ng-v1.0.2-330-g83efce6", &a, &b, &c) && a == 1 && b == 0 && c == 2,
          "version from an esp-hosted git describe");
    CHECK(c6_parse_version("1.5.4", &a, &b, &c) && a == 1 && b == 5 && c == 4, "plain version");
    CHECK(!c6_parse_version("unknown", &a, &b, &c), "no version");

    /* verdict */
    make_image(img, sizeof(img), "1.5.4", C6_CHIP_ID);
    c6_facts_t f = {0};
    c6_image_check(img, sizeof(img), sha256, &f.image);
    c6_verdict_t v;
    c6_verdict(&f, &v);
    CHECK(!v.install_allowed && v.nblockers == 2, "no link, no backup -> 2 blockers (%d)", v.nblockers);
    f.transport_up = true;
    c6_verdict(&f, &v);
    CHECK(!v.install_allowed, "link without version answer -> blocked");
    f.version_known = true;
    snprintf(f.running, sizeof(f.running), "0.0.6");
    c6_verdict(&f, &v);
    CHECK(!v.install_allowed && v.nblockers == 1, "only the backup confirmation missing");
    f.recovery_confirmed = true;
    c6_verdict(&f, &v);
    CHECK(v.install_allowed && !v.already_running, "all checks pass");
    f.on_trial = true;
    c6_verdict(&f, &v);
    CHECK(!v.install_allowed, "image on trial -> blocked");
    f.on_trial = false;
    f.image.hash_ok = false;
    c6_verdict(&f, &v);
    CHECK(!v.install_allowed, "damaged image -> blocked");
    f.image.hash_ok = true;
    snprintf(f.running, sizeof(f.running), "1.5.4");
    c6_verdict(&f, &v);
    CHECK(v.already_running, "same version detected");

    if (real) {
        FILE *fp = fopen(real, "rb");
        CHECK(fp != NULL, "open %s", real);
        if (fp) {
            static uint8_t buf[2 * 1024 * 1024];
            const size_t n = fread(buf, 1, sizeof(buf), fp);
            fclose(fp);
            c6_image_check(buf, n, sha256, &ii);
            printf("  %s: %u bytes, version %s, ESP-IDF %s, %s\n", real, (unsigned)n, ii.version, ii.idf,
                   ii.hash_ok ? "SHA-256 ok" : ii.error);
            CHECK(ii.header_ok && ii.hash_ok, "real C6 image verifies");
        }
    }
}

/* ------------------------------------------------------------------ bond cache */

static int g_locks;
static void lock_fn(void *c)
{
    (void)c;
    g_locks++;
}
static void unlock_fn(void *c)
{
    (void)c;
    g_locks--;
}

static void test_kv(void)
{
    printf("bond cache\n");
    static uint8_t b1[64], b2[16];
    bt_kvcache_t c;
    bt_kv_init(&c, lock_fn, unlock_fn, NULL);
    CHECK(bt_kv_add(&c, "bt.bond", "lebond", b1, sizeof(b1)), "add");
    CHECK(bt_kv_add(&c, "bt.irk", "leirk", b2, sizeof(b2)), "add 2");
    CHECK(!bt_kv_add(&c, "x", "a_much_too_long_nvs_key", b2, sizeof(b2)), "NVS key length checked");
    char out[80];
    size_t len = 0;
    CHECK(!bt_kv_get(&c, "bt.bond", out, sizeof(out), &len), "missing");
    CHECK(bt_kv_load(&c, "lebond", "AABB", 4), "load from NVS");
    CHECK(bt_kv_get(&c, "bt.bond", out, sizeof(out), &len) && len == 4 && memcmp(out, "AABB", 4) == 0, "get");
    char k[16];
    bool present;
    CHECK(bt_kv_take_dirty(&c, k, sizeof(k), out, sizeof(out), &len, &present) == -1, "loaded value is not dirty");
    CHECK(bt_kv_set(&c, "bt.bond", "AABBCC", 6), "set");
    CHECK(!bt_kv_set(&c, "bt.irk", "0123456789abcdef0", 17), "too long rejected");
    CHECK(!bt_kv_set(&c, "bt.other", "1", 1), "unknown key rejected");
    int idx = bt_kv_take_dirty(&c, k, sizeof(k), out, sizeof(out), &len, &present);
    CHECK(idx == 0 && strcmp(k, "lebond") == 0 && len == 6 && present, "dirty entry taken");
    CHECK(bt_kv_take_dirty(&c, k, sizeof(k), out, sizeof(out), &len, &present) == -1, "taken once");
    bt_kv_mark_dirty(&c, idx);
    CHECK(bt_kv_take_dirty(&c, k, sizeof(k), out, sizeof(out), &len, &present) == 0, "re-marked after a failed write");
    CHECK(bt_kv_set(&c, "bt.bond", "AABBCC", 6) &&
              bt_kv_take_dirty(&c, k, sizeof(k), out, sizeof(out), &len, &present) == -1,
          "same value: no flash write");
    CHECK(bt_kv_erase(&c, "bt.bond") && bt_kv_size(&c, "bt.bond") == 0, "erase");
    int zero = 1;
    for (size_t i = 0; i < sizeof(b1); i++) {
        zero &= b1[i] == 0;
    }
    CHECK(zero, "erased key wiped from RAM");
    idx = bt_kv_take_dirty(&c, k, sizeof(k), out, sizeof(out), &len, &present);
    CHECK(idx == 0 && !present, "erase reaches NVS");
    bt_kv_set(&c, "bt.irk", "0123456789abcdef", 16);
    bt_kv_clear_all(&c);
    CHECK(bt_kv_size(&c, "bt.irk") == 0 && b2[0] == 0, "forget all");
    CHECK(g_locks == 0, "lock balanced");
}

int main(int argc, char **argv)
{
    test_sha();
    test_ring();
    test_asrc();
    test_sink();
    test_route();
    test_sm();
    test_fw(argc > 1 ? argv[1] : NULL);
    test_kv();
    printf("\n%d checks, %d failed\n", g_pass + g_fail, g_fail);
    return g_fail ? 1 : 0;
}
