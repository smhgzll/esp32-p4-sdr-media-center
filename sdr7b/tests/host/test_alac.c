/*
 * Host test of the ALAC decoder (main/alac.c) against ffmpeg's encoder: every sample must come back exactly
 * (lossless). Also: AirPlay fmtp parsing, damaged / truncated frames must fail cleanly.
 *
 *   python3 alac_vectors.py /tmp/alac
 *   cc -O2 -Wall -I ../../main test_alac.c ../../main/alac.c -o test_alac && ./test_alac /tmp/alac
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "alac.h"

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

static uint8_t *load(const char *path, size_t *len)
{
    FILE *f = fopen(path, "rb");
    if (!f) {
        return NULL;
    }
    fseek(f, 0, SEEK_END);
    *len = (size_t)ftell(f);
    fseek(f, 0, SEEK_SET);
    uint8_t *p = malloc(*len + 8);
    if (fread(p, 1, *len, f) != *len) {
        free(p);
        p = NULL;
    }
    fclose(f);
    return p;
}

static alac_t g_dec;
static int16_t g_pcm[2 * ALAC_MAX_FRAME];

static void run_case(const char *dir, const char *name)
{
    char path[512];
    size_t plen, rlen;
    snprintf(path, sizeof(path), "%s/%s.pkt", dir, name);
    uint8_t *pk = load(path, &plen);
    snprintf(path, sizeof(path), "%s/%s.pcm", dir, name);
    uint8_t *ref = load(path, &rlen);
    if (!pk || !ref) {
        printf("  SKIP %s (no vectors - run alac_vectors.py)\n", name);
        free(pk);
        free(ref);
        return;
    }
    alac_config_t cfg;
    CHECK(alac_config_from_cookie(&cfg, pk, 24), "%s: cookie", name);
    CHECK(alac_init(&g_dec, &cfg), "%s: init (frame %u, %u ch, pb %u mb %u kb %u)", name, (unsigned)cfg.frame_length,
          cfg.channels, cfg.pb, cfg.mb, cfg.kb);
    uint32_t count;
    memcpy(&count, pk + 24, 4);
    size_t off = 28;
    const int16_t *want = (const int16_t *)ref;
    const size_t want_samples = rlen / 2;
    size_t got_samples = 0, mismatches = 0, bad_frames = 0;
    for (uint32_t i = 0; i < count && off + 4 <= plen; i++) {
        uint32_t sz;
        memcpy(&sz, pk + off, 4);
        off += 4;
        const int n = alac_decode(&g_dec, pk + off, sz, g_pcm, ALAC_MAX_FRAME);
        if (n < 0) {
            bad_frames++;
        } else {
            for (int k = 0; k < n * cfg.channels; k++) {
                if (got_samples + (size_t)k >= want_samples || g_pcm[k] != want[got_samples + (size_t)k]) {
                    if (mismatches++ < 3) {
                        printf("    %s frame %u sample %d: got %d want %d\n", name, (unsigned)i, k, g_pcm[k],
                               got_samples + (size_t)k < want_samples ? want[got_samples + (size_t)k] : 99999);
                    }
                }
            }
            got_samples += (size_t)n * cfg.channels;
        }
        off += sz;
    }
    CHECK(bad_frames == 0, "%s: %zu frames failed", name, bad_frames);
    CHECK(mismatches == 0, "%s: %zu samples differ", name, mismatches);
    CHECK(got_samples == want_samples, "%s: %zu samples decoded, %zu expected", name, got_samples, want_samples);
    printf("  %s: %u frames, %zu samples, bit-exact %s\n", name, (unsigned)count, got_samples,
           mismatches == 0 && bad_frames == 0 ? "yes" : "NO");

    /* damaged input: truncated frames and flipped bits must not crash (and usually fail) */
    off = 28;
    uint8_t buf[65536];
    int failed = 0;
    for (uint32_t i = 0; i < count && i < 20 && off + 4 <= plen; i++) {
        uint32_t sz;
        memcpy(&sz, pk + off, 4);
        off += 4;
        if (sz > sizeof(buf)) {
            off += sz;
            continue;
        }
        for (uint32_t cut = 0; cut < sz; cut += 1 + sz / 7) {
            failed += alac_decode(&g_dec, pk + off, cut, g_pcm, ALAC_MAX_FRAME) < 0;
        }
        memcpy(buf, pk + off, sz);
        for (int flip = 0; flip < 16; flip++) {
            buf[(flip * 131u) % sz] ^= (uint8_t)(1u << (flip & 7));
            (void)alac_decode(&g_dec, buf, sz, g_pcm, ALAC_MAX_FRAME); /* must not crash */
        }
        off += sz;
    }
    CHECK(failed > 0, "%s: truncated frames are refused (%d)", name, failed);
    free(pk);
    free(ref);
}

static void test_fmtp(void)
{
    alac_config_t c;
    CHECK(alac_config_from_fmtp(&c, "96 352 0 16 40 10 14 2 255 0 0 44100"), "fmtp with payload type");
    CHECK(c.frame_length == 352 && c.bit_depth == 16 && c.pb == 40 && c.mb == 10 && c.kb == 14 && c.channels == 2 &&
              c.max_run == 255 && c.sample_rate == 44100,
          "fmtp fields");
    CHECK(alac_config_from_fmtp(&c, "352 0 16 40 10 14 2 255 0 0 44100") && c.frame_length == 352, "without type");
    CHECK(!alac_config_from_fmtp(&c, "96 352 0 16"), "short fmtp refused");
    alac_t a;
    c.bit_depth = 24;
    CHECK(!alac_init(&a, &c), "24-bit refused");
    c.bit_depth = 16;
    c.frame_length = ALAC_MAX_FRAME + 1;
    CHECK(!alac_init(&a, &c), "too long frames refused");
}

int main(int argc, char **argv)
{
    const char *dir = argc > 1 ? argv[1] : ".";
    test_fmtp();
    const char *cases[] = {"l0", "l1", "l2", "lpc30", "mono"};
    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        run_case(dir, cases[i]);
    }
    printf("%s: %d passed, %d failed\n", g_fail ? "FAIL" : "OK", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
