/*
 * Host test for main/dab_mot.c (MOT slideshow reassembly from X-PAD) and the
 * extra FIC parsers in main/dab_fic.c (FIG 0/9, 0/10, 0/17).
 *
 *   cc -O2 -Wall -Wextra -I stubs -I ../../main test_dab_mot.c ../../main/dab_mot.c \
 *      ../../main/dsp_util.c ../../main/dab_viterbi.c ../../main/dab_ofdm.c -lm -o test_dab_mot
 *   ./test_dab_mot
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "dab_mot.h"
#include "../../main/dab_fic.c"

static int g_fail;
#define CHECK(name, cond)                                                   \
    do {                                                                    \
        const int ok_ = (cond);                                             \
        printf("%-50s %s\n", name, ok_ ? "PASS" : "FAIL");                  \
        if (!ok_) g_fail++;                                                 \
    } while (0)

static uint16_t crc_ccitt(const uint8_t *p, size_t n)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < n; i++) {
        crc ^= (uint16_t)p[i] << 8;
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
        }
    }
    return (uint16_t)~crc;
}

/* ---------------------------------------------------------------- MOT encoder */

static size_t make_dg(uint8_t *g, int type, uint16_t tid, int segno, int last, const uint8_t *seg, size_t n,
                      int cont)
{
    size_t p = 0;
    g[p++] = (uint8_t)(0x40 | 0x20 | 0x10 | type); /* crc, segment, user access */
    g[p++] = (uint8_t)((cont & 15) << 4);
    g[p++] = (uint8_t)((last ? 0x80 : 0) | ((segno >> 8) & 0x7F));
    g[p++] = (uint8_t)segno;
    g[p++] = 0x10 | 2; /* tid flag, length 2 */
    g[p++] = (uint8_t)(tid >> 8);
    g[p++] = (uint8_t)tid;
    g[p++] = (uint8_t)((n >> 8) & 0x1F); /* repetition 0, segment size */
    g[p++] = (uint8_t)n;
    memcpy(g + p, seg, n);
    p += n;
    const uint16_t c = crc_ccitt(g, p);
    g[p++] = (uint8_t)(c >> 8);
    g[p++] = (uint8_t)c;
    return p;
}

static void feed_dg(dab_mot_t *m, const uint8_t *g, size_t n, size_t chunk)
{
    uint8_t dgli[4] = {(uint8_t)((n >> 8) & 0x3F), (uint8_t)n, 0, 0};
    const uint16_t c = crc_ccitt(dgli, 2);
    dgli[2] = (uint8_t)(c >> 8);
    dgli[3] = (uint8_t)c;
    dab_mot_xpad(m, 1, dgli, 4);
    for (size_t off = 0; off < n; off += chunk) {
        const size_t k = n - off < chunk ? n - off : chunk;
        dab_mot_xpad(m, off == 0 ? 12 : 13, g + off, k);
    }
}

static size_t make_header(uint8_t *h, uint32_t body_size, int ctype, int sub, const char *name)
{
    size_t p = 7;
    /* ContentName: PLI 3, ParamId 0x0C, length, charset, name */
    const size_t nl = strlen(name);
    h[p++] = 0xC0 | 0x0C;
    h[p++] = (uint8_t)(nl + 1);
    h[p++] = 0x00;
    memcpy(h + p, name, nl);
    p += nl;
    /* TriggerTime "now": PLI 2, ParamId 0x05 */
    h[p++] = 0x80 | 0x05;
    memset(h + p, 0, 4);
    p += 4;
    h[0] = (uint8_t)(body_size >> 20);
    h[1] = (uint8_t)(body_size >> 12);
    h[2] = (uint8_t)(body_size >> 4);
    h[3] = (uint8_t)(((body_size & 15) << 4) | ((p >> 9) & 15));
    h[4] = (uint8_t)(p >> 1);
    h[5] = (uint8_t)(((p & 1) << 7) | ((ctype & 0x3F) << 1) | ((sub >> 8) & 1));
    h[6] = (uint8_t)sub;
    return p;
}

static int g_objs;
static uint8_t g_body[DAB_MOT_BODY_MAX];
static size_t g_body_len;
static dab_mot_object_t g_last;

static void mot_cb(void *ctx, const dab_mot_object_t *o)
{
    (void)ctx;
    g_objs++;
    g_last = *o;
    memcpy(g_body, o->body, o->body_len);
    g_body_len = o->body_len;
}

static void test_mot(void)
{
    dab_mot_t *m = dab_mot_create(mot_cb, NULL);
    CHECK("mot create", m != NULL);
    static uint8_t body[30000], g[9000];
    for (size_t i = 0; i < sizeof(body); i++) {
        body[i] = (uint8_t)(i * 7 + (i >> 8));
    }
    uint8_t hdr[64];
    const size_t hl = make_header(hdr, sizeof(body), 2, 1, "slide_01.jpg");

    /* in order: header, then body in 8000-byte segments, X-PAD chunks of 48 */
    size_t n = make_dg(g, 3, 0x1234, 0, 1, hdr, hl, 0);
    feed_dg(m, g, n, 48);
    const size_t seg = 8000;
    const int nseg = (int)((sizeof(body) + seg - 1) / seg);
    for (int i = 0; i < nseg; i++) {
        const size_t len = (i == nseg - 1) ? sizeof(body) - (size_t)i * seg : seg;
        n = make_dg(g, 4, 0x1234, i, i == nseg - 1, body + (size_t)i * seg, len, i);
        feed_dg(m, g, n, 48);
    }
    CHECK("object delivered once", g_objs == 1);
    CHECK("body intact", g_body_len == sizeof(body) && memcmp(g_body, body, sizeof(body)) == 0);
    CHECK("content type JPEG", g_last.content_type == 2 && g_last.content_subtype == 1);
    CHECK("content name", strcmp(g_last.name, "slide_01.jpg") == 0);

    /* carousel repetition of the same object is not delivered again */
    n = make_dg(g, 3, 0x1234, 0, 1, hdr, hl, 1);
    feed_dg(m, g, n, 48);
    CHECK("repetition ignored", g_objs == 1);

    /* next object: last segment first, body before header, one corrupted DG */
    static uint8_t body2[9000];
    for (size_t i = 0; i < sizeof(body2); i++) {
        body2[i] = (uint8_t)(255 - i);
    }
    const size_t hl2 = make_header(hdr, sizeof(body2), 2, 3, "logo.png");
    const size_t s2 = 4000;
    n = make_dg(g, 4, 0x1235, 2, 1, body2 + 2 * s2, sizeof(body2) - 2 * s2, 0);
    feed_dg(m, g, n, 24);
    n = make_dg(g, 4, 0x1235, 1, 0, body2 + s2, s2, 1);
    g[20] ^= 0x55; /* CRC error */
    feed_dg(m, g, n, 24);
    n = make_dg(g, 4, 0x1235, 0, 0, body2, s2, 2);
    feed_dg(m, g, n, 24);
    n = make_dg(g, 3, 0x1235, 0, 1, hdr, hl2, 0);
    feed_dg(m, g, n, 24);
    CHECK("incomplete object held back", g_objs == 1);
    n = make_dg(g, 4, 0x1235, 1, 0, body2 + s2, s2, 3); /* repetition fills the gap */
    feed_dg(m, g, n, 24);
    CHECK("out-of-order object delivered", g_objs == 2 && g_last.content_subtype == 3);
    CHECK("out-of-order body intact", g_body_len == sizeof(body2) && memcmp(g_body, body2, sizeof(body2)) == 0);
    dab_mot_stats_t st;
    dab_mot_get_stats(m, &st);
    CHECK("crc error counted", st.crc_errors == 1 && st.objects == 2);

    /* MOT data group without a preceding DGLI is ignored, reset clears state */
    dab_mot_reset(m);
    n = make_dg(g, 3, 0x2000, 0, 1, hdr, hl2, 0);
    dab_mot_xpad(m, 12, g, n);
    dab_mot_get_stats(m, &st);
    CHECK("no DGLI -> ignored", st.data_groups == 0);
    dab_mot_destroy(m);
}

/* ---------------------------------------------------------------- FIC */

static void put_fig(uint8_t *fib, size_t *p, int type, const uint8_t *d, size_t n)
{
    fib[(*p)++] = (uint8_t)((type << 5) | n);
    memcpy(fib + *p, d, n);
    *p += n;
}

static void test_fic(void)
{
    dab_fic_t *f = dab_fic_create();
    CHECK("fic create", f != NULL);
    uint8_t fib[32];
    memset(fib, 0xFF, sizeof(fib));
    size_t p = 0;
    /* FIG 0/0: EId 0x3001 (country id 3), CIF counter */
    const uint8_t f00[] = {0x00, 0x30, 0x01, 0x00, 0x10};
    put_fig(fib, &p, 0, f00, sizeof(f00));
    /* FIG 0/9: LTO +6 half hours (UTC+3), ECC E3 (Turkey) */
    const uint8_t f09[] = {0x09, 0x06, 0xE3, 0x00};
    put_fig(fib, &p, 0, f09, sizeof(f09));
    /* FIG 0/10 long form: MJD 61349 (2026-11-05), 11:32:07 UTC */
    const uint32_t mjd = 61349;
    const uint8_t f010[] = {0x0A, (uint8_t)((mjd >> 10) & 0x7F), (uint8_t)(mjd >> 2),
                            (uint8_t)(((mjd & 3) << 6) | 0x08 | (11 >> 2)), (uint8_t)(((11 & 3) << 6) | 32),
                            (uint8_t)(7 << 2), 0x00};
    put_fig(fib, &p, 0, f010, sizeof(f010));
    /* FIG 0/17: SId 0x3201 PTy 10 (Pop), SId 0x3202 with L flag + language, PTy 20 */
    const uint8_t f017[] = {0x11, 0x32, 0x01, 0x00, 0x0A, 0x32, 0x02, 0x20, 0x16, 0x14};
    put_fig(fib, &p, 0, f017, sizeof(f017));
    parse_fib(f, fib);
    memset(fib, 0xFF, sizeof(fib));
    p = 0;
    /* FIG 0/2: SId 0x3201 + 0x3202, DAB+ audio on sub-channels 1, 2 */
    const uint8_t f02[] = {0x02, 0x32, 0x01, 0x01, 0x3F, 0x06, 0x32, 0x02, 0x01, 0x3F, 0x0A};
    put_fig(fib, &p, 0, f02, sizeof(f02));
    parse_fib(f, fib);

    dab_ensemble_t ens;
    dab_fic_get_ensemble(f, &ens);
    CHECK("ECC / LTO", ens.ecc_valid && ens.ecc == 0xE3 && ens.lto == 6);
    CHECK("country Turkey", dab_country_name(ens.ecc, (uint8_t)(ens.eid >> 12)) &&
                                strcmp(dab_country_name(ens.ecc, (uint8_t)(ens.eid >> 12)), "Turkey") == 0);
    CHECK("date/time", ens.time_valid && ens.mjd == mjd && ens.hour == 11 && ens.minute == 32 && ens.second == 7);
    CHECK("two services", ens.num_services == 2);
    CHECK("PTy Pop Music", ens.num_services == 2 && ens.services[0].pty == 10 &&
                               strcmp(dab_pty_name(ens.services[0].pty), "Pop Music") == 0);
    CHECK("PTy after language byte", ens.num_services == 2 && ens.services[1].pty == 20);
    dab_fic_destroy(f);
}

int main(void)
{
    test_mot();
    test_fic();
    printf("%s (%d failures)\n", g_fail ? "FAILED" : "ALL PASSED", g_fail);
    return g_fail ? 1 : 0;
}
