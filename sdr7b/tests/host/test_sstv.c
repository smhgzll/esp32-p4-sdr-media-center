/*
 * Host test for main/sstv.c: an SSTV encoder (VIS + image, phase-continuous
 * FM) feeds the decoder with sound-card clock error and noise; the decoded
 * image is compared with the source picture.
 *
 *   cc -O2 -Wall -Wextra -I stubs -I ../../main test_sstv.c ../../main/sstv.c \
 *      ../../main/dsp_util.c -lm -o test_sstv && ./test_sstv [out_dir]
 *
 * With out_dir, the decoded images are written there as PPM files.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "sstv.h"

static int g_fail;

/* ---------------------------------------------------------------- source picture */

static void src_rgb(int x, int y, int w, int h, int *r, int *g, int *b)
{
    const int bar = x * 8 / w;
    static const int bars[8][3] = {{255, 255, 255}, {255, 255, 0}, {0, 255, 255}, {0, 255, 0},
                                   {255, 0, 255},   {255, 0, 0},   {0, 0, 255},   {0, 0, 0}};
    if (y < h / 2) {
        *r = bars[bar][0];
        *g = bars[bar][1];
        *b = bars[bar][2];
    } else {
        *r = x * 255 / (w - 1);
        *g = (y - h / 2) * 255 / (h / 2);
        *b = 255 - *r;
    }
}

static void rgb_to_ycc(int r, int g, int b, float *y, float *cr, float *cb)
{
    *y = 0.299f * r + 0.587f * g + 0.114f * b;
    *cr = 128.0f + 0.5f * r - 0.418688f * g - 0.081312f * b;
    *cb = 128.0f - 0.168736f * r - 0.331264f * g + 0.5f * b;
}

/* ---------------------------------------------------------------- encoder */

typedef struct {
    sstv_mode_t mode;
    const sstv_mode_info_t *mi;
    double t_img;      /* ms where the image starts (after VIS) */
} enc_t;

static double lum_hz(float v)
{
    v = v < 0 ? 0 : v > 255 ? 255 : v;
    return 1500.0 + v * 800.0 / 255.0;
}

/* channel value of scan `ch` at pixel x, period n */
static float chan_value(const enc_t *e, int ch, int n, int x)
{
    const sstv_mode_info_t *mi = e->mi;
    int line = n;
    if (ch == SSTV_CH_Y0 && mi->periods != mi->height) {
        line = 2 * n;
    } else if (ch == SSTV_CH_Y1) {
        line = 2 * n + 1;
    } else if ((ch == SSTV_CH_CR || ch == SSTV_CH_CB) && mi->periods != mi->height) {
        line = 2 * n; /* PD: chroma of the pair, take the first line */
    }
    int r, g, b;
    src_rgb(x, line, mi->width, mi->height, &r, &g, &b);
    float y, cr, cb;
    rgb_to_ycc(r, g, b, &y, &cr, &cb);
    switch (ch) {
    case SSTV_CH_R: return (float)r;
    case SSTV_CH_G: return (float)g;
    case SSTV_CH_B: return (float)b;
    case SSTV_CH_Y0:
    case SSTV_CH_Y1: return y;
    case SSTV_CH_CR: return cr;
    case SSTV_CH_CB: return cb;
    case SSTV_CH_CRCB: return (n & 1) ? cb : cr;
    }
    return 0;
}

static double vis_hz(uint8_t vis, double t)
{
    if (t < 300) return 1900;
    if (t < 310) return 1200;
    if (t < 610) return 1900;
    if (t < 640) return 1200; /* start bit */
    if (t < 880) {
        const int k = (int)((t - 640) / 30);
        unsigned v = vis & 0x7F, ones = 0;
        for (int i = 0; i < 7; i++) ones += (v >> i) & 1;
        v |= (ones & 1) << 7;
        return ((v >> k) & 1) ? 1100 : 1300;
    }
    return 1200; /* stop bit, to 910 */
}

static double freq_at(const enc_t *e, double t)
{
    const sstv_mode_info_t *mi = e->mi;
    if (t < e->t_img) {
        if (e->t_img - t <= mi->first_sync_ms) {
            return 1200; /* Scottie starting sync */
        }
        return t < 910 ? vis_hz(mi->vis, t) : 1500;
    }
    const double tp = t - e->t_img - mi->first_sync_ms;
    if (tp < 0) {
        return 1200;
    }
    const int n = (int)(tp / mi->period_ms);
    if (n >= mi->periods) {
        return 0;
    }
    const double o = tp - n * mi->period_ms;
    if (o >= mi->sync_off_ms && o < mi->sync_off_ms + mi->sync_ms) {
        return 1200;
    }
    for (int k = 0; k < mi->nscans; k++) {
        const double s0 = mi->scan[k].start_ms, px = mi->scan[k].px_ms;
        if (o >= s0 && o < s0 + mi->width * px) {
            const int x = (int)((o - s0) / px);
            return lum_hz(chan_value(e, mi->scan[k].ch, n, x));
        }
    }
    if (e->mode == SSTV_R36 && o >= 100.0 && o < 104.5) {
        return (n & 1) ? 2300 : 1500;
    }
    if ((e->mode == SSTV_R36 || e->mode == SSTV_R72) && o >= 104.5 && o < 106.0) {
        return 1900;
    }
    return 1500;
}

static uint32_t g_rng = 12345;
static float gauss(void)
{
    float s = 0;
    for (int i = 0; i < 12; i++) {
        g_rng = g_rng * 1664525u + 1013904223u;
        s += (float)(g_rng >> 8) / 16777216.0f;
    }
    return s - 6.0f;
}

/* ---------------------------------------------------------------- test */

static void run(sstv_mode_t mode, double ppm, float noise, bool with_vis, const char *outdir)
{
    sstv_t *s = sstv_create();
    if (!s) {
        printf("create failed\n");
        g_fail++;
        return;
    }
    enc_t e = {.mode = mode, .mi = sstv_mode_info(mode), .t_img = with_vis ? 910.0 : 500.0};
    const double total = e.t_img + e.mi->first_sync_ms + e.mi->periods * e.mi->period_ms + 500.0;
    /* the "transmitter" runs `ppm` fast relative to the receiver clock */
    const double dt = 1000.0 / SSTV_FS * (1.0 + ppm * 1e-6);
    double phase = 0;
    float buf[1000];
    int nb = 0;
    bool manual_started = false;
    for (double t = 0; t < total; t += dt) {
        const double f = freq_at(&e, t);
        phase += 2 * M_PI * f / SSTV_FS;
        buf[nb++] = (f > 0 ? 0.5f * (float)sin(phase) : 0.0f) + noise * gauss();
        if (nb == 1000) {
            sstv_process(s, buf, (size_t)nb);
            nb = 0;
        }
        if (!with_vis && !manual_started && t > 300) {
            sstv_start_manual(s, mode);
            manual_started = true;
        }
    }
    sstv_process(s, buf, (size_t)nb);
    float zeros[16000] = {0};
    sstv_process(s, zeros, 16000);

    sstv_status_t st;
    sstv_get_status(s, &st);
    int w, h;
    const uint16_t *img = sstv_image(s, &w, &h);
    double err = 0;
    long cnt = 0;
    for (int y = 2; y < h - 2; y++) {
        for (int x = 4; x < w - 4; x++) {
            int r, g, b;
            src_rgb(x, y, w, h, &r, &g, &b);
            /* skip pixels next to a vertical colour edge (decoder bandwidth) */
            int r2, g2, b2, r3, g3, b3;
            src_rgb(x - 3, y, w, h, &r2, &g2, &b2);
            src_rgb(x + 3, y, w, h, &r3, &g3, &b3);
            if (abs(r2 - r3) + abs(g2 - g3) + abs(b2 - b3) > 60) {
                continue;
            }
            if (y > h / 2 - 3 && y < h / 2 + 3) {
                continue;
            }
            const uint16_t p = img[(size_t)y * w + x];
            const int dr = ((p >> 11) & 31) * 255 / 31, dg = ((p >> 5) & 63) * 255 / 63, db = (p & 31) * 255 / 31;
            err += abs(dr - r) + abs(dg - g) + abs(db - b);
            cnt += 3;
        }
    }
    const double mae = cnt ? err / cnt : 999;
    const bool ok = st.images_done == 1 && st.mode == mode && st.lines_done == h && mae < (noise > 0.1f ? 25.0 : noise > 0 ? 14.0 : 5.0) &&
                    fabs(st.slant_ppm + ppm) < 150.0; /* fast transmitter = shorter lines */
    printf("%-11s %-6s ppm %+6.0f noise %.2f: lines %3d/%3d syncs %3d slant %+7.0f ppm  MAE %5.1f  %s\n",
           sstv_mode_name(mode), with_vis ? "VIS" : "manual", ppm, noise, st.lines_done, h, st.syncs, st.slant_ppm,
           mae, ok ? "PASS" : "FAIL");
    if (!ok) {
        g_fail++;
    }
    if (outdir) {
        char path[512];
        snprintf(path, sizeof(path), "%s/sstv_%d.ppm", outdir, (int)mode);
        FILE *fp = fopen(path, "wb");
        if (fp) {
            fprintf(fp, "P6\n%d %d\n255\n", w, h);
            for (int i = 0; i < w * h; i++) {
                const uint16_t p = img[i];
                const unsigned char c[3] = {(unsigned char)(((p >> 11) & 31) * 255 / 31),
                                            (unsigned char)(((p >> 5) & 63) * 255 / 63),
                                            (unsigned char)((p & 31) * 255 / 31)};
                fwrite(c, 1, 3, fp);
            }
            fclose(fp);
        }
    }
    sstv_destroy(s);
}

int main(int argc, char **argv)
{
    const char *out = argc > 1 ? argv[1] : NULL;
    run(SSTV_M1, 0, 0, true, out);
    run(SSTV_M2, 1500, 0.05f, true, out);
    run(SSTV_S1, -1200, 0.05f, true, out);
    run(SSTV_S2, 0, 0, true, out);
    run(SSTV_R36, 800, 0.05f, true, out);
    run(SSTV_R72, -500, 0, true, out);
    run(SSTV_PD90, 300, 0.05f, true, out);
    run(SSTV_PD120, -2000, 0, true, out);
    run(SSTV_PD50, 0, 0.05f, false, out);
    run(SSTV_M2, 700, 0.15f, true, out);
    printf("%s (%d failures)\n", g_fail ? "FAILED" : "ALL PASSED", g_fail);
    return g_fail ? 1 : 0;
}
