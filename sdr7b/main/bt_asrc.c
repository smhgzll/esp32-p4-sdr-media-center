#include "bt_asrc.h"

#include <math.h>
#include <string.h>

/* PI loop on the relative queue error e = fill / target - 1 (see bt_asrc.h). With a 100 ms target the closed loop
 * settles in about two minutes and holds a 400 ppm clock offset within ~10 % of the target. */
#define KP 1.0e-3f   /* correction per unit of queue error */
#define KI 8.0e-6f   /* integral gain, 1/s */
#define FILL_TAU 2.0f /* s, queue fill filter */

#define T BT_ASRC_TAPS
#define P BT_ASRC_PHASES
#define CTR (T / 2 - 1) /* the output lies between window taps CTR and CTR + 1 */
#define CUTOFF 0.42      /* -6 dB point, fraction of the input rate */
#define BETA 7.5         /* Kaiser window, ~ -70 dB side lobes */

static float s_coef[P + 1][T];
static int s_coef_ready;

static double bessel_i0(double x)
{
    double sum = 1.0, term = 1.0;
    for (int k = 1; k < 40; k++) {
        term *= (x / (2.0 * k)) * (x / (2.0 * k));
        sum += term;
        if (term < 1e-12 * sum) {
            break;
        }
    }
    return sum;
}

static void build_table(void)
{
    const double half = T / 2.0, i0b = bessel_i0(BETA);
    for (int p = 0; p <= P; p++) {
        const double t = (double)p / P;
        double c[T], sum = 0;
        for (int j = 0; j < T; j++) {
            const double d = j - CTR - t;
            const double x = 2.0 * CUTOFF * d;
            const double sinc = fabs(x) < 1e-12 ? 1.0 : sin(M_PI * x) / (M_PI * x);
            const double r = d / half;
            const double win = fabs(r) >= 1.0 ? 0.0 : bessel_i0(BETA * sqrt(1.0 - r * r)) / i0b;
            c[j] = 2.0 * CUTOFF * sinc * win;
            sum += c[j];
        }
        for (int j = 0; j < T; j++) {
            s_coef[p][j] = (float)(c[j] / sum); /* unity DC gain in every phase */
        }
    }
    s_coef_ready = 1;
}

static inline float clampf(float v, float lim)
{
    return v > lim ? lim : v < -lim ? -lim : v;
}

void bt_asrc_set_rates(bt_asrc_t *a, uint32_t in_rate, uint32_t out_rate)
{
    a->nominal = (in_rate && out_rate) ? (double)in_rate / (double)out_rate : 1.0;
    a->ratio = a->nominal * (1.0 + a->corr);
}

void bt_asrc_reset(bt_asrc_t *a)
{
    a->pos = 0.0;
    memset(a->hist, 0, sizeof(a->hist));
    a->w = 0;
    a->primed = 0;
}

void bt_asrc_init(bt_asrc_t *a, uint32_t in_rate, uint32_t out_rate, float target_fill_frames)
{
    if (!s_coef_ready) {
        build_table();
    }
    memset(a, 0, sizeof(*a));
    a->target = target_fill_frames > 1.0f ? target_fill_frames : 1.0f;
    bt_asrc_set_rates(a, in_rate, out_rate);
}

void bt_asrc_update(bt_asrc_t *a, float fill_frames, float dt_s)
{
    if (dt_s <= 0.0f) {
        return;
    }
    if (dt_s > 1.0f) {
        dt_s = 1.0f;
    }
    if (!a->primed) {
        a->fill_lp = fill_frames;
        a->primed = 1;
    } else {
        a->fill_lp += (fill_frames - a->fill_lp) * (dt_s / (FILL_TAU + dt_s));
    }
    const float lim = BT_ASRC_MAX_PPM * 1e-6f;
    const float e = a->fill_lp / a->target - 1.0f;
    a->integ = clampf(a->integ + KI * e * dt_s, lim);
    a->corr = clampf(KP * e + a->integ, lim);
    a->ratio = a->nominal * (1.0 + (double)a->corr);
}

uint32_t bt_asrc_needed(const bt_asrc_t *a, uint32_t out_frames)
{
    double p = a->pos;
    uint32_t n = 0;
    for (uint32_t k = 0; k < out_frames; k++) {
        while (p >= 1.0) {
            n++;
            p -= 1.0;
        }
        p += a->ratio;
    }
    return n;
}

static inline int16_t sat16(float v)
{
    v += v < 0 ? -0.5f : 0.5f;
    return (int16_t)(v > 32767.0f ? 32767.0f : v < -32768.0f ? -32768.0f : v);
}

uint32_t bt_asrc_process(bt_asrc_t *a, const int16_t *in, uint32_t in_frames, int16_t *out, uint32_t out_frames,
                         uint32_t *in_used)
{
    uint32_t used = 0, n = 0;
    double pos = a->pos;
    int w = a->w;
    while (n < out_frames) {
        while (pos >= 1.0) {
            if (used >= in_frames) {
                goto done;
            }
            const float l = in[2 * used], r = in[2 * used + 1];
            a->hist[w][0] = a->hist[w + T][0] = l;
            a->hist[w][1] = a->hist[w + T][1] = r;
            w = w + 1 == T ? 0 : w + 1;
            used++;
            pos -= 1.0;
        }
        const float fp = (float)pos * P;
        int ip = (int)fp;
        if (ip >= P) {
            ip = P - 1;
        }
        const float fr = fp - (float)ip;
        const float *c0 = s_coef[ip], *c1 = s_coef[ip + 1];
        const float(*x)[2] = &a->hist[w];
        float yl = 0, yr = 0;
        for (int j = 0; j < T; j++) {
            const float c = c0[j] + fr * (c1[j] - c0[j]);
            yl += c * x[j][0];
            yr += c * x[j][1];
        }
        out[2 * n] = sat16(yl);
        out[2 * n + 1] = sat16(yr);
        n++;
        pos += a->ratio;
    }
done:
    a->pos = pos;
    a->w = w;
    if (in_used) {
        *in_used = used;
    }
    return n;
}

float bt_asrc_ppm(const bt_asrc_t *a)
{
    return a->corr * 1e6f;
}
