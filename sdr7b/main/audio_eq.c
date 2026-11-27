#include "audio_eq.h"

#include <math.h>
#include <string.h>

#ifndef Q_BAND
#define Q_BAND 0.7f /* wide bands + interaction compensation: all sliders at +6 dB give 5.6..6.3 dB (host test) */
#endif
#define LIM_CEIL 0.977f       /* -0.2 dBFS */
#define LIM_RELEASE_S 0.15f

const float aeq_band_hz[AEQ_BANDS] = {31.25f, 62.5f, 125.0f, 250.0f, 500.0f, 1000.0f, 2000.0f, 4000.0f, 8000.0f, 16000.0f};

/*                                                   31   62  125  250  500   1k   2k   4k   8k  16k */
const aeq_preset_t aeq_presets[] = {
    {"Flat",                                       {  0,   0,   0,   0,   0,   0,   0,   0,   0,   0}},
    {"Bass boost",                                 {  6,   5,   4,   2,   0,   0,   0,   0,   0,   0}},
    {"Treble boost",                               {  0,   0,   0,   0,   0,   0,   1,   3,   5,   6}},
    {"Loudness",                                   {  6,   5,   3,   0,  -1,  -1,   0,   2,   4,   5}},
    {"Speech",                                     { -8,  -6,  -3,  -1,   1,   3,   4,   3,   0,  -2}},
    {"Small speaker",                              {-12, -12,  -6,  -2,   0,   1,   2,   2,   1,   0}},
    {"Headphones",                                 {  3,   3,   2,   1,   0,   0,   0,   1,   1,   0}},
    {"AM / NFM (less hiss)",                       { -6,  -4,  -1,   0,   1,   2,   2,  -3,  -8, -12}},
    {"Rock",                                       {  4,   3,   1,  -1,  -2,  -1,   1,   3,   4,   4}},
    {"Classical",                                  {  3,   2,   1,   0,   0,   0,  -1,  -1,   1,   2}},
};
const int aeq_preset_count = (int)(sizeof(aeq_presets) / sizeof(aeq_presets[0]));

static float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : v > hi ? hi : v;
}

void aeq_default(aeq_settings_t *s)
{
    memset(s, 0, sizeof(*s));
    s->enabled = false;
    s->auto_preamp = true;
    s->limiter = true;
    s->preset = 0;
}

void aeq_apply_preset(aeq_settings_t *s, int preset)
{
    if (preset < 0 || preset >= aeq_preset_count) {
        return;
    }
    memcpy(s->gain_db, aeq_presets[preset].gain_db, sizeof(s->gain_db));
    s->preset = (int8_t)preset;
}

/* RBJ audio EQ cookbook peaking filter, normalised to a0 = 1 */
static void peaking(double fs, double f0, double gain_db, double q, double c[5])
{
    const double A = pow(10.0, gain_db / 40.0);
    const double w0 = 2.0 * M_PI * f0 / fs;
    const double al = sin(w0) / (2.0 * q);
    const double cw = cos(w0);
    const double a0 = 1.0 + al / A;
    c[0] = (1.0 + al * A) / a0;
    c[1] = (-2.0 * cw) / a0;
    c[2] = (1.0 - al * A) / a0;
    c[3] = (-2.0 * cw) / a0;
    c[4] = (1.0 - al / A) / a0;
}

/* a set of band filters (designed once) and its response */
typedef struct {
    double c[AEQ_BANDS][5];
    uint16_t mask;
} fset_t;

static void fset_make(const double fg[AEQ_BANDS], double fs, fset_t *o)
{
    o->mask = 0;
    for (int b = 0; b < AEQ_BANDS; b++) {
        if (fabs(fg[b]) < 1e-3 || aeq_band_hz[b] >= 0.45 * fs) {
            continue;
        }
        peaking(fs, aeq_band_hz[b], fg[b], Q_BAND, o->c[b]);
        o->mask |= (uint16_t)(1u << b);
    }
}

static double fset_db(const fset_t *o, double fs, double f)
{
    if (!o->mask) {
        return 0.0;
    }
    const double w = 2.0 * M_PI * f / fs;
    const double cr1 = cos(w), si1 = sin(w), cr2 = cos(2 * w), si2 = sin(2 * w);
    double mag2 = 1.0;
    for (int b = 0; b < AEQ_BANDS; b++) {
        if (!(o->mask & (1u << b))) {
            continue;
        }
        const double *c = o->c[b];
        const double nr = c[0] + c[1] * cr1 + c[2] * cr2, ni = -(c[1] * si1 + c[2] * si2);
        const double dr = 1.0 + c[3] * cr1 + c[4] * cr2, di = -(c[3] * si1 + c[4] * si2);
        mag2 *= (nr * nr + ni * ni) / (dr * dr + di * di);
    }
    return 10.0 * log10(mag2);
}

/* Solve A x = y (n <= AEQ_BANDS), Gaussian elimination with partial pivoting. */
static void solve(double A[AEQ_BANDS][AEQ_BANDS], double y[AEQ_BANDS], int n)
{
    for (int c = 0; c < n; c++) {
        int p = c;
        for (int r = c + 1; r < n; r++) {
            if (fabs(A[r][c]) > fabs(A[p][c])) {
                p = r;
            }
        }
        for (int k = 0; k < n; k++) {
            const double t = A[c][k];
            A[c][k] = A[p][k];
            A[p][k] = t;
        }
        const double t = y[c];
        y[c] = y[p];
        y[p] = t;
        for (int r = c + 1; r < n; r++) {
            const double m = A[r][c] / A[c][c];
            for (int k = c; k < n; k++) {
                A[r][k] -= m * A[c][k];
            }
            y[r] -= m * y[c];
        }
    }
    for (int c = n - 1; c >= 0; c--) {
        for (int k = c + 1; k < n; k++) {
            y[c] -= A[c][k] * y[k];
        }
        y[c] /= A[c][c];
    }
}

/* Graphic-EQ interaction compensation: neighbouring peaking filters overlap, so the filter gains are solved for
 * (interaction matrix at the band centres, then correction steps with the exact response) such that the curve
 * goes through the slider values at every band centre. Result: the designed filter set. */
static void design(const aeq_settings_t *s, double fs, fset_t *out)
{
    int n = 0;
    while (n < AEQ_BANDS && aeq_band_hz[n] < 0.45 * fs) {
        n++;
    }
    double want[AEQ_BANDS] = {0}, fg[AEQ_BANDS] = {0};
    bool any = false;
    for (int b = 0; b < n; b++) {
        want[b] = clampf(s->gain_db[b], -AEQ_GAIN_MAX, AEQ_GAIN_MAX);
        any |= fabs(want[b]) >= 0.05;
    }
    if (!any) {
        fset_make(fg, fs, out);
        return;
    }
    static double B[AEQ_BANDS][AEQ_BANDS];
    static double B_fs;
    if (B_fs != fs) { /* response at centre i of band j alone at +6 dB, per dB */
        for (int j = 0; j < AEQ_BANDS; j++) {
            double one[AEQ_BANDS] = {0};
            one[j] = 6.0;
            fset_t f1;
            fset_make(one, fs, &f1);
            for (int i = 0; i < AEQ_BANDS; i++) {
                B[i][j] = fset_db(&f1, fs, aeq_band_hz[i]) / 6.0;
            }
        }
        B_fs = fs;
    }
    for (int it = 0; it < 3; it++) {
        double A[AEQ_BANDS][AEQ_BANDS], e[AEQ_BANDS];
        fset_t cur;
        if (it) {
            fset_make(fg, fs, &cur);
        }
        for (int i = 0; i < n; i++) {
            e[i] = want[i] - (it ? fset_db(&cur, fs, aeq_band_hz[i]) : 0.0);
            for (int j = 0; j < n; j++) {
                A[i][j] = B[i][j];
            }
        }
        solve(A, e, n);
        for (int i = 0; i < n; i++) {
            const double lim = 1.75 * AEQ_GAIN_MAX;
            fg[i] += e[i];
            fg[i] = fg[i] > lim ? lim : fg[i] < -lim ? -lim : fg[i];
        }
    }
    fset_make(fg, fs, out);
}

static float auto_preamp(const fset_t *fs_set, double fs)
{
    float mx = 0.0f;
    for (int i = 0; i <= 120; i++) {
        const double f = 20.0 * pow(1000.0, i / 120.0); /* 20 Hz .. 20 kHz */
        if (f >= 0.48 * fs) {
            break;
        }
        const float r = (float)fset_db(fs_set, fs, f);
        mx = r > mx ? r : mx;
    }
    return clampf(-mx, AEQ_PREAMP_MIN, 0.0f);
}

float aeq_response_db(const aeq_settings_t *s, uint32_t fs, float f)
{
    fset_t o;
    design(s, fs, &o);
    return (float)fset_db(&o, fs, f);
}

void aeq_curve(const aeq_settings_t *s, uint32_t fs, const float *freqs, float *out_db, int n)
{
    fset_t o;
    design(s, fs, &o);
    for (int i = 0; i < n; i++) {
        out_db[i] = (float)fset_db(&o, fs, freqs[i]);
    }
}

float aeq_auto_preamp_db(const aeq_settings_t *s, uint32_t fs)
{
    fset_t o;
    design(s, fs, &o);
    return auto_preamp(&o, fs);
}

float aeq_preamp_db(const aeq_settings_t *s, uint32_t fs)
{
    return s->auto_preamp ? aeq_auto_preamp_db(s, fs) : clampf(s->preamp_db, AEQ_PREAMP_MIN, AEQ_PREAMP_MAX);
}

static void make_coefs(const aeq_settings_t *s, uint32_t fs, aeq_coefs_t *k)
{
    memset(k, 0, sizeof(*k));
    k->enabled = s->enabled;
    k->limiter = s->limiter;
    fset_t o;
    design(s, fs, &o);
    const float pre_db = s->auto_preamp ? auto_preamp(&o, fs) : clampf(s->preamp_db, AEQ_PREAMP_MIN, AEQ_PREAMP_MAX);
    k->pre = powf(10.0f, pre_db / 20.0f);
    k->mask = o.mask;
    for (int b = 0; b < AEQ_BANDS; b++) {
        for (int i = 0; i < 5; i++) {
            k->c[b][i] = (float)o.c[b][i];
        }
    }
}

void aeq_init(aeq_t *e, uint32_t fs)
{
    memset(e, 0, sizeof(*e));
    e->fs = fs ? fs : 48000;
    aeq_settings_t s;
    aeq_default(&s);
    make_coefs(&s, e->fs, &e->act);
    e->pend = e->act;
    e->lim_gain = 1.0f;
    e->lim_rel = 1.0f - expf(-1.0f / (LIM_RELEASE_S * (float)e->fs));
}

void aeq_set(aeq_t *e, const aeq_settings_t *s)
{
    aeq_coefs_t k;
    make_coefs(s, e->fs, &k);
    __atomic_add_fetch(&e->seq, 1, __ATOMIC_ACQ_REL); /* odd: writing */
    e->pend = k;
    __atomic_add_fetch(&e->seq, 1, __ATOMIC_ACQ_REL); /* even: done */
}

static void take_pending(aeq_t *e)
{
    const uint32_t s1 = __atomic_load_n(&e->seq, __ATOMIC_ACQUIRE);
    if ((s1 & 1u) || s1 == e->applied) {
        return;
    }
    aeq_coefs_t k = e->pend;
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    if (__atomic_load_n(&e->seq, __ATOMIC_ACQUIRE) != s1) {
        return; /* changed meanwhile: next block */
    }
    const uint16_t was = e->act.mask;
    e->act = k;
    e->applied = s1;
    /* a band that was off starts from silence; a band that stays keeps its state (no click) */
    for (int b = 0; b < AEQ_BANDS; b++) {
        if (!(was & (1u << b))) {
            memset(e->z[b], 0, sizeof(e->z[b]));
        }
    }
}

bool aeq_active(const aeq_t *e)
{
    return e->act.enabled || ((e->seq != e->applied) && e->pend.enabled);
}

static inline float limit(aeq_t *e, float peak)
{
    float g = e->lim_gain;
    if (peak * g > LIM_CEIL) {
        g = LIM_CEIL / peak;
    }
    e->lim_gain = g + (1.0f - g) * e->lim_rel;
    return g;
}

void aeq_process(aeq_t *e, float *lr, uint32_t frames)
{
    take_pending(e);
    const aeq_coefs_t *k = &e->act;
    if (!k->enabled) {
        return;
    }
    const float pre = k->pre;
    if (pre != 1.0f) {
        for (uint32_t i = 0; i < 2 * frames; i++) {
            lr[i] *= pre;
        }
    }
    for (int b = 0; b < AEQ_BANDS; b++) {
        if (!(k->mask & (1u << b))) {
            continue;
        }
        const float b0 = k->c[b][0], b1 = k->c[b][1], b2 = k->c[b][2], a1 = k->c[b][3], a2 = k->c[b][4];
        float zl0 = e->z[b][0][0], zl1 = e->z[b][0][1], zr0 = e->z[b][1][0], zr1 = e->z[b][1][1];
        for (uint32_t i = 0; i < frames; i++) {
            const float xl = lr[2 * i], xr = lr[2 * i + 1];
            const float yl = b0 * xl + zl0;
            const float yr = b0 * xr + zr0;
            zl0 = b1 * xl - a1 * yl + zl1;
            zr0 = b1 * xr - a1 * yr + zr1;
            zl1 = b2 * xl - a2 * yl;
            zr1 = b2 * xr - a2 * yr;
            lr[2 * i] = yl;
            lr[2 * i + 1] = yr;
        }
        e->z[b][0][0] = zl0, e->z[b][0][1] = zl1, e->z[b][1][0] = zr0, e->z[b][1][1] = zr1;
    }
    if (k->limiter) {
        bool hit = false;
        for (uint32_t i = 0; i < frames; i++) {
            const float al = fabsf(lr[2 * i]), ar = fabsf(lr[2 * i + 1]);
            const float pk = al > ar ? al : ar;
            const float g = limit(e, pk);
            hit |= g < 0.999f;
            lr[2 * i] *= g;
            lr[2 * i + 1] *= g;
        }
        e->lim_events += hit;
    }
}

void aeq_process_mono(aeq_t *e, float *m, uint32_t n)
{
    take_pending(e);
    const aeq_coefs_t *k = &e->act;
    if (!k->enabled) {
        return;
    }
    const float pre = k->pre;
    if (pre != 1.0f) {
        for (uint32_t i = 0; i < n; i++) {
            m[i] *= pre;
        }
    }
    for (int b = 0; b < AEQ_BANDS; b++) {
        if (!(k->mask & (1u << b))) {
            continue;
        }
        const float b0 = k->c[b][0], b1 = k->c[b][1], b2 = k->c[b][2], a1 = k->c[b][3], a2 = k->c[b][4];
        float z0 = e->z[b][0][0], z1 = e->z[b][0][1];
        for (uint32_t i = 0; i < n; i++) {
            const float x = m[i];
            const float y = b0 * x + z0;
            z0 = b1 * x - a1 * y + z1;
            z1 = b2 * x - a2 * y;
            m[i] = y;
        }
        e->z[b][0][0] = z0, e->z[b][0][1] = z1;
        /* keep the right channel's state in step for a later stereo source */
        e->z[b][1][0] = z0, e->z[b][1][1] = z1;
    }
    if (k->limiter) {
        bool hit = false;
        for (uint32_t i = 0; i < n; i++) {
            const float g = limit(e, fabsf(m[i]));
            hit |= g < 0.999f;
            m[i] *= g;
        }
        e->lim_events += hit;
    }
}
