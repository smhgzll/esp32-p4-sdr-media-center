/*
 * Analog TV line / field synchronisation (see atv_sync.h).
 *
 * Horizontal: a second-order PLL on the sync leading edges. Acquisition snaps
 * the line timing to every normal sync pulse and declares lock after six
 * consecutive pulses one line apart. When locked, only pulses whose leading
 * edge falls inside a narrow window around the prediction steer the loop -
 * this ignores the half-line equalising / broad pulses and most noise. Lines
 * without a matching pulse are placed at the prediction (flywheel), and lock
 * is dropped when fewer than 12 of the last 32 lines matched.
 *
 * Vertical: two broad pulses half a line apart start a field. Their phase
 * against the line grid gives the field parity (625/525: field 1 starts at a
 * line start, field 2 half a line later). If no vertical sync arrives within
 * five lines of where it is due, the field is ended anyway (flywheel).
 */
#include "atv_sync.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define FLY_MARGIN_HL 10   /* half lines past the expected vsync before flywheeling */
#define ACQ_PULSES    6
#define LOCK_MIN_OF32 12

static float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : v > hi ? hi : v;
}

void atv_sync_init(atv_sync_t *s, float sample_rate, const atv_timing_t *t, atv_pll_t pll,
                   atv_line_fn line_fn, atv_field_fn field_fn, void *ctx)
{
    memset(s, 0, sizeof(*s));
    const float us = sample_rate / 1e6f;
    s->fs_us = us;
    s->spl_nom = t->line_us * us;
    s->hs_min = 0.72f * t->hsync_us * us;
    s->hs_max = 1.5f * t->hsync_us * us;
    s->eq_min = t->eq_us > 0.0f ? 0.5f * t->eq_us * us : s->hs_min;
    if (t->broad_us > 0.0f) {
        s->broad_min = 0.5f * t->broad_us * us;
        s->broad_max = 1.3f * t->broad_us * us;
    } else {
        s->broad_min = s->broad_max = 1e9f;
    }
    if (s->broad_min < s->hs_max) {
        s->broad_min = s->hs_max;
    }
    s->win_locked = fmaxf(1.5f * us, 0.02f * s->spl_nom);
    s->win_acq = 0.04f * s->spl_nom;
    s->late = s->win_locked + (t->broad_us > 0.0f ? s->broad_max : s->hs_max) + 2.0f;
    switch (pll) {
    case ATV_PLL_FAST:
        s->alpha = 0.5f;
        s->beta = 0.02f;
        break;
    case ATV_PLL_SLOW:
        s->alpha = 0.06f;
        s->beta = 0.0008f;
        break;
    default:
        s->alpha = 0.2f;
        s->beta = 0.005f;
        break;
    }
    s->interlaced = t->interlaced;
    s->field_hl = t->interlaced ? t->lines : 2 * t->lines;
    s->broads_needed = t->interlaced ? 2 : 1;
    s->line_fn = line_fn;
    s->field_fn = field_fn;
    s->ctx = ctx;
    s->hs_width_avg = t->hsync_us * us;
    atv_sync_reset(s, 0);
}

void atv_sync_reset(atv_sync_t *s, uint32_t pos)
{
    s->locked = false;
    s->have_last = false;
    s->spl = s->spl_nom;
    s->pred.n = pos;
    s->pred.f = 0.0f;
    s->pred = atv_tadd(s->pred, s->spl);
    s->deadline = s->pred.n + (uint32_t)s->late;
    s->acq_count = 0;
    s->have_last_h = false;
    s->hist = 0;
    s->have_prev = false;
    s->hl = 0;
    s->have_broad = false;
    s->broad_run = 0;
    s->vsync_pending = false;
    s->v_good = 0;
    s->field_alt_ok = false;
    s->have_hb = false;
    s->hb_run = 0;
}

float atv_sync_match_ratio(const atv_sync_t *s)
{
    return (float)__builtin_popcountll(s->hist) / 64.0f;
}

bool atv_sync_v_locked(const atv_sync_t *s)
{
    return s->v_good >= 2;
}

/* A line starts at t (0H). Emits the previous line, advances the counters. */
static ATV_HOT void establish(atv_sync_t *s, atv_time_t t, bool matched, bool hsync)
{
    atv_line_t line = {.t0 = t, .spl = s->spl, .matched = matched, .hsync = hsync};

    if (s->vsync_pending) {
        s->vsync_pending = false;
        const int hl_new = atv_roundi(2.0f * atv_tdiff(t, s->vsync_t) / s->spl);
        const int since_prev = s->hl + 2 - hl_new; /* half lines between the two vsyncs */
        if (abs(since_prev - s->field_hl) <= 3) {
            s->v_good++;
        } else {
            s->v_good = 0;
        }
        s->field_hl_meas = (float)since_prev;
        s->hl = hl_new;
    } else {
        s->hl += 2;
        if (s->hl >= s->field_hl + FLY_MARGIN_HL) {
            /* vertical sync missing: end the field where it should have ended */
            s->hl -= s->field_hl;
            if (s->field_fn) {
                s->field_fn(s->ctx, s->parity, false);
            }
            if (s->interlaced) {
                s->parity ^= 1;
            }
            s->vsync_flywheel++;
            s->v_good = 0;
        }
    }
    line.hl = s->hl;

    if (s->have_prev && s->line_fn) {
        s->line_fn(s->ctx, &s->prev);
    }
    s->prev = line;
    s->have_prev = true;

    s->t_last = t;
    s->have_last = true;
    s->pred = atv_tadd(t, s->spl);
    s->deadline = s->pred.n + (uint32_t)s->late;
    s->hist = (s->hist << 1) | (matched ? 1u : 0u);
    s->lines++;
    if (matched) {
        s->lines_matched++;
    }
    if (s->locked && __builtin_popcount((uint32_t)s->hist) < LOCK_MIN_OF32) {
        s->locked = false;
        s->acq_count = 0;
        s->have_last_h = false;
        s->h_resyncs++;
    }
}

static ATV_HOT void vsync_detected(atv_sync_t *s, atv_time_t first)
{
    /* the pulse detector and the half-line integrator may both see it */
    if (s->vsyncs > 0 && (int)(s->lines - s->lines_at_vsync) < s->field_hl / 8) {
        return;
    }
    s->lines_at_vsync = s->lines;
    s->first_broad = first;
    int p = 0;
    if (s->interlaced && s->have_last) {
        float ph = atv_tdiff(s->first_broad, s->t_last) / s->spl;
        ph -= atv_floorf(ph);
        p = (ph > 0.25f && ph < 0.75f) ? 1 : 0;
    }
    if (s->field_fn) {
        s->field_fn(s->ctx, s->parity, true); /* the field that just ended */
    }
    s->field_alt_ok = s->interlaced ? (p != s->last_real_parity) : true;
    s->last_real_parity = p;
    s->parity = p;
    s->vsync_pending = true;
    s->vsync_t = s->first_broad;
    s->vsyncs++;
}

ATV_HOT void atv_sync_pulse(atv_sync_t *s, atv_time_t lead, float width, uint32_t pos)
{
    (void)pos;
    atv_pulse_t cls;
    if (width >= s->broad_min && width <= s->broad_max) {
        cls = ATV_PULSE_BROAD;
        s->pulses_broad++;
    } else if (width >= s->hs_min && width <= s->hs_max) {
        cls = ATV_PULSE_HSYNC;
        s->pulses_h++;
        s->hs_width_avg += 0.02f * (width - s->hs_width_avg);
    } else if (width >= s->eq_min && width < s->hs_min) {
        cls = ATV_PULSE_EQ;
        s->pulses_eq++;
    } else {
        s->pulses_noise++;
        return;
    }

    /* vertical: broad pulses half a line apart */
    if (cls == ATV_PULSE_BROAD) {
        const float half = 0.5f * s->spl;
        if (s->have_broad && fabsf(atv_tdiff(lead, s->last_broad) - half) < 0.1f * s->spl) {
            s->broad_run++;
        } else {
            s->broad_run = 1;
            s->first_broad = lead;
        }
        s->have_broad = true;
        s->last_broad = lead;
        if (s->broad_run == s->broads_needed) {
            vsync_detected(s, s->first_broad);
        }
    }

    /* horizontal */
    if (s->locked) {
        const float d = atv_tdiff(lead, s->pred);
        if (fabsf(d) <= s->win_locked) {
            s->spl = clampf(s->spl + s->beta * d, 0.98f * s->spl_nom, 1.02f * s->spl_nom);
            establish(s, atv_tadd(s->pred, s->alpha * d), true, cls == ATV_PULSE_HSYNC);
        }
        return;
    }
    if (cls != ATV_PULSE_HSYNC) {
        return;
    }
    if (s->have_last_h) {
        const float dd = atv_tdiff(lead, s->last_h_lead);
        if (fabsf(dd - s->spl_nom) < s->win_acq) {
            s->acq_count++;
            s->spl = clampf(s->spl + 0.3f * (dd - s->spl), 0.98f * s->spl_nom, 1.02f * s->spl_nom);
        } else {
            s->acq_count = 0;
        }
    }
    s->have_last_h = true;
    s->last_h_lead = lead;
    if (!s->have_last || atv_tdiff(lead, s->t_last) > 0.5f * s->spl) {
        establish(s, lead, true, true);
    }
    if (s->acq_count >= ACQ_PULSES) {
        s->locked = true;
        s->hist = ~0ull; /* fresh lock: assume good history */
    }
}

ATV_HOT void atv_sync_halfline(atv_sync_t *s, atv_time_t start, bool broad)
{
    if (!broad) {
        s->hb_run = 0;
        return;
    }
    if (s->have_hb && s->hb_run > 0 && fabsf(atv_tdiff(start, s->last_hb) - 0.5f * s->spl) < 0.1f * s->spl) {
        s->hb_run++;
    } else {
        s->hb_run = 1;
        s->first_hb = start;
    }
    s->have_hb = true;
    s->last_hb = start;
    if (s->hb_run == s->broads_needed) {
        vsync_detected(s, s->first_hb);
    }
}

ATV_HOT void atv_sync_tick(atv_sync_t *s, uint32_t pos)
{
    (void)pos;
    establish(s, s->pred, false, false);
}
