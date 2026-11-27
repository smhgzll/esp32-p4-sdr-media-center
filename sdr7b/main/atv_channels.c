/*
 * Analog TV standards and channel tables (see atv_channels.h).
 *
 * Timing figures: ITU-R BT.470-6 / BT.1700 (625/50 and 525/60 systems).
 * RF figures: ITU-R BT.470-6 Table 2 (vision/sound carrier spacing, vestigial
 * sideband, residual carrier).
 */
#include "atv_channels.h"

#include <stddef.h>
#include <string.h>
#include <strings.h>

/* 625 lines, 50 fields: 64 us line, 4.7 us sync, 12 us blanking of which
 * 1.5 us front porch -> picture starts 10.5 us after 0H and lasts 52 us.
 * Field 1 broad pulses start at the beginning of line 1, field 2 in the
 * middle of line 313. Picture lines 23-310 and 336-623 (288 per field). */
#define T625 {64.0f, 625, true, 4.7f, 2.35f, 27.3f, 10.5f, 52.0f, 1, 23, 336, 288}
/* 525 lines, 59.94 fields: 63.556 us line, 10.9 us blanking, 1.5 us front
 * porch -> picture from 9.4 us for 52.66 us. Broad pulses: line 4 (field 1),
 * middle of line 266 (field 2). Picture lines 21-262 and 284-525. */
#define T525 {63.5556f, 525, true, 4.7f, 2.3f, 27.1f, 9.4f, 52.66f, 4, 21, 284, 242}

static atv_standard_t s_std[ATV_STD_COUNT] = {
    {ATV_STD_PAL_BG, "PAL B/G", "pal-bg", T625, {true, 0.75f, 0.10f, 2.333f, 0.75f, 5.0f, 5.5f, ATV_SOUND_FM, 50}, true},
    {ATV_STD_PAL_I, "PAL I", "pal-i", T625, {true, 0.76f, 0.20f, 2.333f, 1.25f, 5.5f, 6.0f, ATV_SOUND_FM, 50}, true},
    {ATV_STD_PAL_DK, "PAL D/K", "pal-dk", T625, {true, 0.75f, 0.125f, 2.333f, 0.75f, 6.0f, 6.5f, ATV_SOUND_FM, 50}, true},
    {ATV_STD_SECAM_DK, "SECAM D/K", "secam-dk", T625, {true, 0.75f, 0.125f, 2.333f, 0.75f, 6.0f, 6.5f, ATV_SOUND_FM, 50}, true},
    {ATV_STD_SECAM_L, "SECAM L", "secam-l", T625, {false, 0.30f, 1.00f, 2.333f, 1.25f, 6.0f, 6.5f, ATV_SOUND_AM, 0}, true},
    {ATV_STD_NTSC_M, "NTSC M", "ntsc-m", T525, {true, 0.75f, 0.125f, 2.5f, 0.75f, 4.2f, 4.5f, ATV_SOUND_FM, 25}, true},
    /* NBTVA 32-line standard: 12.5 frames/s, 400 lines/s, non-interlaced.
     * Frame sync is the longer pulse of line 32 (approximated). */
    {ATV_STD_NBTV, "NBTV 32", "nbtv",
     {2500.0f, 32, false, 250.0f, 0.0f, 1500.0f, 300.0f, 2150.0f, 1, 2, 0, 31},
     {true, 0.75f, 0.10f, 2.333f, 0.0f, 0.01f, 0.0f, ATV_SOUND_NONE, 0}, false},
    {ATV_STD_CUSTOM, "Custom", "custom", T625, {true, 0.75f, 0.10f, 2.333f, 0.75f, 5.0f, 5.5f, ATV_SOUND_FM, 50}, false},
};

const atv_standard_t *atv_standard(atv_std_id_t id)
{
    return (id >= 0 && id < ATV_STD_COUNT) ? &s_std[id] : &s_std[ATV_STD_PAL_BG];
}

const atv_standard_t *atv_standard_by_key(const char *key)
{
    for (int i = 0; i < ATV_STD_COUNT; i++) {
        if (!strcasecmp(key, s_std[i].key)) {
            return &s_std[i];
        }
    }
    return NULL;
}

void atv_standard_set_custom(const atv_timing_t *t, bool negative)
{
    s_std[ATV_STD_CUSTOM].t = *t;
    s_std[ATV_STD_CUSTOM].rf.negative = negative;
    if (!negative) {
        s_std[ATV_STD_CUSTOM].rf.blank_level = 0.30f;
        s_std[ATV_STD_CUSTOM].rf.white_level = 1.0f;
    }
}

/* ---- channel plans ------------------------------------------------------- */

static const struct {
    const char *name;
    int vhf1_n, vhf3_n;
    int uhf_first, uhf_last;
    uint32_t uhf_base_khz, uhf_step_khz;
} k_plans[ATV_PLAN_COUNT] = {
    {"Europe (CCIR)", 3, 8, 21, 69, 471250, 8000},
    {"OIRT (D/K)", 5, 7, 21, 69, 471250, 8000},
    {"North America", 5, 7, 14, 69, 471250, 6000},
};

static const uint32_t k_eu_vhf_khz[] = {48250, 55250, 62250,                                  /* E2-E4 */
                                        175250, 182250, 189250, 196250, 203250, 210250, 217250, 224250};
static const uint32_t k_oirt_vhf_khz[] = {49750, 59250, 77250, 85250, 93250,                  /* R1-R5 */
                                          175250, 183250, 191250, 199250, 207250, 215250, 223250};
static const uint32_t k_us_vhf_khz[] = {55250, 61250, 67250, 77250, 83250,                    /* 2-6 */
                                        175250, 181250, 187250, 193250, 199250, 205250, 211250};

const char *atv_plan_name(atv_plan_t plan)
{
    return plan < ATV_PLAN_COUNT ? k_plans[plan].name : "?";
}

const char *atv_band_name(atv_band_t band)
{
    static const char *n[ATV_BAND_COUNT] = {"VHF I", "VHF III", "UHF"};
    return band < ATV_BAND_COUNT ? n[band] : "?";
}

int atv_plan_count(atv_plan_t plan)
{
    if (plan >= ATV_PLAN_COUNT) {
        return 0;
    }
    return k_plans[plan].vhf1_n + k_plans[plan].vhf3_n + (k_plans[plan].uhf_last - k_plans[plan].uhf_first + 1);
}

bool atv_plan_channel(atv_plan_t plan, int i, atv_channel_t *out)
{
    if (plan >= ATV_PLAN_COUNT || i < 0 || i >= atv_plan_count(plan)) {
        return false;
    }
    atv_channel_t c;
    memset(&c, 0, sizeof(c));
    const int nv = k_plans[plan].vhf1_n + k_plans[plan].vhf3_n;
    if (i < nv) {
        const uint32_t *tab = plan == ATV_PLAN_EU ? k_eu_vhf_khz : plan == ATV_PLAN_OIRT ? k_oirt_vhf_khz : k_us_vhf_khz;
        c.picture_hz = tab[i] * 1000u;
        c.band = i < k_plans[plan].vhf1_n ? ATV_BAND_I : ATV_BAND_III;
        const char pfx = plan == ATV_PLAN_EU ? 'E' : plan == ATV_PLAN_OIRT ? 'R' : 0;
        const int n = (plan == ATV_PLAN_OIRT ? 1 : 2) + i;
        char *p = c.name;
        if (pfx) {
            *p++ = pfx;
        }
        if (n >= 10) {
            *p++ = (char)('0' + n / 10);
        }
        *p++ = (char)('0' + n % 10);
        *p = 0;
    } else {
        const int n = k_plans[plan].uhf_first + (i - nv);
        c.picture_hz = (k_plans[plan].uhf_base_khz + (uint32_t)(n - k_plans[plan].uhf_first) * k_plans[plan].uhf_step_khz) * 1000u;
        c.band = ATV_BAND_UHF;
        c.name[0] = (char)('0' + n / 10);
        c.name[1] = (char)('0' + n % 10);
        c.name[2] = 0;
    }
    if (out) {
        *out = c;
    }
    return true;
}

int atv_plan_find(atv_plan_t plan, const char *name)
{
    const int n = atv_plan_count(plan);
    for (int i = 0; i < n; i++) {
        atv_channel_t c = {0};
        atv_plan_channel(plan, i, &c);
        if (!strcasecmp(c.name, name)) {
            return i;
        }
    }
    return -1;
}

int atv_plan_find_hz(atv_plan_t plan, uint32_t hz)
{
    const int n = atv_plan_count(plan);
    for (int i = 0; i < n; i++) {
        atv_channel_t c = {0};
        atv_plan_channel(plan, i, &c);
        const int64_t d = (int64_t)c.picture_hz - (int64_t)hz;
        if (d > -1000000 && d < 1000000) {
            return i;
        }
    }
    return -1;
}

atv_std_id_t atv_plan_default_std(atv_plan_t plan)
{
    return plan == ATV_PLAN_OIRT ? ATV_STD_PAL_DK : plan == ATV_PLAN_US ? ATV_STD_NTSC_M : ATV_STD_PAL_BG;
}
