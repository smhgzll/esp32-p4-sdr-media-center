/*
 * ADS-B / Mode S decoder, see adsb.h.
 *
 * Demodulator model. At 2 MS/s each sample spans one 0.5 us PPM chip. With an
 * arbitrary sub-sample phase a sample j mixes two adjacent chips:
 *     s[j] = Z + A * ((1 - g) * c[j] + g * c[j-1]),   0 <= g < 1
 * (Z = noise floor, A = pulse amplitude). The preamble (chips 0,2,7,9 high)
 * gives A, g and Z. Bit k occupies chips 2k (high for '1') and 2k+1; the
 * previous chip c[2k-1] is known from the previous decision, so the optimum
 * two-sample decision is
 *     (1-g)*s[2k] - (1-2g)*s[2k+1] > g*Z + A*g*(g/2 + (1-g)*c[2k-1])
 * which reduces to the classic s[2k] > s[2k+1] at g = 0 and still works at
 * g = 0.5 where the classic slicer is blind. If that fails CRC, the plain
 * slicer is tried as well.
 */
#include "adsb.h"

#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "dsp_util.h"
#include "msglog.h"

#define AC_MAX ADSB_MAX_AIRCRAFT
#define CHUNK 8192                       /* samples per magnitude block */
#define PRE_SAMPLES 16                   /* 8 us preamble */
#define FRAME_SAMPLES (PRE_SAMPLES + 224) /* preamble + 112 bits */
#define KEEP (FRAME_SAMPLES + 1)         /* history carried between blocks */
#define STALE_MS 60000u
#define CPR_PAIR_MS 10000u
#define POS_REF_MS 60000u                /* own last position usable as local reference */
#define NOISE_SUB 256
#define LUT_SCALE 360.0f                 /* 180.3 * 360 < 65535 */

/* Detection thresholds (relative to mean magnitude of the block). */
#ifndef PAIR_K
#define PAIR_K 3.0f                      /* each pulse (2 samples) > PAIR_K * noise mean */
#endif
#ifndef QUIET_RATIO
#define QUIET_RATIO 2u                   /* quiet samples < weakest pulse / QUIET_RATIO */
#endif
#ifndef PULSE_SPREAD
#define PULSE_SPREAD 3u                  /* strongest pulse < PULSE_SPREAD * weakest */
#endif

#define DF_VALID_MASK ((1u << 0) | (1u << 4) | (1u << 5) | (1u << 11) | (1u << 16) | (1u << 17) | \
                       (1u << 18) | (1u << 20) | (1u << 21))

static const uint32_t crc_tab[256] = {
    0x000000, 0xFFF409, 0x001C1B, 0xFFE812, 0x003836, 0xFFCC3F, 0x00242D, 0xFFD024,
    0x00706C, 0xFF8465, 0x006C77, 0xFF987E, 0x00485A, 0xFFBC53, 0x005441, 0xFFA048,
    0x00E0D8, 0xFF14D1, 0x00FCC3, 0xFF08CA, 0x00D8EE, 0xFF2CE7, 0x00C4F5, 0xFF30FC,
    0x0090B4, 0xFF64BD, 0x008CAF, 0xFF78A6, 0x00A882, 0xFF5C8B, 0x00B499, 0xFF4090,
    0x01C1B0, 0xFE35B9, 0x01DDAB, 0xFE29A2, 0x01F986, 0xFE0D8F, 0x01E59D, 0xFE1194,
    0x01B1DC, 0xFE45D5, 0x01ADC7, 0xFE59CE, 0x0189EA, 0xFE7DE3, 0x0195F1, 0xFE61F8,
    0x012168, 0xFED561, 0x013D73, 0xFEC97A, 0x01195E, 0xFEED57, 0x010545, 0xFEF14C,
    0x015104, 0xFEA50D, 0x014D1F, 0xFEB916, 0x016932, 0xFE9D3B, 0x017529, 0xFE8120,
    0x038360, 0xFC7769, 0x039F7B, 0xFC6B72, 0x03BB56, 0xFC4F5F, 0x03A74D, 0xFC5344,
    0x03F30C, 0xFC0705, 0x03EF17, 0xFC1B1E, 0x03CB3A, 0xFC3F33, 0x03D721, 0xFC2328,
    0x0363B8, 0xFC97B1, 0x037FA3, 0xFC8BAA, 0x035B8E, 0xFCAF87, 0x034795, 0xFCB39C,
    0x0313D4, 0xFCE7DD, 0x030FCF, 0xFCFBC6, 0x032BE2, 0xFCDFEB, 0x0337F9, 0xFCC3F0,
    0x0242D0, 0xFDB6D9, 0x025ECB, 0xFDAAC2, 0x027AE6, 0xFD8EEF, 0x0266FD, 0xFD92F4,
    0x0232BC, 0xFDC6B5, 0x022EA7, 0xFDDAAE, 0x020A8A, 0xFDFE83, 0x021691, 0xFDE298,
    0x02A208, 0xFD5601, 0x02BE13, 0xFD4A1A, 0x029A3E, 0xFD6E37, 0x028625, 0xFD722C,
    0x02D264, 0xFD266D, 0x02CE7F, 0xFD3A76, 0x02EA52, 0xFD1E5B, 0x02F649, 0xFD0240,
    0x0706C0, 0xF8F2C9, 0x071ADB, 0xF8EED2, 0x073EF6, 0xF8CAFF, 0x0722ED, 0xF8D6E4,
    0x0776AC, 0xF882A5, 0x076AB7, 0xF89EBE, 0x074E9A, 0xF8BA93, 0x075281, 0xF8A688,
    0x07E618, 0xF81211, 0x07FA03, 0xF80E0A, 0x07DE2E, 0xF82A27, 0x07C235, 0xF8363C,
    0x079674, 0xF8627D, 0x078A6F, 0xF87E66, 0x07AE42, 0xF85A4B, 0x07B259, 0xF84650,
    0x06C770, 0xF93379, 0x06DB6B, 0xF92F62, 0x06FF46, 0xF90B4F, 0x06E35D, 0xF91754,
    0x06B71C, 0xF94315, 0x06AB07, 0xF95F0E, 0x068F2A, 0xF97B23, 0x069331, 0xF96738,
    0x0627A8, 0xF9D3A1, 0x063BB3, 0xF9CFBA, 0x061F9E, 0xF9EB97, 0x060385, 0xF9F78C,
    0x0657C4, 0xF9A3CD, 0x064BDF, 0xF9BFD6, 0x066FF2, 0xF99BFB, 0x0673E9, 0xF987E0,
    0x0485A0, 0xFB71A9, 0x0499BB, 0xFB6DB2, 0x04BD96, 0xFB499F, 0x04A18D, 0xFB5584,
    0x04F5CC, 0xFB01C5, 0x04E9D7, 0xFB1DDE, 0x04CDFA, 0xFB39F3, 0x04D1E1, 0xFB25E8,
    0x046578, 0xFB9171, 0x047963, 0xFB8D6A, 0x045D4E, 0xFBA947, 0x044155, 0xFBB55C,
    0x041514, 0xFBE11D, 0x04090F, 0xFBFD06, 0x042D22, 0xFBD92B, 0x043139, 0xFBC530,
    0x054410, 0xFAB019, 0x05580B, 0xFAAC02, 0x057C26, 0xFA882F, 0x05603D, 0xFA9434,
    0x05347C, 0xFAC075, 0x052867, 0xFADC6E, 0x050C4A, 0xFAF843, 0x051051, 0xFAE458,
    0x05A4C8, 0xFA50C1, 0x05B8D3, 0xFA4CDA, 0x059CFE, 0xFA68F7, 0x0580E5, 0xFA74EC,
    0x05D4A4, 0xFA20AD, 0x05C8BF, 0xFA3CB6, 0x05EC92, 0xFA189B, 0x05F089, 0xFA0480,
};

typedef struct {
    bool used;
    bool logged_cs, logged_pos;
    adsb_aircraft_t ac;
    uint32_t cpr_lat[2], cpr_lon[2], cpr_t[2];
    bool cpr_ok[2];
    uint32_t pos_t;
    uint32_t alt_t;
} ac_ent_t;

struct adsb {
    uint16_t *lut;          /* 65536 entries, index = I | Q << 8 */
    uint16_t *mag;          /* KEEP + CHUNK */
    int scan_start;
    float noise;            /* smoothed mean magnitude */
    bool noise_init;
    uint32_t err_syn[112];  /* syndrome of a single-bit error at each position */
    uint32_t last_cleanup;

    ac_ent_t ent[AC_MAX];   /* DSP task only */

    portMUX_TYPE mux;       /* guards everything below */
    adsb_aircraft_t pub[AC_MAX];
    bool pub_used[AC_MAX];
    double rx_lat, rx_lon;
    bool rx_valid;
    uint32_t n_pre, n_ok, n_fixed;

    adsb_aircraft_t snap[AC_MAX]; /* getter scratch (UI task only) */
};

/* ------------------------------------------------------------------ CRC */

static uint32_t crc_bytes(const uint8_t *p, int n)
{
    uint32_t crc = 0;
    for (int i = 0; i < n; i++) {
        crc = ((crc << 8) ^ crc_tab[((crc >> 16) ^ p[i]) & 0xFF]) & 0xFFFFFF;
    }
    return crc;
}

uint32_t adsb_crc_syndrome(const uint8_t *msg, int bits)
{
    const int n = bits / 8;
    const uint32_t par = ((uint32_t)msg[n - 3] << 16) | ((uint32_t)msg[n - 2] << 8) | msg[n - 1];
    return crc_bytes(msg, n - 3) ^ par;
}

/* ------------------------------------------------------------ altitude */

bool adsb_decode_ac13(uint32_t ac13, int32_t *alt_ft)
{
    ac13 &= 0x1FFF;
    if (ac13 == 0 || (ac13 & 0x40)) { /* not available / metric */
        return false;
    }
    if (ac13 & 0x10) { /* Q bit: 25 ft steps */
        const int32_t n = (int32_t)(((ac13 & 0x1F80) >> 2) | ((ac13 & 0x20) >> 1) | (ac13 & 0x0F));
        *alt_ft = n * 25 - 1000;
        return true;
    }
    /* Gillham (Mode C) 100 ft code. Rearrange into Mode A bit layout. */
    uint32_t g = 0;
    if (ac13 & 0x1000) g |= 0x0010; /* C1 */
    if (ac13 & 0x0800) g |= 0x1000; /* A1 */
    if (ac13 & 0x0400) g |= 0x0020; /* C2 */
    if (ac13 & 0x0200) g |= 0x2000; /* A2 */
    if (ac13 & 0x0100) g |= 0x0040; /* C4 */
    if (ac13 & 0x0080) g |= 0x4000; /* A4 */
    if (ac13 & 0x0020) g |= 0x0100; /* B1 */
    if (ac13 & 0x0010) g |= 0x0001; /* D1 */
    if (ac13 & 0x0008) g |= 0x0200; /* B2 */
    if (ac13 & 0x0004) g |= 0x0002; /* D2 */
    if (ac13 & 0x0002) g |= 0x0400; /* B4 */
    if (ac13 & 0x0001) g |= 0x0004; /* D4 */
    if ((g & 0x8889) != 0 || (g & 0xF0) == 0) {
        return false;
    }
    uint32_t h = 0, f = 0;
    if (g & 0x0010) h ^= 7; /* C1 */
    if (g & 0x0020) h ^= 3; /* C2 */
    if (g & 0x0040) h ^= 1; /* C4 */
    if ((h & 5) == 5) h ^= 2;
    if (h > 5) {
        return false;
    }
    if (g & 0x0002) f ^= 0xFF;  /* D2 */
    if (g & 0x0004) f ^= 0x7F;  /* D4 */
    if (g & 0x1000) f ^= 0x3F;  /* A1 */
    if (g & 0x2000) f ^= 0x1F;  /* A2 */
    if (g & 0x4000) f ^= 0x0F;  /* A4 */
    if (g & 0x0100) f ^= 0x07;  /* B1 */
    if (g & 0x0200) f ^= 0x03;  /* B2 */
    if (g & 0x0400) f ^= 0x01;  /* B4 */
    if (f & 1) h = 6 - h;
    *alt_ft = ((int32_t)f * 5 + (int32_t)h - 13) * 100;
    return true;
}

/* ----------------------------------------------------------------- CPR */

static double cpr_mod(double a, double b)
{
    double r = fmod(a, b);
    return r < 0 ? r + b : r;
}

static int cpr_nl(double lat)
{
    lat = fabs(lat);
    if (lat < 1e-9) return 59;
    if (lat > 87.0) return 1;
    if (lat == 87.0) return 2;
    const double a = 1.0 - cos(M_PI / 30.0); /* NZ = 15 */
    const double c = cos(M_PI / 180.0 * lat);
    const double x = 1.0 - a / (c * c);
    if (x <= -1.0) return 2;
    return (int)floor(2.0 * M_PI / acos(x));
}

/* Global decode from an even/odd pair; latest selects which one is newest. */
static bool cpr_global(const uint32_t lat_cpr[2], const uint32_t lon_cpr[2], int latest,
                       double *olat, double *olon)
{
    const double l0 = lat_cpr[0] / 131072.0, l1 = lat_cpr[1] / 131072.0;
    const double n0 = lon_cpr[0] / 131072.0, n1 = lon_cpr[1] / 131072.0;
    const double j = floor(59.0 * l0 - 60.0 * l1 + 0.5);
    double r0 = 6.0 * (cpr_mod(j, 60.0) + l0);
    double r1 = (360.0 / 59.0) * (cpr_mod(j, 59.0) + l1);
    if (r0 >= 270.0) r0 -= 360.0;
    if (r1 >= 270.0) r1 -= 360.0;
    if (r0 < -90.0 || r0 > 90.0 || r1 < -90.0 || r1 > 90.0) {
        return false;
    }
    const int nl = cpr_nl(r0);
    if (nl != cpr_nl(r1)) {
        return false; /* pair straddles a longitude-zone boundary */
    }
    const double m = floor(n0 * (nl - 1) - n1 * nl + 0.5);
    double lon;
    if (latest == 0) {
        const int ni = nl > 1 ? nl : 1;
        lon = (360.0 / ni) * (cpr_mod(m, ni) + n0);
        *olat = r0;
    } else {
        const int ni = nl - 1 > 1 ? nl - 1 : 1;
        lon = (360.0 / ni) * (cpr_mod(m, ni) + n1);
        *olat = r1;
    }
    if (lon >= 180.0) lon -= 360.0;
    *olon = lon;
    return true;
}

/* Local decode relative to a reference within ~180 NM. */
static void cpr_local(uint32_t lat_cpr, uint32_t lon_cpr, int odd, double rlat, double rlon,
                      double *olat, double *olon)
{
    const double fl = lat_cpr / 131072.0, fn = lon_cpr / 131072.0;
    const double dlat = 360.0 / (odd ? 59.0 : 60.0);
    const double j = floor(rlat / dlat) + floor(0.5 + cpr_mod(rlat, dlat) / dlat - fl);
    const double lat = dlat * (j + fl);
    int ni = cpr_nl(lat) - odd;
    if (ni < 1) ni = 1;
    const double dlon = 360.0 / ni;
    const double m = floor(rlon / dlon) + floor(0.5 + cpr_mod(rlon, dlon) / dlon - fn);
    double lon = dlon * (m + fn);
    if (lon >= 180.0) lon -= 360.0;
    if (lon < -180.0) lon += 360.0;
    *olat = lat;
    *olon = lon;
}

/* ------------------------------------------------------- aircraft table */

static inline bool older_than(uint32_t now, uint32_t t, uint32_t ms)
{
    return (int32_t)(now - t) > (int32_t)ms;
}

static void publish(adsb_t *a, int idx)
{
    portENTER_CRITICAL(&a->mux);
    a->pub[idx] = a->ent[idx].ac;
    a->pub_used[idx] = a->ent[idx].used;
    portEXIT_CRITICAL(&a->mux);
}

static int find_ac(adsb_t *a, uint32_t icao)
{
    for (int i = 0; i < AC_MAX; i++) {
        if (a->ent[i].used && a->ent[i].ac.icao == icao) {
            return i;
        }
    }
    return -1;
}

static int new_ac(adsb_t *a, uint32_t icao, uint32_t now)
{
    int idx = -1;
    for (int i = 0; i < AC_MAX; i++) {
        if (!a->ent[i].used) {
            idx = i;
            break;
        }
        if (idx < 0 || (int32_t)(a->ent[i].ac.last_seen_ms - a->ent[idx].ac.last_seen_ms) < 0) {
            idx = i; /* oldest so far */
        }
    }
    ac_ent_t *e = &a->ent[idx];
    memset(e, 0, sizeof(*e));
    e->used = true;
    e->ac.icao = icao;
    e->ac.last_seen_ms = now;
    return idx;
}

static void cleanup(adsb_t *a, uint32_t now)
{
    for (int i = 0; i < AC_MAX; i++) {
        if (a->ent[i].used && older_than(now, a->ent[i].ac.last_seen_ms, STALE_MS)) {
            a->ent[i].used = false;
            publish(a, i);
        }
    }
}

static void log_ac(const ac_ent_t *e, const char *tag)
{
    char buf[112];
    int n = snprintf(buf, sizeof(buf), "%06" PRIX32 " %-8s", e->ac.icao,
                     e->ac.callsign[0] ? e->ac.callsign : "-");
    if (e->ac.has_alt && n < (int)sizeof(buf)) {
        if (e->ac.altitude_ft >= 0) {
            n += snprintf(buf + n, sizeof(buf) - n, " FL%03d", (int)((e->ac.altitude_ft + 50) / 100));
        } else {
            n += snprintf(buf + n, sizeof(buf) - n, " %dft", (int)e->ac.altitude_ft);
        }
    }
    if (e->ac.has_vel && n < (int)sizeof(buf)) {
        n += snprintf(buf + n, sizeof(buf) - n, " %.0fkt %.0fdeg", (double)e->ac.speed_kt,
                      (double)e->ac.track_deg);
    }
    if (e->ac.has_pos && n < (int)sizeof(buf)) {
        n += snprintf(buf + n, sizeof(buf) - n, " %.3f%c %.3f%c", fabs(e->ac.lat), e->ac.lat < 0 ? 'S' : 'N',
                      fabs(e->ac.lon), e->ac.lon < 0 ? 'W' : 'E');
    }
    if (n < (int)sizeof(buf)) {
        snprintf(buf + n, sizeof(buf) - n, " %s", tag);
    }
    msglog_add(MSG_ADSB, "%s", buf);
}

/* ----------------------------------------------------------- ME decoding */

static const char ais_charset[65] =
    "#ABCDEFGHIJKLMNOPQRSTUVWXYZ##### ###############0123456789######";

static void decode_ident(ac_ent_t *e, const uint8_t *me)
{
    /* 8 x 6-bit chars in ME bits 9..56 */
    char cs[9];
    uint64_t v = 0;
    for (int i = 1; i < 7; i++) {
        v = (v << 8) | me[i];
    }
    for (int i = 0; i < 8; i++) {
        const char c = ais_charset[(v >> (42 - 6 * i)) & 0x3F];
        if (c == '#') {
            return; /* invalid character: ignore */
        }
        cs[i] = c;
    }
    int len = 8;
    while (len > 0 && cs[len - 1] == ' ') len--;
    cs[len] = 0;
    if (len > 0) {
        memcpy(e->ac.callsign, cs, sizeof(cs));
    }
}

static void decode_airborne_pos(adsb_t *a, ac_ent_t *e, const uint8_t *me, int tc, uint32_t now,
                                bool rx_valid, double rx_lat, double rx_lon)
{
    if (tc >= 9 && tc <= 18) {
        const uint32_t alt12 = ((uint32_t)me[1] << 4) | (me[2] >> 4);
        const uint32_t ac13 = ((alt12 & 0xFC0) << 1) | (alt12 & 0x3F);
        int32_t alt;
        if (adsb_decode_ac13(ac13, &alt)) {
            e->ac.altitude_ft = alt;
            e->ac.has_alt = true;
            e->alt_t = now;
        }
    }
    const int odd = (me[2] >> 2) & 1;
    const uint32_t lat_cpr = ((uint32_t)(me[2] & 3) << 15) | ((uint32_t)me[3] << 7) | (me[4] >> 1);
    const uint32_t lon_cpr = ((uint32_t)(me[4] & 1) << 16) | ((uint32_t)me[5] << 8) | me[6];
    e->cpr_lat[odd] = lat_cpr;
    e->cpr_lon[odd] = lon_cpr;
    e->cpr_t[odd] = now;
    e->cpr_ok[odd] = true;

    double lat = 0, lon = 0;
    bool ok = false;
    if (e->ac.has_pos && !older_than(now, e->pos_t, POS_REF_MS)) {
        cpr_local(lat_cpr, lon_cpr, odd, e->ac.lat, e->ac.lon, &lat, &lon);
        ok = true;
    } else if (e->cpr_ok[!odd] && !older_than(now, e->cpr_t[!odd], CPR_PAIR_MS)) {
        ok = cpr_global(e->cpr_lat, e->cpr_lon, odd, &lat, &lon);
    }
    if (!ok && rx_valid) {
        cpr_local(lat_cpr, lon_cpr, odd, rx_lat, rx_lon, &lat, &lon);
        ok = true;
    }
    (void)a;
    if (ok) {
        e->ac.lat = lat;
        e->ac.lon = lon;
        e->ac.has_pos = true;
        e->pos_t = now;
    }
}

static void decode_velocity(ac_ent_t *e, const uint8_t *me)
{
    const int st = me[0] & 7;
    if (st == 1 || st == 2) {
        const int vew = ((me[1] & 3) << 8) | me[2];
        const int vns = ((me[3] & 0x7F) << 3) | (me[4] >> 5);
        if (vew == 0 || vns == 0) {
            return;
        }
        const int mul = st == 2 ? 4 : 1;
        const float vx = (float)((vew - 1) * mul) * ((me[1] & 4) ? -1.0f : 1.0f);
        const float vy = (float)((vns - 1) * mul) * ((me[3] & 0x80) ? -1.0f : 1.0f);
        e->ac.speed_kt = sqrtf(vx * vx + vy * vy);
        float trk = atan2f(vx, vy) * (180.0f / (float)M_PI);
        if (trk < 0) trk += 360.0f;
        e->ac.track_deg = trk;
    } else if (st == 3 || st == 4) {
        const int as = ((me[3] & 0x7F) << 3) | (me[4] >> 5);
        if (!(me[1] & 4) || as == 0) {
            return; /* no heading or airspeed */
        }
        e->ac.track_deg = (float)(((me[1] & 3) << 8) | me[2]) * (360.0f / 1024.0f);
        e->ac.speed_kt = (float)((as - 1) * (st == 4 ? 4 : 1));
    } else {
        return;
    }
    const int vr = ((me[4] & 7) << 6) | (me[5] >> 2);
    e->ac.vrate_fpm = vr ? (vr - 1) * 64 * ((me[4] & 8) ? -1 : 1) : 0;
    e->ac.has_vel = true;
}

/* ------------------------------------------------------- frame handling */

typedef struct {
    bool rx_valid;
    double rx_lat, rx_lon;
} rx_t;

static bool handle_frame(adsb_t *a, uint8_t *msg, int bits, uint32_t now, const rx_t *rx)
{
    const int df = msg[0] >> 3;
    uint32_t syn = adsb_crc_syndrome(msg, bits);
    bool fixed = false;
    int idx;

    switch (df) {
    case 17:
    case 18:
        if (bits != 112) return false;
        if (syn) {
            if (df != 17) return false;
            int k;
            for (k = 5; k < 112; k++) { /* never touch the DF field */
                if (a->err_syn[k] == syn) break;
            }
            if (k == 112) return false;
            msg[k >> 3] ^= (uint8_t)(0x80 >> (k & 7));
            fixed = true;
        }
        break;
    case 11:
        if (bits != 56 || syn != 0) return false;
        break;
    case 0: case 4: case 5: case 16: case 20: case 21:
        if (bits != ((df >= 16) ? 112 : 56)) return false;
        break;
    default:
        return false;
    }

    uint32_t icao;
    bool created = false;
    if (df == 11 || df == 17 || df == 18) {
        icao = ((uint32_t)msg[1] << 16) | ((uint32_t)msg[2] << 8) | msg[3];
        if (df == 18 && (msg[0] & 7) > 1) {
            /* TIS-B / ADS-R with non-ICAO addressing: count only */
            portENTER_CRITICAL(&a->mux);
            a->n_ok++;
            portEXIT_CRITICAL(&a->mux);
            return true;
        }
        idx = find_ac(a, icao);
        if (idx < 0) {
            idx = new_ac(a, icao, now);
            created = true;
        }
    } else {
        icao = syn; /* address/parity */
        idx = find_ac(a, icao);
        if (idx < 0) return false;
        /* A corrupted reply can alias onto a known address (~64 in 2^24 per
         * failed frame). Reject altitude jumps that no aircraft can make. */
        const ac_ent_t *k = &a->ent[idx];
        int32_t alt;
        if ((df == 0 || df == 4 || df == 16 || df == 20) && k->ac.has_alt && !older_than(now, k->alt_t, 30000) &&
            adsb_decode_ac13(((uint32_t)(msg[2] & 0x1F) << 8) | msg[3], &alt) &&
            labs((long)alt - (long)k->ac.altitude_ft) > 5000) {
            return false;
        }
    }

    ac_ent_t *e = &a->ent[idx];
    e->ac.msgs++;
    e->ac.last_seen_ms = now;

    if (df == 17 || df == 18) {
        const uint8_t *me = msg + 4;
        const int tc = me[0] >> 3;
        if (tc >= 1 && tc <= 4) {
            decode_ident(e, me);
        } else if ((tc >= 9 && tc <= 18) || (tc >= 20 && tc <= 22)) {
            decode_airborne_pos(a, e, me, tc, now, rx->rx_valid, rx->rx_lat, rx->rx_lon);
        } else if (tc == 19) {
            decode_velocity(e, me);
        }
    } else if (df == 0 || df == 4 || df == 16 || df == 20) {
        int32_t alt;
        const uint32_t ac13 = ((uint32_t)(msg[2] & 0x1F) << 8) | msg[3];
        if (adsb_decode_ac13(ac13, &alt)) {
            e->ac.altitude_ft = alt;
            e->ac.has_alt = true;
            e->alt_t = now;
        }
    }

    const bool new_cs = !e->logged_cs && e->ac.callsign[0];
    const bool new_pos = !e->logged_pos && e->ac.has_pos;
    if (created || new_cs || new_pos) {
        e->logged_cs |= new_cs;
        e->logged_pos |= new_pos;
        log_ac(e, created ? "new" : new_pos ? "pos" : "id");
    }
    publish(a, idx);

    portENTER_CRITICAL(&a->mux);
    a->n_ok++;
    if (fixed) a->n_fixed++;
    portEXIT_CRITICAL(&a->mux);
    return true;
}

bool adsb_feed_frame(adsb_t *a, uint8_t *msg, int bits, uint32_t now_ms)
{
    rx_t rx;
    portENTER_CRITICAL(&a->mux);
    rx.rx_valid = a->rx_valid;
    rx.rx_lat = a->rx_lat;
    rx.rx_lon = a->rx_lon;
    portEXIT_CRITICAL(&a->mux);
    return handle_frame(a, msg, bits, now_ms, &rx);
}

/* ------------------------------------------------------------- demod */

/* Slice bits starting at d (first data sample). Returns 56/112, or 0 if the
 * DF is not one we handle. */
static int slice(const uint16_t *d, float wa, float wb, float t0, float t1, uint8_t *msg)
{
    int prev = 0; /* chip before bit 0 (end of preamble) is low */
    int nbits = 112;
    uint32_t acc = 0;
    for (int k = 0; k < nbits; k++) {
        const float m = wa * (float)d[2 * k] - wb * (float)d[2 * k + 1] - (prev ? t1 : t0);
        const uint32_t bit = m > 0.0f;
        acc = (acc << 1) | bit;
        prev = !bit; /* second chip is high for a '0' */
        if ((k & 7) == 7) {
            msg[k >> 3] = (uint8_t)acc;
            acc = 0;
        }
        if (k == 4) {
            const uint32_t df = acc & 0x1F;
            if (!(DF_VALID_MASK & (1u << df))) return 0;
            nbits = df >= 16 ? 112 : 56;
        }
    }
    return nbits;
}

/* Maximum-likelihood sequence detection over the 2-state trellis (state =
 * last chip). Each bit k produces samples
 *     s[2k]   = Z + A*((1-g)*b + g*p)          p = previous chip
 *     s[2k+1] = Z + A*((1-g)*(1-b) + g*b)
 * At g = 0.5 half of the information about a bit sits in the following bit's
 * first sample, which a per-bit slicer cannot use. Returns 56/112 or 0. */
static int viterbi(const uint16_t *d, float amp, float g, float z, uint8_t *msg)
{
    uint8_t dec[112]; /* bit s: predecessor of state s */
    float pm0 = 0.0f, pm1 = 1e30f; /* chip before bit 0 is low */
    const float hi = amp * (1.0f - g), lo = amp * g;
    /* expected s[2k] for (b,p): z + hi*b + lo*p; s[2k+1]: z + hi*(1-b) + lo*b */
    const float e1_b0 = z + hi, e1_b1 = z + lo;
    int nbits = 56;
    int k = 0;
    for (int pass = 0; pass < 2; pass++) {
        for (; k < nbits; k++) {
            const float s0 = (float)d[2 * k], s1 = (float)d[2 * k + 1];
            const float d10 = s1 - e1_b0, d11 = s1 - e1_b1;
            const float c10 = d10 * d10, c11 = d11 * d11;
            /* b = 1 -> new state 0 (second chip low) */
            const float a00 = s0 - (z + hi), a01 = s0 - (z + hi + lo);
            const float m1p0 = pm0 + a00 * a00, m1p1 = pm1 + a01 * a01;
            /* b = 0 -> new state 1 */
            const float b00 = s0 - z, b01 = s0 - (z + lo);
            const float m0p0 = pm0 + b00 * b00, m0p1 = pm1 + b01 * b01;
            uint8_t dk = 0;
            float n0, n1;
            if (m1p1 < m1p0) { n0 = m1p1; dk |= 1; } else { n0 = m1p0; }
            if (m0p1 < m0p0) { n1 = m0p1; dk |= 2; } else { n1 = m0p0; }
            n0 += c11;
            n1 += c10;
            const float mn = n0 < n1 ? n0 : n1;
            pm0 = n0 - mn;
            pm1 = n1 - mn;
            dec[k] = dk;
        }
        /* traceback */
        int st = pm1 < pm0 ? 1 : 0;
        memset(msg, 0, (size_t)nbits / 8);
        for (int j = nbits - 1; j >= 0; j--) {
            if (st == 0) msg[j >> 3] |= (uint8_t)(0x80 >> (j & 7));
            st = (dec[j] >> st) & 1;
        }
        const uint32_t df = msg[0] >> 3;
        if (!(DF_VALID_MASK & (1u << df))) return 0;
        if (df < 16 || pass == 1) break;
        nbits = 112;
    }
    return nbits;
}

/* Returns frame length in bits if a frame was accepted at s, else 0. */
static int try_frame(adsb_t *a, const uint16_t *s, uint32_t now, const rx_t *rx)
{
    const float hi = (float)((uint32_t)s[0] + s[2] + s[7] + s[9]) * 0.25f;
    const float lo = (float)((uint32_t)s[1] + s[3] + s[8] + s[10]) * 0.25f;
    const float z = (float)((uint32_t)s[4] + s[5] + s[6] + s[11] + s[12] + s[13] + s[14]) * (1.0f / 7.0f);
    float h = hi - z, l = lo - z;
    if (h <= 0.0f) return 0;
    if (l < 0.0f) l = 0.0f;
    const float amp = h + l;
    float g = l / amp;
    if (g > 0.95f) g = 0.95f;

    uint8_t msg[14];
    /* the phase estimate from 8 preamble samples is noisy: retry nearby */
    static const float dg[3] = {0.0f, -0.15f, 0.15f};
    int nb;
    for (int t = 0; t < 3; t++) {
        float gt = g + dg[t];
        if (gt < 0.0f || gt > 0.95f) continue;
        nb = viterbi(s + PRE_SAMPLES, amp, gt, z, msg);
        if (nb && handle_frame(a, msg, nb, now, rx)) return nb;
        if (!nb && t == 0) break; /* DF not plausible: give up early */
    }
    /* fall back to the plain slicer (robust to amplitude misestimates) */
    nb = slice(s + PRE_SAMPLES, 1.0f, 1.0f, 0.0f, 0.0f, msg);
    if (nb && handle_frame(a, msg, nb, now, rx)) return nb;
    return 0;
}

static void demod(adsb_t *a, int total, uint32_t now, const rx_t *rx)
{
    const uint16_t *m = a->mag;
    const uint32_t thr = (uint32_t)(a->noise * PAIR_K) + 1;
    const int end = total - FRAME_SAMPLES;
    uint32_t pre = 0;
    int i;
    for (i = a->scan_start; i <= end; i++) {
        const uint16_t *s = m + i;
        const uint32_t p0 = (uint32_t)s[0] + s[1];
        if (p0 < thr) continue;
        const uint32_t p1 = (uint32_t)s[2] + s[3];
        if (p1 < thr) continue;
        const uint32_t p2 = (uint32_t)s[7] + s[8];
        if (p2 < thr) continue;
        const uint32_t p3 = (uint32_t)s[9] + s[10];
        if (p3 < thr) continue;
        uint32_t pmin = p0 < p1 ? p0 : p1;
        uint32_t pmax = p0 < p1 ? p1 : p0;
        pmin = p2 < pmin ? p2 : pmin;
        pmax = p2 > pmax ? p2 : pmax;
        pmin = p3 < pmin ? p3 : pmin;
        pmax = p3 > pmax ? p3 : pmax;
        if (pmax > PULSE_SPREAD * pmin) continue;
        uint32_t q = s[4];
        q = s[5] > q ? s[5] : q;
        q = s[6] > q ? s[6] : q;
        q = s[11] > q ? s[11] : q;
        q = s[12] > q ? s[12] : q;
        q = s[13] > q ? s[13] : q;
        q = s[14] > q ? s[14] : q;
        if (q * QUIET_RATIO > pmin) continue;
        pre++;
        const int nb = try_frame(a, s, now, rx);
        if (nb) {
            i += PRE_SAMPLES + 2 * nb - 1;
        }
    }
    memmove(a->mag, a->mag + (total - KEEP), KEEP * sizeof(uint16_t));
    a->scan_start = i - (total - KEEP);
    if (pre) {
        portENTER_CRITICAL(&a->mux);
        a->n_pre += pre;
        portEXIT_CRITICAL(&a->mux);
    }
}

/* Magnitude via LUT; returns the sum. The _al variant needs iq 2-byte aligned
 * and fetches each I/Q pair with one halfword load (little endian: I | Q << 8). */
static inline uint32_t mag_run(const uint8_t *iq, const uint16_t *lut, uint16_t *m, int n)
{
    uint32_t sum = 0;
    for (int k = 0; k < n; k++) {
        const uint16_t v = lut[iq[2 * k] | ((unsigned)iq[2 * k + 1] << 8)];
        m[k] = v;
        sum += v;
    }
    return sum;
}

static inline uint32_t mag_run_al(const uint8_t *iq, const uint16_t *lut, uint16_t *m, int n)
{
    const uint8_t *p = __builtin_assume_aligned(iq, 2);
    uint32_t sum = 0;
    for (int k = 0; k < n; k++) {
        uint16_t idx;
        memcpy(&idx, p + 2 * k, 2);
        const uint16_t v = lut[idx];
        m[k] = v;
        sum += v;
    }
    return sum;
}

void adsb_process(adsb_t *a, const uint8_t *iq, size_t bytes, uint32_t now_ms)
{
    rx_t rx;
    portENTER_CRITICAL(&a->mux);
    rx.rx_valid = a->rx_valid;
    rx.rx_lat = a->rx_lat;
    rx.rx_lon = a->rx_lon;
    portEXIT_CRITICAL(&a->mux);

    size_t ns = bytes / 2;
    const uint16_t *lut = a->lut;
    while (ns > 0) {
        const int n = ns > CHUNK ? CHUNK : (int)ns;
        uint16_t *m = a->mag + KEEP;
        /* Noise floor = smallest mean over 256-sample sub-blocks (a frame is
         * 240 samples, so busy traffic does not inflate it). */
        const bool al = ((uintptr_t)iq & 1) == 0;
        float best = -1.0f;
        int k = 0;
        for (; k + NOISE_SUB <= n; k += NOISE_SUB) {
            const uint32_t sum = al ? mag_run_al(iq + 2 * k, lut, m + k, NOISE_SUB)
                                    : mag_run(iq + 2 * k, lut, m + k, NOISE_SUB);
            const float mean = (float)sum * (1.0f / NOISE_SUB);
            best = (best < 0.0f || mean < best) ? mean : best;
        }
        if (k < n) {
            const uint32_t sum = al ? mag_run_al(iq + 2 * k, lut, m + k, n - k) : mag_run(iq + 2 * k, lut, m + k, n - k);
            if (best < 0.0f && !a->noise_init) {
                best = (float)sum / (float)(n - k);
            }
        }
        if (best >= 0.0f) {
            const float mean = best;
            if (!a->noise_init) {
                a->noise = mean;
                a->noise_init = true;
            } else {
                /* weight by block length so tiny blocks do not dominate */
                const float w = 0.25f * (float)n / (float)CHUNK;
                a->noise += w * (mean - a->noise);
            }
        }
        demod(a, KEEP + n, now_ms, &rx);
        iq += 2 * n;
        ns -= n;
    }
    if (older_than(now_ms, a->last_cleanup, 1000)) {
        a->last_cleanup = now_ms;
        cleanup(a, now_ms);
    }
}

/* -------------------------------------------------------------- API */

static void reset_state(adsb_t *a)
{
    memset(a->mag, 0, (KEEP + CHUNK) * sizeof(uint16_t));
    a->scan_start = KEEP;
    a->noise = 0;
    a->noise_init = false;
    memset(a->ent, 0, sizeof(a->ent));
    portENTER_CRITICAL(&a->mux);
    memset(a->pub_used, 0, sizeof(a->pub_used));
    a->n_pre = a->n_ok = a->n_fixed = 0;
    portEXIT_CRITICAL(&a->mux);
}

adsb_t *adsb_create(void)
{
    adsb_t *a = dsp_alloc(sizeof(adsb_t));
    if (!a) return NULL;
    a->lut = dsp_alloc(65536 * sizeof(uint16_t));
    a->mag = dsp_alloc((KEEP + CHUNK) * sizeof(uint16_t));
    if (!a->lut || !a->mag) {
        adsb_destroy(a);
        return NULL;
    }
    portMUX_INITIALIZE(&a->mux);
    for (int q = 0; q < 256; q++) {
        for (int i = 0; i < 256; i++) {
            const float fi = (float)i - 127.5f, fq = (float)q - 127.5f;
            a->lut[i | (q << 8)] = (uint16_t)(sqrtf(fi * fi + fq * fq) * LUT_SCALE + 0.5f);
        }
    }
    uint8_t m[14];
    for (int k = 0; k < 112; k++) {
        memset(m, 0, sizeof(m));
        m[k >> 3] = (uint8_t)(0x80 >> (k & 7));
        a->err_syn[k] = adsb_crc_syndrome(m, 112);
    }
    reset_state(a);
    return a;
}

void adsb_destroy(adsb_t *a)
{
    if (!a) return;
    free(a->lut);
    free(a->mag);
    free(a);
}

void adsb_reset(adsb_t *a)
{
    reset_state(a);
}

void adsb_set_receiver(adsb_t *a, double lat, double lon, bool valid)
{
    portENTER_CRITICAL(&a->mux);
    a->rx_lat = lat;
    a->rx_lon = lon;
    a->rx_valid = valid;
    portEXIT_CRITICAL(&a->mux);
}

void adsb_get_stats(adsb_t *a, uint32_t *preambles, uint32_t *frames_ok, uint32_t *frames_fixed)
{
    portENTER_CRITICAL(&a->mux);
    if (preambles) *preambles = a->n_pre;
    if (frames_ok) *frames_ok = a->n_ok;
    if (frames_fixed) *frames_fixed = a->n_fixed;
    portEXIT_CRITICAL(&a->mux);
}

size_t adsb_get_aircraft(adsb_t *a, adsb_aircraft_t *out, size_t max, uint32_t now_ms)
{
    size_t n = 0;
    for (int i = 0; i < AC_MAX; i++) {
        bool used;
        portENTER_CRITICAL(&a->mux);
        used = a->pub_used[i];
        if (used) a->snap[n] = a->pub[i];
        portEXIT_CRITICAL(&a->mux);
        if (used && !older_than(now_ms, a->snap[n].last_seen_ms, STALE_MS)) {
            n++;
        }
    }
    /* insertion sort, most recent first */
    for (size_t i = 1; i < n; i++) {
        adsb_aircraft_t t = a->snap[i];
        size_t j = i;
        while (j > 0 && (int32_t)(t.last_seen_ms - a->snap[j - 1].last_seen_ms) > 0) {
            a->snap[j] = a->snap[j - 1];
            j--;
        }
        a->snap[j] = t;
    }
    if (n > max) n = max;
    if (n) memcpy(out, a->snap, n * sizeof(adsb_aircraft_t));
    return n;
}
