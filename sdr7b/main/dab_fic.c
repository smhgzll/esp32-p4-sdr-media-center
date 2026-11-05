/*
 * DAB FIC decoder and ensemble database. See dab_fic.h.
 */
#include "dab_fic.h"

#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "dsp_util.h"
#include "dab_ofdm.h"
#include "dab_viterbi.h"

#define FIC_BITS (3 * DAB_SYM_BITS) /* 9216 per frame */
#define FIC_BLOCK 2304              /* coded bits per CIF */
#define FIC_INFO 768                /* 3 FIBs */

typedef struct {
    bool used;
    bool has_audio;
    uint8_t ascty;
    uint8_t subch;
    uint8_t pty;
    uint32_t sid;
    char label[DAB_LABEL_LEN + 1];
} svc_ent_t;

struct dab_fic {
    dab_viterbi_t *vit;
    int8_t *soft;   /* FIC_BITS */
    int8_t *mother; /* 4 * (FIC_INFO + 6) */
    uint8_t bytes[FIC_INFO / 8];
    dab_punct_t punct;
    uint32_t frame;
    uint8_t have;   /* bit l set when symbol l of `frame` was stored */
    bool economy;   /* decode one CIF's FIBs per frame */
    dab_fib_cb_t fib_cb;
    void *fib_ctx;

    portMUX_TYPE mux; /* guards everything below */
    bool valid;
    uint16_t eid;
    uint16_t cif;
    bool ecc_valid;
    uint8_t ecc;
    int8_t lto;
    bool time_valid;
    uint32_t mjd;
    uint8_t hour, minute, second;
    uint32_t time_seq;
    char label[DAB_LABEL_LEN + 1];
    bool sub_valid[DAB_MAX_SUBCH];
    dab_subch_t sub[DAB_MAX_SUBCH];
    svc_ent_t svc[DAB_MAX_SERVICES];
    dab_fic_stats_t stats;
};

static void copy_label(char *dst, const uint8_t *src)
{
    int n = DAB_LABEL_LEN;
    for (int i = 0; i < DAB_LABEL_LEN; i++) {
        const uint8_t c = src[i];
        dst[i] = (c >= 0x20 && c <= 0x7E) ? (char)c : '?';
    }
    while (n > 0 && dst[n - 1] == ' ') {
        n--;
    }
    dst[n] = 0;
}

/* caller holds mux */
static svc_ent_t *svc_get(dab_fic_t *f, uint32_t sid, bool create)
{
    svc_ent_t *free_e = NULL;
    for (int i = 0; i < DAB_MAX_SERVICES; i++) {
        if (f->svc[i].used && f->svc[i].sid == sid) {
            return &f->svc[i];
        }
        if (!f->svc[i].used && !free_e) {
            free_e = &f->svc[i];
        }
    }
    if (create && free_e) {
        memset(free_e, 0, sizeof(*free_e));
        free_e->used = true;
        free_e->sid = sid;
        return free_e;
    }
    return NULL;
}

static void fig0_1(dab_fic_t *f, const uint8_t *d, int len)
{
    int p = 0;
    while (p + 3 <= len) {
        dab_subch_t sc;
        memset(&sc, 0, sizeof(sc));
        sc.id = d[p] >> 2;
        sc.start_cu = (uint16_t)(((d[p] & 3) << 8) | d[p + 1]);
        dab_punct_t pu;
        if (!(d[p + 2] & 0x80)) { /* short form: UEP */
            int size = 0, level = 0;
            sc.uep = true;
            sc.uep_index = d[p + 2] & 0x3F;
            sc.bitrate = (uint16_t)dab_punct_uep(&pu, sc.uep_index, &size, &level);
            sc.size_cu = (uint16_t)size;
            sc.level = (uint8_t)level;
            p += 3;
        } else {
            if (p + 4 > len) {
                break;
            }
            sc.eep_option = (d[p + 2] >> 4) & 7;
            sc.level = (uint8_t)(((d[p + 2] >> 2) & 3) + 1);
            sc.size_cu = (uint16_t)(((d[p + 2] & 3) << 8) | d[p + 3]);
            sc.bitrate = (uint16_t)dab_punct_eep(&pu, sc.eep_option, sc.level, sc.size_cu);
            p += 4;
        }
        f->sub[sc.id] = sc;
        f->sub_valid[sc.id] = true;
    }
}

static void fig0_2(dab_fic_t *f, const uint8_t *d, int len, bool pd)
{
    int p = 0;
    while (p < len) {
        uint32_t sid;
        if (pd) {
            if (p + 5 > len) {
                return;
            }
            sid = ((uint32_t)d[p] << 24) | ((uint32_t)d[p + 1] << 16) | ((uint32_t)d[p + 2] << 8) | d[p + 3];
            p += 4;
        } else {
            if (p + 3 > len) {
                return;
            }
            sid = ((uint32_t)d[p] << 8) | d[p + 1];
            p += 2;
        }
        const int nsc = d[p++] & 0x0F;
        for (int i = 0; i < nsc && p + 2 <= len; i++, p += 2) {
            const int tmid = d[p] >> 6;
            const bool primary = (d[p + 1] >> 1) & 1;
            if (pd || tmid != 0 || !primary) {
                continue; /* programme services, primary MSC stream audio only */
            }
            svc_ent_t *s = svc_get(f, sid, true);
            if (s) {
                s->has_audio = true;
                s->ascty = d[p] & 0x3F;
                s->subch = d[p + 1] >> 2;
            }
        }
    }
}

/* FIG 0/9: ensemble LTO + ECC */
static void fig0_9(dab_fic_t *f, const uint8_t *d, int len)
{
    if (len < 2) {
        return;
    }
    const int lto = d[0] & 0x1F;
    f->lto = (int8_t)((d[0] & 0x20) ? -lto : lto);
    f->ecc = d[1];
    f->ecc_valid = true;
}

/* FIG 0/10: date and time (UTC) */
static void fig0_10(dab_fic_t *f, const uint8_t *d, int len)
{
    if (len < 4) {
        return;
    }
    f->mjd = ((uint32_t)(d[0] & 0x7F) << 10) | ((uint32_t)d[1] << 2) | (d[2] >> 6);
    const bool utc_long = d[2] & 0x08;
    f->hour = (uint8_t)(((d[2] & 7) << 2) | (d[3] >> 6));
    f->minute = d[3] & 0x3F;
    f->second = (utc_long && len >= 6) ? (uint8_t)(d[4] >> 2) : 0;
    if (f->hour < 24 && f->minute < 60 && f->second < 60) {
        f->time_valid = true;
        f->time_seq++;
    }
}

/* FIG 0/17: programme type (V1 layout with optional language / CC bytes;
 * in V2 those flags are rfu = 0) */
static void fig0_17(dab_fic_t *f, const uint8_t *d, int len)
{
    int p = 0;
    while (p + 4 <= len) {
        const uint32_t sid = ((uint32_t)d[p] << 8) | d[p + 1];
        const bool lflag = d[p + 2] & 0x20, ccflag = d[p + 2] & 0x10;
        p += 3 + (lflag ? 1 : 0);
        if (p >= len) {
            return;
        }
        const uint8_t pty = d[p] & 0x1F;
        p += 1 + (ccflag ? 1 : 0);
        svc_ent_t *s = svc_get(f, sid, true);
        if (s) {
            s->pty = pty;
        }
    }
}

static void parse_fib(dab_fic_t *f, const uint8_t *fib)
{
    int i = 0;
    portENTER_CRITICAL(&f->mux);
    while (i < 30) {
        const uint8_t h = fib[i];
        if (h == 0xFF) {
            break;
        }
        const int type = h >> 5, len = h & 0x1F;
        if (len < 1 || i + 1 + len > 30) {
            break;
        }
        const uint8_t *d = fib + i + 1;
        f->stats.figs++;
        if (type == 0) {
            const bool cn = d[0] & 0x80, oe = d[0] & 0x40, pd = d[0] & 0x20;
            const int ext = d[0] & 0x1F;
            if (!cn && !oe) {
                if (ext == 0 && len >= 5) {
                    f->eid = (uint16_t)((d[1] << 8) | d[2]);
                    f->cif = (uint16_t)((d[3] & 0x1F) * 250 + d[4]);
                    f->valid = true;
                } else if (ext == 1) {
                    fig0_1(f, d + 1, len - 1);
                } else if (ext == 2) {
                    fig0_2(f, d + 1, len - 1, pd);
                }
            }
            if (!oe) {
                if (ext == 9) {
                    fig0_9(f, d + 1, len - 1);
                } else if (ext == 10) {
                    fig0_10(f, d + 1, len - 1);
                } else if (ext == 17 && !pd) {
                    fig0_17(f, d + 1, len - 1);
                }
            }
        } else if (type == 1 && len >= 19) {
            const bool oe = d[0] & 0x08;
            const int ext = d[0] & 7;
            if (!oe && ext == 0) {
                copy_label(f->label, d + 3);
            } else if (!oe && ext == 1) {
                svc_ent_t *s = svc_get(f, ((uint32_t)d[1] << 8) | d[2], true);
                if (s) {
                    copy_label(s->label, d + 3);
                }
            }
        }
        i += 1 + len;
    }
    portEXIT_CRITICAL(&f->mux);
}

static void decode_block(dab_fic_t *f, const int8_t *soft)
{
    dab_depuncture(&f->punct, soft, f->mother);
    dab_viterbi_decode(f->vit, f->mother, FIC_INFO, f->bytes);
    dab_prbs_xor(f->bytes, sizeof(f->bytes));
    for (int k = 0; k < 3; k++) {
        const uint8_t *fib = f->bytes + 32 * k;
        const bool ok = dab_fib_crc_ok(fib);
        portENTER_CRITICAL(&f->mux);
        f->stats.fibs++;
        f->stats.fibs_ok += ok;
        portEXIT_CRITICAL(&f->mux);
        if (ok) {
            parse_fib(f, fib);
            if (f->fib_cb) {
                f->fib_cb(f->fib_ctx, fib);
            }
        }
    }
}

/* FIC block b (CIF b of the frame) occupies bits [2304b, 2304b+2304) of
 * symbols 2..4: b0 = sym 2, b1 = 2-3, b2 = 3-4, b3 = 4 */
static int blk_first_sym(int b) { return 2 + (FIC_BLOCK * b) / DAB_SYM_BITS; }
static int blk_last_sym(int b) { return 2 + (FIC_BLOCK * b + FIC_BLOCK - 1) / DAB_SYM_BITS; }

void dab_fic_symbols_needed(const dab_fic_t *f, uint32_t frame, uint8_t need[])
{
    if (!f->economy) {
        need[2] = need[3] = need[4] = 1;
        return;
    }
    const int b = (int)(frame & 3u);
    for (int l = blk_first_sym(b); l <= blk_last_sym(b); l++) {
        need[l] = 1;
    }
}

void dab_fic_set_economy(dab_fic_t *f, bool on)
{
    f->economy = on;
}

void dab_fic_symbol(dab_fic_t *f, int l, const int8_t *soft, uint32_t frame)
{
    if (l < 2 || l > 4 || !soft) {
        return;
    }
    if (frame != f->frame) {
        f->frame = frame;
        f->have = 0;
    }
    memcpy(f->soft + (l - 2) * DAB_SYM_BITS, soft, DAB_SYM_BITS);
    f->have |= (uint8_t)(1u << l);
    for (int b = 0; b < FIC_BITS / FIC_BLOCK; b++) {
        if (blk_last_sym(b) != l) {
            continue;
        }
        bool ok = true;
        for (int k = blk_first_sym(b); k <= l; k++) {
            ok = ok && (f->have & (1u << k));
        }
        if (ok && (!f->economy || b == (int)(frame & 3u))) {
            decode_block(f, f->soft + b * FIC_BLOCK);
        }
    }
}

dab_fic_t *dab_fic_create(void)
{
    dab_fic_t *f = dsp_alloc(sizeof(*f));
    if (!f) {
        return NULL;
    }
    f->vit = dab_viterbi_create(FIC_INFO);
    f->soft = dsp_alloc(FIC_BITS);
    f->mother = dsp_alloc(4 * (FIC_INFO + 6));
    if (!f->vit || !f->soft || !f->mother) {
        dab_fic_destroy(f);
        return NULL;
    }
    dab_punct_fic(&f->punct);
    portMUX_INITIALIZE(&f->mux);
    return f;
}

void dab_fic_destroy(dab_fic_t *f)
{
    if (f) {
        dab_viterbi_destroy(f->vit);
        free(f->soft);
        free(f->mother);
        free(f);
    }
}

void dab_fic_reset(dab_fic_t *f)
{
    portENTER_CRITICAL(&f->mux);
    f->valid = false;
    f->eid = 0;
    f->cif = 0;
    f->ecc_valid = false;
    f->time_valid = false;
    f->label[0] = 0;
    memset(f->sub_valid, 0, sizeof(f->sub_valid));
    memset(f->svc, 0, sizeof(f->svc));
    memset(&f->stats, 0, sizeof(f->stats));
    portEXIT_CRITICAL(&f->mux);
    f->have = 0;
}

void dab_fic_set_fib_callback(dab_fic_t *f, dab_fib_cb_t cb, void *ctx)
{
    f->fib_cb = cb;
    f->fib_ctx = ctx;
}

void dab_fic_get_ensemble(dab_fic_t *f, dab_ensemble_t *out)
{
    memset(out, 0, sizeof(*out));
    portENTER_CRITICAL(&f->mux);
    out->valid = f->valid;
    out->eid = f->eid;
    out->cif_count = f->cif;
    out->ecc_valid = f->ecc_valid;
    out->ecc = f->ecc;
    out->lto = f->lto;
    out->time_valid = f->time_valid;
    out->mjd = f->mjd;
    out->hour = f->hour;
    out->minute = f->minute;
    out->second = f->second;
    out->time_seq = f->time_seq;
    memcpy(out->label, f->label, sizeof(out->label));
    for (int i = 0; i < DAB_MAX_SERVICES; i++) {
        const svc_ent_t *s = &f->svc[i];
        if (!s->used || !s->has_audio) {
            continue;
        }
        dab_service_t *o = &out->services[out->num_services++];
        o->sid = s->sid;
        memcpy(o->label, s->label, sizeof(o->label));
        o->ascty = s->ascty;
        o->pty = s->pty;
        o->is_dabplus = s->ascty == 63;
        o->subch_known = f->sub_valid[s->subch];
        o->subch = f->sub[s->subch];
        o->subch.id = s->subch;
    }
    portEXIT_CRITICAL(&f->mux);
    /* insertion sort by SId (outside the critical section) */
    for (int i = 1; i < out->num_services; i++) {
        for (int j = i; j > 0 && out->services[j - 1].sid > out->services[j].sid; j--) {
            const dab_service_t t = out->services[j];
            out->services[j] = out->services[j - 1];
            out->services[j - 1] = t;
        }
    }
}

bool dab_fic_get_subch(dab_fic_t *f, int id, dab_subch_t *out)
{
    if (id < 0 || id >= DAB_MAX_SUBCH) {
        return false;
    }
    portENTER_CRITICAL(&f->mux);
    const bool ok = f->sub_valid[id];
    *out = f->sub[id];
    portEXIT_CRITICAL(&f->mux);
    return ok;
}

int dab_fic_service_subch(dab_fic_t *f, uint32_t sid)
{
    int id = -1;
    portENTER_CRITICAL(&f->mux);
    const svc_ent_t *s = svc_get(f, sid, false);
    if (s && s->has_audio) {
        id = s->subch;
    }
    portEXIT_CRITICAL(&f->mux);
    return id;
}

void dab_fic_get_stats(dab_fic_t *f, dab_fic_stats_t *st)
{
    portENTER_CRITICAL(&f->mux);
    *st = f->stats;
    portEXIT_CRITICAL(&f->mux);
}

const char *dab_pty_name(uint8_t pty)
{
    static const char *const names[32] = {
        "", "News", "Current Affairs", "Information", "Sport", "Education", "Drama", "Culture",
        "Science", "Varied", "Pop Music", "Rock Music", "Easy Listening", "Light Classical",
        "Classical", "Other Music", "Weather", "Finance", "Children's", "Social Affairs",
        "Religion", "Phone-In", "Travel", "Leisure", "Jazz", "Country Music", "National Music",
        "Oldies", "Folk Music", "Documentary", "", "",
    };
    return names[pty & 31];
}

const char *dab_country_name(uint8_t ecc, uint8_t cid)
{
    static const struct { uint8_t ecc, cid; const char *name; } k[] = {
        {0xE3, 0x3, "Turkey"},   {0xE0, 0xD, "Germany"},  {0xE0, 0x5, "Italy"},
        {0xE0, 0x6, "Belgium"},  {0xE0, 0x7, "Russia"},   {0xE0, 0xA, "Austria"},
        {0xE0, 0xB, "Hungary"},  {0xE1, 0x1, "Greece"},   {0xE1, 0x2, "Cyprus"},
        {0xE1, 0x4, "Switzerland"}, {0xE1, 0x6, "Finland"}, {0xE1, 0x7, "Luxembourg"},
        {0xE1, 0x8, "Bulgaria"}, {0xE1, 0x9, "Denmark"},  {0xE1, 0xC, "United Kingdom"},
        {0xE1, 0xE, "Romania"},  {0xE1, 0xF, "France"},   {0xE2, 0x2, "Czechia"},
        {0xE2, 0x3, "Poland"},   {0xE2, 0x5, "Slovakia"}, {0xE2, 0xD, "Serbia"},
        {0xE2, 0xE, "Spain"},    {0xE2, 0xF, "Norway"},   {0xE3, 0x2, "Ireland"},
        {0xE3, 0x8, "Netherlands"}, {0xE3, 0xC, "Croatia"}, {0xE3, 0xE, "Sweden"},
        {0xE4, 0x6, "Ukraine"},  {0xE4, 0x8, "Portugal"}, {0xE4, 0x9, "Slovenia"},
    };
    for (size_t i = 0; i < sizeof(k) / sizeof(k[0]); i++) {
        if (k[i].ecc == ecc && k[i].cid == (cid & 0xF)) {
            return k[i].name;
        }
    }
    return NULL;
}
