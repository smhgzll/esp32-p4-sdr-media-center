/*
 * DAB MOT object reassembly from X-PAD. See dab_mot.h.
 *
 * MSC data group (EN 300 401 5.3.3):
 *   [0] ext | crc | segment | user access | type(4)   [1] continuity | repetition
 *   [ext: 2 bytes]  [segment: last(1) segno(15)]
 *   [user access: rfa(3) tid_flag(1) len(4), transport id(16), end user address]
 *   data field ... [CRC-CCITT, init 0xFFFF, inverted]
 * MOT segment (data field of type 3/4): rep(3) size(13), segment bytes.
 * MOT header core: BodySize(28) HeaderSize(13) ContentType(6) SubType(9),
 * then extension parameters PLI(2) ParamId(6) [data]; 0x0C = ContentName.
 */
#include "dab_mot.h"

#include <stdlib.h>
#include <string.h>

#include "dsp_util.h"

#define DG_MAX 16384        /* 14-bit data group length */
#define HDR_MAX 4096
#define SEG_MAX 8192        /* 13-bit segment size */
#define MAX_SEGS 1024

typedef struct {
    uint8_t *buf;
    size_t cap;
    uint16_t seg_size;     /* size of every segment but the last, 0 = unknown */
    int last;              /* last segment number, -1 = unknown */
    size_t total;          /* known once last and seg_size are known */
    uint8_t mask[MAX_SEGS / 8];
    uint8_t *stash;        /* last segment received before seg_size was known */
    uint16_t stash_len;
    int stash_no;          /* -1 = empty */
    bool broken;           /* inconsistent segment sizes / too big */
} seg_asm_t;

struct dab_mot {
    dab_mot_cb_t cb;
    void *ctx;

    /* X-PAD -> data group */
    uint8_t dgli[4];
    size_t dgli_len;
    size_t dg_expect;      /* from the last DGLI, 0 = unknown */
    uint8_t *dg;
    size_t dg_len, dg_need;
    bool dg_active;

    /* current object */
    bool obj_active;
    uint16_t tid;
    bool have_done_tid;
    uint16_t done_tid;
    seg_asm_t hdr, body;

    dab_mot_stats_t stats;
};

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

/* ------------------------------------------------------------ segments */

static void asm_reset(seg_asm_t *a)
{
    a->seg_size = 0;
    a->last = -1;
    a->total = 0;
    memset(a->mask, 0, sizeof(a->mask));
    a->stash_no = -1;
    a->stash_len = 0;
    a->broken = false;
}

static void asm_place(seg_asm_t *a, int no, const uint8_t *p, size_t n)
{
    const size_t off = (size_t)no * a->seg_size;
    if (off + n > a->cap) {
        a->broken = true;
        return;
    }
    memcpy(a->buf + off, p, n);
    a->mask[no >> 3] |= (uint8_t)(1u << (no & 7));
}

static void asm_add(seg_asm_t *a, int no, bool last, const uint8_t *p, size_t n)
{
    if (a->broken || no >= MAX_SEGS || n == 0) {
        return;
    }
    if (last) {
        a->last = no;
        if (no == 0) {
            a->seg_size = a->seg_size ? a->seg_size : (uint16_t)n;
            a->total = n;
            asm_place(a, 0, p, n);
            return;
        }
        if (!a->seg_size) {
            memcpy(a->stash, p, n);
            a->stash_len = (uint16_t)n;
            a->stash_no = no;
            return;
        }
        a->total = (size_t)no * a->seg_size + n;
        asm_place(a, no, p, n);
        return;
    }
    if (!a->seg_size) {
        a->seg_size = (uint16_t)n;
        if (a->stash_no >= 0) {
            a->total = (size_t)a->stash_no * a->seg_size + a->stash_len;
            asm_place(a, a->stash_no, a->stash, a->stash_len);
            a->stash_no = -1;
        }
    } else if (n != a->seg_size) {
        a->broken = true;
        return;
    }
    asm_place(a, no, p, n);
}

static bool asm_complete(const seg_asm_t *a)
{
    if (a->broken || a->last < 0 || a->stash_no >= 0 || !a->total) {
        return false;
    }
    for (int i = 0; i <= a->last; i++) {
        if (!(a->mask[i >> 3] & (1u << (i & 7)))) {
            return false;
        }
    }
    return true;
}

/* ------------------------------------------------------------ objects */

static void obj_start(dab_mot_t *m, uint16_t tid)
{
    m->obj_active = true;
    m->tid = tid;
    asm_reset(&m->hdr);
    asm_reset(&m->body);
}

static void try_deliver(dab_mot_t *m)
{
    if (!asm_complete(&m->hdr) || !asm_complete(&m->body) || m->hdr.total < 7) {
        return;
    }
    const uint8_t *h = m->hdr.buf;
    const size_t hlen = m->hdr.total;
    const uint32_t body_size = ((uint32_t)h[0] << 20) | ((uint32_t)h[1] << 12) | ((uint32_t)h[2] << 4) | (h[3] >> 4);
    size_t hdr_size = ((size_t)(h[3] & 0x0F) << 9) | ((size_t)h[4] << 1) | (h[5] >> 7);
    if (hdr_size > hlen) {
        hdr_size = hlen;
    }
    if (body_size != m->body.total) {
        return; /* wait: a repetition may fill what is missing */
    }
    dab_mot_object_t o;
    memset(&o, 0, sizeof(o));
    o.transport_id = m->tid;
    o.content_type = (h[5] >> 1) & 0x3F;
    o.content_subtype = (uint16_t)(((h[5] & 1) << 8) | h[6]);
    size_t p = 7;
    while (p < hdr_size) {
        const int pli = h[p] >> 6, pid = h[p] & 0x3F;
        p++;
        size_t len = 0;
        if (pli == 1) {
            len = 1;
        } else if (pli == 2) {
            len = 4;
        } else if (pli == 3) {
            if (p >= hdr_size) {
                break;
            }
            if (h[p] & 0x80) {
                if (p + 1 >= hdr_size) {
                    break;
                }
                len = ((size_t)(h[p] & 0x7F) << 8) | h[p + 1];
                p += 2;
            } else {
                len = h[p] & 0x7F;
                p++;
            }
        }
        if (p + len > hdr_size) {
            break;
        }
        if (pid == 0x0C && len > 1) { /* ContentName: charset byte + name */
            size_t k = 0;
            for (size_t i = 1; i < len && k < DAB_MOT_NAME_MAX; i++) {
                const uint8_t c = h[p + i];
                o.name[k++] = (c >= 0x20 && c < 0x7F) ? (char)c : '?';
            }
            o.name[k] = 0;
        }
        p += len;
    }
    o.body = m->body.buf;
    o.body_len = m->body.total;
    m->stats.objects++;
    m->have_done_tid = true;
    m->done_tid = m->tid;
    m->obj_active = false;
    if (m->cb) {
        m->cb(m->ctx, &o);
    }
}

static void data_group(dab_mot_t *m, const uint8_t *g, size_t n)
{
    if (n < 3) {
        return;
    }
    const bool ext = g[0] & 0x80, crc = g[0] & 0x40, seg = g[0] & 0x20, ua = g[0] & 0x10;
    const int type = g[0] & 0x0F;
    if (crc) {
        if (n < 4 || crc_ccitt(g, n - 2) != (uint16_t)((g[n - 2] << 8) | g[n - 1])) {
            m->stats.crc_errors++;
            return;
        }
        n -= 2;
    }
    m->stats.data_groups++;
    if ((type != 3 && type != 4) || !seg || !ua) {
        return; /* directory mode, scrambled body, ... not supported */
    }
    size_t p = 2 + (ext ? 2 : 0);
    if (p + 3 > n) {
        return;
    }
    const bool last = g[p] & 0x80;
    const int segno = ((g[p] & 0x7F) << 8) | g[p + 1];
    p += 2;
    const int li = g[p] & 0x0F;
    const bool tidf = g[p] & 0x10;
    p++;
    if (!tidf || li < 2 || p + (size_t)li > n) {
        return;
    }
    const uint16_t tid = (uint16_t)((g[p] << 8) | g[p + 1]);
    p += (size_t)li;
    if (p + 2 > n) {
        return;
    }
    const size_t seg_size = ((size_t)(g[p] & 0x1F) << 8) | g[p + 1];
    p += 2;
    if (seg_size == 0 || p + seg_size > n) {
        return;
    }
    if (m->have_done_tid && tid == m->done_tid) {
        return; /* repetition of what was already delivered */
    }
    if (!m->obj_active || tid != m->tid) {
        obj_start(m, tid);
    }
    asm_add(type == 3 ? &m->hdr : &m->body, segno, last, g + p, seg_size);
    try_deliver(m);
}

/* ------------------------------------------------------------ X-PAD */

void dab_mot_xpad(dab_mot_t *m, int app_type, const uint8_t *p, size_t n)
{
    if (app_type == 1) { /* data group length indicator: rfa(2) len(14) CRC(16) */
        if (n >= 4 && crc_ccitt(p, 2) == (uint16_t)((p[2] << 8) | p[3])) {
            m->dg_expect = ((size_t)(p[0] & 0x3F) << 8) | p[1];
        }
        return;
    }
    if (app_type == 12) {
        m->dg_active = m->dg_expect > 0;
        m->dg_need = m->dg_expect;
        m->dg_expect = 0;
        m->dg_len = 0;
    } else if (app_type != 13 || !m->dg_active) {
        return;
    }
    const size_t room = m->dg_need - m->dg_len;
    const size_t c = n < room ? n : room;
    memcpy(m->dg + m->dg_len, p, c);
    m->dg_len += c;
    if (m->dg_len >= m->dg_need) {
        m->dg_active = false;
        data_group(m, m->dg, m->dg_need);
    }
}

/* ------------------------------------------------------------ API */

dab_mot_t *dab_mot_create(dab_mot_cb_t cb, void *ctx)
{
    dab_mot_t *m = calloc(1, sizeof(*m));
    if (!m) {
        return NULL;
    }
    m->cb = cb;
    m->ctx = ctx;
    m->dg = dsp_alloc(DG_MAX);
    m->hdr.buf = dsp_alloc(HDR_MAX);
    m->hdr.cap = HDR_MAX;
    m->hdr.stash = dsp_alloc(SEG_MAX);
    m->body.buf = dsp_alloc(DAB_MOT_BODY_MAX);
    m->body.cap = DAB_MOT_BODY_MAX;
    m->body.stash = dsp_alloc(SEG_MAX);
    if (!m->dg || !m->hdr.buf || !m->hdr.stash || !m->body.buf || !m->body.stash) {
        dab_mot_destroy(m);
        return NULL;
    }
    dab_mot_reset(m);
    return m;
}

void dab_mot_destroy(dab_mot_t *m)
{
    if (m) {
        free(m->dg);
        free(m->hdr.buf);
        free(m->hdr.stash);
        free(m->body.buf);
        free(m->body.stash);
        free(m);
    }
}

void dab_mot_reset(dab_mot_t *m)
{
    m->dgli_len = 0;
    m->dg_expect = 0;
    m->dg_len = 0;
    m->dg_active = false;
    m->obj_active = false;
    m->have_done_tid = false;
    asm_reset(&m->hdr);
    asm_reset(&m->body);
    memset(&m->stats, 0, sizeof(m->stats));
}

void dab_mot_get_stats(const dab_mot_t *m, dab_mot_stats_t *st)
{
    *st = m->stats;
}
