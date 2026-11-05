/*
 * DAB receiver top level. See dab_rx.h.
 */
#include "dab_rx.h"

#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "dsp_util.h"

struct dab_rx {
    dab_ofdm_t *ofdm;
    dab_fic_t *fic;
    dab_msc_t *msc;

    /* DSP-task state */
    int cur_id;            /* applied selection, -1 none */
    bool cur_ok;
    bool cur_known;        /* cur_sc holds the FIG 0/1 parameters used */
    dab_subch_t cur_sc;
    dab_frame_cb_t cur_cb;
    void *cur_ctx;

    portMUX_TYPE mux;      /* guards the fields below */
    bool pend;             /* new selection requested */
    bool pend_reset;
    bool economy;          /* FIC economy mode allowed */
    int pend_id;
    dab_frame_cb_t pend_cb;
    void *pend_ctx;
    dab_msc_stats_t msc_pub;
    int pub_id;
    bool pub_ok;
};

/* symbol mask for the frame after `frame` */
static void update_mask(dab_rx_t *rx, uint32_t frame)
{
    uint8_t need[DAB_SYMS + 1];
    memset(need, 0, sizeof(need));
    dab_fic_symbols_needed(rx->fic, frame + 1u, need);
    dab_msc_symbols_needed(rx->msc, need);
    dab_ofdm_set_symbol_mask(rx->ofdm, need);
}

static bool subch_eq(const dab_subch_t *a, const dab_subch_t *b)
{
    return a->id == b->id && a->start_cu == b->start_cu && a->size_cu == b->size_cu && a->uep == b->uep &&
           a->uep_index == b->uep_index && a->eep_option == b->eep_option && a->level == b->level;
}

/* DSP task, at every frame start: apply requests, follow reconfigurations */
static void frame_start(dab_rx_t *rx, uint32_t frame)
{
    bool reset = false, sel = false;
    int id = rx->cur_id;
    dab_frame_cb_t cb = rx->cur_cb;
    void *ctx = rx->cur_ctx;
    portENTER_CRITICAL(&rx->mux);
    if (rx->pend_reset) {
        reset = true;
        rx->pend_reset = false;
    }
    const bool eco = rx->economy;
    if (rx->pend) {
        sel = true;
        id = rx->pend_id;
        cb = rx->pend_cb;
        ctx = rx->pend_ctx;
        rx->pend = false;
    }
    portEXIT_CRITICAL(&rx->mux);
    if (reset) {
        dab_fic_reset(rx->fic);
        id = -1;
        sel = true;
    }
    dab_subch_t sc;
    const bool known = id >= 0 && dab_fic_get_subch(rx->fic, id, &sc);
    if (sel || (known && (!rx->cur_known || !subch_eq(&sc, &rx->cur_sc)))) {
        rx->cur_id = id;
        rx->cur_cb = cb;
        rx->cur_ctx = ctx;
        rx->cur_ok = known && dab_msc_select(rx->msc, &sc, cb, ctx);
        if (!rx->cur_ok) {
            dab_msc_select(rx->msc, NULL, NULL, NULL);
        }
        rx->cur_known = known;
        if (known) {
            rx->cur_sc = sc;
        }
    }
    /* FIC economy only while a sub-channel is being decoded */
    dab_fic_set_economy(rx->fic, eco && rx->cur_ok);
    update_mask(rx, frame);
    portENTER_CRITICAL(&rx->mux);
    dab_msc_get_stats(rx->msc, &rx->msc_pub);
    rx->pub_id = rx->cur_id;
    rx->pub_ok = rx->cur_ok;
    portEXIT_CRITICAL(&rx->mux);
}

static void sym_cb(void *ctx, int l, const int8_t *soft, uint32_t frame)
{
    dab_rx_t *rx = ctx;
    if (l == 1) {
        frame_start(rx, frame);
        return;
    }
    if (l <= 4) {
        dab_fic_symbol(rx->fic, l, soft, frame);
    } else {
        dab_msc_symbol(rx->msc, l, soft, frame);
    }
}

dab_rx_t *dab_rx_create(void)
{
    dab_rx_t *rx = dsp_alloc(sizeof(*rx));
    if (!rx) {
        return NULL;
    }
    rx->ofdm = dab_ofdm_create(sym_cb, rx);
    rx->fic = dab_fic_create();
    rx->msc = dab_msc_create();
    if (!rx->ofdm || !rx->fic || !rx->msc) {
        dab_rx_destroy(rx);
        return NULL;
    }
    portMUX_INITIALIZE(&rx->mux);
    rx->cur_id = -1;
    rx->pub_id = -1;
    rx->economy = true;
    update_mask(rx, 0);
    return rx;
}

void dab_rx_destroy(dab_rx_t *rx)
{
    if (rx) {
        dab_ofdm_destroy(rx->ofdm);
        dab_fic_destroy(rx->fic);
        dab_msc_destroy(rx->msc);
        free(rx);
    }
}

void dab_rx_reset(dab_rx_t *rx)
{
    portENTER_CRITICAL(&rx->mux);
    rx->pend_reset = true;
    rx->pend = false;
    portEXIT_CRITICAL(&rx->mux);
}

void dab_rx_process(dab_rx_t *rx, const uint8_t *iq, size_t bytes)
{
    bool reset;
    portENTER_CRITICAL(&rx->mux);
    reset = rx->pend_reset;
    portEXIT_CRITICAL(&rx->mux);
    if (reset) {
        dab_ofdm_reset(rx->ofdm);
        frame_start(rx, 0); /* clears the database and the selection */
    }
    dab_ofdm_process(rx->ofdm, iq, bytes);
}

void dab_rx_get_ensemble(dab_rx_t *rx, dab_ensemble_t *out)
{
    dab_fic_get_ensemble(rx->fic, out);
}

void dab_rx_select_subch(dab_rx_t *rx, int subch_id, dab_frame_cb_t cb, void *ctx)
{
    portENTER_CRITICAL(&rx->mux);
    rx->pend = true;
    rx->pend_id = subch_id;
    rx->pend_cb = cb;
    rx->pend_ctx = ctx;
    portEXIT_CRITICAL(&rx->mux);
}

bool dab_rx_select_service(dab_rx_t *rx, uint32_t sid, dab_frame_cb_t cb, void *ctx)
{
    const int id = dab_fic_service_subch(rx->fic, sid);
    if (id < 0) {
        return false;
    }
    dab_rx_select_subch(rx, id, cb, ctx);
    return true;
}

void dab_rx_set_fic_economy(dab_rx_t *rx, bool on)
{
    portENTER_CRITICAL(&rx->mux);
    rx->economy = on;
    portEXIT_CRITICAL(&rx->mux);
}

void dab_rx_get_status(dab_rx_t *rx, dab_rx_status_t *st)
{
    dab_ofdm_get_status(rx->ofdm, &st->ofdm);
    dab_fic_get_stats(rx->fic, &st->fic);
    portENTER_CRITICAL(&rx->mux);
    st->msc = rx->msc_pub;
    st->subch = rx->pub_id;
    st->subch_ok = rx->pub_ok;
    portEXIT_CRITICAL(&rx->mux);
}
