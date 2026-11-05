/*
 * DAB Fast Information Channel decoder (Mode I) and ensemble database.
 *
 * Input: the soft bits of OFDM symbols 2..4 (dab_ofdm callback). Per frame the
 * 9216 FIC bits form 4 blocks of 2304 bits -> depuncture (21 x PI16, 3 x PI15,
 * tail) -> Viterbi -> energy-dispersal descrambling -> 3 FIBs (CRC-16).
 * Parsed FIGs: 0/0 (ensemble id, CIF counter), 0/1 (sub-channel organisation,
 * short/UEP and long/EEP form), 0/2 (service organisation, audio components,
 * ASCTy 63 = DAB+), 1/0 (ensemble label), 1/1 (programme service label).
 * Only the current configuration (C/N = 0) of this ensemble (OE = 0) is used.
 *
 * dab_fic_symbol() runs on the DSP task; the getters may be called from any
 * task (short portMUX critical sections).
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DAB_MAX_SERVICES 48
#define DAB_MAX_SUBCH 64
#define DAB_LABEL_LEN 16

typedef struct {
    uint8_t id;          /* SubChId 0..63 */
    uint16_t start_cu;   /* start address in the CIF, CU */
    uint16_t size_cu;
    bool uep;            /* short form: UEP table index */
    uint8_t uep_index;   /* 0..63 (uep) */
    uint8_t eep_option;  /* 0 = EEP-A, 1 = EEP-B (!uep) */
    uint8_t level;       /* protection level: EEP 1..4, UEP 1..5 */
    uint16_t bitrate;    /* kbit/s (0 = unsupported parameters) */
} dab_subch_t;

typedef struct {
    uint32_t sid;
    char label[DAB_LABEL_LEN + 1]; /* ASCII, trailing spaces trimmed, "" if unknown */
    uint8_t ascty;       /* audio service component type: 0 = MPEG-1 L2, 63 = DAB+ */
    bool is_dabplus;
    bool subch_known;    /* FIG 0/1 seen for subch.id */
    dab_subch_t subch;   /* primary audio component's sub-channel */
    uint8_t pty;         /* programme type (FIG 0/17), 0 = none / unknown */
} dab_service_t;

typedef struct {
    bool valid;          /* FIG 0/0 seen */
    uint16_t eid;
    char label[DAB_LABEL_LEN + 1];
    uint16_t cif_count;  /* last CIF counter (0..4999) from FIG 0/0 */
    bool ecc_valid;      /* FIG 0/9 seen */
    uint8_t ecc;         /* extended country code */
    int8_t lto;          /* ensemble local time offset, half hours */
    bool time_valid;     /* FIG 0/10 seen */
    uint32_t mjd;        /* modified Julian date (UTC) */
    uint8_t hour, minute, second; /* UTC; second = 0 for the short form */
    uint32_t time_seq;   /* incremented with every FIG 0/10 */
    int num_services;    /* audio (programme) services with a primary MSC stream audio component */
    dab_service_t services[DAB_MAX_SERVICES];
} dab_ensemble_t;

typedef struct {
    uint32_t fibs;       /* FIBs decoded */
    uint32_t fibs_ok;    /* FIBs with valid CRC */
    uint32_t figs;       /* FIGs parsed */
} dab_fic_stats_t;

typedef struct dab_fic dab_fic_t;

dab_fic_t *dab_fic_create(void);
void dab_fic_destroy(dab_fic_t *f);
/** Clears the database and statistics (new ensemble / retune). */
void dab_fic_reset(dab_fic_t *f);
/** Economy mode: decode only the 3 FIBs of CIF (frame mod 4) per frame,
 *  i.e. 1/4 of the FIC Viterbi load and 1-2 instead of 3 FIC symbols (FIG
 *  repetition rates are high enough; reconfigurations are seen ~4x later).
 *  DSP task. */
void dab_fic_set_economy(dab_fic_t *f, bool on);
/** ORs the FIC symbols needed for `frame` into need[]. */
void dab_fic_symbols_needed(const dab_fic_t *f, uint32_t frame, uint8_t need[]);
/** Feed OFDM symbols; uses l = 2..4 (others ignored). */
void dab_fic_symbol(dab_fic_t *f, int l, const int8_t *soft, uint32_t frame);
/** Snapshot of the ensemble (services sorted by SId). ~2.5 KB. */
void dab_fic_get_ensemble(dab_fic_t *f, dab_ensemble_t *out);
/** Sub-channel parameters by id; false if not (yet) known. */
bool dab_fic_get_subch(dab_fic_t *f, int id, dab_subch_t *out);
/** Sub-channel id of a service's primary audio component, -1 if unknown. */
int dab_fic_service_subch(dab_fic_t *f, uint32_t sid);
void dab_fic_get_stats(dab_fic_t *f, dab_fic_stats_t *st);

/** Programme type name (European table, as RDS), "" for 0 / unknown. */
const char *dab_pty_name(uint8_t pty);
/** Country name from the EId/SId country id nibble and the ECC, NULL if unknown. */
const char *dab_country_name(uint8_t ecc, uint8_t country_id);

/** Optional hook for every CRC-valid FIB (e.g. for other FIG parsers);
 *  called on the DSP task. */
typedef void (*dab_fib_cb_t)(void *ctx, const uint8_t fib[32]);
void dab_fic_set_fib_callback(dab_fic_t *f, dab_fib_cb_t cb, void *ctx);

#ifdef __cplusplus
}
#endif
