/*
 * DAB MOT (ETSI EN 301 234) object reassembly from X-PAD data groups, as
 * used by the DAB+ SlideShow (ETSI TS 101 499, header mode).
 *
 * Input: X-PAD subfields of application type 1 (data group length
 * indicator), 12 (MOT, start of data group) and 13 (MOT, continuation), in
 * order. Data groups of type 3 (MOT header) and 4 (MOT body, unscrambled)
 * are assembled per transport id; when header and all body segments of an
 * object are present the callback gets the complete body.
 *
 * Runs in the caller's task (the DSP task); no allocation after create().
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DAB_MOT_BODY_MAX (96 * 1024)  /* TS 101 499 limits slides to 50 KB */
#define DAB_MOT_NAME_MAX 48

typedef struct {
    uint16_t transport_id;
    uint8_t content_type;     /* 2 = image */
    uint16_t content_subtype; /* image: 1 = JPEG, 3 = PNG */
    char name[DAB_MOT_NAME_MAX + 1];
    const uint8_t *body;
    size_t body_len;
} dab_mot_object_t;

typedef void (*dab_mot_cb_t)(void *ctx, const dab_mot_object_t *obj);

typedef struct {
    uint32_t data_groups;     /* MOT data groups with a valid CRC */
    uint32_t crc_errors;
    uint32_t objects;         /* complete objects delivered */
} dab_mot_stats_t;

typedef struct dab_mot dab_mot_t;

dab_mot_t *dab_mot_create(dab_mot_cb_t cb, void *ctx);
void dab_mot_destroy(dab_mot_t *m);
void dab_mot_reset(dab_mot_t *m);
/** One X-PAD subfield. app_type: 1, 12 or 13 (others ignored). */
void dab_mot_xpad(dab_mot_t *m, int app_type, const uint8_t *p, size_t n);
void dab_mot_get_stats(const dab_mot_t *m, dab_mot_stats_t *st);

#ifdef __cplusplus
}
#endif
