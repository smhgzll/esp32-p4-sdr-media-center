/*
 * SSTV on the board: feeds the SSTV decoder from the on-board microphones
 * (ES7210, MIC1 + MIC2 averaged) or from the radio's demodulated audio, and
 * saves finished images to the microSD card (/sdcard/SSTV/Snnnn.BMP) when
 * one is inserted.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "sstv.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum { SSTV_SRC_OFF = 0, SSTV_SRC_MIC, SSTV_SRC_RADIO } sstv_src_t;

typedef struct {
    sstv_src_t source;
    bool ready;               /* decoder allocated */
    bool mic_ok;
    int mic_gain_db;
    bool sd_ok;               /* card mounted */
    int saved;                /* images saved this session */
    char last_file[40];
    sstv_status_t st;
} sstv_rx_info_t;

void sstv_rx_start(void);
void sstv_rx_set_source(sstv_src_t src);
void sstv_rx_set_mic_gain(int db);
void sstv_rx_manual(sstv_mode_t mode);
void sstv_rx_stop_image(void);
void sstv_rx_get_info(sstv_rx_info_t *out);
/** Current image (RGB565, st.width x st.height), NULL before the decoder exists. */
const uint16_t *sstv_rx_image(void);

#ifdef __cplusplus
}
#endif
