#pragma once
/* Naive host stand-ins: DFT in place (already in natural order) */
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "esp_err.h"
static inline esp_err_t dsps_fft2r_init_fc32(float *t, int n) { (void)t; (void)n; return ESP_OK; }
static inline void dsps_fft2r_fc32(float *d, int n) {
    float *o = malloc(sizeof(float) * 2 * n);
    for (int k = 0; k < n; k++) { double re = 0, im = 0;
        for (int i = 0; i < n; i++) { double a = -2 * M_PI * k * i / n;
            re += d[2*i] * cos(a) - d[2*i+1] * sin(a); im += d[2*i] * sin(a) + d[2*i+1] * cos(a); }
        o[2*k] = re; o[2*k+1] = im; }
    memcpy(d, o, sizeof(float) * 2 * n); free(o);
}
static inline void dsps_bit_rev_fc32(float *d, int n) { (void)d; (void)n; }
