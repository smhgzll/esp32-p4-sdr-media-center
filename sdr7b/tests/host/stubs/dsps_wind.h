#pragma once
#include <math.h>
static inline void dsps_wind_blackman_harris_f32(float *w, int n) {
    for (int i = 0; i < n; i++) { double x = 2 * M_PI * i / (n - 1);
        w[i] = 0.35875 - 0.48829 * cos(x) + 0.14128 * cos(2 * x) - 0.01168 * cos(3 * x); }
}
