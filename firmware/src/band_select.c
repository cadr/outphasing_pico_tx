// band_select.c - anchor selection (pure C).
#include "band_table.h"

#include <math.h>

uint32_t band_select(double f_hz) {
    uint32_t best = 0;
    double best_r = INFINITY;
    for (uint32_t i = 0; i < band_n_anchors; ++i) {
        double r = fabs(f_hz - band_fc_hz(&band_anchors[i]));
        // Strictly smaller by more than a micro-hertz: an exact midpoint keeps the
        // lower anchor (the table is sorted by frequency).
        if (r < best_r - 1e-6) {
            best_r = r;
            best = i;
        }
    }
    return best;
}
