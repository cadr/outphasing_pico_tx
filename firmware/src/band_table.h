// band_table.h - 40 m and 20 m "clock anchors": PLL_SYS settings that put the carrier on
// the generator's grid (pure C).
//
// clk_sys = clk_hstx = 12 MHz * FBDIV / (REFDIV * POSTDIV1 * POSTDIV2) in 140..146 MHz;
// the window rate is clk / 20 on both bands. 40 m: carrier = clk / 20 (one cycle per
// 40-sample window); 20 m: carrier = clk / 10 (two cycles per window, rtgen window
// mode K2). The live NCO adds the residual (<= 15 kHz on 40 m, <= 16.7 kHz on 20 m).
// Data: band_table.c.
#ifndef BAND_TABLE_H
#define BAND_TABLE_H

#include <stdint.h>

#define BAND_XOSC_HZ     12000000u
#define BAND_CLK_PER_FC  20u          // 40 m: fc = clk_hstx / 20 (N = 40 samples, DDR)
#define BAND_CLK_PER_FC_20M 10u       // 20 m: fc = clk_hstx / 10 (2 cycles per window)
#define BAND_CLK_PER_WINDOW 20u       // window rate = clk_hstx / 20 on both bands
#define BAND_MIN_HZ      7000000.0    // 40 m
#define BAND_MAX_HZ      7300000.0
#define BAND20_MIN_HZ    14000000.0   // 20 m
#define BAND20_MAX_HZ    14350000.0

typedef struct {
    uint8_t refdiv, postdiv1, postdiv2;
    uint8_t clk_per_fc;           // BAND_CLK_PER_FC (40 m) or BAND_CLK_PER_FC_20M (20 m)
    uint16_t fbdiv;
    uint16_t pad2;
    uint32_t vco_hz;              // 12 MHz * fbdiv / refdiv (exact)
} band_anchor_t;

extern const band_anchor_t band_anchors[];
extern const uint32_t band_n_anchors;       // both bands, sorted by carrier
extern const uint32_t band_n_anchors_40m;   // the first ones are 40 m, the rest 20 m
extern const uint32_t band_default_index;   // 144 MHz (boot setting, 7.200 MHz)

// Exact clk (double: the value is vco / (p1 p2), not always an integer number of Hz).
static inline double band_clk_hz(const band_anchor_t *a) {
    return (double)a->vco_hz / (double)(a->postdiv1 * a->postdiv2);
}
static inline double band_fc_hz(const band_anchor_t *a) {     // carrier
    return band_clk_hz(a) / (double)a->clk_per_fc;
}
static inline double band_window_hz(const band_anchor_t *a) { // window rate (rtgen_set_band)
    return band_clk_hz(a) / (double)BAND_CLK_PER_WINDOW;
}
static inline uint32_t band_cycles_per_window(const band_anchor_t *a) {  // 1 or 2
    return BAND_CLK_PER_WINDOW / a->clk_per_fc;
}
// Target carrier inside one of the tunable bands (40 m or 20 m)?
static inline int band_hz_ok(double f_hz) {
    return (f_hz >= BAND_MIN_HZ && f_hz <= BAND_MAX_HZ) ||
           (f_hz >= BAND20_MIN_HZ && f_hz <= BAND20_MAX_HZ);
}

// Anchor index for a target carrier f_hz: minimum |f - fc| over both bands, ties to
// the lower anchor. Any f (callers check band_hz_ok).
uint32_t band_select(double f_hz);

#endif
