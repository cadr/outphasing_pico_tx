// band.h - runtime PLL_SYS retune to a 40 m or 20 m clock anchor (`tune`).
//
// clk_sys = clk_hstx = PLL_SYS (as at boot), moved to one of the anchors in
// band_table.c (140..146 MHz); the carrier grid is clk / 20 and the live NCO adds
// the residual. USB stays on PLL_USB (48 MHz) and the timer/watchdog ticks on
// clk_ref (XOSC), so neither moves. The boot state is untouched until the first
// band_retune(): 144 MHz, 7.200 MHz.
#ifndef BAND_H
#define BAND_H

#include <stdbool.h>
#include <stdint.h>

#include "band_table.h"

void band_init(void);            // bookkeeping only: the boot anchor (no hardware access)

uint32_t band_index(void);       // current anchor (band_anchors[])
double band_now_clk_hz(void);    // exact clk_sys = clk_hstx of the current anchor
double band_now_fc_hz(void);     // carrier grid: clk / 20 (40 m) or clk / 10 (20 m)
double band_now_window_hz(void); // window rate clk / 20 (both bands)

typedef struct {
    bool locked;                 // PLL_SYS locked on the requested anchor
    bool fell_back;              // lock timed out: back on the boot anchor (144 MHz)
    uint32_t lock_us;            // PLL lock wait
    uint32_t total_us;           // whole clock switch (HSTX reset to clocks back)
} band_retune_t;

// Retune PLL_SYS to anchor idx. The caller must have stopped every output first
// (live_stop(): core 1 parked, DMA aborted, HSTX off, pins low). Sequence:
// HSTX into reset and clk_hstx stopped, clk_sys glitchlessly onto PLL_USB (48 MHz),
// PLL_SYS reprogrammed (lock wait with a timeout), clk_sys back onto PLL_SYS, clk_peri
// bookkeeping, clk_hstx = clk_sys, HSTX out of reset, rtgen_set_band(). Returns true if
// the requested anchor is running.
bool band_retune(uint32_t idx, band_retune_t *r);

#endif
