// band.c - runtime PLL_SYS retune (see band.h).
//
// Checked against pico-sdk 2.3.1:
//  * hardware_clocks/clocks.c clock_configure_internal: for clk_sys / clk_ref (the two
//    clocks with a glitchless mux) and an aux source, it first switches the glitchless
//    mux to source 0 (clk_ref, the 12 MHz XOSC), waits for SELECTED, changes AUXSRC,
//    then switches back to the aux input: never a glitch on clk_sys. Other clocks
//    (clk_hstx) have only the glitchy aux mux: it clears ENABLE, waits 3 cycles if the
//    clock was running, changes AUXSRC and re-enables.
//  * set_sys_clock_pll does the same PLL_USB detour as below, but always with
//    PLL_SYS_REFDIV and it moves clk_peri to PLL_USB; half the anchors need REFDIV 2,
//    so the PLL is programmed here (pll_sys_program mirrors hardware_pll/pll.c
//    pll_init step by step, plus a lock timeout instead of an endless wait).
//  * runtime_init_clocks: clk_peri and clk_hstx have aux source CLK_SYS, clk_usb /
//    clk_adc PLL_USB, clk_ref XOSC; the ticks (TIMER0/1, watchdog, SysTick refs) run
//    from clk_ref. So moving PLL_SYS moves clk_sys, clk_peri and clk_hstx only.
#include "band.h"

#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "hardware/pll.h"
#include "hardware/resets.h"
#include "hardware/structs/pll.h"

#include "rtgen.h"

#define PLL_LOCK_TIMEOUT_US 10000u      // datasheet: lock in well under 1 ms (unmeasured here)

static uint32_t s_index;

void band_init(void) { s_index = band_default_index; }

uint32_t band_index(void) { return s_index; }
double band_now_clk_hz(void) { return band_clk_hz(&band_anchors[s_index]); }
double band_now_fc_hz(void) { return band_fc_hz(&band_anchors[s_index]); }
double band_now_window_hz(void) { return band_window_hz(&band_anchors[s_index]); }

// pico-sdk pll_init (hardware_pll/pll.c), with REFDIV/FBDIV given directly and a lock
// timeout. PLL_SYS must not be feeding anything (clk_sys is on PLL_USB, clk_hstx stopped).
static bool pll_sys_program(const band_anchor_t *a, uint32_t *lock_us) {
    pll_hw_t *pll = pll_sys_hw;
    const uint32_t pdiv = ((uint32_t)a->postdiv1 << PLL_PRIM_POSTDIV1_LSB) |
                          ((uint32_t)a->postdiv2 << PLL_PRIM_POSTDIV2_LSB);
    *lock_us = 0;
    if ((pll->cs & PLL_CS_LOCK_BITS) && a->refdiv == (pll->cs & PLL_CS_REFDIV_BITS) &&
        a->fbdiv == (pll->fbdiv_int & PLL_FBDIV_INT_BITS) &&
        pdiv == (pll->prim & (PLL_PRIM_POSTDIV1_BITS | PLL_PRIM_POSTDIV2_BITS)))
        return true;                                  // already running this setting
    reset_unreset_block_num_wait_blocking(PLL_RESET_NUM(pll));   // powered down by the reset
    pll->cs = a->refdiv;                              // VCO dividers before the VCO starts
    pll->fbdiv_int = a->fbdiv;
    hw_clear_bits(&pll->pwr, PLL_PWR_PD_BITS | PLL_PWR_VCOPD_BITS);
    uint32_t t0 = time_us_32();                       // TIMER0 ticks from clk_ref: unaffected
    while (!(pll->cs & PLL_CS_LOCK_BITS)) {
        if (time_us_32() - t0 > PLL_LOCK_TIMEOUT_US) {
            *lock_us = time_us_32() - t0;
            return false;
        }
        tight_loop_contents();
    }
    *lock_us = time_us_32() - t0;
    pll->prim = pdiv;
    hw_clear_bits(&pll->pwr, PLL_PWR_POSTDIVPD_BITS);
    return true;
}

bool band_retune(uint32_t idx, band_retune_t *r) {
    if (idx >= band_n_anchors) idx = band_default_index;
    r->locked = r->fell_back = false;
    r->lock_us = 0;
    const uint32_t t0 = time_us_32();

    // HSTX: held in reset and its clock stopped while the source changes (the aux mux
    // can glitch, datasheet 8.1.3.2; main.c clocks_setup does the same at boot).
    reset_block_mask(RESETS_RESET_HSTX_BITS);
    clock_stop(clk_hstx);

    // clk_sys onto PLL_USB (48 MHz, free-running): glitchless, via clk_ref (see top).
    // clk_peri (aux CLK_SYS) follows clk_sys; nothing on it is in use (no UART/SPI/I2C).
    clock_configure_undivided(clk_sys, CLOCKS_CLK_SYS_CTRL_SRC_VALUE_CLKSRC_CLK_SYS_AUX,
                              CLOCKS_CLK_SYS_CTRL_AUXSRC_VALUE_CLKSRC_PLL_USB, USB_CLK_HZ);
    clock_set_reported_hz(clk_peri, USB_CLK_HZ);

    const band_anchor_t *a = &band_anchors[idx];
    r->locked = pll_sys_program(a, &r->lock_us);
    if (!r->locked) {                                 // never seen; keep a known-good clock
        idx = band_default_index;
        a = &band_anchors[idx];
        uint32_t us2;
        r->fell_back = pll_sys_program(a, &us2);
        r->lock_us += us2;
        if (!r->fell_back) {
            // Stay on PLL_USB (clk_sys 48 MHz: USB and commands still work, live
            // generation cannot keep up and its guard stops it). HSTX is clocked and
            // out of reset again so its registers stay accessible.
            clock_configure_undivided(clk_hstx, 0, CLOCKS_CLK_HSTX_CTRL_AUXSRC_VALUE_CLK_SYS,
                                      USB_CLK_HZ);
            unreset_block_mask_wait_blocking(RESETS_RESET_HSTX_BITS);
            s_index = band_default_index;
            rtgen_set_band(band_window_hz(a), band_cycles_per_window(a));
            r->total_us = time_us_32() - t0;
            return false;
        }
    }

    const uint32_t clk = (uint32_t)(band_clk_hz(a) + 0.5);   // SDK bookkeeping (integer Hz)
    clock_configure_undivided(clk_sys, CLOCKS_CLK_SYS_CTRL_SRC_VALUE_CLKSRC_CLK_SYS_AUX,
                              CLOCKS_CLK_SYS_CTRL_AUXSRC_VALUE_CLKSRC_PLL_SYS, clk);
    clock_set_reported_hz(clk_peri, clk);
    clock_configure_undivided(clk_hstx, 0, CLOCKS_CLK_HSTX_CTRL_AUXSRC_VALUE_CLK_SYS, clk);
    unreset_block_mask_wait_blocking(RESETS_RESET_HSTX_BITS);

    s_index = idx;
    rtgen_set_band(band_window_hz(a), band_cycles_per_window(a));
    r->total_us = time_us_32() - t0;
    return r->locked;
}
