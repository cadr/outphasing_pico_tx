// rtgen_k2_ram.c - rtgen_end_level_k2, the K2 / K2S (20 m) end level after a skipped
// segment (rtgen.c level_after; off the hot path: once per skipped slot and branch).
//
// It must run from SRAM: core 1 calls it every time it skips one of core 0's slots, and
// core 1 must never wait for flash. Its own file, linked after rtgen_m33.S
// (firmware/CMakeLists.txt), so that the hot kernels keep their SRAM addresses (their
// speed is layout-sensitive).
#include "rtgen_cycle20.h"

#if defined(__arm__) && !defined(RTGEN_NO_RAM_FUNC)
#define RTGEN_K2_RAM __attribute__((section(".time_critical.rtgen_k2"), noinline))
#else
#define RTGEN_K2_RAM
#endif

uint32_t RTGEN_K2_RAM rtgen_end_level_k2(uint32_t i, uint32_t s_end, uint32_t alt,
                                         rtgen_mode_t mode) {
    uint32_t c1, c2;
    window_cycles((int32_t)i, mode, &c1, &c2);
    uint32_t rise = alt & (s_end ^ duty_flip(i, mode)) & (c2 & 1u);
    return cycle_sample20(c2, 19u, rise);
}

// Layout only: the voice chain's SRAM code (voice_ram.h) keeps its offset within the
// SRAM bank stripes.
const uint32_t __attribute__((section(".time_critical.layout_pad"))) linc_layout_pad2[5] = { 0 };
