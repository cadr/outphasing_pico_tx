// rtgen_cycle20.h - window-pattern helpers shared by rtgen.c and rtgen_k2_ram.c
// (internal to the generator; not part of the rtgen.h API).
#ifndef RTGEN_CYCLE20_H
#define RTGEN_CYCLE20_H

#include <stdint.h>

#include "rtgen.h"

static uint32_t mod40(int32_t v) {
    int32_t m = v % 40;
    return (uint32_t)(m < 0 ? m + 40 : m);
}

// ---- K2 / K2S (two 20-sample carrier cycles per window)

// Sample k (0..19) of the cycle of RF half-sample index c (0..39); rise != 0: an odd c
// gives its extra half sample to the rising edge.
static uint32_t cycle_sample20(uint32_t c, uint32_t k, uint32_t rise) {
    uint32_t m = c >> 1, odd = c & 1u;
    uint32_t f = (m + (rise ? 0u : odd)) % 20u;
    uint32_t r = (m + 10u + (rise ? odd : 0u)) % 20u;
    uint32_t len = (f + 20u - r) % 20u;
    return (k + 20u - r) % 20u < len;
}

// RF indices of the two cycles of window i (K2: both i mod 40; K2S: cycle 2 at i + 1).
static void window_cycles(int32_t i, rtgen_mode_t mode, uint32_t *c1, uint32_t *c2) {
    *c1 = mod40(i);
    *c2 = mode == RTGEN_MODE_K2S ? mod40(i + 1) : *c1;
}

// ALT state flips of window i: its odd cycles (K1, K2: i & 1; K2S: always one).
static inline uint32_t duty_flip(uint32_t i, rtgen_mode_t mode) {
    return mode == RTGEN_MODE_K2S ? 1u : (i & 1u);
}

// End level of a K2 / K2S segment (rtgen_k2_ram.c): sample 19 of cycle 2 of window i,
// drawn in duty state s_end ^ flip.
// const: a pure function of its arguments (as the static original was known to be in
// rtgen.c; without it advance_k2 compiles differently and moves the code after it).
uint32_t rtgen_end_level_k2(uint32_t i, uint32_t s_end, uint32_t alt, rtgen_mode_t mode)
    __attribute__((const));

#endif
