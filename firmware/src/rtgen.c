// rtgen.c - see rtgen.h. Pure C (no Pico SDK).
#include "rtgen.h"
#include "rtgen_cycle20.h"   // mod40, cycle_sample20, window_cycles, duty_flip

#include <math.h>
#include <stddef.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// The kernel runs from SRAM on the Pico (the SDK linker scripts copy
// .time_critical.* to RAM): no XIP cache misses in the inner loop.
#if defined(__arm__) && !defined(RTGEN_NO_RAM_FUNC)
#define RTGEN_FAST __attribute__((section(".time_critical.rtgen"), noinline))
// Constant data read on the render path: also copied to SRAM (no XIP access there).
#define RTGEN_RAM_CONST __attribute__((section(".time_critical.rtgen_data")))
#else
#define RTGEN_FAST
#define RTGEN_RAM_CONST
#endif

// ---------------------------------------------------------------------------
// Window patterns (half-sample index i: falling edge (i+1)/2, rising edge i/2+20,
// positions mod 40; the pattern is high on the cyclic interval [rising, falling)).
// "rise" (ALT duty state 1, odd i only): falling edge i/2, rising edge i/2 + 21.

// Level of sample k (0..39) of the cyclic window pattern of half-sample index i;
// rise != 0: an odd i gives its extra half sample to the rising edge.
static uint32_t pattern_sample_c(int32_t i, uint32_t k, uint32_t rise) {
    int32_t m = i >> 1;                  // floor division (arithmetic shift)
    int32_t odd = i & 1;                 // also for i < 0 (two's complement)
    uint32_t f = mod40(m + (rise ? 0 : odd));
    uint32_t r = mod40(m + 20 + (rise ? odd : 0));
    uint32_t len = (f + 40u - r) % 40u;  // high run length
    return (k + 40u - r) % 40u < len;
}

static uint32_t pattern_sample(int32_t i, uint32_t k) { return pattern_sample_c(i, k, 0); }

// Bit k (0..39) of the 64-bit result = sample k of the window.
static uint64_t base_pattern(int32_t i, uint32_t rise) {
    uint64_t p = 0;
    for (uint32_t k = 0; k < 40u; ++k)
        if (pattern_sample_c(i, k, rise)) p |= 1ull << k;
    return p;
}

// Boundary fix: if the window starts at the other level than the previous one
// ended with (prev) and its first edge comes within 4 samples, hold prev there.
static uint64_t fix_start(uint64_t p, uint32_t prev) {
    uint32_t s0 = (uint32_t)(p & 1u);
    if (s0 == prev) return p;
    uint32_t first = 1;
    while (first < 40u && ((p >> first) & 1u) == s0) ++first;
    if (first < 4u) {
        uint64_t mask = (1ull << first) - 1u;
        p = prev ? (p | mask) : (p & ~mask);
    }
    return p;
}

static uint32_t end_level(int32_t i, uint32_t rise) { return pattern_sample_c(i, 39u, rise); }

// ---- K2 / K2S (cycle_sample20, window_cycles: rtgen_cycle20.h)

static uint64_t base_pattern_mode(int32_t i, uint32_t rise, rtgen_mode_t mode) {
    if (mode == RTGEN_MODE_K1) return base_pattern(i, rise);
    uint32_t c1, c2;
    window_cycles(i, mode, &c1, &c2);
    uint64_t p = 0;
    for (uint32_t k = 0; k < 20u; ++k) {
        if (cycle_sample20(c1, k, rise)) p |= 1ull << k;
        if (cycle_sample20(c2, k, rise)) p |= 1ull << (k + 20u);
    }
    return p;
}

static uint32_t end_level_mode(int32_t i, uint32_t rise, rtgen_mode_t mode) {
    if (mode == RTGEN_MODE_K1) return end_level(i, rise);
    return (uint32_t)(base_pattern_mode(i, rise, mode) >> 39) & 1u;
}

const char *rtgen_mode_name(rtgen_mode_t m) {
    return m == RTGEN_MODE_K2S ? "k2s" : m == RTGEN_MODE_K2 ? "k2" : "k1";
}

void rtgen_build_table(rtgen_entry_t *tab, rtgen_duty_t duty) {
    rtgen_build_table_mode(tab, duty, RTGEN_MODE_K1);
}

void rtgen_build_table_mode(rtgen_entry_t *tab, rtgen_duty_t duty, rtgen_mode_t mode) {
    const uint32_t alt = duty == RTGEN_DUTY_ALT;
    memset(tab, 0, RTGEN_TABLE_ROWS * sizeof *tab);
    for (int32_t i = 0; i <= 80; ++i) {
        for (int32_t d = -2; d <= 2; ++d) {
            int32_t ip = i + d;
            uint32_t idx = (uint32_t)(ip + 4 * i + (int32_t)RTGEN_IDX_OFFSET);
            for (uint32_t s = 0; s < 2u; ++s) {
                // Duty state of each window (ALT: an odd window flips it) and the
                // edge that takes an odd window's extra half sample (rise = state 1).
                // (K2S: every window has one odd cycle, so it always flips the state.)
                uint32_t oi = duty_flip((uint32_t)i, mode), oip = duty_flip((uint32_t)ip, mode);
                uint32_t rise1 = alt & s & oi, smid = alt & (s ^ oi);
                uint32_t rise2 = smid & oip, s_out = alt & (smid ^ oip);
                uint32_t lend = end_level_mode(ip, rise2, mode) + RTGEN_S_ROWS * s_out;
                for (uint32_t l = 0; l < 2u; ++l) {
                    uint64_t p1 = fix_start(base_pattern_mode(i, rise1, mode), l);
                    uint64_t p2 = fix_start(base_pattern_mode(ip, rise2, mode),
                                            end_level_mode(i, rise1, mode));
                    // 80 samples: p1 = 0..39, p2 = 40..79 -> halfwords h0..h4
                    uint64_t lo = p1 | (p2 << 40);                 // samples 0..63
                    uint32_t h4 = (uint32_t)(p2 >> 24) & 0xFFFFu;  // samples 64..79
                    rtgen_entry_t *e = &tab[2u * idx + l + RTGEN_S_ROWS * s];
                    e->w[0] = (uint32_t)lo;                        // h0 | h1 << 16
                    e->w[1] = (uint32_t)(lo >> 32);                // h2 | h3 << 16
                    e->w[2] = h4 | (16u * lend) << 16;             // next row byte offset << 16
                    e->w[3] = 0;
                }
            }
        }
    }
}

void rtgen_link_table(rtgen_entry_t *tab) {
    const uint32_t base = (uint32_t)(uintptr_t)tab + 64u;
    for (uint32_t r = 0; r < RTGEN_TABLE_ROWS; ++r) tab[r].w[3] = base + (tab[r].w[2] >> 16);
}

// ---------------------------------------------------------------------------
// Segment parameters and closed form

// Large-offset wrap blocks of a segment:
// W_b = |floor((u0 + 4 d b) / 2^32)|, u0 = 2 tk mod 2^32. A falling phase (d < 0) is
// the mirror image: u0 -> 2^32 - 1 - u0 counts the same crossings upward. One
// multiply decides W_31 (0, 1 or 2); a division finds the first block of each wrap
// (the second from the overshoot r1 = u0 + m b1 - 2^32 of the first).
// K2 (k2 = 1): wraps of frac(4 tau), u0 = 4 tk, m = 8 |d| per block, step |d| >> 2.
static inline void segment_wrap(uint32_t tk, int32_t d, rtgen_wrap_t *w, uint32_t k2) {
    uint32_t ad = d < 0 ? 0u - (uint32_t)d : (uint32_t)d;
    uint32_t u0 = d < 0 ? ~(tk << (1u + k2)) : tk << (1u + k2);
    uint32_t m = (4u << k2) * ad;                         // < 2^28 (|d| <= the clamp)
    w->step = ad >> (1u + k2);
    uint32_t w31 = (uint32_t)(((uint64_t)u0 + (uint64_t)m * 31u) >> 32);
    if (w31 == 0u) {
        w->runs = RTGEN_NO_WRAP;
        return;
    }
    uint32_t b1 = (0xFFFFFFFFu - u0) / m + 1u;            // ceil((2^32 - u0) / m) <= 31
    if (w31 == 1u) {
        w->runs = b1 | (RTGEN_NO_WRAP - b1) << 8;
        return;
    }
    uint32_t r1 = u0 + m * b1;                            // overshoot past 2^32: in [0, m)
    uint32_t b2 = b1 + (0xFFFFFFFFu - r1) / m + 1u;       // next crossing (<= 31: W_31 = 2)
    w->runs = b1 | (b2 - b1) << 8 | (RTGEN_NO_WRAP - b2) << 16;
}

// K2 / K2S (mode != K1): theta -> RF tau with 7 LSBs cleared, the step from the RF
// difference (>> 7), the start halved into window turns (the 2^31 ambiguity of the
// halving moves i by 40, one RF cycle: invisible);
// A = tau_k + dtau * frac(4 tau_k) / 4 + 3 dtau / 8.
static inline rtgen_seg_t segment_params(uint32_t theta_k, uint32_t theta_k1, uint32_t k,
                                         int32_t nco, rtgen_wrap_t *w, rtgen_mode_t mode) {
    uint32_t tk, tk1;
    int32_t d, clamp = RTGEN_D_CLAMP;
    const uint32_t k2 = mode != RTGEN_MODE_K1;
    if (!k2) {
        tk = rtgen_theta_to_tau(theta_k);
        tk1 = rtgen_theta_to_tau(theta_k1);
        d = (int32_t)(tk1 - tk) >> RTGEN_SEG_SHIFT;       // exact: low bits cleared
    } else {
        tk = (0x40000000u - theta_k) & RTGEN_TAU_MASK_K2;
        tk1 = (0x40000000u - theta_k1) & RTGEN_TAU_MASK_K2;
        d = (int32_t)(tk1 - tk) >> (RTGEN_SEG_SHIFT + 1u);
        tk >>= 1;
        clamp = RTGEN_D_CLAMP_K2;
    }
    // Carrier offset: tau = 1/4 - theta - 64 k nco at the boundary, slope d - nco.
    if (nco) {
        tk -= (k << RTGEN_SEG_SHIFT) * (uint32_t)nco;
        d -= nco;
        // Keep |80 B| < 2^32 (block table range; K2: <= 2 wraps). Not needed without an offset.
        if (d > clamp) d = clamp;
        if (d < -clamp) d = -clamp;
    }
    rtgen_seg_t s;
    if (!k2) {
        // A = tau_k + dtau * frac(2 tau_k) / 2 + dtau / 4;  B = dtau + dtau^2  (turns)
        int64_t corr = ((int64_t)(uint32_t)(tk << 1) * d) >> 33;
        s.a = tk + (uint32_t)(int32_t)corr + (uint32_t)(d >> 2);
    } else {
        int64_t corr = ((int64_t)(uint32_t)(tk << 2) * d) >> 34;
        s.a = tk + (uint32_t)(int32_t)corr + (uint32_t)((3 * d) >> 3);
    }
    s.b = d + (int32_t)(((int64_t)d * d) >> 32);
    if (w) segment_wrap(tk, d, w, k2);                    // large-offset mode
    return s;
}

// sum over the windows of W_j (2 per block and wrap), from the runs.
static inline uint32_t wrap_window_sum(const rtgen_wrap_t *w) {
    return 2u * (((w->runs >> 8) & 0xFFu) + 2u * (w->runs >> 16));
}

rtgen_seg_t RTGEN_FAST rtgen_segment(uint32_t theta_k, uint32_t theta_k1) {
    return segment_params(theta_k, theta_k1, 0, 0, NULL, RTGEN_MODE_K1);
}

rtgen_seg_t rtgen_segment_nco(uint32_t theta_k, uint32_t theta_k1, uint32_t k, int32_t nco) {
    return segment_params(theta_k, theta_k1, k, nco, NULL, RTGEN_MODE_K1);
}

rtgen_seg_t rtgen_segment_wrap(uint32_t theta_k, uint32_t theta_k1, uint32_t k, int32_t nco,
                               rtgen_wrap_t *w) {
    return segment_params(theta_k, theta_k1, k, nco, w, RTGEN_MODE_K1);
}

// Window rate for the Hz conversions (see rtgen.h). At the default every result is
// bit-identical to the constant-rate code (fc / 64 = 112500.0 exactly, the clamp
// 80000.0 * 1.0 exactly).
static double s_fc_hz = RTGEN_FC_HZ;
static double s_seg_rate_hz = RTGEN_FC_HZ / RTGEN_SEG_WINDOWS;
static uint32_t s_cycles = 1u;            // carrier cycles per window (K2: 2)

void rtgen_set_band(double window_hz, uint32_t cycles_per_window) {
    s_fc_hz = window_hz;
    s_seg_rate_hz = window_hz / RTGEN_SEG_WINDOWS;
    s_cycles = cycles_per_window == 2u ? 2u : 1u;
}

void rtgen_set_fc(double fc_hz) { rtgen_set_band(fc_hz, 1u); }

double rtgen_fc_hz(void) { return s_fc_hz; }
uint32_t rtgen_cycles_per_window(void) { return s_cycles; }
double rtgen_carrier_hz(void) { return s_fc_hz * (double)s_cycles; }

double rtgen_nco_max_hz(void) { return RTGEN_NCO_MAX_HZ * (s_fc_hz / RTGEN_FC_HZ); }

int32_t rtgen_nco_step_at(double df_hz, double fc_hz) {
    return (int32_t)floor(df_hz / fc_hz * 4294967296.0 + 0.5);
}

int32_t rtgen_nco_step(double df_hz) {
    double mx = rtgen_nco_max_hz();
    if (df_hz > mx) df_hz = mx;
    if (df_hz < -mx) df_hz = -mx;
    return rtgen_nco_step_at(df_hz, s_fc_hz * (double)s_cycles);   // K2: window turns
}

// Half-sample index of a window: i = X2 + carry(e_before + phi), returns e after.
static int32_t window_index(uint32_t tau, uint32_t e_before, uint32_t *e_after) {
    uint64_t p = (uint64_t)tau * 80u;
    uint32_t x2 = (uint32_t)(p >> 32), phi = (uint32_t)p;
    uint64_t s = (uint64_t)e_before + phi;
    if (e_after) *e_after = (uint32_t)s;
    return (int32_t)(x2 + (uint32_t)(s >> 32));
}

// End level (sample 39) of window index i in 0..80, without divisions:
// equals pattern_sample(i, 39) (high run [i/2 + 20, (i+1)/2) mod 40).
static inline uint32_t end_level_fast(uint32_t i) { return i <= 39u || i >= 79u; }

// Level state L + RTGEN_S_ROWS s after a segment from the closed form: s_end = duty
// state after it (always 0 for LEGACY). An odd last window flipped the state, so it
// was drawn in state s_end ^ 1: in state 1 (s_end == 0) it ends high only for
// i <= 37 (high run [i/2 + 21, i/2) mod 40).
// K2 / K2S: sample 19 of cycle 2, drawn in duty state s_end ^ flip (off the hot path:
// once per skip): rtgen_end_level_k2, out of line (the K1 path's code stays as before)
// and in SRAM (rtgen_k2_ram.c: core 1 calls it).

static inline uint32_t level_after(rtgen_seg_t s, uint32_t e_end, uint32_t s_end, uint32_t alt,
                                   rtgen_mode_t mode) {
    uint32_t tau = s.a + (uint32_t)s.b * (RTGEN_SEG_WINDOWS - 1u);
    uint32_t phi = (uint32_t)((uint64_t)tau * 80u);
    uint32_t i = (uint32_t)window_index(tau, e_end - phi, NULL);
    uint32_t lv;
    if (mode != RTGEN_MODE_K1) lv = rtgen_end_level_k2(i, s_end, alt, mode);
    else lv = (alt & i & (s_end ^ 1u) & 1u) ? (uint32_t)(i <= 37u) : end_level_fast(i);
    return lv + RTGEN_S_ROWS * s_end;
}

uint32_t RTGEN_FAST rtgen_level_after(rtgen_seg_t s, uint32_t e_end) {
    return level_after(s, e_end, 0u, 0u, RTGEN_MODE_K1);
}

// Closed-form skip over segments whose window phases sum to t (mod 2^32, the sum of
// their rtgen_tau_sum): e += 80 t, and the ALT duty state *s flips with the parity
// of the odd windows, which is bit 32 of the same sum in 64 bits (one UMLAL: the parity of sum i is bit 32 of e + 80 t
// for any representative of t mod 2^29, so the per-segment sums can be added first).
static inline uint32_t skip_e(uint32_t e, uint32_t t, uint32_t *s, uint32_t alt) {
    uint64_t v = (uint64_t)e + (uint64_t)t * 80u;
    *s ^= (uint32_t)(v >> 32) & alt;
    return (uint32_t)v;
}

// Duty state of a level state l (0xFF, "not known yet", is state 0).
static inline uint32_t duty_state(uint32_t l) { return l != 0xFFu && l >= RTGEN_S_ROWS; }

uint32_t RTGEN_FAST rtgen_first_level(uint32_t a, uint32_t e) {
    return pattern_sample(window_index(a, e, NULL), 0u);
}

static inline uint32_t first_level_mode(uint32_t a, uint32_t e, rtgen_mode_t mode) {
    if (mode == RTGEN_MODE_K1) return rtgen_first_level(a, e);
    return cycle_sample20(mod40(window_index(a, e, NULL)), 0u, 0u);   // state 0: falling edge
}

// ---------------------------------------------------------------------------
// Kernel: one branch, one segment (32 blocks). Per block ~13 ALU ops, 3 loads,
// 5 halfword stores.

void RTGEN_FAST rtgen_branch_segment(const rtgen_entry_t *tab, uint16_t *out, rtgen_seg_t s,
                                     uint32_t *e_io, uint32_t *l_io) {
    uint32_t tau = s.a;
    const uint32_t step2 = 2u * (uint32_t)s.b;
    const int64_t b80 = (int64_t)s.b * 80;
    const uint32_t b80lo = (uint32_t)b80, b80hi = (uint32_t)(b80 >> 32);
    uint32_t e = *e_io;
    uint32_t lbytes = *l_io << 4;              // row byte offset of the level: 0 or 16
    // Row 2 (idx + 2) + L at byte offset ((idx + 2) << 5) + (L << 4). idx + 2 >= 0, so
    // the unsigned offset never wraps (rtgen_m33.S uses tab + 64 as its base instead).
    const uint8_t *base = (const uint8_t *)tab;
    uint16_t *const end = out + 2u * RTGEN_SEG_WORDS;
    do {
        uint64_t p = (uint64_t)tau * 80u;                  // umull
        uint32_t x2 = (uint32_t)(p >> 32), phi = (uint32_t)p;
        uint64_t s1 = (uint64_t)e + phi;                   // adds
        uint32_t i = x2 + (uint32_t)(s1 >> 32);            // adc
        uint64_t q = (uint64_t)phi + b80lo;                // adds   (window 2: tau + B)
        x2 = x2 + b80hi + (uint32_t)(q >> 32);             // adc
        uint64_t s2 = (s1 & 0xFFFFFFFFu) + (uint32_t)q;    // adds
        uint32_t ip = x2 + (uint32_t)(s2 >> 32);           // adc
        e = (uint32_t)s2;
        const uint32_t *w = (const uint32_t *)(const void *)(base + ((ip + 4u * i + RTGEN_IDX_OFFSET) << 5) + lbytes);
        uint32_t w0 = w[0], w1 = w[1], w2 = w[2];          // ldm
        out[0] = (uint16_t)w0;
        out[2] = (uint16_t)(w0 >> 16);
        out[4] = (uint16_t)w1;
        out[6] = (uint16_t)(w1 >> 16);
        out[8] = (uint16_t)w2;
        lbytes = w2 >> 16;
        out += 10;
        tau += step2;
    } while (out != end);
    *e_io = e;
    *l_io = lbytes >> 4;
}

// rtgen_branch_segment with the large-offset wrap steps: run r (w->runs byte r)
// starts with tau -= r * step. Precondition (segment_wrap guarantees it): the
// nonzero bytes come first and sum to RTGEN_SEG_BLOCKS. A zero byte ends the
// segment here and in rtgen_branch_runs_m33 alike (no runaway on bad input).
void RTGEN_FAST rtgen_branch_runs(const rtgen_entry_t *tab, uint16_t *out, rtgen_seg_t s,
                                  uint32_t *e_io, uint32_t *l_io, const rtgen_wrap_t *w) {
    uint32_t tau = s.a;
    const uint32_t step2 = 2u * (uint32_t)s.b;
    const int64_t b80 = (int64_t)s.b * 80;
    const uint32_t b80lo = (uint32_t)b80, b80hi = (uint32_t)(b80 >> 32);
    uint32_t e = *e_io;
    uint32_t lbytes = *l_io << 4;
    const uint8_t *base = (const uint8_t *)tab;
    for (uint32_t runs = w->runs; runs & 0xFFu; runs >>= 8) {
        for (uint32_t n = runs & 0xFFu; n; --n) {
            uint64_t p = (uint64_t)tau * 80u;
            uint32_t x2 = (uint32_t)(p >> 32), phi = (uint32_t)p;
            uint64_t s1 = (uint64_t)e + phi;
            uint32_t i = x2 + (uint32_t)(s1 >> 32);
            uint64_t q = (uint64_t)phi + b80lo;
            x2 = x2 + b80hi + (uint32_t)(q >> 32);
            uint64_t s2 = (s1 & 0xFFFFFFFFu) + (uint32_t)q;
            uint32_t ip = x2 + (uint32_t)(s2 >> 32);
            e = (uint32_t)s2;
            const uint32_t *wp = (const uint32_t *)(const void *)(base + ((ip + 4u * i + RTGEN_IDX_OFFSET) << 5) + lbytes);
            uint32_t w0 = wp[0], w1 = wp[1], w2 = wp[2];
            out[0] = (uint16_t)w0;
            out[2] = (uint16_t)(w0 >> 16);
            out[4] = (uint16_t)w1;
            out[6] = (uint16_t)(w1 >> 16);
            out[8] = (uint16_t)w2;
            lbytes = w2 >> 16;
            out += 10;
            tau += step2;
        }
        tau -= w->step;
    }
    *e_io = e;
    *l_io = lbytes >> 4;
}

// Both branches (rtgen_pair_m33 is the M33 version): the block of rtgen_branch_runs
// for each, alternately.
typedef struct {
    uint32_t tau, step2, b80lo, b80hi, e, lbytes;
} pair_branch_t;

static inline void pair_branch_init(pair_branch_t *b, rtgen_seg_t s, uint32_t e, uint32_t l) {
    const int64_t b80 = (int64_t)s.b * 80;
    b->tau = s.a;
    b->step2 = 2u * (uint32_t)s.b;
    b->b80lo = (uint32_t)b80;
    b->b80hi = (uint32_t)(b80 >> 32);
    b->e = e;
    b->lbytes = l << 4;
}

static inline void pair_block(const uint8_t *base, pair_branch_t *b, uint16_t *out) {
    uint64_t p = (uint64_t)b->tau * 80u;
    uint32_t x2 = (uint32_t)(p >> 32), phi = (uint32_t)p;
    uint64_t s1 = (uint64_t)b->e + phi;
    uint32_t i = x2 + (uint32_t)(s1 >> 32);
    uint64_t q = (uint64_t)phi + b->b80lo;
    x2 = x2 + b->b80hi + (uint32_t)(q >> 32);
    uint64_t s2 = (s1 & 0xFFFFFFFFu) + (uint32_t)q;
    uint32_t ip = x2 + (uint32_t)(s2 >> 32);
    b->e = (uint32_t)s2;
    const uint32_t *wp = (const uint32_t *)(const void *)(base + ((ip + 4u * i + RTGEN_IDX_OFFSET) << 5) + b->lbytes);
    uint32_t w0 = wp[0], w1 = wp[1], w2 = wp[2];
    out[0] = (uint16_t)w0;
    out[2] = (uint16_t)(w0 >> 16);
    out[4] = (uint16_t)w1;
    out[6] = (uint16_t)(w1 >> 16);
    out[8] = (uint16_t)w2;
    b->lbytes = w2 >> 16;
    b->tau += b->step2;
}

const rtgen_run_t RTGEN_RAM_CONST rtgen_runs_whole[2] = { { RTGEN_SEG_BLOCKS, 0u, 0u }, { 0u, 0u, 0u } };

void rtgen_pair(const rtgen_entry_t *tab, uint32_t *out, rtgen_pair_t *p) {   // C reference
    pair_branch_t a, b;
    pair_branch_init(&a, (rtgen_seg_t){ p->a_a, p->b_a }, p->e_a, p->l_a);
    pair_branch_init(&b, (rtgen_seg_t){ p->a_b, p->b_b }, p->e_b, p->l_b);
    const uint8_t *base = (const uint8_t *)tab;
    uint16_t *h = (uint16_t *)(void *)out;
    for (const rtgen_run_t *r = p->runs; r->n; ++r) {
        a.tau -= r->sub_a;
        b.tau -= r->sub_b;
        for (uint32_t n = r->n; n; --n) {
            pair_block(base, &a, h);
            pair_block(base, &b, h + 1);
            h += 10;
        }
    }
    p->e_a = a.e;
    p->e_b = b.e;
    p->l_a = a.lbytes >> 4;
    p->l_b = b.lbytes >> 4;
}

bool RTGEN_FAST rtgen_merge_runs(rtgen_run_t r[RTGEN_PAIR_MAX_RUNS], const rtgen_wrap_t *wa,
                                 const rtgen_wrap_t *wb) {
    uint32_t ra = wa->runs, rb = wb->runs;
    uint32_t na = ra & 0xFFu, nb = rb & 0xFFu, sa = 0, sb = 0, left = RTGEN_SEG_BLOCKS;
    const rtgen_run_t *end = r + RTGEN_PAIR_MAX_RUNS - 1u;
    while (left) {
        uint32_t n = na < nb ? na : nb;
        if (n == 0u || n > left || r == end) return false;
        r->n = n;
        r->sub_a = sa;
        r->sub_b = sb;
        ++r;
        left -= n;
        na -= n;
        nb -= n;
        sa = sb = 0;
        if (na == 0u) {
            ra >>= 8;
            na = ra & 0xFFu;
            sa = wa->step;
        }
        if (nb == 0u) {
            rb >>= 8;
            nb = rb & 0xFFu;
            sb = wb->step;
        }
    }
    r->n = 0;
    return na == 0u && nb == 0u;
}

// ---------------------------------------------------------------------------
// Sources

static uint32_t round_u32(double turns_times_2_32) {
    double v = floor(turns_times_2_32 + 0.5);
    double w = fmod(v, 4294967296.0);
    if (w < 0) w += 4294967296.0;
    return (uint32_t)w;
}

uint32_t rtgen_freq_step(double f_hz) {
    return round_u32(f_hz * 4294967296.0 / s_seg_rate_hz);
}

uint32_t rtgen_alpha(double a) {
    if (a > 1.0) a = 1.0;
    if (a < -1.0) a = -1.0;
    return round_u32(acos(a) / (2.0 * M_PI) * 4294967296.0);
}

void rtgen_trim_alphas(double a, double gain_b, uint32_t *al_a, uint32_t *al_b) {
    if (a > 1.0) a = 1.0;
    if (a < -1.0) a = -1.0;
    const double eq = acos(a);
    double xa = eq, xb = eq;
    if (gain_b != 1.0) {
        const double S = 1.0 + gain_b, D = 1.0 - gain_b;
        const double r = fabs(D) / S;
        // q: rounding can make it <= 0 just above r (sqrt NaN / c = 0): treat as the edge
        const double q = S * S * a * a - D * D;
        if (fabs(a) > r && q > 0.0) {
            double c = sqrt(q / (4.0 * gain_b));
            if (c > 1.0) c = 1.0;
            if (a < 0.0) c = -c;
            const double p = acos(c);
            const double d = atan(D * sin(p) / (S * c));
            xa = p - d;
            xb = p + d;
        }
    }
    *al_a = round_u32(xa / (2.0 * M_PI) * 4294967296.0);
    *al_b = round_u32(xb / (2.0 * M_PI) * 4294967296.0);
}

uint32_t rtgen_skew_off(double skew_ps, double f_hz) {
    return round_u32(-skew_ps * 1e-12 * f_hz * 4294967296.0);
}

void rtgen_source_tone_trim(rtgen_source_t *src, double f_hz, double level, double gain_b,
                            uint32_t off_b) {
    memset(src, 0, sizeof *src);
    src->kind = RTGEN_SRC_TONE;
    src->dphi = rtgen_freq_step(f_hz);
    if (gain_b == 1.0) {
        src->alpha = rtgen_alpha(level);
        src->alpha_b = src->alpha;
    } else {
        rtgen_trim_alphas(level, gain_b, &src->alpha, &src->alpha_b);
    }
    src->alpha_b -= off_b;
}

void rtgen_source_tone(rtgen_source_t *src, double f_hz, double level) {
    rtgen_source_tone_trim(src, f_hz, level, 1.0, 0u);
}

void rtgen_source_twotone_trim(rtgen_source_t *src, double f1_hz, double f2_hz, double level,
                               double gain_b, uint32_t off_b, uint32_t *alpha_tab,
                               uint32_t *alpha_tab_b) {
    memset(src, 0, sizeof *src);
    const bool trim = (gain_b != 1.0 || off_b != 0u) && alpha_tab_b;
    src->kind = trim ? RTGEN_SRC_TWOTONE_B : RTGEN_SRC_TWOTONE;
    src->dphi = rtgen_freq_step(0.5 * (f1_hz + f2_hz));
    src->dpsi = rtgen_freq_step(0.5 * (f2_hz - f1_hz));
    const uint32_t n = 1u << RTGEN_ALPHA_BITS;
    for (uint32_t k = 0; k <= n; ++k) {
        const double a = level * cos(2.0 * M_PI * (double)k / (double)n);
        if (!trim) {
            alpha_tab[k] = rtgen_alpha(a);
            continue;
        }
        if (gain_b == 1.0) alpha_tab[k] = alpha_tab_b[k] = rtgen_alpha(a);
        else rtgen_trim_alphas(a, gain_b, &alpha_tab[k], &alpha_tab_b[k]);
        alpha_tab_b[k] -= off_b;   // exact: the interpolation only uses differences
    }
    src->alpha_tab = alpha_tab;
    src->alpha_tab_b = trim ? alpha_tab_b : NULL;
}

void rtgen_source_twotone(rtgen_source_t *src, double f1_hz, double f2_hz, double level,
                          uint32_t *alpha_tab) {
    rtgen_source_twotone_trim(src, f1_hz, f2_hz, level, 1.0, 0u, alpha_tab, NULL);
}

void rtgen_source_idle(rtgen_source_t *src, uint32_t phi) {
    memset(src, 0, sizeof *src);
    src->kind = RTGEN_SRC_IDLE;
    src->phase0 = phi;
    src->alpha = 0x40000000u;
    src->alpha_b = 0x40000000u;
}

static inline uint32_t alpha_interp(const uint32_t *tab, uint32_t j, uint32_t frac) {
    uint32_t t0 = tab[j], t1 = tab[j + 1u];
    return t0 + (uint32_t)(int32_t)(((int64_t)(int32_t)(t1 - t0) * (int64_t)frac) >> 16);
}

// The trimmed two-tone (two tables) on its own, so the untrimmed paths below need
// no extra registers or stack. Every field is read before
// the first store (th_a / th_b could alias *src as far as the compiler knows).
static void RTGEN_FAST __attribute__((noinline)) source_theta_twotone_b(const rtgen_source_t *src,
                                                                        uint32_t k, uint32_t *th_a,
                                                                        uint32_t *th_b) {
    uint32_t phi = src->phase0 + k * src->dphi;
    uint32_t psi = k * src->dpsi;
    uint32_t j = psi >> (32u - RTGEN_ALPHA_BITS);
    uint32_t frac = (psi >> (16u - RTGEN_ALPHA_BITS)) & 0xFFFFu;
    uint32_t alpha = alpha_interp(src->alpha_tab, j, frac);
    uint32_t alpha_b = alpha_interp(src->alpha_tab_b, j, frac);
    *th_a = phi + alpha;
    *th_b = phi - alpha_b;
}

void RTGEN_FAST rtgen_source_theta(const rtgen_source_t *src, uint32_t k, uint32_t *th_a, uint32_t *th_b) {
    if (src->kind == RTGEN_SRC_TWOTONE_B) {
        source_theta_twotone_b(src, k, th_a, th_b);
        return;
    }
    uint32_t phi = src->phase0 + k * src->dphi;
    uint32_t alpha = src->alpha, alpha_b = src->alpha_b;
    if (src->kind == RTGEN_SRC_TWOTONE) {
        uint32_t psi = k * src->dpsi;
        alpha = alpha_interp(src->alpha_tab, psi >> (32u - RTGEN_ALPHA_BITS),
                             (psi >> (16u - RTGEN_ALPHA_BITS)) & 0xFFFFu);
        alpha_b = alpha;
    }
    *th_a = phi + alpha;
    *th_b = phi - alpha_b;
}

void RTGEN_FAST rtgen_source_fn(void *ctx, uint32_t k, uint32_t *th_a, uint32_t *th_b) {
    rtgen_source_theta((const rtgen_source_t *)ctx, k, th_a, th_b);
}

// ---------------------------------------------------------------------------
// Stream helpers

uint32_t rtgen_midpoint(uint32_t t0, uint32_t t1, uint32_t t2, uint32_t t3) {
    // -t0 + 9 t1 + 9 t2 - t3 = 16 t1 + d1 + 8 d2 - d3 with consecutive differences
    // d1 = t1 - t0, d2 = t2 - t1, d3 = t3 - t2 (each a small signed phase step).
    int64_t d1 = (int32_t)(t1 - t0), d2 = (int32_t)(t2 - t1), d3 = (int32_t)(t3 - t2);
    int64_t num = d1 + 8 * d2 - d3;
    return t1 + (uint32_t)(int32_t)(num >> 4);
}

uint32_t rtgen_upsample_push(rtgen_upsampler_t *u, uint32_t t, uint32_t out[2]) {
    uint32_t n = u->n++;
    uint32_t written = 0;
    if (n >= 2) {
        uint32_t tj = u->h[1];                           // t_{n-2}
        uint32_t tjm1 = n >= 3 ? u->h[0] : tj;           // t_{n-3}, or t_0 for j = 0
        out[0] = tj;
        out[1] = rtgen_midpoint(tjm1, tj, u->h[2], t);
        written = 2;
    }
    u->h[0] = u->h[1];
    u->h[1] = u->h[2];
    u->h[2] = t;
    return written;
}

void RTGEN_FAST rtgen_fade_step(uint32_t *th_a, uint32_t *th_b) {
    uint32_t alpha = (*th_a - *th_b) >> 1;               // in [0, 1/2) turn
    uint32_t phi = *th_b + alpha;
    int32_t diff = (int32_t)(0x40000000u - alpha);
    alpha += (uint32_t)(diff / 32);                      // time constant 32 segments
    if (diff != 0 && diff / 32 == 0) alpha = 0x40000000u;
    *th_a = phi + alpha;
    *th_b = phi - alpha;
}

// ---------------------------------------------------------------------------
// Stream state

void rtgen_state_init(rtgen_state_t *st, rtgen_theta_fn fn, void *ctx) {
    st->kernel = rtgen_branch_segment;
    st->runs_kernel = rtgen_branch_runs;
    st->pair_kernel = rtgen_pair;
    st->k = 0;
    fn(ctx, 0, &st->th_a, &st->th_b);
    st->e_a = st->e_b = RTGEN_E_INIT;
    st->l_a = st->l_b = 0xFFu;
    st->nco = 0;
    st->wrap_ok = true;
    st->duty = RTGEN_DUTY_ALT;
    st->mode = RTGEN_MODE_K1;
}

// Large-offset mode (|nco| >= RTGEN_WRAP_MIN_NCO): rtgen_advance with the wrap
// steps, in separate render and skip loops (fewer live values; the default path
// keeps its code). The window mode is a parameter: the K1 instances get a
// constant, the K2 / K2S ones live in advance_k2.
static inline __attribute__((always_inline)) void advance_wrap_m(rtgen_state_t *st,
        const rtgen_entry_t *tab, rtgen_theta_fn fn, void *ctx, uint32_t n_seg, uint32_t *out,
        const rtgen_mode_t mode) {
    uint32_t th_a = st->th_a, th_b = st->th_b, k = st->k;
    uint32_t e_a = st->e_a, e_b = st->e_b, l_a = st->l_a, l_b = st->l_b;
    const int32_t nco = st->nco;
    if (out) {
        rtgen_wrap_t wa, wb;
        for (uint32_t n = 0; n < n_seg; ++n) {
            uint32_t na, nb;
            fn(ctx, k + 1u, &na, &nb);
            rtgen_seg_t sa = segment_params(th_a, na, k, nco, &wa, mode);
            rtgen_seg_t sb = segment_params(th_b, nb, k, nco, &wb, mode);
            if (l_a == 0xFFu) {
                l_a = first_level_mode(sa.a, e_a, mode);
                l_b = first_level_mode(sb.a, e_b, mode);
            }
            uint32_t *o = out + n * RTGEN_SEG_WORDS;
            rtgen_run_t runs[RTGEN_PAIR_MAX_RUNS];
            if (rtgen_merge_runs(runs, &wa, &wb)) {
                rtgen_pair_t p = { l_a, l_b, e_a, e_b, sa.a, sb.a, sa.b, sb.b, runs };
                st->pair_kernel(tab, o, &p);
                e_a = p.e_a;
                e_b = p.e_b;
                l_a = p.l_a;
                l_b = p.l_b;
            } else {             // malformed run list (not expected): per branch
                uint16_t *h = (uint16_t *)(void *)o;
                st->runs_kernel(tab, h, sa, &e_a, &l_a, &wa);
                st->runs_kernel(tab, h + 1, sb, &e_b, &l_b, &wb);
            }
            th_a = na;
            th_b = nb;
            ++k;
        }
    } else {
        // e and the ALT duty state from the summed window phases (skip_e) after the
        // last segment; e at the start is still needed for a stream's first level.
        const uint32_t alt = st->duty == RTGEN_DUTY_ALT;
        const uint32_t alt_par = alt & (mode != RTGEN_MODE_K2S);   // K2S: 64 flips a segment
        uint32_t t_a = 0, t_b = 0;
        for (uint32_t n = 0; n < n_seg; ++n) {
            uint32_t na, nb;
            rtgen_wrap_t wa, wb;     // not address-taken here: may stay in registers
            fn(ctx, k + 1u, &na, &nb);
            rtgen_seg_t sa = segment_params(th_a, na, k, nco, &wa, mode);
            rtgen_seg_t sb = segment_params(th_b, nb, k, nco, &wb, mode);
            if (l_a == 0xFFu) {      // (only in the first segment: e_a is still e)
                l_a = first_level_mode(sa.a, e_a, mode);
                l_b = first_level_mode(sb.a, e_b, mode);
            }
            t_a += rtgen_tau_sum(sa) - wa.step * wrap_window_sum(&wa);
            t_b += rtgen_tau_sum(sb) - wb.step * wrap_window_sum(&wb);
            if (n + 1u == n_seg) {   // last window: tau - W_31 step
                uint32_t s_a = duty_state(l_a), s_b = duty_state(l_b);
                e_a = skip_e(e_a, t_a, &s_a, alt_par);
                e_b = skip_e(e_b, t_b, &s_b, alt_par);
                sa.a -= wa.step * ((wa.runs > 0xFFu) + (wa.runs > 0xFFFFu));
                sb.a -= wb.step * ((wb.runs > 0xFFu) + (wb.runs > 0xFFFFu));
                l_a = level_after(sa, e_a, s_a, alt, mode);
                l_b = level_after(sb, e_b, s_b, alt, mode);
            }
            th_a = na;
            th_b = nb;
            ++k;
        }
    }
    st->th_a = th_a;
    st->th_b = th_b;
    st->k = k;
    st->e_a = e_a;
    st->e_b = e_b;
    st->l_a = l_a;
    st->l_b = l_b;
}

// Skip path of rtgen_advance (out == NULL, no wrap correction): e and the ALT duty
// state advance by the closed form every segment, but L is only needed after the
// last skipped segment. A separate loop (fewer live values than a shared one).
static inline __attribute__((always_inline)) void advance_skip(rtgen_state_t *st, rtgen_theta_fn fn, void *ctx, uint32_t n_seg,
                                                               const rtgen_mode_t mode) {
    uint32_t th_a = st->th_a, th_b = st->th_b, k = st->k;
    uint32_t e_a = st->e_a, e_b = st->e_b, l_a = st->l_a, l_b = st->l_b;
    const int32_t nco = st->nco;
    const uint32_t alt = st->duty == RTGEN_DUTY_ALT;
    const uint32_t alt_par = alt & (mode != RTGEN_MODE_K2S);   // K2S: 64 flips a segment
    uint32_t t_a = 0, t_b = 0;               // summed window phases (skip_e)
    for (uint32_t n = 0; n < n_seg; ++n) {
        uint32_t na, nb;
        fn(ctx, k + 1u, &na, &nb);
        rtgen_seg_t sa = segment_params(th_a, na, k, nco, NULL, mode);
        rtgen_seg_t sb = segment_params(th_b, nb, k, nco, NULL, mode);
        if (l_a == 0xFFu) {          // (only in the first segment: e_a is still e)
            l_a = first_level_mode(sa.a, e_a, mode);
            l_b = first_level_mode(sb.a, e_b, mode);
        }
        t_a += rtgen_tau_sum(sa);
        t_b += rtgen_tau_sum(sb);
        if (n + 1u == n_seg) {
            uint32_t s_a = duty_state(l_a), s_b = duty_state(l_b);
            e_a = skip_e(e_a, t_a, &s_a, alt_par);
            e_b = skip_e(e_b, t_b, &s_b, alt_par);
            l_a = level_after(sa, e_a, s_a, alt, mode);
            l_b = level_after(sb, e_b, s_b, alt, mode);
        }
        th_a = na;
        th_b = nb;
        ++k;
    }
    st->th_a = th_a;
    st->th_b = th_b;
    st->k = k;
    st->e_a = e_a;
    st->e_b = e_b;
    st->l_a = l_a;
    st->l_b = l_b;
}

static void RTGEN_FAST advance_wrap(rtgen_state_t *st, const rtgen_entry_t *tab, rtgen_theta_fn fn,
                                    void *ctx, uint32_t n_seg, uint32_t *out) {
    advance_wrap_m(st, tab, fn, ctx, n_seg, out, RTGEN_MODE_K1);
}

// Render path: the kernel itself leaves e and l of the segment end (identical to
// the closed form by construction).
// Skip path (out == NULL): advance_skip / advance_wrap.
static inline __attribute__((always_inline)) void advance_m(rtgen_state_t *st,
        const rtgen_entry_t *tab, rtgen_theta_fn fn, void *ctx, uint32_t n_seg, uint32_t *out,
        const rtgen_mode_t mode) {
    if (st->wrap_ok && rtgen_wrap_enabled_mode(st->nco, mode)) {
        if (mode == RTGEN_MODE_K1) advance_wrap(st, tab, fn, ctx, n_seg, out);
        else advance_wrap_m(st, tab, fn, ctx, n_seg, out, mode);
        return;
    }
    if (!out) {
        advance_skip(st, fn, ctx, n_seg, mode);
        return;
    }
    uint32_t th_a = st->th_a, th_b = st->th_b, k = st->k;
    uint32_t e_a = st->e_a, e_b = st->e_b, l_a = st->l_a, l_b = st->l_b;
    const int32_t nco = st->nco;
    for (uint32_t n = 0; n < n_seg; ++n) {
        uint32_t na, nb;
        fn(ctx, k + 1u, &na, &nb);
        rtgen_seg_t sa = segment_params(th_a, na, k, nco, NULL, mode);
        rtgen_seg_t sb = segment_params(th_b, nb, k, nco, NULL, mode);
        if (l_a == 0xFFu) {
            l_a = first_level_mode(sa.a, e_a, mode);
            l_b = first_level_mode(sb.a, e_b, mode);
        }
        rtgen_pair_t p = { l_a, l_b, e_a, e_b, sa.a, sb.a, sa.b, sb.b, rtgen_runs_whole };
        st->pair_kernel(tab, out + n * RTGEN_SEG_WORDS, &p);
        e_a = p.e_a;
        e_b = p.e_b;
        l_a = p.l_a;
        l_b = p.l_b;
        th_a = na;
        th_b = nb;
        ++k;
    }
    st->th_a = th_a;
    st->th_b = th_b;
    st->k = k;
    st->e_a = e_a;
    st->e_b = e_b;
    st->l_a = l_a;
    st->l_b = l_b;
}

// K2 / K2S (20 m): the same loops with the window mode read once per call, in their own
// function, so the K1 path of rtgen_advance costs one extra compare only.
static void RTGEN_FAST advance_k2(rtgen_state_t *st, const rtgen_entry_t *tab, rtgen_theta_fn fn,
                                  void *ctx, uint32_t n_seg, uint32_t *out) {
    advance_m(st, tab, fn, ctx, n_seg, out, st->mode);
}

void RTGEN_FAST rtgen_advance(rtgen_state_t *st, const rtgen_entry_t *tab, rtgen_theta_fn fn, void *ctx,
                              uint32_t n_seg, uint32_t *out) {
    if (st->mode != RTGEN_MODE_K1) {
        advance_k2(st, tab, fn, ctx, n_seg, out);
        return;
    }
    advance_m(st, tab, fn, ctx, n_seg, out, RTGEN_MODE_K1);
}
