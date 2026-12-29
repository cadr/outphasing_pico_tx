// mic_proc.h - pure-C parts of the ADC / microphone path (no SDK).
//
//   * adcpos_*: absolute sample position of the free-running ADC's endless DMA ring
//     (no IRQ): the ring's write index fixes the position modulo the ring, the system
//     timer (same 12 MHz crystal as clk_adc) fixes it to within a few samples; the
//     nearest match is exact as long as the two agree to within half a ring (87 ms).
//   * mp_*: conditioning: conversion-error hold, rail/clip count, DC blocker, 12-bit
//     code -> int16 PCM (x16), level meter, PTT gate ramp, and the PTT debouncer.
#ifndef MIC_PROC_H
#define MIC_PROC_H

#include <stdbool.h>
#include <stdint.h>

// ---- ADC constants (RP2350 datasheet 12.4.3: period = 1 + INT + FRAC/256 clk_adc cycles)
#define ADCM_CLK_HZ        48000000u      // clk_adc = PLL_USB 48 MHz (SDK runtime_init_clocks)
#define ADCM_DIV_INT       1023u          // 1024 cycles per sample, FRAC 0 (no delta-sigma jitter)
#define ADCM_RATE          46875u         // 48 MHz / 1024, exactly
#define ADCM_CODE_MAX      4095u
#define ADCM_FIFO_ERR_BIT  0x8000u        // FCS.ERR = 1: bit 15 of each FIFO entry = conversion error

// ---- absolute position of the endless DMA ring ------------------------------------
// Samples completed dt_us after START_MANY: one per 1024/48 = 64/3 us. The first
// conversion's exact start (<= one period) does not matter: the estimate only selects
// which lap the write index is in.
static inline uint64_t adcpos_est(uint64_t dt_us) { return dt_us * 3u / 64u; }

// The value congruent to widx (mod n, a power of 2) nearest to est. *dev (optional):
// that value minus est (the timer / write-index disagreement, samples; a health check:
// it stays within a few samples when clk_adc is exactly 48 MHz).
static inline uint64_t adcpos_abs(uint64_t est, uint32_t widx, uint32_t n, int32_t *dev) {
    uint32_t d = (widx - (uint32_t)est) & (n - 1u);
    int32_t sd = (int32_t)d - (d >= n / 2u ? (int32_t)n : 0);
    if (dev) *dev = sd;
    if (sd < 0 && (uint64_t)(-(int64_t)sd) > est) return widx & (n - 1u);   // first lap
    return (uint64_t)((int64_t)est + sd);
}

// A reader at *rd (absolute) of a ring of n samples written up to w (absolute): if it
// fell more than n - margin behind, it skips forward to w - keep and the skipped
// samples are added to *lost (an overrun). Returns the samples now readable.
static inline uint32_t adcpos_take(uint64_t w, uint64_t *rd, uint32_t n, uint32_t margin,
                                   uint32_t keep, uint64_t *lost) {
    if (w < *rd) return 0;                 // never: the writer is monotonic
    uint64_t avail = w - *rd;
    if (avail > (uint64_t)(n - margin)) {
        *lost += avail - keep;
        *rd = w - keep;
        avail = keep;
    }
    return (uint32_t)avail;
}

// ---- microphone conditioning --------------------------------------------------------
#define MP_DC_SHIFT     10                 // DC blocker: corner 46875 / (2 pi 1024) = 7.3 Hz
#define MP_RAMP_N       240u               // PTT gate ramp: 5.12 ms
#define MP_UNITY        32768              // gate gain Q15
#define MP_PTT_POLL_US    1000u            // the switch is sampled at most this often
#define MP_PTT_PRESS_US   20000u           // stable time to accept a press
#define MP_PTT_RELEASE_US 50000u           // ... a release (keeps the last word)

typedef struct {
    uint16_t last;                         // last good code (error hold)
    bool primed;                           // dc set from the first good sample
    int32_t dc;                            // DC estimate, codes Q16
    int32_t gain, target;                  // gate gain, Q15 (MP_UNITY = open)
    uint32_t errors, clips;                // conversion errors held; rail codes / int16 clips
    uint32_t peak;                         // meter: max |pcm| (pre-gate) since mp_meter_reset
    uint64_t sumsq;                        // meter: sum pcm^2 ...
    uint32_t nmeter;                       // meter: samples ...
    uint32_t peak_hold;                    // max |pcm| since mp_init
    uint64_t n;                            // samples processed
} mp_t;

// open: gate starts open (no PTT) or closed (PTT mode, released).
void mp_init(mp_t *m, bool open);
static inline void mp_gate(mp_t *m, bool open) { m->target = open ? MP_UNITY : 0; }
static inline void mp_meter_reset(mp_t *m) { m->peak = 0; m->sumsq = 0; m->nmeter = 0; }

// n raw ADC FIFO entries in[(ird + k) & imask] -> int16 PCM out[(owr + k) & omask].
uint32_t mp_process(mp_t *m, const volatile uint16_t *in, uint32_t imask, uint32_t ird,
                    int16_t *out, uint32_t omask, uint32_t owr, uint32_t n);

// PTT debouncer: raw_on = switch closed (GPIO low), call as often as you like; it takes
// one sample per MP_PTT_POLL_US. A change is accepted after every sample agreed for
// MP_PTT_PRESS_US (press) / MP_PTT_RELEASE_US (release); a bounce restarts the time.
// now_us = the raw 32-bit microsecond timer: the differences are mod 2^32, so its wrap
// (every 71.6 min) is harmless. Do not pass a divided clock (us / 1000 wraps at 4294967,
// not at 2^32, and would accept a bounce early there).
typedef struct {
    bool on, raw;
    uint32_t t_change, t_poll;
} mp_ptt_t;

static inline bool mp_ptt_update(mp_ptt_t *p, bool raw_on, uint32_t now_us) {
    if (now_us - p->t_poll < MP_PTT_POLL_US) return p->on;
    p->t_poll = now_us;
    if (raw_on != p->raw) {
        p->raw = raw_on;
        p->t_change = now_us;
    } else if (raw_on != p->on &&
               now_us - p->t_change >= (raw_on ? MP_PTT_PRESS_US : MP_PTT_RELEASE_US)) {
        p->on = raw_on;
    }
    return p->on;
}

#endif
