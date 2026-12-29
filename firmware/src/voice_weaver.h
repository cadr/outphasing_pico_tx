// voice_weaver.h - fixed-point Weaver SSB voice chain for the M33 (pure C, no SDK).
//
//   audio int16 Q15 at 11.25 kS/s  (optional vw_dec_*: 46.875 kS/s -> 11.25 kS/s, 6/25)
//   -> low-cut (2 biquads) -> mix down 1500 Hz -> pre LPF + decimate 2 (5.625 kS/s)
//   -> leveler + |z| clipper -> post LPF (x scale) -> x2 half-band (11.25 kS/s)
//   -> look-ahead limiter (2 boxcars) -> rational L/M interpolator -> |z| <= level guard
//   -> complex baseband int16 Q1.14 (1.0 = 16384) at out_num / out_den S/s
//
// The output is the baseband BEFORE the +1500 Hz up-shift and the LSB conj(): the
// LINC angle stage (voice_angle.h) adds the up-shift as a phase ramp
// (vw_upshift_next) to arg(z) and negates the angle for LSB.
//
// Processing goes in frames of VW_FRAME input samples; vw_process() keeps a partial
// frame, so any block partition gives the same output samples.
// Static memory only: the caller owns the vw_t (about 2 KB).
#ifndef VOICE_WEAVER_H
#define VOICE_WEAVER_H

#include <stdbool.h>
#include <stdint.h>

#define VW_FRAME 32u                 // input samples per frame (2.84 ms at 11.25 kS/s)
#define VW_FRAME_B 16u               // at 5.625 kS/s (one leveler frame)
#define VW_RATE_IN 11250u
#define VW_MAX_RATIO 16u             // out rate < 16 x 11.25 kS/s
#define VW_TAP_WORDS 5u              // interpolator taps per row / 2 (VW_INTERP_N / 2)

// Most outputs one frame can produce at ratio L/M (L/M < VW_MAX_RATIO).
#define VW_MAX_OUT_PER_FRAME (VW_FRAME * VW_MAX_RATIO + 1u)

// Per-configuration constants (generated defaults: vw_const_clip, vw_const_linear). float32 values are used as is by the FPU.
typedef struct {
    uint8_t proc_clip;               // 1: leveler + clipper; 0: linear (scale only)
    uint32_t scale_q16;              // post-filter scale, 65536 = 1
    float lev_target;                // leveler target, Q15 units (32768 = 1)
    float lev_floor;                 // envelope floor (max gain), Q15 units
    float lev_gate;                  // below this frame peak the gain holds
    float lev_decay;                 // envelope decay per frame
    uint32_t lim_pth;                // limiter: |z|^2 threshold (Q1.14^2 units)
    float lim_lvl;                   // limiter level, Q1.14 units
    uint32_t guard_pth;              // guard: |z|^2 threshold
    float guard_lvl;                 // guard level, Q1.14 units (x (1 - 2^-16))
} vw_const_t;

extern const vw_const_t vw_const_clip;
extern const vw_const_t vw_const_linear;

typedef struct {
    vw_const_t c;
    uint32_t L, M;                   // out rate / 11.25 k = L / M (reduced)
    uint64_t recip;                  // floor(2^48 / L) (r recip < 2^48)
    // partial input frame
    int16_t in[VW_FRAME];
    uint32_t n_in;
    // low-cut, DF1 per section: x1 x2 y1 y2 (Q4.27)
    int32_t hpf_st[2][4];
    uint32_t mix_k;                  // mix-down table index of the next sample
    // FIR histories (as many samples as the padded, even tap count) + one frame,
    // oldest first; word aligned, so the decimating pre filter's pairs are aligned
#define VW_ALIGNED __attribute__((aligned(4)))
    int16_t pre_i[48 + VW_FRAME] VW_ALIGNED, pre_q[48 + VW_FRAME] VW_ALIGNED;
    int16_t post_i[132 + VW_FRAME_B] VW_ALIGNED, post_q[132 + VW_FRAME_B] VW_ALIGNED;
    int16_t hb_i[18 + VW_FRAME_B] VW_ALIGNED, hb_q[18 + VW_FRAME_B] VW_ALIGNED;
    int16_t it_i[10 + VW_FRAME] VW_ALIGNED, it_q[10 + VW_FRAME] VW_ALIGNED;
    // leveler
    float env, g;
    // limiter: running-min deque (gain Q16, sample index), boxcar rings, delay line
    uint32_t dq_val[68], dq_idx[68];
    uint32_t dq_head, dq_len;
    uint32_t lim_n;                  // limiter input index (wraps; only differences used)
    uint32_t box1[34], box2[34];
    uint32_t box_pos;
    uint32_t s1, s2;
    int16_t zd_i[67], zd_q[67];
    uint32_t zd_pos;
    // interpolator: remainder r of the next output's position (m M - i L)
    uint32_t r;
    // optional tap cache (vw_set_taps): the interpolated taps of every r, packed as
    // the SMLAD words (VW_INTERP_N / 2 per r); NULL: interpolated per output
    const uint32_t *taps;
    // statistics
    uint32_t guard_hits;
    uint32_t n_out;
} vw_t;

// Set up for out rate out_num / out_den S/s (exact; e.g. 56250 / 1 at 144 MHz, or
// vco_hz / (postdiv1 postdiv2 20 128) for a clock anchor). False if the ratio
// L/M = out / 11250 is not in (1, 16) with L < 65536 after reduction.
bool vw_init(vw_t *s, const vw_const_t *c, uint32_t out_num, uint32_t out_den);

// Optional, after vw_init: precompute the interpolator's taps for every remainder r
// (L rows of VW_INTERP_N / 2 words in tab) if L <= rows, else keep interpolating per
// output (taps NULL). The output is the same either way, bit for bit: it saves the
// tap interpolation per output sample.
void vw_set_taps(vw_t *s, uint32_t *tab, uint32_t rows);

// Feed n Q15 samples at 11.25 kS/s. Complete frames are processed; out (interleaved
// I, Q pairs, Q1.14) receives every output sample, up to cap pairs. Returns the
// number of pairs written. cap >= ((s->n_in + n) / VW_FRAME) * VW_MAX_OUT_PER_FRAME
// never truncates; a smaller cap drops the excess (counted nowhere: size it).
uint32_t vw_process(vw_t *s, const int16_t *x, uint32_t n, int16_t *out, uint32_t cap);

// Optional first stage: 46.875 kS/s -> 11.25 kS/s, exact 6/25 polyphase (Q15).
typedef struct {
    int16_t hist[52 + 64] VW_ALIGNED;   // history + up to 64 new inputs per step
    uint32_t n_hist;                 // history kept in front of the new inputs (VW_DEC_N)
    uint32_t p;                      // phase (m M) mod L of the next output
    uint32_t skip;                   // inputs to consume before the next output
} vw_dec_t;

void vw_dec_init(vw_dec_t *d);
// n inputs -> returns the number of outputs written to y (<= n * 6 / 25 + 1).
uint32_t vw_dec_process(vw_dec_t *d, const int16_t *x, uint32_t n, int16_t *y);

// +1500 Hz up-shift phase (uint32 turns) per output sample, exact rational
// (phase(n) = floor(n S 2^32 / D) mod 2^32, S / D = 2 M / (15 L)).
typedef struct {
    uint32_t ph, step_int;
    uint32_t rem, step_rem, den;
} vw_upshift_t;

void vw_upshift_init(vw_upshift_t *u, const vw_t *s);
static inline uint32_t vw_upshift_next(vw_upshift_t *u) {
    uint32_t p = u->ph;
    u->ph += u->step_int;
    u->rem += u->step_rem;
    if (u->rem >= u->den) { u->rem -= u->den; u->ph += 1u; }
    return p;
}

#endif
