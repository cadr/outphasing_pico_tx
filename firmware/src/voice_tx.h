// voice_tx.h - the voice transmit chain (pure C, no SDK).
//
//   PCM int16 mono at 46.875 kS/s (the ADC rate)
//   -> vw_dec (6/25) -> vw_process (Weaver chain, voice_weaver.h)
//   -> va_process (angle stage, voice_angle.h; +1500 Hz up-shift, LSB/USB, gain_b)
//   -> uint16 wire pairs (theta_a, theta_b) at the stream rate, for live_stream_push_n()
//
// The stream rate is exact (out_num / out_den, as vw_init); the PCM rate is then
// exactly 11250 * 25 / 6 = 46875 S/s for every anchor (the chain's L/M follows the
// anchor, the crystal is the common clock).
#ifndef VOICE_TX_H
#define VOICE_TX_H

#include <stdbool.h>
#include <stdint.h>

#include "voice_angle.h"
#include "voice_weaver.h"

#define VT_PCM_RATE 46875u
#define VT_BLOCK 64u                         // most PCM samples per vt_feed call
// Most wire pairs one vt_feed call returns: at most one Weaver frame completes per
// call (64 PCM -> <= 16 samples at 11.25 kS/s, the partial frame holds < 32).
#define VT_MAX_OUT VW_MAX_OUT_PER_FRAME
// Interpolator tap cache rows (vw_set_taps): every band anchor's L fits (largest
// 1085). 21.8 KB.
#define VT_TAP_ROWS 1088u

typedef struct {
    vw_dec_t dec;
    vw_t vw;
    vw_upshift_t up;
    va_t ang;
    int16_t x11[VT_BLOCK / 4u + 2u];         // decimator output of one call (<= 16)
    int16_t iq[2u * VT_MAX_OUT];             // Weaver output of one call
    uint32_t taps[VT_TAP_ROWS * VW_TAP_WORDS];   // Weaver interpolator tap cache
    uint32_t n_pcm;                          // PCM samples fed
    uint32_t n_out;                          // wire pairs produced
} vt_t;

// False if the stream rate out_num / out_den is not supported by vw_init.
bool vt_init(vt_t *t, const vw_const_t *c, uint32_t out_num, uint32_t out_den, bool lsb,
             double gain_b);

// Feed n <= VT_BLOCK PCM samples; out (interleaved theta_a, theta_b, >= 2 VT_MAX_OUT
// uint16) receives the wire pairs that became ready. Returns their number.
uint32_t vt_feed(vt_t *t, const int16_t *pcm, uint32_t n, uint16_t *out);

#endif
