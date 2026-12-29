// voice_angle.h - LINC angle stage of the voice path (pure C, no SDK).
//
// Weaver baseband (Q1.14 I/Q at the stream rate, voice_weaver.h) -> uint16 branch phase
// pairs (theta_a, theta_b) for live_stream_push_n():
//   ang   = arg(z) + up-shift phase (+1500 Hz, vw_upshift_next), negated for LSB
//   flip  : a step of ang above pi/2 toggles the envelope sign (no parity ramp)
//   alpha = arccos(|z|) (|z| clipped to 1), or the gain_b trim solution (XA, XB)
//   theta_a = ang +- XA, theta_b = ang -+ XB   (sign by the envelope sign)
//   wire  = (theta + 2^15) >> 16
// in integers plus correctly rounded float32 ops (no libm, no FMA).
// The skew trim is not here: live.c adds it to every theta_b of the stream.
#ifndef VOICE_ANGLE_H
#define VOICE_ANGLE_H

#include <stdbool.h>
#include <stdint.h>

#include "voice_weaver.h"

typedef struct {
    uint8_t lsb;                 // 1: LSB (angle negated)
    uint8_t trim;                // gain_b != 1: unequal-branch solution
    uint8_t dneg;                // gain_b > 1: delta negative
    uint8_t neg;                 // envelope sign of the previous sample
    uint8_t primed;              // prev is valid
    uint32_t prev;               // ang of the previous sample (uint32 turns)
    uint32_t s_dead;             // trim dead zone: |z|^2 <= s_dead (Q2.28)
    float ks2, kd2, kds;         // trim: S^2, D^2 2^28, (D / S)^2 (S = 1 + g, D = 1 - g)
    double gain_b;
} va_t;

// gain_b in [0.5, 1.5] (live_set_trim), 1.0 = equal branches.
void va_init(va_t *v, bool lsb, double gain_b);

// n samples: iq = interleaved I, Q (Q1.14); u supplies the up-shift phase of each
// sample (one vw_upshift_next per sample); out = interleaved (theta_a, theta_b) uint16.
void va_process(va_t *v, const int16_t *iq, uint32_t n, vw_upshift_t *u, uint16_t *out);

#endif
