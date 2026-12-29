// voice_angle.c - LINC angle stage (see voice_angle.h). Integer octant logic, float32
// VDIV / VSQRT / VMUL / VSUB (correctly rounded), truncating float -> uint32
// conversions, no FMA contraction (pragma below).
#if defined(__clang__)
#pragma clang fp contract(off)
#elif defined(__GNUC__)
#pragma GCC optimize("fp-contract=off")
#endif

#include "voice_angle.h"

#include <math.h>

#include "voice_ram.h"
#include "voice_tx_tables.h"

#define ONE_Q28 (1u << 28)
#define QUARTER (1u << 30)
#define HALF    (1u << 31)

// atan(q / 2^24) in uint32 turns, q in [0, 2^24] (table + 16-bit linear interpolation).
static inline __attribute__((always_inline)) uint32_t atan_q24(uint32_t q) {
    uint32_t i = q >> 16, f = q & 0xFFFFu;
    uint32_t t0 = va_atan_tab[i];
    uint32_t d = va_atan_tab[i + 1u] - t0;
    return t0 + (uint32_t)(((uint64_t)d * f + 0x8000u) >> 16);
}

static inline __attribute__((always_inline)) uint32_t q24(float t) { return (uint32_t)(t * 16777216.0f); }

// atan2(sqrt(num), sqrt(den)), num, den >= 0, not both 0 (float inputs).
static inline __attribute__((always_inline)) uint32_t octant_pair(float num, float den) {
    if (num <= den) return atan_q24(q24(sqrtf(num / den)));
    return QUARTER - atan_q24(q24(sqrtf(den / num)));
}

void va_init(va_t *v, bool lsb, double gain_b) {
    v->lsb = lsb ? 1u : 0u;
    v->neg = 0;
    v->primed = 0;
    v->prev = 0;
    v->gain_b = gain_b;
    v->trim = gain_b != 1.0;
    v->dneg = 0;
    v->s_dead = 0;
    v->ks2 = v->kd2 = v->kds = 0.0f;
    if (v->trim) {
        double S = 1.0 + gain_b, D = 1.0 - gain_b;
        double r = fabs(D) / S;
        v->ks2 = (float)(S * S);
        v->kd2 = (float)(D * D * 268435456.0);
        v->kds = (float)((D * D) / (S * S));
        v->s_dead = (uint32_t)floor(r * r * 268435456.0);
        v->dneg = D < 0.0;
    }
}

// One sample. Always inlined: va_process instantiates it twice, with and without
// the gain trim, and keeps the per-call state (prev, neg) in registers. trim is a compile-time constant at every use.
static inline __attribute__((always_inline)) void angle_one(const va_t *v, const bool trim,
        int32_t i, int32_t q, uint32_t up, uint32_t *prev, uint32_t *neg, uint16_t *ua,
        uint16_t *ub) {
    // arg(z)
    uint32_t ai = (uint32_t)(i < 0 ? -i : i), aq = (uint32_t)(q < 0 ? -q : q);
    uint32_t lo = ai < aq ? ai : aq, hi = ai < aq ? aq : ai;
    uint32_t a = hi ? atan_q24(q24((float)lo / (float)hi)) : 0u;
    if (aq > ai) a = QUARTER - a;
    if (i < 0) a = HALF - a;
    if (q < 0) a = 0u - a;
    uint32_t ang = a + up;
    if (v->lsb) ang = 0u - ang;
    if (!hi) ang = 0;          // z = 0: angle 0, as numpy's angle(0) in the float framer
    // flip tracking (*prev is primed by the caller)
    int32_t d = (int32_t)(ang - *prev);
    uint32_t ad = d < 0 ? 0u - (uint32_t)d : (uint32_t)d;
    if (ad > QUARTER) *neg ^= 1u;
    *prev = ang;
    // outphasing angles
    uint32_t s = (uint32_t)(i * i) + (uint32_t)(q * q);
    if (s > ONE_Q28) s = ONE_Q28;
    uint32_t c = ONE_Q28 - s;
    uint32_t xa, xb;
    float den = 0.0f;
    bool live = false;
    if (trim && s > v->s_dead) {
        den = v->ks2 * (float)s - v->kd2;
        live = den > 0.0f;
    }
    if (trim && live) {
        float num = v->ks2 * (float)c;
        uint32_t p = octant_pair(num, den);
        uint32_t dm = octant_pair(num * v->kds, den);
        uint32_t dl = v->dneg ? 0u - dm : dm;
        xa = p - dl;
        xb = p + dl;
    } else {
        xa = xb = octant_pair((float)c, (float)s);
    }
    uint32_t ta = *neg ? ang - xa : ang + xa;
    uint32_t tb = *neg ? ang + xb : ang - xb;
    *ua = (uint16_t)((ta + 0x8000u) >> 16);
    *ub = (uint16_t)((tb + 0x8000u) >> 16);
}

// First sample of the stream: its angle is the flip reference (no flip).
static inline __attribute__((always_inline)) void angle_prime(va_t *v, int32_t i, int32_t q, uint32_t up) {
    if (v->primed) return;
    uint32_t ai = (uint32_t)(i < 0 ? -i : i), aq = (uint32_t)(q < 0 ? -q : q);
    uint32_t lo = ai < aq ? ai : aq, hi = ai < aq ? aq : ai;
    uint32_t a = hi ? atan_q24(q24((float)lo / (float)hi)) : 0u;
    if (aq > ai) a = QUARTER - a;
    if (i < 0) a = HALF - a;
    if (q < 0) a = 0u - a;
    uint32_t ang = a + up;
    if (v->lsb) ang = 0u - ang;
    if (!hi) ang = 0;
    v->prev = ang;
    v->primed = 1;
}

// The up-shift phase is stepped here (vw_upshift_next, inlined, state in registers).
static inline __attribute__((always_inline)) void angle_run(va_t *v, const bool trim,
        const int16_t *iq, uint32_t n, vw_upshift_t *u, uint16_t *out) {
    uint32_t prev = v->prev, neg = v->neg;
    vw_upshift_t up = *u;
    for (uint32_t k = 0; k < n; ++k) {
        uint32_t ph = vw_upshift_next(&up);
        angle_one(v, trim, iq[2u * k], iq[2u * k + 1u], ph, &prev, &neg, &out[2u * k],
                  &out[2u * k + 1u]);
    }
    *u = up;
    v->prev = prev;
    v->neg = (uint8_t)neg;
}

void VOICE_RAM_FUNC va_process(va_t *v, const int16_t *iq, uint32_t n, vw_upshift_t *u,
                               uint16_t *out) {
    if (!n) return;
    angle_prime(v, iq[0], iq[1], u->ph);
    if (v->trim) angle_run(v, true, iq, n, u, out);
    else angle_run(v, false, iq, n, u, out);
}
