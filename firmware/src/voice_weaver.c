// voice_weaver.c - fixed-point Weaver SSB voice chain (see voice_weaver.h).
//
// The arithmetic is exact and reproducible: int64 FIR/IIR accumulators, round-half-up shifts (x + 2^(s-1)) >> s, int16 saturation at stage
// boundaries, float32 in a fixed order with no FMA contraction (pragma below).
#if defined(__clang__)
#pragma clang fp contract(off)
#elif defined(__GNUC__)
#pragma GCC optimize("fp-contract=off")
#endif

#include "voice_weaver.h"

#include <math.h>
#include <string.h>

#include "voice_ram.h"
#include "voice_weaver_coefs.h"

#if defined(__ARM_FEATURE_DSP) && __ARM_FEATURE_DSP
#include <arm_acle.h>
#define VW_HAVE_SMLALD 1
#endif

_Static_assert(VW_PRE_N == 48 && VW_POST_N == 132 && VW_HB_N == 18 && VW_INTERP_N == 10 &&
               VW_DEC_N == 52 && VW_LIM_W == 68 && VW_LIM_BOX == 34 &&
               VW_INTERP_P == (1 << VW_INTERP_PHASE_BITS) && VW_TAP_WORDS * 2 == VW_INTERP_N,
               "voice_weaver.h buffer sizes do not match voice_weaver_coefs.h");

const vw_const_t vw_const_clip = VW_CONST_CLIP;
const vw_const_t vw_const_linear = VW_CONST_LINEAR;

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

static inline int16_t sat16(int64_t v) {
    return (int16_t)(v > 32767 ? 32767 : v < -32768 ? -32768 : v);
}

static inline int64_t rsr(int64_t a, unsigned s) {   // round half up
    return (a + ((int64_t)1 << (s - 1))) >> s;
}

static inline uint32_t ld2(const int16_t *p) {        // two int16 as one word (unaligned ok)
    uint32_t w;
    memcpy(&w, p, 4);
    return w;
}

// acc += x.lo h.lo + x.hi h.hi: SMLALD (64-bit) / SMLAD (32-bit) on the M33, plain C
// elsewhere. The 32-bit form is only used on tables whose rows have sum |h| < 2^16
// (checked by the generator), so with int16 data it never overflows.
static inline int64_t mac2(int64_t acc, uint32_t x, uint32_t h) {
#ifdef VW_HAVE_SMLALD
    return __smlald((int16x2_t)x, (int16x2_t)h, acc);
#else
    return acc + (int64_t)(int16_t)x * (int16_t)h + (int64_t)(int16_t)(x >> 16) * (int16_t)(h >> 16);
#endif
}

static inline int32_t mac2s(int32_t acc, uint32_t x, uint32_t h) {
#ifdef VW_HAVE_SMLALD
    return __smlad((int16x2_t)x, (int16x2_t)h, acc);
#else
    return acc + (int32_t)(int16_t)x * (int16_t)h + (int32_t)(int16_t)(x >> 16) * (int16_t)(h >> 16);
#endif
}

static inline int16_t sat16s(int32_t v) {
#ifdef VW_HAVE_SMLALD
    return (int16_t)__ssat(v, 16);
#else
    return (int16_t)(v > 32767 ? 32767 : v < -32768 ? -32768 : v);
#endif
}

static inline int32_t rsrs(int32_t a, unsigned s) {   // round half up, 32-bit
    return (a + (1 << (s - 1))) >> s;
}

// History shifts and input copies without a library call, so the SRAM hot path
// never calls the C library's memmove/memcpy in flash (XIP). Forward copies:
// dst <= src or disjoint. The empty asm keeps gcc from turning the loops back into
// memmove/memcpy calls (-ftree-loop-distribute-patterns).
#define VW_NO_LIBCALL() __asm__ volatile("" ::: "memory")

static inline void copy16(int16_t *dst, const int16_t *src, uint32_t n) {
    for (uint32_t k = 0; k < n; ++k) {
        dst[k] = src[k];
        VW_NO_LIBCALL();
    }
}

// n even, dst and src 4-byte aligned. Four words are loaded before they are
// stored, so any forward shift (src > dst) is safe, even by one word.
static inline void copy16w(int16_t *dst, const int16_t *src, uint32_t n) {
    uint32_t k = 0;
    for (; k + 8u <= n; k += 8u) {
        uint32_t w0, w1, w2, w3;
        memcpy(&w0, src + k, 4);
        memcpy(&w1, src + k + 2, 4);
        memcpy(&w2, src + k + 4, 4);
        memcpy(&w3, src + k + 6, 4);
        memcpy(dst + k, &w0, 4);
        memcpy(dst + k + 2, &w1, 4);
        memcpy(dst + k + 4, &w2, 4);
        memcpy(dst + k + 6, &w3, 4);
        VW_NO_LIBCALL();
    }
    for (; k < n; k += 2u) {
        uint32_t w;
        memcpy(&w, src + k, 4);
        memcpy(dst + k, &w, 4);
        VW_NO_LIBCALL();
    }
}

// Two taps between adjacent interpolator phases, packed: per half,
// h0 + (((h1 - h0) mu + 2^9) >> 10). The generator checks that h1 - h0 and the
// result fit int16 (so the SIMD halfword arithmetic is exact).
static inline uint32_t interp_taps(uint32_t w0, uint32_t w1, uint32_t mu) {
#ifdef VW_HAVE_SMLALD
    uint32_t d = (uint32_t)__ssub16((int16x2_t)w1, (int16x2_t)w0);
    int32_t lo = __smlabb((int32_t)d, (int32_t)mu, 1 << (VW_INTERP_MU_BITS - 1));
    int32_t hi = __smlatb((int32_t)d, (int32_t)mu, 1 << (VW_INTERP_MU_BITS - 1));
    uint32_t f = ((uint32_t)(lo >> VW_INTERP_MU_BITS) & 0xFFFFu) |
                 (((uint32_t)hi << (16 - VW_INTERP_MU_BITS)) & 0xFFFF0000u);
    return (uint32_t)__sadd16((int16x2_t)w0, (int16x2_t)f);
#else
    int32_t h0l = (int16_t)w0, h0h = (int16_t)(w0 >> 16);
    int32_t h1l = (int16_t)w1, h1h = (int16_t)(w1 >> 16);
    int32_t m = (int32_t)mu, r = 1 << (VW_INTERP_MU_BITS - 1);
    int32_t cl = h0l + (((h1l - h0l) * m + r) >> VW_INTERP_MU_BITS);
    int32_t ch = h0h + (((h1h - h0h) * m + r) >> VW_INTERP_MU_BITS);
    return (uint32_t)(uint16_t)cl | ((uint32_t)(uint16_t)ch << 16);
#endif
}

// Dot products over n (even) taps, oldest sample first.
static inline int32_t dot1s(const int16_t *h, const int16_t *x, uint32_t n) {
    int32_t a = 0;
#pragma GCC unroll 26
    for (uint32_t k = 0; k < n; k += 2) a = mac2s(a, ld2(x + k), ld2(h + k));
    return a;
}

static inline void dot2s(const int16_t *h, const int16_t *xi, const int16_t *xq, uint32_t n,
                         int32_t *ai, int32_t *aq) {
    int32_t a = 0, b = 0;
#pragma GCC unroll 24
    for (uint32_t k = 0; k < n; k += 2) {
        uint32_t hw = ld2(h + k);
        a = mac2s(a, ld2(xi + k), hw);
        b = mac2s(b, ld2(xq + k), hw);
    }
    *ai = a;
    *aq = b;
}

static inline void dot2l(const int16_t *h, const int16_t *xi, const int16_t *xq, uint32_t n,
                         int64_t *ai, int64_t *aq) {
    int64_t a = 0, b = 0;
#pragma GCC unroll 6
    for (uint32_t k = 0; k < n; k += 2) {
        uint32_t hw = ld2(h + k);
        a = mac2(a, ld2(xi + k), hw);
        b = mac2(b, ld2(xq + k), hw);
    }
    *ai = a;
    *aq = b;
}

// C roundf (half away from zero) to int, saturated to int16.
// Callers pass |v| <= 32768 (+ rounding): int32 conversion, no library call.
static inline int16_t f2s16(float v) { return sat16s((int32_t)roundf(v)); }

// ---------------------------------------------------------------------------
// Set-up
// ---------------------------------------------------------------------------

static uint32_t gcd32(uint32_t a, uint32_t b) {
    while (b) { uint32_t t = a % b; a = b; b = t; }
    return a;
}

bool vw_init(vw_t *s, const vw_const_t *c, uint32_t out_num, uint32_t out_den) {
    memset(s, 0, sizeof *s);
    s->c = *c;
    if (!out_num || !out_den) return false;
    // L / M = out_num / (out_den 11250), reduced in 64 bits.
    uint64_t num = out_num, den = (uint64_t)out_den * VW_RATE_IN;
    uint64_t a = num, b = den;
    while (b) { uint64_t t = a % b; a = b; b = t; }
    num /= a;
    den /= a;
    if (!(den < num && num < 65536u && num < VW_MAX_RATIO * den)) return false;
    s->L = (uint32_t)num;
    s->M = (uint32_t)den;
    s->recip = ((uint64_t)1 << 48) / s->L;
    (void)gcd32;
    s->env = c->lev_floor;
    s->g = c->lev_target / c->lev_floor;
    // limiter: history of unity gain
    s->dq_val[0] = 65536u;
    s->dq_idx[0] = (uint32_t)-1;
    s->dq_head = 0;
    s->dq_len = 1;
    for (uint32_t k = 0; k < VW_LIM_BOX; ++k) {
        s->box1[k] = 65536u;
        s->box2[k] = VW_LIM_BOX * 65536u;
    }
    s->s1 = VW_LIM_BOX * 65536u;
    s->s2 = VW_LIM_BOX * VW_LIM_BOX * 65536u;
    return true;
}

void vw_set_taps(vw_t *s, uint32_t *tab, uint32_t rows) {
    s->taps = NULL;
    if (!tab || s->L > rows) return;
    for (uint32_t r = 0; r < s->L; ++r) {
        uint32_t frac = (uint32_t)(((uint64_t)r * s->recip) >> 32);
        uint32_t ph = frac >> VW_INTERP_MU_BITS;
        uint32_t mu = frac & ((1u << VW_INTERP_MU_BITS) - 1u);
        const int16_t *h0 = vw_interp_h + ph * VW_INTERP_N, *h1 = h0 + VW_INTERP_N;
        for (uint32_t k = 0; k < VW_INTERP_N; k += 2)
            tab[r * (VW_INTERP_N / 2) + k / 2] = interp_taps(ld2(h0 + k), ld2(h1 + k), mu);
    }
    s->taps = tab;
}

// ---------------------------------------------------------------------------
// One frame of VW_FRAME inputs
// ---------------------------------------------------------------------------

// Low-cut (2 DF1 biquads, Q4.27 data, Q2.30 coefficients) and mix-down into the
// pre-filter buffers (after their history).
static VOICE_RAM_FUNC void stage_hpf_mix(vw_t *s, const int16_t *x) {
    int16_t *bi = s->pre_i + VW_PRE_N, *bq = s->pre_q + VW_PRE_N;
    const int64_t half = (int64_t)1 << (VW_HPF_COEF_SHIFT - 1);
    const int32_t b00 = vw_hpf[0], b01 = vw_hpf[1], b02 = vw_hpf[2], a01 = vw_hpf[3], a02 = vw_hpf[4];
    const int32_t b10 = vw_hpf[5], b11 = vw_hpf[6], b12 = vw_hpf[7], a11 = vw_hpf[8], a12 = vw_hpf[9];
    int32_t x01 = s->hpf_st[0][0], x02 = s->hpf_st[0][1], y01 = s->hpf_st[0][2], y02 = s->hpf_st[0][3];
    int32_t x11 = s->hpf_st[1][0], x12 = s->hpf_st[1][1], y11 = s->hpf_st[1][2], y12 = s->hpf_st[1][3];
    uint32_t k = s->mix_k;
    for (uint32_t n = 0; n < VW_FRAME; ++n) {
        int32_t v = (int32_t)x[n] * (1 << VW_HPF_DATA_SHIFT);
        int32_t y0 = (int32_t)(((int64_t)b00 * v + (int64_t)b01 * x01 + (int64_t)b02 * x02
                                - (int64_t)a01 * y01 - (int64_t)a02 * y02 + half) >> VW_HPF_COEF_SHIFT);
        x02 = x01; x01 = v; y02 = y01; y01 = y0;
        int32_t y1 = (int32_t)(((int64_t)b10 * y0 + (int64_t)b11 * x11 + (int64_t)b12 * x12
                                - (int64_t)a11 * y11 - (int64_t)a12 * y12 + half) >> VW_HPF_COEF_SHIFT);
        x12 = x11; x11 = y0; y12 = y11; y11 = y1;
        int32_t a = sat16s(rsrs(y1, VW_HPF_DATA_SHIFT));
        bi[n] = sat16s(rsrs(a * vw_mix_c[k], 15));
        bq[n] = sat16s(rsrs(a * vw_mix_s[k], 15));
        k += VW_MIX_STEP;
        if (k >= VW_MIX_LEN) k -= VW_MIX_LEN;
    }
    s->hpf_st[0][0] = x01; s->hpf_st[0][1] = x02; s->hpf_st[0][2] = y01; s->hpf_st[0][3] = y02;
    s->hpf_st[1][0] = x11; s->hpf_st[1][1] = x12; s->hpf_st[1][2] = y11; s->hpf_st[1][3] = y12;
    s->mix_k = k;
}

// Pre low-pass at the odd input indices -> 16 samples at 5.625 kS/s into the post
// buffers (after their history), through the leveler + clipper in clip mode.
static VOICE_RAM_FUNC void stage_pre(vw_t *s) {
    int16_t *oi = s->post_i + VW_POST_N, *oq = s->post_q + VW_POST_N;
    for (uint32_t j = 0; j < VW_FRAME_B; ++j) {
        uint32_t n = 2u * j + 1u;   // newest input of this output, frame index
        int32_t ai, aq;
        dot2s(vw_pre_h, s->pre_i + n + 1, s->pre_q + n + 1, VW_PRE_N, &ai, &aq);
        oi[j] = sat16s(rsrs(ai, 15));
        oq[j] = sat16s(rsrs(aq, 15));
    }
    copy16w(s->pre_i, s->pre_i + VW_FRAME, VW_PRE_N);
    copy16w(s->pre_q, s->pre_q + VW_FRAME, VW_PRE_N);
    if (!s->c.proc_clip) return;
    // leveler: frame peak, envelope, gain ramp; clipper |z| <= 1 (float32)
    uint32_t pmax = 0;
    for (uint32_t j = 0; j < VW_FRAME_B; ++j) {
        uint32_t p = (uint32_t)((int32_t)oi[j] * oi[j]) + (uint32_t)((int32_t)oq[j] * oq[j]);
        if (p > pmax) pmax = p;
    }
    float peak = sqrtf((float)pmax);
    float env = s->env;
    if (peak >= env) env = peak;
    else if (peak > s->c.lev_gate) {
        float dd = env * s->c.lev_decay;
        env = peak > dd ? peak : dd;
    }
    s->env = env;
    float gn = s->c.lev_target / (env > s->c.lev_floor ? env : s->c.lev_floor);
    float g0 = s->g, dg = gn - g0;
    for (uint32_t j = 0; j < VW_FRAME_B; ++j) {
        float gj = g0 + dg * ((float)(j + 1u) / (float)VW_FRAME_B);
        float vi = (float)oi[j] * gj, vq = (float)oq[j] * gj;
        float p = vi * vi + vq * vq;
        if (p > 1073741824.0f) {
            float sc = 32768.0f / sqrtf(p);
            vi = vi * sc;
            vq = vq * sc;
        }
        oi[j] = f2s16(vi);
        oq[j] = f2s16(vq);
    }
    s->g = gn;
}

// Post low-pass x scale -> Q1.14 into the half-band buffers.
static VOICE_RAM_FUNC void stage_post(vw_t *s) {
    int16_t *oi = s->hb_i + VW_HB_N, *oq = s->hb_q + VW_HB_N;
    const int64_t sc = s->c.scale_q16;
    for (uint32_t j = 0; j < VW_FRAME_B; ++j) {
        int64_t ai, aq;
        dot2l(vw_post_h, s->post_i + j + 1, s->post_q + j + 1, VW_POST_N, &ai, &aq);
        oi[j] = sat16(rsr(ai * sc, 32));
        oq[j] = sat16(rsr(aq * sc, 32));
    }
    copy16w(s->post_i, s->post_i + VW_FRAME_B, VW_POST_N);
    copy16w(s->post_q, s->post_q + VW_FRAME_B, VW_POST_N);
}

// One limiter step on a Q1.14 sample at 11.25 kS/s: returns the delayed, scaled sample.
static inline VOICE_RAM_FUNC void limiter_step(vw_t *s, int16_t zi, int16_t zq, int16_t *yi, int16_t *yq) {
    const vw_const_t *c = &s->c;
    uint32_t p = (uint32_t)((int32_t)zi * zi) + (uint32_t)((int32_t)zq * zq);
    uint32_t g = 65536u;
    if (p > c->lim_pth) {
        float gf = c->lim_lvl / sqrtf((float)p);
        uint32_t gq = (uint32_t)(gf * 65536.0f);
        g = gq < 65536u ? gq : 65536u;
    }
    // running minimum over VW_LIM_W (monotone deque, ring of VW_LIM_W entries):
    // drop the expired front first, so at most VW_LIM_W entries are ever held
    uint32_t n = s->lim_n++;
    if ((uint32_t)(n - s->dq_idx[s->dq_head]) >= VW_LIM_W) {
        s->dq_head = s->dq_head + 1u == VW_LIM_W ? 0u : s->dq_head + 1u;
        s->dq_len--;
    }
    while (s->dq_len) {
        uint32_t back = s->dq_head + s->dq_len - 1u;
        if (back >= VW_LIM_W) back -= VW_LIM_W;
        if (s->dq_val[back] < g) break;
        s->dq_len--;
    }
    uint32_t tail = s->dq_head + s->dq_len;
    if (tail >= VW_LIM_W) tail -= VW_LIM_W;
    s->dq_val[tail] = g;
    s->dq_idx[tail] = n;
    s->dq_len++;
    uint32_t m = s->dq_val[s->dq_head];
    // two boxcars of VW_LIM_BOX
    uint32_t bp = s->box_pos;
    s->s1 += m - s->box1[bp];
    s->box1[bp] = m;
    s->s2 += s->s1 - s->box2[bp];
    s->box2[bp] = s->s1;
    s->box_pos = bp + 1u == VW_LIM_BOX ? 0u : bp + 1u;
    uint32_t gain = s->s2 / (VW_LIM_BOX * VW_LIM_BOX);
    // delay line of VW_LIM_W - 1
    uint32_t dp = s->zd_pos;
    int16_t di = s->zd_i[dp], dq = s->zd_q[dp];
    s->zd_i[dp] = zi;
    s->zd_q[dp] = zq;
    s->zd_pos = dp + 1u == VW_LIM_W - 1u ? 0u : dp + 1u;
    *yi = sat16s(rsrs(di * (int32_t)gain, 16));   // |di| gain <= 2^31 - 2^16: no overflow
    *yq = sat16s(rsrs(dq * (int32_t)gain, 16));
}

// Half-band x2 (phase 0: 18 taps; phase 1: delay), limiter, interpolator, guard.
static VOICE_RAM_FUNC uint32_t stage_out(vw_t *s, int16_t *out, uint32_t cap) {
    int16_t *li = s->it_i + VW_INTERP_N, *lq = s->it_q + VW_INTERP_N;
    for (uint32_t j = 0; j < VW_FRAME_B; ++j) {
        int32_t ai, aq;
        dot2s(vw_hb_h, s->hb_i + j + 1, s->hb_q + j + 1, VW_HB_N, &ai, &aq);
        // newest half-band input is hb[j + VW_HB_N - 1]; the delay phase takes x[m - 8]
        const uint32_t dly = j + VW_HB_N - VW_HB_DELAY;
        limiter_step(s, sat16s(rsrs(ai, 15)), sat16s(rsrs(aq, 15)), &li[2 * j], &lq[2 * j]);
        limiter_step(s, s->hb_i[dly], s->hb_q[dly], &li[2 * j + 1], &lq[2 * j + 1]);
    }
    copy16w(s->hb_i, s->hb_i + VW_FRAME_B, VW_HB_N);
    copy16w(s->hb_q, s->hb_q + VW_FRAME_B, VW_HB_N);
    // rational interpolator: emit every output whose newest input is this one
    const vw_const_t *c = &s->c;
    uint32_t n_out = 0, r = s->r;
    const uint32_t L = s->L, M = s->M;
    const uint32_t *taps = s->taps;
    for (uint32_t n = 0; n < VW_FRAME; ++n) {
        // window of this input (oldest first), loaded once for all its outputs
        uint32_t wi[VW_INTERP_N / 2], wq[VW_INTERP_N / 2];
        for (uint32_t k = 0; k < VW_INTERP_N / 2; ++k) {
            wi[k] = ld2(s->it_i + n + 1 + 2 * k);
            wq[k] = ld2(s->it_q + n + 1 + 2 * k);
        }
        for (; r < L; r += M) {
            // taps between the two adjacent phases: hc = h0 + ((h1 - h0) mu + 2^9) >> 10,
            // then one dot product for I and Q (32-bit: rows have sum |h| < 2^16).
            // With a tap cache (vw_set_taps) the hc of this r are precomputed.
            int32_t yi32 = 0, yq32 = 0;
            if (taps) {
                const uint32_t *hc = taps + r * (VW_INTERP_N / 2);
#pragma GCC unroll 5
                for (uint32_t k = 0; k < VW_INTERP_N / 2; ++k) {
                    yi32 = mac2s(yi32, wi[k], hc[k]);
                    yq32 = mac2s(yq32, wq[k], hc[k]);
                }
            } else {
                uint32_t frac = (uint32_t)(((uint64_t)r * s->recip) >> 32);
                uint32_t ph = frac >> VW_INTERP_MU_BITS;
                int32_t mu = (int32_t)(frac & ((1u << VW_INTERP_MU_BITS) - 1u));
                const int16_t *h0 = vw_interp_h + ph * VW_INTERP_N, *h1 = h0 + VW_INTERP_N;
#pragma GCC unroll 5
                for (uint32_t k = 0; k < VW_INTERP_N; k += 2) {
                    uint32_t hw = interp_taps(ld2(h0 + k), ld2(h1 + k), (uint32_t)mu);
                    yi32 = mac2s(yi32, wi[k / 2], hw);
                    yq32 = mac2s(yq32, wq[k / 2], hw);
                }
            }
            int16_t yi = sat16s(rsrs(yi32, 15)), yq = sat16s(rsrs(yq32, 15));
            // exact |z| <= level guard
            uint32_t p = (uint32_t)((int32_t)yi * yi) + (uint32_t)((int32_t)yq * yq);
            if (p > c->guard_pth) {
                float g = c->guard_lvl / sqrtf((float)p);
                yi = (int16_t)(int32_t)((float)yi * g);   // truncation toward zero
                yq = (int16_t)(int32_t)((float)yq * g);
                s->guard_hits++;
            }
            if (n_out < cap) {
                out[2 * n_out] = yi;
                out[2 * n_out + 1] = yq;
            }
            n_out++;
        }
        r -= L;
    }
    s->r = r;
    copy16w(s->it_i, s->it_i + VW_FRAME, VW_INTERP_N);
    copy16w(s->it_q, s->it_q + VW_FRAME, VW_INTERP_N);
    s->n_out += n_out;
    return n_out < cap ? n_out : cap;
}

uint32_t VOICE_RAM_FUNC vw_process(vw_t *s, const int16_t *x, uint32_t n, int16_t *out, uint32_t cap) {
    uint32_t written = 0;
    while (n) {
        uint32_t take = VW_FRAME - s->n_in;
        if (take > n) take = n;
        copy16(s->in + s->n_in, x, take);
        s->n_in += take;
        x += take;
        n -= take;
        if (s->n_in < VW_FRAME) break;
        s->n_in = 0;
        stage_hpf_mix(s, s->in);
        stage_pre(s);
        stage_post(s);
        written += stage_out(s, out + 2 * written, cap - written);
    }
    return written;
}

// ---------------------------------------------------------------------------
// 46.875 -> 11.25 kS/s decimator
// ---------------------------------------------------------------------------

void vw_dec_init(vw_dec_t *d) {
    memset(d, 0, sizeof *d);
    d->n_hist = VW_DEC_N;
}

// Walks the outputs, not the inputs: d->skip is the index of the next output in the
// next chunk of new inputs, and after each output the phase step M / L gives the
// distance to the following one (4 or 5 inputs). Same outputs as one input at a
// time with a skip counter.
uint32_t VOICE_RAM_FUNC vw_dec_process(vw_dec_t *d, const int16_t *x, uint32_t n, int16_t *y) {
    uint32_t n_y = 0;
    int16_t *buf = d->hist + VW_DEC_N;
    uint32_t p = d->p, j = d->skip;
    while (n) {
        uint32_t take = n < 64u ? n : 64u;
        if (!(((uintptr_t)x & 3u) | (take & 1u))) copy16w(buf, x, take);   // buf is aligned
        else copy16(buf, x, take);
        for (; j < take; ) {
            int32_t a = dot1s(vw_dec_h + p * VW_DEC_N, d->hist + j + 1, VW_DEC_N);
            y[n_y++] = sat16s(rsrs(a, 15));
            p += VW_DEC_M;
            j += p / VW_DEC_L;
            p %= VW_DEC_L;
        }
        j -= take;
        if (take & 1u) copy16(d->hist, d->hist + take, VW_DEC_N);
        else copy16w(d->hist, d->hist + take, VW_DEC_N);
        x += take;
        n -= take;
    }
    d->p = p;
    d->skip = j;
    return n_y;
}

// ---------------------------------------------------------------------------
// Up-shift phase
// ---------------------------------------------------------------------------

void vw_upshift_init(vw_upshift_t *u, const vw_t *s) {
    uint64_t den = 15ull * s->L;
    uint64_t num = (uint64_t)(2u * s->M) << 32;   // S 2^32
    u->ph = 0;
    u->rem = 0;
    u->den = (uint32_t)den;
    u->step_int = (uint32_t)(num / den);
    u->step_rem = (uint32_t)(num % den);
}
