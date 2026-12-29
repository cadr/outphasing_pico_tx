// rtgen.h - real-time LINC branch generator (pure C, no Pico SDK).
//
//   * Output: HSTX 288 Msps, 40 samples per 7.2 MHz carrier cycle ("window"),
//     PLANAR words: word k = A[16k..16k+15] | B[16k..16k+15] << 16 (sample s of a
//     branch in bit s of its halfword). HSTX CSR SHIFT=2 (output.c).
//   * Baseband: one branch phase pair (uint32 turns) per SEGMENT of 64 windows
//     (112.5 kS/s), interpolated linearly per window, with an edge-time
//     correction folded into the segment start/step (A, B).
//   * Quantizer: first-order error feedback with one rounding per window, a
//     carry: {X2, phi} = tau * 80; i = X2 + carry(e + phi); e += phi.
//   * Rendering: one table lookup per block of 2 windows (80 samples, 5 words)
//     and branch: rtgen_table[2 * (i' + 4 i + 2) + l], l = L + RTGEN_S_ROWS * s.
//   * Duty handling of an odd window's extra half sample (rtgen_duty_t): LEGACY =
//     always the falling edge; ALT (default) = per branch alternately the
//     falling and the rising edge (state bit s, carried in l: it selects the table
//     half, so the kernels are unchanged).
//   * The EF state has a closed form, so each core can render any slot after
//     advancing its own copy of the state over the other core's segments.
//   * Window modes (rtgen_mode_t):
//     K1 = one carrier cycle per window (40 m); K2 = two cycles per 40-sample window
//     (20 m, carrier = 2 x window rate, N = 20), tau in window turns (half the RF
//     phase), the pattern of index i drawn twice at RF index i mod 40; K2S = K2 with
//     the half-sample stagger (cycle 2 at i + 1, the ALT state flips every window).
//     Same table size and layout, same kernels: only the table contents and the
//     per-segment C (segment parameters, closed-form level/duty state) differ.
#ifndef RTGEN_H
#define RTGEN_H

#include <stdbool.h>
#include <stdint.h>

#define RTGEN_N             40u          // samples per window at 288 Msps
#define RTGEN_SEG_SHIFT     6u
#define RTGEN_SEG_WINDOWS   (1u << RTGEN_SEG_SHIFT)        // 64
#define RTGEN_SEG_BLOCKS    (RTGEN_SEG_WINDOWS / 2u)       // 32
#define RTGEN_SEG_WORDS     (RTGEN_SEG_BLOCKS * 5u)        // 160 words per segment
#define RTGEN_SEG_RATE_HZ   112500u      // 7.2 MHz / 64 (at the 144 MHz boot clock)
#define RTGEN_FC_HZ         7200000.0    // grid carrier (window rate) at the 144 MHz boot clock;
                                         // after `tune` the window rate is rtgen_fc_hz()
#define RTGEN_TAU_MASK      (~((1u << RTGEN_SEG_SHIFT) - 1u))
#define RTGEN_E_INIT        0x80000000u  // biased EF error 0.5 = zero error
#define RTGEN_IDX_OFFSET    2u
#define RTGEN_N_IDX         405u         // idx = i' + 4 i + 2 in 0..404
#define RTGEN_S_ROWS        (2u * RTGEN_N_IDX)   // 810: rows of one duty-state half
#define RTGEN_TABLE_ROWS    (2u * RTGEN_S_ROWS)  // 1620 rows, 25920 bytes
#define RTGEN_ALPHA_BITS    10u          // two-tone alpha table: 1024 (+1) entries
#define RTGEN_STREAM_DECIM  2u           // stream rate = segment rate / 2
#define RTGEN_STREAM_RATE_HZ 56250u     // at the 144 MHz boot clock: rtgen_fc_hz() / 128

// Window rate (= grid carrier, clk_hstx / 20) used by the Hz -> step conversions
// below (rtgen_nco_step, rtgen_freq_step). Default RTGEN_FC_HZ (144 MHz boot clock);
// band.c sets it after a PLL retune. The generator itself
// works in samples and windows and never needs it. Set only while live is stopped.
void rtgen_set_fc(double fc_hz);          // = rtgen_set_band(fc_hz, 1)
double rtgen_fc_hz(void);                 // window rate
// Window rate and carrier cycles per window (1: 40 m, K1; 2: 20 m, K2/K2S). The NCO
// step (rtgen_nco_step) is per window in window turns: df / (cycles * window rate).
void rtgen_set_band(double window_hz, uint32_t cycles_per_window);
uint32_t rtgen_cycles_per_window(void);
double rtgen_carrier_hz(void);            // grid carrier = cycles * window rate

// Window mode (see the top). K1 is the default everywhere.
typedef enum { RTGEN_MODE_K1 = 0, RTGEN_MODE_K2 = 1, RTGEN_MODE_K2S = 2 } rtgen_mode_t;
#define RTGEN_TAU_MASK_K2  (~((2u << RTGEN_SEG_SHIFT) - 1u))   // RF tau, 7 LSBs (exact / 2 / 64)
#define RTGEN_D_CLAMP_K2   33000000    // K2 |window step| clamp: <= 2 frac(4 tau) wraps per segment
const char *rtgen_mode_name(rtgen_mode_t m);   // "k1", "k2", "k2s"

// One table row: the 5 halfwords of one branch for one block; w[2] bits 16..31 =
// 16 l' (l' = Lend + RTGEN_S_ROWS s': end level and duty state after the block, as
// the byte offset of the next row's half and level). 16 bytes so that a row address
// is tab + (row << 4).
typedef struct {
    uint32_t w[4];
} rtgen_entry_t;

// Duty handling of the odd half sample.
typedef enum { RTGEN_DUTY_LEGACY = 0, RTGEN_DUTY_ALT = 1 } rtgen_duty_t;

// Fill the block table (RTGEN_TABLE_ROWS rows, 25920 bytes). LEGACY: rows 0..809 are
// for state 0 (s' = 0 always), rows 810.. a copy of them. ALT:
// row 2 (idx + 2) + L + 810 s draws window i in duty state s, window i' in state
// s ^ odd(i), and ends in state s' = s ^ odd(i) ^ odd(i'); an odd window in state 1
// gives its extra half sample to the rising edge.
void rtgen_build_table(rtgen_entry_t *tab, rtgen_duty_t duty);
// The same for any window mode (K1: rtgen_build_table). K2 / K2S: the 40-sample window
// patterns hold two 20-sample cycles; K2S flips the ALT state every window.
void rtgen_build_table_mode(rtgen_entry_t *tab, rtgen_duty_t duty, rtgen_mode_t mode);

// Per-segment interpolation parameters of one branch: window j of the segment
// uses tau_j = A + j * B (mod 2^32).
typedef struct {
    uint32_t a;
    int32_t b;
} rtgen_seg_t;

// Falling-edge window phase of a branch phase theta (uint32 turns).
static inline uint32_t rtgen_theta_to_tau(uint32_t theta) {
    return (0x40000000u - theta) & RTGEN_TAU_MASK;
}

rtgen_seg_t rtgen_segment(uint32_t theta_k, uint32_t theta_k1);

// Carrier offset (continuous phase accumulator): theta gains nco per window and
// 64 k nco at boundary k, outside the wrapped segment difference (no alias at
// |df| > SEG_RATE / 2). Window k of segment k uses the parameters below. The block
// table needs |80 B| < 2^32: |df + baseband frequency| below about 90 kHz.
#define RTGEN_NCO_MAX_HZ 80000.0       // at RTGEN_FC_HZ; at another window rate the limit
                                       // scales with it (rtgen_nco_max_hz): same step range
#define RTGEN_D_CLAMP    53000000      // |window step| clamp (block table range)
rtgen_seg_t rtgen_segment_nco(uint32_t theta_k, uint32_t theta_k1, uint32_t k, int32_t nco);
// Signed theta step per window of a carrier offset df_hz at the current window rate
// (clamped to +-rtgen_nco_max_hz()).
int32_t rtgen_nco_step(double df_hz);
// Same at window rate fc_hz, unclamped.
int32_t rtgen_nco_step_at(double df_hz, double fc_hz);
double rtgen_nco_max_hz(void);        // RTGEN_NCO_MAX_HZ * rtgen_fc_hz() / RTGEN_FC_HZ

// Large-offset edge-time correction with
// |nco| >= RTGEN_WRAP_MIN_NCO (|offset| >= 4 kHz), tau steps down by `step` =
// |dtau| >> 1 at each block where frac(2 tau) has wrapped inside the segment (at
// most 2). Runs of blocks between the steps: n0 | n1 << 8 | n2 << 16, n0 + n1 +
// n2 = 32 (runs == 32: no wrap, the plain kernel applies). The kernels stop at the
// first zero byte.
#define RTGEN_WRAP_MIN_NCO 2386093     // rtgen_nco_step(4000.0)
typedef struct {
    uint32_t runs;
    uint32_t step;
} rtgen_wrap_t;
#define RTGEN_NO_WRAP RTGEN_SEG_BLOCKS
static inline bool rtgen_wrap_enabled(int32_t nco) {
    uint32_t a = nco < 0 ? 0u - (uint32_t)nco : (uint32_t)nco;
    return a >= (uint32_t)RTGEN_WRAP_MIN_NCO;
}
// Any window mode: K2 steps are in window turns (half the RF phase), so the 4 kHz
// threshold is half the step.
static inline bool rtgen_wrap_enabled_mode(int32_t nco, rtgen_mode_t mode) {
    uint32_t a = nco < 0 ? 0u - (uint32_t)nco : (uint32_t)nco;
    return a >= ((uint32_t)RTGEN_WRAP_MIN_NCO >> (mode != RTGEN_MODE_K1));
}
rtgen_seg_t rtgen_segment_wrap(uint32_t theta_k, uint32_t theta_k1, uint32_t k, int32_t nco,
                               rtgen_wrap_t *w);

// Closed form: EF error change over a segment, 80 * (64 A + 2016 B) mod 2^32.
static inline uint32_t rtgen_e_increment(rtgen_seg_t s) {
    return 80u * (RTGEN_SEG_WINDOWS * s.a +
                  (uint32_t)s.b * (RTGEN_SEG_WINDOWS * (RTGEN_SEG_WINDOWS - 1u) / 2u));
}

// Level after a segment (end level of its last window), given the error after it
// (legacy duty; the closed form in rtgen_advance also handles ALT).
uint32_t rtgen_level_after(rtgen_seg_t s, uint32_t e_end);

// Sum of the window phases of a segment, 64 A + 2016 B (mod 2^32; minus the wrap
// steps in large-offset mode). e changes by 80 times it, and the parity of the odd
// windows (the flips of the ALT duty state) is bit 32 of (uint64_t)e + 80 * sum.
static inline uint32_t rtgen_tau_sum(rtgen_seg_t s) {
    return RTGEN_SEG_WINDOWS * s.a + (uint32_t)s.b * (RTGEN_SEG_WINDOWS * (RTGEN_SEG_WINDOWS - 1u) / 2u);
}

// Start level of the first window of a stream (no previous window).
uint32_t rtgen_first_level(uint32_t a, uint32_t e);

// Render one segment of one branch. out = first halfword of this branch in the
// segment's first word (uint16 index 0 for branch A, 1 for branch B); writes
// every other halfword (RTGEN_SEG_WORDS of them). Updates *e and *l (the level
// state l = L + RTGEN_S_ROWS s; the table carries s, the kernels never look at it).
void rtgen_branch_segment(const rtgen_entry_t *tab, uint16_t *out, rtgen_seg_t s,
                          uint32_t *e, uint32_t *l);

typedef void (*rtgen_kernel_t)(const rtgen_entry_t *tab, uint16_t *out, rtgen_seg_t s,
                               uint32_t *e, uint32_t *l);

// Same with the wrap steps of *w (large-offset mode; any runs, also 32).
void rtgen_branch_runs(const rtgen_entry_t *tab, uint16_t *out, rtgen_seg_t s,
                       uint32_t *e, uint32_t *l, const rtgen_wrap_t *w);
typedef void (*rtgen_runs_kernel_t)(const rtgen_entry_t *tab, uint16_t *out, rtgen_seg_t s,
                                    uint32_t *e, uint32_t *l, const rtgen_wrap_t *w);

// Both branches of a segment in one pass (the M33 version stores whole words).
// Runs of blocks: before run r, tau_a -= sub_a and tau_b -= sub_b; n == 0 ends the
// list (one run of RTGEN_SEG_BLOCKS without a wrap). Same output, e and L as
// rtgen_branch_segment / rtgen_branch_runs on each branch.
typedef struct {
    uint32_t n, sub_a, sub_b;
} rtgen_run_t;
typedef struct {               // field order: rtgen_m33.S loads it with one LDM
    uint32_t l_a, l_b;         // in and out (level state L + RTGEN_S_ROWS s)
    uint32_t e_a, e_b;         // in and out
    uint32_t a_a, a_b;         // rtgen_seg_t a of each branch
    int32_t b_a, b_b;          // rtgen_seg_t b of each branch
    const rtgen_run_t *runs;
} rtgen_pair_t;
#define RTGEN_PAIR_MAX_RUNS 6u // 5 runs + the end mark
extern const rtgen_run_t rtgen_runs_whole[2];   // { {32, 0, 0}, {0} }
void rtgen_pair(const rtgen_entry_t *tab, uint32_t *out, rtgen_pair_t *p);
typedef void (*rtgen_pair_kernel_t)(const rtgen_entry_t *tab, uint32_t *out, rtgen_pair_t *p);
// Merged run list of two branches' wrap steps; false if a list is malformed (its
// runs do not add up to RTGEN_SEG_BLOCKS): then use the per-branch kernels.
bool rtgen_merge_runs(rtgen_run_t r[RTGEN_PAIR_MAX_RUNS], const rtgen_wrap_t *wa,
                      const rtgen_wrap_t *wb);
// Word 3 of every row = tab + 64 + (w[2] >> 16) = tab + 64 + 16 l' (row base of the
// next block's level and duty state), used by rtgen_pair_m33. rtgen_build_table
// leaves it 0; call this after it.
void rtgen_link_table(rtgen_entry_t *tab);

#if defined(__ARM_ARCH_8M_MAIN__)
// rtgen_pair on the M33 (rtgen_m33.S); needs rtgen_link_table.
void rtgen_pair_m33(const rtgen_entry_t *tab, uint32_t *out, rtgen_pair_t *p);
// Hand-scheduled Cortex-M33 twin of rtgen_branch_segment (rtgen_m33.S).
void rtgen_branch_segment_m33(const rtgen_entry_t *tab, uint16_t *out, rtgen_seg_t s,
                              uint32_t *e, uint32_t *l);
void rtgen_branch_runs_m33(const rtgen_entry_t *tab, uint16_t *out, rtgen_seg_t s,
                           uint32_t *e, uint32_t *l, const rtgen_wrap_t *w);
#endif

// ---------------------------------------------------------------------------
// Baseband sources: branch phases (uint32 turns) at segment boundary k.

typedef enum {
    RTGEN_SRC_TONE = 0, RTGEN_SRC_TWOTONE = 1, RTGEN_SRC_IDLE = 2,
    RTGEN_SRC_TWOTONE_B = 3    // TWOTONE with branch trims: own branch-B table
} rtgen_src_kind_t;

typedef struct {
    rtgen_src_kind_t kind;
    uint32_t phase0;           // common phase at k = 0
    uint32_t dphi;             // common phase step per segment (two's complement)
    uint32_t alpha;            // TONE: arccos(level) in turns (branch A: th_a = phi + alpha)
    uint32_t dpsi;             // TWOTONE: envelope phase step per segment
    uint32_t *alpha_tab;       // TWOTONE: arccos(level cos psi), 2^ALPHA_BITS + 1 entries
    // Branch trims (live_set_trim), with the skew
    // offset folded in (th_b = phi - alpha_b): no extra work per segment. Untrimmed:
    // alpha_b = alpha.
    uint32_t alpha_b;          // TONE/IDLE: branch-B angle minus the skew offset
    uint32_t *alpha_tab_b;     // TWOTONE_B: branch-B table (gain trim) minus the skew offset
} rtgen_source_t;

// Per-segment phase step of baseband frequency f_hz (signed; LSB tone f -> -f) at
// the current segment rate rtgen_fc_hz() / 64.
uint32_t rtgen_freq_step(double f_hz);
// arccos(a) in uint32 turns (a clipped to [-1, 1]).
uint32_t rtgen_alpha(double a);

// level * exp(j 2 pi f t): f = -audio for LSB. level in [0, 1].
void rtgen_source_tone(rtgen_source_t *src, double f_hz, double level);

// Branch gain trim: branch angles for a signed envelope a when branch B's actual
// amplitude is gain_b times A's (th_a = phi + *al_a, th_b = phi - *al_b give
// 0.5 (e^{j th_a} + gain_b e^{j th_b}) = (1 + gain_b) / 2 * a e^{j phi}). Exact for
// |a| > |1 - g| / (1 + g); below (unreachable) the plain arccos(a). gain_b == 1:
// both equal rtgen_alpha(a).
void rtgen_trim_alphas(double a, double gain_b, uint32_t *al_a, uint32_t *al_b);
// Skew trim: branch-B phase offset (uint32 turns) for a time offset skew_ps of
// branch B (positive = B later; -tau cancels a hardware B delay tau) at the output
// carrier f_hz: theta_B -= 2 pi f skew.
uint32_t rtgen_skew_off(double skew_ps, double f_hz);
// rtgen_source_tone / _twotone with the branch trims: gain_b and the skew's branch-B
// phase offset off_b (rtgen_skew_off), th_b = phi - alpha_B + off_b. With a trim
// (gain_b != 1 or off_b != 0) the two-tone fills alpha_tab_b ((1 << RTGEN_ALPHA_BITS)
// + 1 entries) as its own branch-B table (kind TWOTONE_B); without, alpha_tab_b may
// be NULL and the source is the untrimmed one, bit for bit.
void rtgen_source_tone_trim(rtgen_source_t *src, double f_hz, double level, double gain_b,
                            uint32_t off_b);
void rtgen_source_twotone_trim(rtgen_source_t *src, double f1_hz, double f2_hz, double level,
                               double gain_b, uint32_t off_b, uint32_t *alpha_tab,
                               uint32_t *alpha_tab_b);
// level/2 * (exp(j 2 pi f1 t) + exp(j 2 pi f2 t)) (peak |z| = level).
// alpha_tab must hold (1 << RTGEN_ALPHA_BITS) + 1 entries.
void rtgen_source_twotone(rtgen_source_t *src, double f1_hz, double f2_hz, double level,
                          uint32_t *alpha_tab);
// Zero envelope (branches antiphase) at common phase phi.
void rtgen_source_idle(rtgen_source_t *src, uint32_t phi);
void rtgen_source_theta(const rtgen_source_t *src, uint32_t k, uint32_t *th_a, uint32_t *th_b);

// ---------------------------------------------------------------------------
// Stream state of one generator (one per core): closed-form EF state of both
// branches at segment boundary k.

typedef void (*rtgen_theta_fn)(void *ctx, uint32_t k, uint32_t *th_a, uint32_t *th_b);

typedef struct {
    rtgen_kernel_t kernel;     // rtgen_branch_segment (default) or the M33 version
    rtgen_runs_kernel_t runs_kernel;   // rtgen_branch_runs (default) or the M33 version
    rtgen_pair_kernel_t pair_kernel;   // rtgen_pair (default) or rtgen_pair_m33
    uint32_t k;                // next segment (its start boundary)
    uint32_t th_a, th_b;       // theta at boundary k
    uint32_t e_a, e_b;         // EF error at the start of segment k
    uint32_t l_a, l_b;         // level state before segment k, L + RTGEN_S_ROWS s
                               // (0xFF: not known yet)
    int32_t nco;               // carrier offset step per window (0: none; set after init)
    rtgen_duty_t duty;         // must match the table (default RTGEN_DUTY_ALT; set after
                               // init): the closed form tracks s only for ALT
    bool wrap_ok;              // allow the large-offset wrap correction (default true;
                               // live.c clears it for the stream, see rtgen_wrap_t)
    rtgen_mode_t mode;         // window mode, must match the table (default K1; set
                               // after init)
} rtgen_state_t;

void rtgen_state_init(rtgen_state_t *st, rtgen_theta_fn fn, void *ctx);

// Process n_seg segments: render them into out (n_seg * RTGEN_SEG_WORDS words)
// or, with out == NULL, only advance the closed-form state.
void rtgen_advance(rtgen_state_t *st, const rtgen_entry_t *tab, rtgen_theta_fn fn, void *ctx,
                   uint32_t n_seg, uint32_t *out);

// rtgen_theta_fn for a rtgen_source_t (ctx = the source).
void rtgen_source_fn(void *ctx, uint32_t k, uint32_t *th_a, uint32_t *th_b);

// ---------------------------------------------------------------------------
// Stream: the voice chain delivers uint16 branch phases at half the segment rate
// (56.25 kS/s); the upsampler doubles the rate with a 4-tap midpoint interpolator,
// mid = (-t0 + 9 t1 + 9 t2 - t3) / 16, evaluated on unwrapped phase differences.
// Entry 2j = t_j, entry 2j+1 = mid(t_{j-1}, t_j, t_{j+1}, t_{j+2}) (t_{-1} = t_0).

typedef struct {
    uint32_t h[3];             // last three samples (uint32 turns)
    uint32_t n;                // samples pushed so far
} rtgen_upsampler_t;

static inline void rtgen_upsampler_init(rtgen_upsampler_t *u) {
    u->h[0] = u->h[1] = u->h[2] = 0;     // never read before written (n < 3); keeps gcc quiet
    u->n = 0;
}

uint32_t rtgen_midpoint(uint32_t t0, uint32_t t1, uint32_t t2, uint32_t t3);

// Push sample t_n (uint32 turns; uint16 << 16 from the wire). Returns the number
// of entries written to out: 0 for n < 2, else 2 (entries 2j and 2j+1, j = n - 2).
uint32_t rtgen_upsample_push(rtgen_upsampler_t *u, uint32_t t, uint32_t out[2]);

// The same for a wire sample w (t = w << 16), inline and in 32-bit arithmetic (the
// on-Pico voice path, live_stream_push_n). With t = w 2^16 every difference is
// d = D 2^16 with |D| <= 2^15, so num = 2^16 (D1 + 8 D2 - D3) and num >> 4 =
// 2^12 (D1 + 8 D2 - D3) exactly, |.| < 2^31: rtgen_midpoint's int64 result, bit for
// bit.
static inline uint32_t rtgen_upsample_push_wire(rtgen_upsampler_t *u, uint16_t w, uint32_t out[2]) {
    uint32_t t = (uint32_t)w << 16;
    uint32_t n = u->n++;
    uint32_t written = 0;
    if (n >= 2) {
        uint32_t tj = u->h[1];                           // t_{n-2}
        uint32_t tjm1 = n >= 3 ? u->h[0] : tj;           // t_{n-3}, or t_0 for j = 0
        int32_t d1 = (int32_t)(tj - tjm1) >> 16, d2 = (int32_t)(u->h[2] - tj) >> 16;
        int32_t d3 = (int32_t)(t - u->h[2]) >> 16;
        out[0] = tj;
        out[1] = tj + ((uint32_t)(d1 + 8 * d2 - d3) << 12);
        written = 2;
    }
    u->h[0] = u->h[1];
    u->h[1] = u->h[2];
    u->h[2] = t;
    return written;
}

// m interleaved wire pairs (th_a, th_b) through the branch upsamplers ua and ub
// (pushed together, so ua->n == ub->n): entries to ea / eb (>= 2 m each). Returns the
// entries per branch. Same entries as rtgen_upsample_push_wire pair by pair; once
// both hold three samples the loop keeps their histories in registers.
static inline uint32_t rtgen_upsample_wire_block(rtgen_upsampler_t *ua, rtgen_upsampler_t *ub,
                                                 const uint16_t *pairs, uint32_t m, uint32_t *ea,
                                                 uint32_t *eb) {
    uint32_t ne = 0, i = 0;
    for (; i < m && ua->n < 3u; ++i) {
        uint32_t na = rtgen_upsample_push_wire(ua, pairs[2u * i], &ea[ne]);
        rtgen_upsample_push_wire(ub, pairs[2u * i + 1u], &eb[ne]);
        ne += na;
    }
    if (i == m) return ne;
    const uint32_t i0 = i;
    uint32_t a0 = ua->h[0], a1 = ua->h[1], a2 = ua->h[2];
    uint32_t b0 = ub->h[0], b1 = ub->h[1], b2 = ub->h[2];
    for (; i < m; ++i) {
        uint32_t ta = (uint32_t)pairs[2u * i] << 16, tb = (uint32_t)pairs[2u * i + 1u] << 16;
        int32_t da = ((int32_t)(a1 - a0) >> 16) + 8 * ((int32_t)(a2 - a1) >> 16) - ((int32_t)(ta - a2) >> 16);
        int32_t db = ((int32_t)(b1 - b0) >> 16) + 8 * ((int32_t)(b2 - b1) >> 16) - ((int32_t)(tb - b2) >> 16);
        ea[ne] = a1;
        ea[ne + 1u] = a1 + ((uint32_t)da << 12);
        eb[ne] = b1;
        eb[ne + 1u] = b1 + ((uint32_t)db << 12);
        ne += 2u;
        a0 = a1; a1 = a2; a2 = ta;
        b0 = b1; b1 = b2; b2 = tb;
    }
    ua->h[0] = a0; ua->h[1] = a1; ua->h[2] = a2;
    ub->h[0] = b0; ub->h[1] = b1; ub->h[2] = b2;
    ua->n += m - i0;         // as one rtgen_upsample_push_wire per sample
    ub->n += m - i0;
    return ne;
}

// Zero-envelope fade used when the stream runs dry: one step of the branch pair
// toward alpha = 1/4 turn at constant common phase (deterministic, so both cores
// see the same values).
void rtgen_fade_step(uint32_t *th_a, uint32_t *th_b);

#endif
