// live.c - real-time LINC generation (see live.h, rtgen.h).
//
// Ring: OUTPUT_RING_SLOTS (16) slots of LIVE_SLOT_WORDS (640) planar words in the
// output RAM buffer, played gaplessly by output_start_ring(). Slot p (p = 0, 1, ...)
// lives at ring index p % 16.
//
// Work split ("time split"): slot p belongs to core 0 if p < LIVE_PREFILL or bit
// (p % 16) of s_split_mask is set, else to core 1 (split n/16, evenly spread). Each core keeps its OWN
// generator state (rtgen_state_t) and walks every slot in order: it renders its own
// slots and only advances the closed-form EF state over the other core's slots
// (rtgen_advance(.., NULL)), so the cores never exchange state.
//
// Core 1 runs a busy loop. Core 0 renders from a lowest-priority user IRQ, kicked
// by the DMA slot IRQ, so a long command (e.g. `status` printing over USB) cannot
// stall generation -- but that IRQ is DUTY-CAPPED: a token bucket lets it use at
// most LIVE_IRQ_DUTY_PCT % of core 0 over time (burst LIVE_IRQ_BURST_US). Thread
// mode therefore always keeps >= 20 % of core 0 for the voice chain, USB, commands and
// the watchdog feed, whatever the load. Thread mode also helps: live_poll() (main loop)
// renders at most one slot per call with the IRQ masked, and runs the overload guard, which stops
// live generation if underruns stay above LIVE_GUARD_PCT % of the slots. So
// overload always ends as counted underruns/skips and, if sustained, a clean stop.
//
// The DMA slot IRQ (DMA_IRQ_0, high priority, short) counts played slots and
// detects underruns: when slot c starts playing, its ready tag must be c + 1.
//
// A core renders slot p only when it is free (p <= consumed + 15) and not already
// being played (p > consumed); if the DMA has already passed it, it is skipped.
#include "live.h"

#include <limits.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "pico/multicore.h"
#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "hardware/irq.h"
#include "hardware/sync.h"
#include "hardware/structs/m33.h"
#include "hardware/structs/xip_ctrl.h"

#include "output.h"

#define NSLOT OUTPUT_RING_SLOTS
#define CORE1_STOP_TIMEOUT_US 20000u
#define CORE1_START_TIMEOUT_US 5000u  // core 1 prefill wait (normally ~0.3 ms)
#define LIVE_PREFILL_CORE1 4u         // slots past LIVE_PREFILL core 1 walks before the DMA starts
#define STREAM_MARGIN 64u       // FIFO entries kept free beyond the slowest reader

static_assert(LIVE_SLOT_WORDS % OUTPUT_WORD_MULTIPLE == 0, "slot must be a multiple of 5 words");
static_assert(NSLOT * LIVE_SLOT_WORDS + 2u * LIVE_STREAM_FIFO <= OUTPUT_MAX_WORDS,
              "ring + stream FIFO must fit in the output buffer");
static_assert((LIVE_STREAM_FIFO & (LIVE_STREAM_FIFO - 1u)) == 0, "FIFO size must be a power of 2");

// Block table (25920 bytes, .bss = striped SRAM: the render path never reads XIP).
// Built for the window mode of the band (s_tab_mode); a band change (`tune`, 40 m <->
// 20 m) rebuilds it in place (~22 ms, live_prepare_table).
static rtgen_entry_t s_tab[RTGEN_TABLE_ROWS] __attribute__((aligned(32)));
static rtgen_mode_t s_tab_mode;                // what s_tab holds now
static uint32_t *s_ptrs[NSLOT] __attribute__((aligned(OUTPUT_RING_PTRS_ALIGN)));
static uint32_t *s_ring;        // NSLOT * LIVE_SLOT_WORDS words in the output buffer
static uint32_t *s_fifo;        // LIVE_STREAM_FIFO (a, b) pairs, after the ring

static rtgen_source_t s_src;
// Branch trims (live_set_trim): settings, applied at every live start (so they persist
// across `tune`: the skew's phase offset is recomputed for the new carrier there).
static double s_gain_b = 1.0, s_skew_ps = 0.0;
static uint32_t s_off_b;                       // skew offset of the running generation
static rtgen_theta_fn s_fn;
static void *s_ctx;

typedef struct {
    rtgen_state_t st;
    uint32_t p;                 // next slot to process
    uint64_t busy_us;
    uint32_t max_us;
} worker_t;

static worker_t s_w[2];
static volatile uint32_t s_consumed;          // slots completed by the DMA
static volatile uint32_t s_ready[NSLOT];      // p + 1 once slot p is written
static volatile uint32_t s_underruns, s_skipped;
// Diagnostics: IRQs that covered more than one slot completion,
// slots whose ready tag was set after the DMA had already started them (true
// underruns, whatever slot_done saw), and the minimum lead (us) per core between a
// slot becoming ready and the DMA starting it.
static volatile uint32_t s_merged, s_late_ready;
static volatile int32_t s_min_lead_us[2];
static volatile uint32_t s_pos_race;          // position reads the old order got wrong
// First late-ready event of the run, one record per core (each written only by
// its own core: no mixed records), printed by `status`.
typedef struct {
    uint32_t valid, p, cur, idx, words_in, c0, c1, t_ms;
    int32_t lead_us;
} late_rec_t;
static volatile late_rec_t s_late_first[2];
static volatile bool s_dma_running;
static volatile bool s_live;
static volatile bool s_core1_run, s_core1_active;
static uint32_t s_active16 = 8;                // core 0's slots out of every 16
static int32_t s_nco;                          // carrier offset step per window
static double s_offset_hz;
// HSTX words per ms (one 32-bit word per 8 clk_hstx cycles): 18000 at 144 MHz. Only
// for the min-lead diagnostic (us); set by live_clock_changed after a retune.
static uint32_t s_words_per_ms = LIVE_WORDS_PER_US * 1000u;
static uint32_t s_t0_us;
static int s_render_irq = -1;
static int32_t s_irq_tokens_us;               // render IRQ token bucket (us of work)
static uint32_t s_irq_last_us;

// Overload guard (core 0, live_poll): window of LIVE_GUARD_WINDOW_US.
static bool s_guard = true;
static uint32_t s_guard_t0, s_guard_slots0, s_guard_under0, s_guard_bad;
static uint32_t s_sus_t0, s_sus_under0, s_sus_bad;   // sustained-rate condition
static bool s_sus_armed;                              // past the start-up grace time
static bool s_overload_sustained;
static volatile bool s_overload_stopped;
static uint32_t s_overload_under, s_overload_slots;

// In RAM, not flash: core 1 reads it every step and must never wait for XIP.
static uint32_t __not_in_flash("live") s_split_mask = 0x5555u;

// Stream FIFO state (guarded by s_lock).
static spin_lock_t *s_lock;
// The entry indices s_wr and s_up_idx, like the generators' segment index k, are
// uint32 and wrap after 2^32 entries (10.6 h at 112.5 kS/s): they are only ever
// compared as signed differences (live_before) and used modulo the FIFO size, so
// the wrap is seamless (the rtgen core's use of k is wrap-safe too: rtgen.c
// segment_params takes k modulo 2^32). The sample counts (received, credit)
// are 64-bit and never wrap.
static volatile uint32_t s_wr;                // entries written (real or synthesised)
static uint32_t s_up_idx;                     // next upsampler entry index
static rtgen_upsampler_t s_up_a, s_up_b;
static volatile uint32_t s_starved;
static uint32_t s_resyncs, s_resync_entries;    // live_stream_push_n resyncs (thread only)
static uint64_t s_received;                   // wire pairs received (thread context only)
static uint64_t s_min_k64;                    // stream_min_k() extended to 64 bits
static volatile bool s_fifo_empty;            // nothing written since live_stream_reset
static volatile bool s_stream_ended;
static volatile uint32_t s_generation;        // live starts (live_generation)

// a precedes b in wrapping uint32 index order (|a - b| < 2^31 always holds here:
// the indices in use are at most LIVE_STREAM_FIFO apart).
static inline bool live_before(uint32_t a, uint32_t b) { return (int32_t)(a - b) < 0; }

bool live_running(void) { return s_live; }
double live_offset_hz(void) { return s_offset_hz; }

// (Re)build the block table for window mode m. Live generation must be stopped.
static void build_table(rtgen_mode_t m) {
    rtgen_build_table_mode(s_tab, RTGEN_DUTY_ALT, m);
    rtgen_link_table(s_tab);           // word 3: row links for rtgen_pair_m33
    s_tab_mode = m;
}

// Window mode of the current band: K1 on 40 m, K2 on 20 m (two carrier cycles per
// window: rtgen_set_band from band.c).
static rtgen_mode_t window_mode(void) {
    return rtgen_cycles_per_window() == 2u ? RTGEN_MODE_K2 : RTGEN_MODE_K1;
}

void live_prepare_table(void) {
    if (!s_live && s_tab_mode != window_mode()) build_table(window_mode());
}

bool live_set_trim(double gain_b, double skew_ps) {
    if (!(gain_b >= LIVE_TRIM_GAIN_MIN && gain_b <= LIVE_TRIM_GAIN_MAX) ||
        !(fabs(skew_ps) <= LIVE_TRIM_SKEW_MAX_PS))
        return false;
    s_gain_b = gain_b;
    s_skew_ps = skew_ps;
    return true;
}

double live_trim_gain_b(void) { return s_gain_b; }
double live_trim_skew_ps(void) { return s_skew_ps; }

// Branch-B phase offset of the skew trim at the output carrier (window rate + offset).
uint32_t live_trim_off_b(void) { return rtgen_skew_off(s_skew_ps, rtgen_carrier_hz() + s_offset_hz); }

bool live_set_offset(double hz) {
    if (!(fabs(hz) <= rtgen_nco_max_hz())) return false;
    s_offset_hz = hz;
    s_nco = rtgen_nco_step(hz);   // takes effect at the next start
    return true;
}

// After a PLL retune (band.c, rtgen_set_fc): the same offset in Hz is another step
// per window. Clamped to the new limit (it scales with the window rate).
void live_clock_changed(void) {
    double mx = rtgen_nco_max_hz();
    if (s_offset_hz > mx) s_offset_hz = mx;
    if (s_offset_hz < -mx) s_offset_hz = -mx;
    s_nco = rtgen_nco_step(s_offset_hz);
    s_words_per_ms = clock_get_hz(clk_hstx) / 8000u;
}

// ---------------------------------------------------------------------------
// Slot bookkeeping

static inline uint32_t slot_owner(uint32_t p) {
    if (p < LIVE_PREFILL) return 0;
    return ((s_split_mask >> (p & 15u)) & 1u) ? 0u : 1u;
}

// Playback position from the DMA read address: the ring slot the DMA is reading
// (or, exactly at a boundary, about to read; both mean "slot idx has started").
static inline uint32_t dma_slot_index(void) {
    uint32_t off = output_read_addr() - (uint32_t)(uintptr_t)s_ring;
    return (off / (LIVE_SLOT_WORDS * 4u)) & (NSLOT - 1u);   // off == ring end -> 0
}

// Unwrapped number of the slot the DMA is playing now (>= s_consumed).
static inline uint32_t dma_slot_now(void) {
    uint32_t c = s_consumed;
    return c + ((dma_slot_index() - c) & (NSLOT - 1u));
}

// DMA_IRQ_0, one call per pending IRQ, which may stand for several completions
// (interrupts off for more than one 35.6 us slot): s_consumed follows the DMA read
// address, not the IRQ count.
static void __attribute__((noinline)) __not_in_flash_func(slot_done)(void) {
    uint32_t c = s_consumed;
    uint32_t d = (dma_slot_index() - c) & (NSLOT - 1u);   // 0: already accounted
    if (d > 1u) s_merged = s_merged + (d - 1u);
    for (; d; --d) {
        ++c;
        if (s_ready[c % NSLOT] != c + 1u) s_underruns = s_underruns + 1u;
    }
    s_consumed = c;
    if (s_render_irq >= 0) irq_set_pending((uint)s_render_irq);
}

// One unit of work for a core. Returns false if it has to wait for a free slot.
static bool __not_in_flash_func(worker_step)(worker_t *w, uint32_t core) {
    uint32_t p = w->p;
    if (slot_owner(p) != core) {
        rtgen_advance(&w->st, s_tab, s_fn, s_ctx, LIVE_SLOT_SEGS, NULL);
        w->p = p + 1u;
        return true;
    }
    uint32_t c = s_dma_running ? dma_slot_now() : s_consumed;
    // Slot numbers wrap after 2^32 slots (42.4 h): compare as signed differences.
    if (live_before(c + NSLOT - 1u, p)) return false;   // p > c + 15: still queued
    if (s_dma_running && !live_before(c, p)) {          // p <= c: too late, DMA on it or past it
        s_skipped = s_skipped + 1u;
        rtgen_advance(&w->st, s_tab, s_fn, s_ctx, LIVE_SLOT_SEGS, NULL);
        w->p = p + 1u;
        return true;
    }
    uint32_t t0 = time_us_32();
    rtgen_advance(&w->st, s_tab, s_fn, s_ctx, LIVE_SLOT_SEGS, s_ring + (p % NSLOT) * LIVE_SLOT_WORDS);
    __dmb();
    s_ready[p % NSLOT] = p + 1u;
    if (s_dma_running) {
        // Lead: time until the DMA starts slot p (negative: it already has).
        // Read s_consumed BEFORE the read address. s_consumed never runs ahead of
        // the DMA, so idx - c (mod 16) is the true advance since c. The opposite
        // order breaks when slot_done runs between the two reads: idx - c wraps to 15.
        // s_pos_race counts the cases where it would have given another cur.
        uint32_t c0 = s_consumed;
        uint32_t ra = output_read_addr() - (uint32_t)(uintptr_t)s_ring;
        uint32_t c1 = s_consumed;
        uint32_t idx = (ra / (LIVE_SLOT_WORDS * 4u)) & (NSLOT - 1u);
        uint32_t cur = c0 + ((idx - c0) & (NSLOT - 1u));
        if (c1 + ((idx - c1) & (NSLOT - 1u)) != cur) s_pos_race = s_pos_race + 1u;
        uint32_t words_in = (ra / 4u) % LIVE_SLOT_WORDS;
        int32_t lead = (int32_t)(p - cur) * (int32_t)LIVE_SLOT_WORDS - (int32_t)words_in;
        lead = lead * 1000 / (int32_t)s_words_per_ms;
        if (!live_before(cur, p)) {          // p <= cur
            s_late_ready = s_late_ready + 1u;
            volatile late_rec_t *r = &s_late_first[core];
            if (!r->valid) {
                r->p = p;
                r->cur = cur;
                r->idx = idx;
                r->words_in = words_in;
                r->c0 = c0;
                r->c1 = c1;
                r->lead_us = lead;
                r->t_ms = (time_us_32() - s_t0_us) / 1000u;
                __dmb();
                r->valid = 1u;
            }
        }
        if (lead < s_min_lead_us[core]) s_min_lead_us[core] = lead;
    }
    uint32_t dt = time_us_32() - t0;
    w->busy_us += dt;
    if (dt > w->max_us) w->max_us = dt;
    w->p = p + 1u;
    return true;
}

static void guard_stop(bool sustained) {
    s_overload_under = s_underruns;
    s_overload_slots = s_consumed;
    s_overload_sustained = sustained;
    live_stop();
    s_overload_stopped = true;
}

static void guard_check(void) {
    uint32_t now = time_us_32();
    if (!s_sus_armed) {
        if (now - s_t0_us >= LIVE_GUARD_GRACE_US) {
            s_sus_armed = true;
            s_sus_t0 = now;
            s_sus_under0 = s_underruns;
        }
    } else if (now - s_sus_t0 >= LIVE_GUARD_SUSTAIN_US) {
        uint32_t under = s_underruns - s_sus_under0;
        s_sus_t0 = now;
        s_sus_under0 += under;
        s_sus_bad = under ? s_sus_bad + 1u : 0u;
        if (s_sus_bad >= LIVE_GUARD_SUSTAIN_WINDOWS && s_guard) {
            guard_stop(true);
            return;
        }
    }
    if (now - s_guard_t0 < LIVE_GUARD_WINDOW_US) return;
    uint32_t slots = s_consumed - s_guard_slots0, under = s_underruns - s_guard_under0;
    s_guard_t0 = now;
    s_guard_slots0 += slots;
    s_guard_under0 += under;
    if (slots && under * 100u > slots * LIVE_GUARD_PCT) {
        if (++s_guard_bad >= LIVE_GUARD_WINDOWS && s_guard) guard_stop(false);
    } else {
        s_guard_bad = 0;
    }
}

// Core 0's render IRQ (lowest priority). Earns LIVE_IRQ_DUTY_PCT us of work per
// us of wall time (capped at LIVE_IRQ_BURST_US) and spends the time its work
// takes, so its long-run duty is <= LIVE_IRQ_DUTY_PCT % even at overload.
static void __attribute__((noinline)) __not_in_flash_func(render_irq_handler)(void) {
    if (!s_live) return;
    uint32_t now = time_us_32();
    uint32_t el = now - s_irq_last_us;   // since the previous ENTRY: work time earns too
    s_irq_last_us = now;
    if (el > 2u * LIVE_IRQ_BURST_US) el = 2u * LIVE_IRQ_BURST_US;
    int32_t tok = s_irq_tokens_us + (int32_t)(el * LIVE_IRQ_DUTY_PCT / 100u);
    if (tok > (int32_t)LIVE_IRQ_BURST_US) tok = (int32_t)LIVE_IRQ_BURST_US;
    for (uint32_t i = 0; i < 2u * NSLOT && tok > 0; ++i) {
        if (!worker_step(&s_w[0], 0)) break;
        uint32_t t = time_us_32();
        tok -= (int32_t)(t - now);
        now = t;
    }
    s_irq_tokens_us = tok;
}

// Core 0's share from thread mode: at most one slot rendered per call (~40 us),
// with the render IRQ masked so the two never run worker_step concurrently.
void __not_in_flash_func(live_poll)(void) {
    if (!s_live) return;
    irq_set_enabled((uint)s_render_irq, false);
    for (uint32_t i = 0; i < 2u * NSLOT && s_live; ++i) {
        uint32_t p = s_w[0].p;
        bool render = slot_owner(p) == 0u && !(s_dma_running && !live_before(s_consumed, p));
        if (!worker_step(&s_w[0], 0)) break;
        if (render) break;
    }
    irq_set_enabled((uint)s_render_irq, true);
    guard_check();
}

// ---------------------------------------------------------------------------
// Core-0 load accounting (`status`)
//
// DWT CYCCNT (core 0's) around the two live IRQ handlers and the thread-mode
// live_poll, plus thread-mode time reported by the on-chip voice source
// (live_account_thread). The IRQ wrappers only add to wrapping 32-bit counters (a
// few cycles per IRQ); live_account_fold (thread mode, every background() pass and
// before each status print) folds them into 64-bit totals and samples the XIP cache
// counters (32-bit saturating in hardware: folded every <= 100 ms). The wrappers live
// in SRAM after all .time_critical code (.after_data), so the render kernels'
// addresses do not move; the handlers themselves are unchanged (noinline).
#define LIVE_LATE_RAM __attribute__((section(".after_data.live_acct")))
#define XIP_FOLD_US 100000u

static volatile uint32_t s_acct_render32, s_acct_dma32;   // IRQ cycles, wrapping (IRQ-written)
static uint32_t s_fold_render32, s_fold_dma32;
static uint64_t s_acct_render, s_acct_dma, s_acct_poll, s_acct_thread;
static uint64_t s_acct_t0_us;
static uint64_t s_xip_hit, s_xip_acc;
static uint32_t s_xip_fold_us;

static inline uint32_t cyccnt(void) { return m33_hw->dwt_cyccnt; }

uint32_t live_irq_cycles32(void) { return s_acct_render32 + s_acct_dma32; }

static void LIVE_LATE_RAM slot_done_timed(void) {
    uint32_t t0 = cyccnt();
    slot_done();
    s_acct_dma32 = s_acct_dma32 + (cyccnt() - t0);
}

// The DMA IRQ (higher priority) can preempt the render IRQ: its cycles are taken out.
// Read order (here and in live_poll_timed, pico_voice.c acct_leave): t0 before the IRQ
// count, the IRQ count before t1, so every subtracted IRQ cycle lies inside [t0, t1]
// and the difference never goes negative (a uint32 underflow would add ~2^32).
static void LIVE_LATE_RAM render_irq_timed(void) {
    uint32_t t0 = cyccnt();
    uint32_t d0 = s_acct_dma32;
    render_irq_handler();
    uint32_t d1 = s_acct_dma32;
    uint32_t t1 = cyccnt();
    s_acct_render32 = s_acct_render32 + (t1 - t0 - (d1 - d0));
}

static void xip_fold(void) {
    uint32_t h = xip_ctrl_hw->ctr_hit, a = xip_ctrl_hw->ctr_acc;
    xip_ctrl_hw->ctr_hit = 0;            // write any value: clear
    xip_ctrl_hw->ctr_acc = 0;
    s_xip_hit += h;
    s_xip_acc += a;
}

static void live_account_reset(void) {
    m33_hw->demcr |= M33_DEMCR_TRCENA_BITS;
    m33_hw->dwt_ctrl |= M33_DWT_CTRL_CYCCNTENA_BITS;
    uint32_t save = save_and_disable_interrupts();
    s_fold_render32 = s_acct_render32;
    s_fold_dma32 = s_acct_dma32;
    restore_interrupts(save);
    s_acct_render = s_acct_dma = s_acct_poll = s_acct_thread = 0;
    xip_ctrl_hw->ctr_hit = 0;
    xip_ctrl_hw->ctr_acc = 0;
    s_xip_hit = s_xip_acc = 0;
    s_xip_fold_us = time_us_32();
    s_acct_t0_us = time_us_64();
}

static void live_account_fold(void) {
    uint32_t r = s_acct_render32, d = s_acct_dma32;
    s_acct_render += r - s_fold_render32;
    s_acct_dma += d - s_fold_dma32;
    s_fold_render32 = r;
    s_fold_dma32 = d;
    uint32_t now = time_us_32();
    if (now - s_xip_fold_us >= XIP_FOLD_US) {
        s_xip_fold_us = now;
        xip_fold();
    }
}

void live_account_thread(uint32_t cycles) { s_acct_thread += cycles; }

// live_poll with its thread-mode cycles counted, both live IRQs' taken out (the
// render IRQ is masked inside live_poll, but a pending one runs as live_poll unmasks
// it, still inside this window).
void live_poll_timed(void) {
    if (!s_live) return;
    uint32_t t0 = cyccnt();
    uint32_t i0 = live_irq_cycles32();
    live_poll();
    uint32_t i1 = live_irq_cycles32();
    uint32_t t1 = cyccnt();
    s_acct_poll += t1 - t0 - (i1 - i0);
    live_account_fold();
}

static void get_load(live_load_t *ld) {
    live_account_fold();
    xip_fold();
    s_xip_fold_us = time_us_32();
    double clk = (double)clock_get_hz(clk_sys);
    double el = (double)(time_us_64() - s_acct_t0_us) * 1e-6 * clk;   // cycles since reset
    double k = el > 0.0 ? 100.0 / el : 0.0;
    ld->render_irq_pct = k * (double)s_acct_render;
    ld->dma_irq_pct = k * (double)s_acct_dma;
    ld->poll_pct = k * (double)s_acct_poll;
    ld->thread_pct = k * (double)s_acct_thread;
    ld->other_idle_pct = 100.0 - ld->render_irq_pct - ld->dma_irq_pct - ld->poll_pct - ld->thread_pct;
    ld->seconds = (double)(time_us_64() - s_acct_t0_us) * 1e-6;
    ld->xip_acc = s_xip_acc;
    ld->xip_hit = s_xip_hit;
}

bool live_take_overload(uint32_t *underruns, uint32_t *slots) {
    if (!s_overload_stopped) return false;
    s_overload_stopped = false;
    *underruns = s_overload_under;
    *slots = s_overload_slots;
    return true;
}

void live_set_guard(bool on) { s_guard = on; }
bool live_overload_sustained(void) { return s_overload_sustained; }
bool live_guard(void) { return s_guard; }

static volatile uint32_t s_core1_msplim;   // core 1's MSPLIM as core 1 sees it (`status`)

static void __not_in_flash_func(core1_main)(void) {
    uint32_t lim;
    __asm volatile("mrs %0, msplim" : "=r"(lim));
    s_core1_msplim = lim;
    s_core1_active = true;
    while (s_core1_run)
        if (!worker_step(&s_w[1], 1)) tight_loop_contents();
    s_core1_active = false;
    while (true) __wfe();
}

// ---------------------------------------------------------------------------
// Start / stop

void live_init(void) {
    build_table(RTGEN_MODE_K1);
    s_ring = output_buffer();
    s_fifo = s_ring + NSLOT * LIVE_SLOT_WORDS;
    for (uint32_t i = 0; i < NSLOT; ++i) s_ptrs[i] = s_ring + i * LIVE_SLOT_WORDS;
    s_lock = spin_lock_init((uint)spin_lock_claim_unused(true));
    s_render_irq = user_irq_claim_unused(true);
    irq_set_exclusive_handler((uint)s_render_irq, render_irq_timed);   // -> render_irq_handler
    irq_set_priority((uint)s_render_irq, PICO_LOWEST_IRQ_PRIORITY);
    irq_set_priority(DMA_IRQ_0, PICO_HIGHEST_IRQ_PRIORITY);
    irq_set_enabled((uint)s_render_irq, true);
}

void live_stop(void) {
    if (s_core1_active || s_core1_run) {
        s_core1_run = false;
        uint32_t t0 = time_us_32();
        while (s_core1_active && time_us_32() - t0 < CORE1_STOP_TIMEOUT_US) tight_loop_contents();
        multicore_reset_core1();
        // If core 1 had to be reset (timeout) inside stream_theta, it held s_lock:
        // release it, or core 0 would later spin on it with interrupts off.
        spin_unlock_unsafe(s_lock);
        s_core1_active = false;
    }
    s_live = false;
    s_dma_running = false;
    output_stop();
}

// Stacks. Core 0: all of SCRATCH_Y (PICO_STACK_SIZE 4 KB, firmware/CMakeLists.txt). Core 1: its own
// 2 KB array at the bottom of SCRATCH_X, so the rest of SCRATCH_X is an unused gap
// below core 0's stack: an overflow of core 0 lands there, not in core 1's frames.
#define CORE1_STACK_WORDS 512u
static uint32_t __attribute__((section(".scratch_x.core1_stack"), aligned(8)))
    s_core1_stack[CORE1_STACK_WORDS];

// Stack high water (`status`): painted at each live start (core 1's stack before
// its launch; core 0's stack and the gap below the current sp with interrupts off)
// and scanned on demand. Off the hot path.
extern uint32_t __StackBottom[], __StackTop[];      // linker symbols (addresses only)
extern uint32_t __scratch_x_end__[], __scratch_y_start__[], __scratch_y_end__[];
#define STACK_PAINT 0x57AC57ACu
static void stack_paint(uint32_t *lo, uint32_t *hi) {
    while (lo < hi) *lo++ = STACK_PAINT;
}

static void __attribute__((noinline)) stack_paint_core0(void) {
    uint32_t sp;
    __asm volatile("mov %0, sp" : "=r"(sp));
    uint32_t save = save_and_disable_interrupts();   // IRQ frames go below sp too
    stack_paint(__scratch_x_end__, __scratch_y_start__);                // the gap
    stack_paint(__scratch_y_end__, (uint32_t *)(uintptr_t)((sp - 64u) & ~3u));
    restore_interrupts(save);
}

// Bytes used from the top: everything above the lowest overwritten word.
static uint32_t stack_used(const uint32_t *lo, const uint32_t *hi) {
    const uint32_t *p = lo;
    while (p < hi && *p == STACK_PAINT) ++p;
    return (uint32_t)((uintptr_t)hi - (uintptr_t)p);
}

static uint32_t split_mask(uint32_t n16);
static void stream_theta(void *ctx, uint32_t k, uint32_t *th_a, uint32_t *th_b);

// flatten: inlines worker_step here (as in its other callers) instead of adding an
// out-of-line copy to SRAM, which would move the render kernels.
static bool __attribute__((flatten)) live_start_fn(rtgen_theta_fn fn, void *ctx, uint32_t split16) {
    live_stop();
    live_prepare_table();
    s_generation = s_generation + 1u;
    s_active16 = split16;
    s_split_mask = split_mask(split16);
    s_fn = fn;
    s_ctx = ctx;
    s_consumed = 0;
    s_underruns = s_skipped = 0;
    s_merged = s_late_ready = s_pos_race = 0;
    s_late_first[0].valid = s_late_first[1].valid = 0;
    s_min_lead_us[0] = s_min_lead_us[1] = INT32_MAX;
    for (uint32_t i = 0; i < NSLOT; ++i) s_ready[i] = 0;
    for (uint32_t c = 0; c < 2; ++c) {
        rtgen_state_init(&s_w[c].st, fn, ctx);
        s_w[c].st.kernel = rtgen_branch_segment_m33;
        s_w[c].st.runs_kernel = rtgen_branch_runs_m33;
        s_w[c].st.pair_kernel = rtgen_pair_m33;
        s_w[c].st.nco = s_nco;
        s_w[c].st.duty = RTGEN_DUTY_ALT;
        s_w[c].st.mode = s_tab_mode;
        // The large-offset wrap correction costs ~+4 render / +2 skip cycles per
        // carrier cycle: the stream (core 0 also runs the voice chain) cannot afford it.
        s_w[c].st.wrap_ok = fn != stream_theta;
        s_w[c].p = 0;
        s_w[c].busy_us = 0;
        s_w[c].max_us = 0;
    }
    // Start core 1 first, then prefill on both cores before the DMA runs: core 0
    // renders slots 0..LIVE_PREFILL-1, core 1 meanwhile walks to its own first
    // slots and renders them (no deadline yet: s_dma_running is false). The DMA
    // starts only once core 1 is running and LIVE_PREFILL_CORE1 slots ahead.
    s_core1_run = true;
    multicore_reset_core1();
    stack_paint(s_core1_stack, s_core1_stack + CORE1_STACK_WORDS);   // core 1 is in reset
    stack_paint_core0();
    multicore_launch_core1_with_stack(core1_main, s_core1_stack, sizeof s_core1_stack);
    while (s_w[0].p < LIVE_PREFILL) worker_step(&s_w[0], 0);
    uint32_t t0 = time_us_32();
    while ((!s_core1_active || s_w[1].p < LIVE_PREFILL + LIVE_PREFILL_CORE1) &&
           time_us_32() - t0 < CORE1_START_TIMEOUT_US)
        tight_loop_contents();
    s_live = true;
    s_t0_us = time_us_32();
    live_account_reset();
    if (!output_start_ring(s_ptrs, LIVE_SLOT_WORDS, slot_done_timed)) {   // -> slot_done
        live_stop();
        return false;
    }
    s_dma_running = true;
    s_guard_t0 = time_us_32();
    s_guard_slots0 = s_guard_under0 = s_guard_bad = 0;
    s_sus_bad = 0;
    s_sus_armed = false;     // armed by guard_check after LIVE_GUARD_GRACE_US
    s_irq_last_us = time_us_32();
    s_irq_tokens_us = (int32_t)LIVE_IRQ_BURST_US;
    irq_set_pending((uint)s_render_irq);
    return true;
}

bool live_start_tone(double f_hz, double level) {
    live_stop();
    rtgen_source_tone_trim(&s_src, f_hz, level, s_gain_b, live_trim_off_b());
    return live_start_fn(rtgen_source_fn, &s_src,
                         rtgen_wrap_enabled_mode(s_nco, window_mode()) ? LIVE_WRAP_SPLIT16 : LIVE_TONE_SPLIT16);
}

// n/16 slots to core 0. Quarters keep the classic patterns (2/4: slots 0, 2 of
// every 4); other values spread core 0's slots evenly (Bresenham).
static uint32_t split_mask(uint32_t n16) {
    static const uint16_t quarters[5] = { 0x0000, 0x1111, 0x5555, 0x7777, 0xFFFF };
    if ((n16 & 3u) == 0) return quarters[n16 >> 2];
    uint32_t m = 0;
    for (uint32_t p = 0; p < 16; ++p)
        if (((p + 1u) * n16) / 16u > (p * n16) / 16u) m |= 1u << p;
    return m;
}

// ---------------------------------------------------------------------------
// Stream source

static void __not_in_flash_func(stream_theta)(void *ctx, uint32_t k, uint32_t *th_a, uint32_t *th_b) {
    (void)ctx;
    uint32_t save = spin_lock_blocking(s_lock);
    while (!live_before(k, s_wr)) {   // s_wr <= k: the source is late: synthesise a fade
        uint32_t a, b;                  // (same for both cores)
        if (s_fifo_empty) {
            a = 0x40000000u;  // zero envelope, common phase 0
            b = 0xC0000000u;
        } else {
            uint32_t j = (s_wr - 1u) & (LIVE_STREAM_FIFO - 1u);
            a = s_fifo[2u * j];
            b = s_fifo[2u * j + 1u];
            rtgen_fade_step(&a, &b);
        }
        uint32_t j = s_wr & (LIVE_STREAM_FIFO - 1u);
        s_fifo[2u * j] = a;
        s_fifo[2u * j + 1u] = b;
        s_wr = s_wr + 1u;
        s_fifo_empty = false;
        if (!s_stream_ended) s_starved = s_starved + 1u;
    }
    uint32_t j = k & (LIVE_STREAM_FIFO - 1u);
    *th_a = s_fifo[2u * j];
    *th_b = s_fifo[2u * j + 1u] + s_off_b;   // skew trim (the gain trim is in the angle stage)
    spin_unlock(s_lock, save);
}

static uint32_t stream_min_k(void) {
    if (!s_live) return 0;
    uint32_t k0 = s_w[0].st.k, k1 = s_w[1].st.k;
    return live_before(k0, k1) ? k0 : k1;
}

// stream_min_k() as a 64-bit count (thread context only). Both generators' k only
// grow, so the minimum does too; it advances by far less than 2^31 between calls
// (the main loop polls it all the time). While not live it holds the last value
// (0 after live_stream_reset).
static uint64_t stream_min_k64(void) {
    if (!s_live) return s_min_k64;
    s_min_k64 += (uint32_t)(stream_min_k() - (uint32_t)s_min_k64);
    return s_min_k64;
}

void live_stream_reset(void) {
    live_stop();
    s_wr = 0;
    s_up_idx = 0;
    rtgen_upsampler_init(&s_up_a);
    rtgen_upsampler_init(&s_up_b);
    s_starved = 0;
    s_resyncs = s_resync_entries = 0;
    s_received = 0;
    s_min_k64 = 0;
    s_fifo_empty = true;
    s_stream_ended = false;
}

// Core 0 also runs the voice chain, so it gets fewer slots (LIVE_STREAM_SPLIT16).
bool live_start_stream(void) {
    s_off_b = live_trim_off_b();
    return live_start_fn(stream_theta, NULL, LIVE_STREAM_SPLIT16);
}

static uint64_t stream_credit(void) {
    return (stream_min_k64() + LIVE_STREAM_FIFO - STREAM_MARGIN) / RTGEN_STREAM_DECIM;
}

// Push a block of wire pairs (pico_voice.c feed): one credit check per call, the FIFO
// lock taken once per PUSH_N_CHUNK pairs (the upsampling is done outside it: short holds
// for core 1's stream_theta). If the generators have already passed the write position
// (the chain fell behind, a fade was synthesised), the upsampler index jumps to it, so
// the next samples play at once. In SRAM (.after_data): core 0 only.
#define PUSH_N_CHUNK 16u

uint32_t LIVE_LATE_RAM live_stream_push_n(const uint16_t *pairs, uint32_t n) {
    uint64_t credit = stream_credit();
    uint32_t room = credit > s_received ? (credit - s_received < n ? (uint32_t)(credit - s_received) : n)
                                        : 0u;
    // never more than the FIFO holds ahead of the slower generator (the resync moves
    // s_up_idx ahead of 2 s_received, so the credit alone does not bound it)
    int32_t ahead = (int32_t)(s_up_idx - stream_min_k());
    if (ahead < 0) ahead = 0;
    int32_t space = (int32_t)(LIVE_STREAM_FIFO - STREAM_MARGIN) - ahead;
    uint32_t max_pairs = space > 0 ? (uint32_t)space / 2u : 0u;
    if (room > max_pairs) room = max_pairs;
    rtgen_upsampler_t ua = s_up_a, ub = s_up_b;   // in registers / stack for the call
    // Static, not on the stack (256 B): this runs in thread mode with the render IRQ
    // (20 m: ~860 B deep) able to land on top of it; core 0 thread mode only.
    static uint32_t ea[2u * PUSH_N_CHUNK], eb[2u * PUSH_N_CHUNK];
    for (uint32_t done = 0; done < room;) {
        uint32_t m = room - done < PUSH_N_CHUNK ? room - done : PUSH_N_CHUNK;
        uint32_t ne = rtgen_upsample_wire_block(&ua, &ub, pairs + 2u * done, m, ea, eb);
        if (ne) {
            uint32_t save = spin_lock_blocking(s_lock);
            uint32_t wr = s_wr;
            if (live_before(s_up_idx, wr)) {             // behind the generators: resync
                s_resyncs = s_resyncs + 1u;
                s_resync_entries += wr - s_up_idx;
                s_up_idx = wr;
            }
            for (uint32_t e = 0; e < ne; ++e) {
                uint32_t j = (wr + e) & (LIVE_STREAM_FIFO - 1u);
                s_fifo[2u * j] = ea[e];
                s_fifo[2u * j + 1u] = eb[e];
            }
            s_wr = wr + ne;
            s_up_idx += ne;
            s_fifo_empty = false;
            spin_unlock(s_lock, save);
        }
        done += m;
    }
    s_up_a = ua;
    s_up_b = ub;
    s_received += room;
    return room;
}

uint32_t live_stream_starved(void) { return s_starved; }

void live_stream_resyncs(uint32_t *events, uint32_t *entries) {
    *events = s_resyncs;
    *entries = s_resync_entries;
}

uint32_t live_stream_fill(void) { return s_wr - stream_min_k(); }

uint32_t live_generation(void) { return s_generation; }

void live_stream_end(void) { s_stream_ended = true; }

// ---------------------------------------------------------------------------
// Status

static void get_stats(live_stats_t *st) {
    st->slots_played = s_consumed;
    st->underruns = s_underruns;
    st->merged_irqs = s_merged;
    st->late_ready = s_late_ready;
    st->min_lead_us[0] = s_min_lead_us[0];
    st->min_lead_us[1] = s_min_lead_us[1];
    st->skipped = s_skipped;
    st->starved = s_starved;
    uint32_t el = time_us_32() - s_t0_us;
    for (uint32_t c = 0; c < 2; ++c) {
        st->busy_pct[c] = el ? (uint32_t)(s_w[c].busy_us * 100u / el) : 0u;
        st->max_slot_us[c] = s_w[c].max_us;
    }
}

static void print_timing(void) {
    live_stats_t st;
    get_stats(&st);
    printf("  timing: late-ready %lu (slot ready after the DMA started it), min lead core0 %ld us, "
           "core1 %ld us, merged slot IRQs %lu (corrected); split core0 %lu/16\n",
           (unsigned long)st.late_ready, (long)(st.min_lead_us[0] == INT32_MAX ? -1 : st.min_lead_us[0]),
           (long)(st.min_lead_us[1] == INT32_MAX ? -1 : st.min_lead_us[1]),
           (unsigned long)st.merged_irqs, (unsigned long)s_active16);
    printf("  position re-reads %lu\n", (unsigned long)s_pos_race);
    for (uint32_t c = 0; c < 2u; ++c) {
        const volatile late_rec_t *r = &s_late_first[c];
        if (!r->valid) continue;
        printf("  first late-ready: t %lu ms core%lu p %lu cur %lu dma idx %lu words_in %lu "
               "consumed %lu/%lu (before/after read addr) lead %ld us\n",
               (unsigned long)r->t_ms, (unsigned long)c, (unsigned long)r->p,
               (unsigned long)r->cur, (unsigned long)r->idx, (unsigned long)r->words_in,
               (unsigned long)r->c0, (unsigned long)r->c1, (long)r->lead_us);
    }
}

void live_print_status(void) {
    if (!s_live) {
        printf("live: not running\n");
        return;
    }
    live_stats_t st;
    get_stats(&st);
    bool q = (s_active16 & 3u) == 0;
    printf("live: %s, split core0 %lu/%u slots; played %lu slots (%.1f ms), underruns %lu, "
           "skipped %lu\n",
           s_fn == stream_theta ? "stream" : "on-chip source",
           (unsigned long)(q ? s_active16 / 4u : s_active16), q ? 4u : 16u,
           (unsigned long)st.slots_played,
           (double)st.slots_played * LIVE_SLOT_SEGS * RTGEN_SEG_WINDOWS / rtgen_fc_hz() * 1e3,
           (unsigned long)st.underruns, (unsigned long)st.skipped);
    print_timing();
    if (s_w[0].st.mode != RTGEN_MODE_K1) printf("  20 m: 2 carrier cycles per window\n");
    if (s_gain_b != 1.0 || s_skew_ps != 0.0)
        printf("  trim gain_b %.4f, skew_ps %+.1f (branch-B phase %+.4f deg)\n", s_gain_b, s_skew_ps,
               -360.0 * s_skew_ps * 1e-12 * (rtgen_carrier_hz() + s_offset_hz));
    if (s_nco) printf("  carrier offset %+.1f Hz (output carrier %.1f Hz), edge correction %s\n",
                      s_offset_hz, rtgen_carrier_hz() + s_offset_hz,
                      (s_w[0].st.wrap_ok && rtgen_wrap_enabled_mode(s_w[0].st.nco, s_w[0].st.mode))
                          ? "per block (wrap)" : "per segment");
    printf("  core busy (render only): core0 %lu%% (max slot %lu us), core1 %lu%% (max slot %lu us); "
           "slot period %.1f us\n",
           (unsigned long)st.busy_pct[0], (unsigned long)st.max_slot_us[0],
           (unsigned long)st.busy_pct[1], (unsigned long)st.max_slot_us[1],
           (double)LIVE_SLOT_SEGS * RTGEN_SEG_WINDOWS * 1e6 / rtgen_fc_hz());
    live_load_t ld;
    get_load(&ld);
    printf("  core0 load (DWT, %.1f s): render IRQ %.1f%%, DMA IRQ %.1f%%, live_poll %.1f%%, "
           "voice thread %.1f%%, other+idle %.1f%%; core1 render %lu%%, idle %lu%%\n",
           ld.seconds, ld.render_irq_pct, ld.dma_irq_pct, ld.poll_pct, ld.thread_pct,
           ld.other_idle_pct,
           (unsigned long)st.busy_pct[1], (unsigned long)(100u - (st.busy_pct[1] > 100u ? 100u : st.busy_pct[1])));
    printf("  XIP cache: %llu accesses, %.2f%% hits, %.0f misses/s (core 0 flash code + data; "
           "16 KB cache)\n", (unsigned long long)ld.xip_acc,
           ld.xip_acc ? 100.0 * (double)ld.xip_hit / (double)ld.xip_acc : 100.0,
           ld.seconds > 0.0 ? (double)(ld.xip_acc - ld.xip_hit) / ld.seconds : 0.0);
    // Core 0's stack and the gap below it are contiguous (SCRATCH_Y holds only the
    // stack): scan both, so any word written in the gap (not just its top word: a
    // frame need not write every word) counts as an overflow.
    uint32_t c0_used = stack_used(__scratch_x_end__, __StackTop);
    bool c0_over = c0_used > (uint32_t)((uintptr_t)__StackTop - (uintptr_t)__scratch_y_end__);
    printf("  stack high water since start: core0 %lu of %lu B, core1 %lu of %lu B%s\n",
           (unsigned long)c0_used,
           (unsigned long)((uintptr_t)__StackTop - (uintptr_t)__StackBottom),
           (unsigned long)stack_used(s_core1_stack, s_core1_stack + CORE1_STACK_WORDS),
           (unsigned long)sizeof s_core1_stack, c0_over ? " (core0 OVERFLOWED its stack)" : "");
    uint32_t lim0;
    __asm volatile("mrs %0, msplim" : "=r"(lim0));
    printf("  stack guards (MSPLIM): core0 0x%08lx, core1 0x%08lx (stack bottoms 0x%08lx, 0x%08lx)\n",
           (unsigned long)lim0, (unsigned long)s_core1_msplim, (unsigned long)(uintptr_t)__StackBottom,
           (unsigned long)(uintptr_t)s_core1_stack);
    if (s_fn == stream_theta)
        printf("  stream: received %llu samples, starved %lu segments, "
               "FIFO %lu entries ahead, resyncs %lu (%lu entries skipped)\n",
               (unsigned long long)s_received, (unsigned long)st.starved,
               (unsigned long)(s_wr - stream_min_k()), (unsigned long)s_resyncs,
               (unsigned long)s_resync_entries);
}
