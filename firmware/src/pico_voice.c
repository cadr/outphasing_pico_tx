// pico_voice.c - the voice chain between a PCM source and the RF generator (see pico_voice.h).
#include "pico_voice.h"

#include <stdio.h>
#include <string.h>

#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "hardware/watchdog.h"
#include "hardware/structs/m33.h"

#include "band.h"
#include "live.h"
#include "rtgen.h"
#include "voice_ram.h"

static_assert((PV_PCM_RING & (PV_PCM_RING - 1u)) == 0 && PV_PCM_RING % VT_BLOCK == 0,
              "PCM ring: a power of 2 and whole blocks");

// Chain state and buffers (static: core 0's stack carries the render, USB and DMA
// IRQs on top of thread mode).
static vt_t s_vt;
static uint16_t s_out[2u * VT_MAX_OUT];
static int16_t s_blk[VT_BLOCK];
static int16_t s_ring[PV_PCM_RING];
static uint32_t s_in, s_taken;          // PCM samples written to / taken from the ring
static uint64_t s_taken64;              // the same, 64-bit
static uint32_t s_lead;                 // FIFO lead target (entries)
static uint32_t s_push_fail;            // live_stream_push refused (no credit: never expected)
static uint32_t s_blocks;               // blocks processed since the start
static pv_opts_t s_opts;
static bool s_ok;                       // chain set up

// In-situ accounting of the pump (thread mode, DWT CYCCNT; `status`): cycles net
// of the render and DMA IRQs that preempted it, calls, the longest gap between calls
// and the longest call, the FIFO's lowest fill once the lead was first reached, and
// starvation seen while the source runs (voice overload).
typedef struct {
    uint64_t cyc;                        // thread cycles in the pump (IRQs taken out)
    uint32_t calls, busy_calls;          // pump calls; calls that processed >= 1 block
    uint32_t blocks;                     // blocks those calls processed
    uint32_t max_gap_us, max_call_cyc;   // longest gap between calls; longest call
    uint32_t last_us;
    uint32_t fill_min;                   // lowest FIFO fill since the lead was reached
    bool lead_reached;
    uint32_t starved0;                   // live_stream_starved() at the start
    uint32_t starved_seen;               // ... at the last check
    uint32_t overload_events;            // checks that found new starvation
    uint32_t overload_first_ms;          // since the start
    uint32_t t0_us;
    bool overload_note;                  // pv_take_overload_note: print once
} pv_acct_t;
static pv_acct_t s_acct;

static inline uint32_t cyc(void) { return m33_hw->dwt_cyccnt; }

static void acct_reset(void) {
    memset(&s_acct, 0, sizeof s_acct);
    s_acct.fill_min = UINT32_MAX;
    s_acct.t0_us = s_acct.last_us = time_us_32();
    s_acct.starved0 = s_acct.starved_seen = live_stream_starved();
}

// Before a pump call: gap, FIFO low water, starvation (overload) check.
static inline void acct_enter(void) {
    uint32_t now = time_us_32();
    uint32_t gap = now - s_acct.last_us;
    s_acct.last_us = now;
    if (!live_running()) return;
    if (gap > s_acct.max_gap_us) s_acct.max_gap_us = gap;
    uint32_t fill = live_stream_fill();
    if (fill >= s_lead) s_acct.lead_reached = true;
    else if (s_acct.lead_reached && fill < s_acct.fill_min) s_acct.fill_min = fill;
    uint32_t st = live_stream_starved();
    if (st != s_acct.starved_seen) {
        s_acct.starved_seen = st;
        if (s_acct.overload_events++ == 0) {
            s_acct.overload_first_ms = (now - s_acct.t0_us) / 1000u;
            s_acct.overload_note = true;
        }
    }
}

static inline void acct_leave(uint32_t t0, uint32_t irq0, uint32_t blocks, bool work) {
    uint32_t irq1 = live_irq_cycles32();   // before t1 (live.c render_irq_timed)
    uint32_t dt = cyc() - t0 - (irq1 - irq0);
    s_acct.calls++;
    if (blocks || work) {                  // work: an external source took samples
        s_acct.busy_calls += blocks != 0;
        s_acct.blocks += blocks;
        s_acct.cyc += dt;
        live_account_thread(dt);
        if (dt > s_acct.max_call_cyc) s_acct.max_call_cyc = dt;
    }
}

// PCM source (the microphone, pico_mic.c)
static pv_fill_fn s_src_fill;
static pv_stop_fn s_src_stop;
static bool s_src_on;
static uint32_t s_src_gen;

static void src_off(void) {
    pv_stop_fn f = s_src_stop;
    s_src_on = false;
    s_src_fill = NULL;
    s_src_stop = NULL;
    if (f) f();
}

static void stream_ratio(uint32_t *num, uint32_t *den) {
    const band_anchor_t *a = &band_anchors[band_index()];
    *num = a->vco_hz;
    *den = (uint32_t)a->postdiv1 * a->postdiv2 * BAND_CLK_PER_WINDOW * RTGEN_SEG_WINDOWS *
           RTGEN_STREAM_DECIM;
}

static bool chain_init(const pv_opts_t *o, uint32_t lead) {
    uint32_t num, den;
    stream_ratio(&num, &den);
    s_opts = *o;
    s_ok = vt_init(&s_vt, o->linear ? &vw_const_linear : &vw_const_clip, num, den, o->lsb,
                   live_trim_gain_b());
    s_in = s_taken = 0;
    s_taken64 = 0;
    s_lead = lead;
    s_push_fail = 0;
    s_blocks = 0;
    acct_reset();
    return s_ok;
}

// vt_feed one block and push its wire pairs into the stream FIFO.
static inline __attribute__((always_inline)) void feed(const int16_t *x, uint32_t n) {
    uint32_t m = vt_feed(&s_vt, x, n, s_out);
    if (m) s_push_fail += m - live_stream_push_n(s_out, m);
    s_blocks++;
}

static uint32_t __attribute__((noinline)) VOICE_RAM_FUNC pcm_pump(uint32_t max_blocks) {
    uint32_t done = 0;
    while (s_ok && done < max_blocks && live_stream_fill() < s_lead) {
        const uint32_t n = VT_BLOCK;
        if (s_in - s_taken < n) break;
        for (uint32_t k = 0; k < n; ++k) s_blk[k] = s_ring[(s_taken + k) & (PV_PCM_RING - 1u)];
        s_taken += n;                    // the ring slot is free again
        s_taken64 += n;
        feed(s_blk, n);
        done++;
    }
    return done;
}

static uint32_t VOICE_RAM_FUNC src_take(void) {
    uint32_t n = s_src_fill(s_ring, PV_PCM_RING - 1u, s_in, PV_PCM_RING - (s_in - s_taken));
    s_in += n;
    return n;
}

bool pv_src_start(const pv_opts_t *o, uint32_t lead, pv_fill_fn fill, pv_stop_fn stop,
                  uint32_t timeout_ms) {
    src_off();
    live_stream_reset();
    s_src_fill = fill;
    s_src_stop = stop;
    if (!chain_init(o, lead)) { src_off(); return false; }
    const uint32_t t0 = time_us_32();
    while (live_stream_fill() < s_lead) {
        src_take();
        pcm_pump(PV_PUMP_BLOCKS);
        watchdog_update();
        if (time_us_32() - t0 > timeout_ms * 1000u) { src_off(); return false; }
    }
    if (!live_start_stream()) { src_off(); return false; }
    acct_reset();
    s_src_gen = live_generation();
    s_src_on = true;
    return true;
}

void pv_src_stop(void) { src_off(); }

bool pv_src_active(void) {
    return s_src_on && live_running() && live_generation() == s_src_gen;
}

void pv_poll(void) {
    if (!s_src_on) return;
    if (!pv_src_active()) { src_off(); return; }
    acct_enter();
    uint32_t t0 = cyc(), irq0 = live_irq_cycles32();
    uint32_t done = 0, n = 0;
    if (live_stream_fill() < s_lead) {
        n = src_take();
        done = pcm_pump(PV_PUMP_BLOCKS);
    }
    acct_leave(t0, irq0, done, n != 0);
}

bool pv_take_overload_note(void) {
    if (!s_acct.overload_note) return false;
    s_acct.overload_note = false;
    return true;
}

void pv_print_status(void) {
    uint32_t num, den;
    stream_ratio(&num, &den);
    printf("  pico voice: %s, %s, gain_b %.4f (on-chip angle stage), L/M %lu/%lu at %.4f S/s; "
           "%lu blocks of %u PCM (%.2f s at 46.875 kS/s), FIFO %lu entries (lead target %lu), "
           "push refused %lu\n",
           s_opts.lsb ? "LSB" : "USB", s_opts.linear ? "linear" : "clip", s_vt.ang.gain_b,
           (unsigned long)s_vt.vw.L, (unsigned long)s_vt.vw.M, (double)num / den,
           (unsigned long)s_blocks, VT_BLOCK, (double)s_taken64 / VT_PCM_RATE,
           (unsigned long)live_stream_fill(), (unsigned long)s_lead, (unsigned long)s_push_fail);
    // To the last pump call: after the source stopped the
    // rates stay those of the run instead of decaying with the idle time.
    double el = (double)(s_acct.last_us - s_acct.t0_us) * 1e-6;
    double clk = (double)clock_get_hz(clk_sys);
    uint32_t ev, ent;
    live_stream_resyncs(&ev, &ent);
    printf("  pico voice load (DWT, %.1f s): thread %.1f%% of core 0 (IRQs taken out); pump %.0f "
           "calls/s (%.0f%% did work), %.2f blocks per working call, longest call %.2f ms, longest "
           "gap %.2f ms; FIFO low water %ld entries (%.1f ms) since the lead was reached\n", el,
           el > 0.0 ? 100.0 * (double)s_acct.cyc / (el * clk) : 0.0,
           el > 0.0 ? s_acct.calls / el : 0.0,
           s_acct.calls ? 100.0 * s_acct.busy_calls / s_acct.calls : 0.0,
           s_acct.busy_calls ? (double)s_acct.blocks / s_acct.busy_calls : 0.0,
           1e3 * s_acct.max_call_cyc / clk, 1e-3 * s_acct.max_gap_us,
           s_acct.fill_min == UINT32_MAX ? -1L : (long)s_acct.fill_min,
           s_acct.fill_min == UINT32_MAX ? -1.0 : 1e3 * s_acct.fill_min * den / ((double)RTGEN_STREAM_DECIM * num));
    if (s_acct.overload_events)
        printf("  VOICE OVERLOAD: the chain fell behind real time (starved %lu segments since the "
               "start, first at %lu ms; %lu resyncs, %lu entries skipped). Core 0 is out of time.\n",
               (unsigned long)(live_stream_starved() - s_acct.starved0),
               (unsigned long)s_acct.overload_first_ms, (unsigned long)ev, (unsigned long)ent);
    else
        printf("  voice keeping up: starved 0 since the start\n");
}
