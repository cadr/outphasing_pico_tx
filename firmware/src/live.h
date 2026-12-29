// live.h - real-time LINC generation on both cores (rtgen.c) into a DMA slot ring
// (output_start_ring), from a test tone or from the stream FIFO (the voice chain).
#ifndef LIVE_H
#define LIVE_H

#include <stdbool.h>
#include <stdint.h>

#include "rtgen.h"

#define LIVE_SLOT_SEGS   4u                                   // segments per DMA slot
#define LIVE_SLOT_WORDS  (LIVE_SLOT_SEGS * RTGEN_SEG_WORDS)   // 640 words = 35.6 us at 144 MHz
#define LIVE_WORDS_PER_US 18u   // HSTX: one 32-bit word per 8 clk_hstx cycles at 144 MHz
                                // (17.5..18.25 at the 140..146 MHz anchors)
#define LIVE_PREFILL     8u                                   // slots rendered before start

// Stream FIFO of segment-rate phase pairs (after the on-chip 2x upsampler).
#define LIVE_STREAM_FIFO 16384u                               // entries (146 ms)

void live_init(void);   // once, after output_init()

// Start (or restart) live generation of a tone. Stops other output.
bool live_start_tone(double f_hz, double level);
// Live generation from the stream FIFO (which starts empty, i.e. faded to zero
// envelope, until live_stream_push_n() supplies samples).
bool live_start_stream(void);

void live_stop(void);          // stop the generators (and the output)
bool live_running(void);

// Core 0 renders from a lowest-priority IRQ capped at LIVE_IRQ_DUTY_PCT % of the
// core (token bucket, burst LIVE_IRQ_BURST_US), so thread mode always keeps the rest.
#define LIVE_IRQ_DUTY_PCT  80u
#define LIVE_IRQ_BURST_US  2000u

// Core 0's thread-mode share: renders at most one due slot per call (~40 us) and
// runs the overload guard. Call it from the main loop.
void live_poll(void);
void live_poll_timed(void);             // live_poll + its load accounting

// Overload guard: if more than LIVE_GUARD_PCT % of the slots underrun in
// LIVE_GUARD_WINDOWS consecutive windows of LIVE_GUARD_WINDOW_US, live_poll stops
// live generation (output off). live_take_overload() reports that once.
#define LIVE_GUARD_WINDOW_US 100000u
#define LIVE_GUARD_WINDOWS   3u
#define LIVE_GUARD_PCT       10u
// Second guard condition: underruns in each of LIVE_GUARD_SUSTAIN_WINDOWS
// consecutive windows of LIVE_GUARD_SUSTAIN_US also stop live generation, so a low
// but steady underrun rate (stale slots, phase jumps) is never played silently.
// The first LIVE_GUARD_GRACE_US after a start are not counted (start-up transient;
// the 10 % condition still applies there).
#define LIVE_GUARD_SUSTAIN_US      1000000u
#define LIVE_GUARD_SUSTAIN_WINDOWS 5u
#define LIVE_GUARD_GRACE_US        1000000u
void live_set_guard(bool on);           // default on
bool live_take_overload(uint32_t *underruns, uint32_t *slots);

// Core 0's share of every 16 slots: a tone; the stream (core 0 also runs the voice
// chain); a tone at a large offset (wrap correction active, |offset| >= 4 kHz).
#define LIVE_TONE_SPLIT16   8u
#define LIVE_STREAM_SPLIT16 6u
#define LIVE_WRAP_SPLIT16   7u

// Carrier offset (tone and stream): the output carrier is
// the grid carrier rtgen_fc_hz() (7.2 MHz at boot, the anchor after `tune`) + hz,
// |hz| <= rtgen_nco_max_hz() (80 kHz at 7.2 MHz; continuous phase accumulator, see
// rtgen.h). Takes effect at the next start. `tune` sets it to the residual.
bool live_set_offset(double hz);
double live_offset_hz(void);
// After a PLL retune (live stopped): recompute the NCO step of the offset (and the
// lead diagnostic's clock) for the new window rate.
void live_clock_changed(void);

// Branch trims (no console command; the defaults 1.0 / 0 change nothing): gain_b =
// actual branch-B amplitude relative to A (the decomposition is solved for it), skew_ps
// = branch-B time offset (positive = B later; to cancel a hardware B delay tau use
// -tau), applied as a constant branch-B phase offset of 2 pi f skew at the output
// carrier f. Take effect at the next start.
#define LIVE_TRIM_GAIN_MIN    0.5
#define LIVE_TRIM_GAIN_MAX    1.5
#define LIVE_TRIM_SKEW_MAX_PS 5000.0
bool live_set_trim(double gain_b, double skew_ps);
double live_trim_gain_b(void);
uint32_t live_trim_off_b(void);       // phase offset (uint32 turns) at the current carrier

// Rebuild the block table now if the band changed (live stopped).
void live_prepare_table(void);

// ---- stream source --------------------------------------------------------
void live_stream_reset(void);
// Push n wire pairs (interleaved uint16 th_a, th_b in turns). Returns the pairs accepted
// (fewer only without credit / FIFO space). If the generators have passed the write
// position (starved), it resyncs to it instead of dropping late samples.
uint32_t live_stream_push_n(const uint16_t *pairs, uint32_t n);
uint32_t live_stream_starved(void);    // segments synthesised since live_stream_reset
void live_stream_resyncs(uint32_t *events, uint32_t *entries);   // live_stream_push_n resyncs
// FIFO entries written ahead of the slower generator (all written entries before the
// start). The on-chip voice source (pico_voice.c) keeps this near its lead target.
uint32_t live_stream_fill(void);
// Count of live starts (any source); a source that feeds the stream FIFO from thread
// mode records it at its start and stops feeding once another start happened.
uint32_t live_generation(void);
void live_stream_end(void);           // no more samples: later starvation is not an error

typedef struct {
    uint32_t slots_played;      // DMA slot completions
    uint32_t underruns;         // slots the DMA started before they were written
    uint32_t skipped;           // slots a core gave up because the DMA had passed them
    uint32_t starved;           // stream segments synthesised (fade) while the source lagged
    uint32_t busy_pct[2];       // rendering time / elapsed, per core (since start)
    uint32_t max_slot_us[2];    // longest single-slot render, per core
    uint32_t merged_irqs;       // slot IRQs that covered > 1 DMA completion (corrected)
    uint32_t late_ready;        // slots made ready after the DMA had started them
    int32_t min_lead_us[2];     // per core: min time from ready to DMA start (INT32_MAX: none)
} live_stats_t;

// Core-0 load since the live start, DWT CYCCNT (`status`): render IRQ handler
// (its slot work, the skip/advance over core 1's slots and the overhead), DMA slot
// IRQ, thread-mode live_poll, thread-mode time reported via live_account_thread (the
// on-chip voice pump), and the rest (main loop, USB, console, idle). The USB and
// timer IRQs count where they interrupt (mostly "other"). XIP cache counters
// (accesses, hits) over the same time.
typedef struct {
    double render_irq_pct, dma_irq_pct, poll_pct, thread_pct, other_idle_pct, seconds;
    uint64_t xip_acc, xip_hit;
} live_load_t;

void live_account_thread(uint32_t cycles);
uint32_t live_irq_cycles32(void);     // render + DMA IRQ cycles so far (wrapping)
void live_print_status(void);

#endif
