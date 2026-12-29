// pico_voice.h - the voice chain between a PCM source (the microphone, pico_mic.c) and
// the live generator's stream FIFO: PCM ring -> voice_tx (decimator -> Weaver -> angle
// stage) -> live_stream_push_n(). Core 0, thread mode only: the render IRQ preempts it,
// so an overload here starves the stream (fade, counted) instead of breaking the RF slots.
//
// Clocking: the chain is set up for the anchor's exact stream rate (vco /
// (postdiv1 postdiv2 2560)), so it consumes exactly 46875 PCM samples per second of
// the crystal for every anchor; the stream FIFO's fill (the generators' position)
// paces it.
#ifndef PICO_VOICE_H
#define PICO_VOICE_H

#include <stdbool.h>
#include <stdint.h>

#include "voice_tx.h"

#define PV_PCM_RING       8192u          // PCM samples (175 ms at 46.875 kS/s), power of 2
#define PV_PUMP_BLOCKS    4u             // most blocks per pump call (main loop)

typedef struct {
    bool lsb;
    bool linear;                         // no speech processing (else clip: leveler + clipper)
} pv_opts_t;

// fill(ring, mask, in, space) writes up to space PCM samples at ring[(in + k) & mask] and
// returns how many; the pump calls it (in thread mode, inside the voice-thread
// accounting) whenever the stream FIFO is below the lead, then runs the chain. stop()
// is called once when the source ends (another mode, `off`, a failed start).
typedef uint32_t (*pv_fill_fn)(int16_t *ring, uint32_t mask, uint32_t in, uint32_t space);
typedef void (*pv_stop_fn)(void);
// Chain set-up, FIFO prefill to lead (waiting up to timeout_ms for the source), then
// live_start_stream(). False (and stop() called) if any of it failed.
bool pv_src_start(const pv_opts_t *o, uint32_t lead, pv_fill_fn fill, pv_stop_fn stop,
                  uint32_t timeout_ms);
bool pv_src_active(void);
void pv_src_stop(void);                 // end the source now (calls its stop())
void pv_poll(void);                     // main-loop pump: at most a few blocks per call

// True once (per start) when the source first saw starvation (voice overload).
bool pv_take_overload_note(void);
// Status lines: chain, rate, blocks, FIFO fill; pump load; keeping up / VOICE OVERLOAD.
void pv_print_status(void);

#endif
