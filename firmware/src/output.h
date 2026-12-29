// output.h - RF output on GPIO12/13: HSTX (raw DDR), fed from a slot ring in RAM by a
// gapless, hardware-looped DMA pair.
#ifndef OUTPUT_H
#define OUTPUT_H

#include <stdbool.h>
#include <stdint.h>

#define PIN_BRANCH_A 12u   // channel 0, HSTX bit 0
#define PIN_BRANCH_B 13u   // channel 1, HSTX bit 1

#define OUTPUT_MAX_WORDS 48000u      // RAM buffer: slot ring + stream FIFO (live.c), some headroom
#define OUTPUT_WORD_MULTIPLE 5u      // whole carrier cycles: 40 samples = 2.5 words

// One-time setup: claims DMA channels, raises DMA bus priority, drives both pins low
// via SIO.
void output_init(void);

// The RAM buffer (OUTPUT_MAX_WORDS words).
uint32_t *output_buffer(void);

// Stop the output cleanly and drive both pins low via SIO.
void output_stop(void);

// ---------------------------------------------------------------------------
// Slot ring (real-time generator, live.c), PLANAR word layout
//   word k = branch A samples 16k..16k+15 (bits 0..15) | branch B (bits 16..31),
// i.e. HSTX CSR SHIFT=2 with BIT0 = {SEL_P 0, SEL_N 1}, BIT1 = {SEL_P 16, SEL_N 17}.
// The data channel plays slot after slot; the control channel reloads its read
// address from ptrs[] (OUTPUT_RING_SLOTS entries, read with a DMA address ring, so
// ptrs must be aligned to OUTPUT_RING_SLOTS * 4 bytes). After each slot the DMA
// IRQ (DMA_IRQ_0, core 0) calls slot_done(): the hardware has already moved on.
#define OUTPUT_RING_SLOTS 16u
#define OUTPUT_RING_PTRS_ALIGN (OUTPUT_RING_SLOTS * 4u)

bool output_start_ring(uint32_t *const *ptrs, uint32_t slot_words, void (*slot_done)(void));

// Current DMA read address of the data channel (the next word the DMA will read).
// This is the authoritative playback position (the slot_done IRQ is a single
// pending bit, so completions during an interrupts-off window coalesce).
uint32_t output_read_addr(void);

bool output_is_running(void);
#endif
