// pico_adc.h - free-running ADC0 (GPIO26) at exactly 46.875 kS/s into a DMA ring.
//
// ADC: clk_adc = PLL_USB 48 MHz (runtime_init_clocks; band.c's `tune` moves only
// clk_sys / clk_peri / clk_hstx), DIV.INT 1023, FRAC 0: one conversion per 1024 cycles
// (RP2350 datasheet 12.4.3.2: period = 1 + INT + FRAC/256), so 46875.000 S/s on every
// band anchor and no delta-sigma pacing jitter. FIFO with the error flag in bit 15, DREQ
// threshold 1.
//
// DMA: two chained channels, no IRQ. The data channel moves ADCM_RING_N 16-bit entries
// from the FIFO into s_zz_adc_ring (normal priority), then chains to a control channel that
// rewrites its write address (trigger alias): the data channel restarts at the ring
// start with its reloaded count. (An endless ring-wrapped channel would need the ring
// aligned to its 16 KB size, which would move every other .bss variable.) Readers poll:
// adc_src_now() gives the absolute sample count (mic_proc.h adcpos_abs: timer estimate +
// write index; the timer runs from the same crystal), each reader keeps its own
// absolute read position and detects its own overruns (adcpos_take).
//
// The ADC and both DMA channels are claimed at the first use.
#ifndef PICO_ADC_H
#define PICO_ADC_H

#include <stdbool.h>
#include <stdint.h>

#include "mic_proc.h"

#define ADCM_GPIO        26u
#define ADCM_INPUT       0u
#define ADCM_RING_N      8192u            // samples (16 KB, 175 ms), power of 2
#define ADCM_TAKE_MARGIN 256u             // a reader more than N - margin behind has overrun
#define ADCM_TAKE_KEEP   (ADCM_RING_N / 2u)   // ... and restarts this far behind the writer

bool adc_src_acquire(void);              // start; false: no free DMA channel
void adc_src_release(void);              // stop
uint64_t adc_src_now(void);              // absolute samples written since the start
const volatile uint16_t *adc_src_ring(void);
void adc_print_status(void);

#endif
