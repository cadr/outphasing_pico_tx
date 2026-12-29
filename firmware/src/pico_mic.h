// pico_mic.h - microphone source: ADC0 (GPIO26, the MAX9814 output) -> voice chain
// (pico_voice.c) -> live generation.
//
// Core 0, thread mode, polled from the main loop (no IRQ): each pump pass reads the ADC
// DMA ring's position (pico_adc.c), conditions the new samples into the PCM ring
// (mic_proc.c mp_process: error hold, clip count, DC blocker, code x 16, level meter,
// PTT gate ramp) and runs the chain while the FIFO is below its lead.
//
// PTT: GPIO22 with the internal pull-up, switch to GND; polled every >= 1 ms in the pump,
// debounced 20 ms press / 50 ms release (mic_proc.h mp_ptt_update). Released: the PCM is
// ramped to zero over 5.12 ms before the chain, so the output decays through the chain's
// band-limiting filters (no splatter) to a zero envelope; the generator keeps running
// (the HSTX pins still toggle, the LINC branches cancel).
// Without `ptt` the input is always transmitted (with the input floating: noise).
#ifndef PICO_MIC_H
#define PICO_MIC_H

#include <stdbool.h>
#include <stdint.h>

#include "pico_voice.h"

#define PMIC_PTT_GPIO  22u
#define PMIC_LEAD      8192u             // stream-FIFO entries kept ahead (73 ms)
#define PMIC_START_MS  500u              // prefill timeout (the ADC must deliver)

typedef struct {
    pv_opts_t o;
    bool ptt;                            // gate on GPIO22
} pmic_cfg_t;

bool pmic_start(const pmic_cfg_t *c);    // false: ADC or chain could not start
bool pmic_active(void);
void pmic_print_status(void);            // mic line(s): level, clips, errors, overruns, PTT, load

#endif
