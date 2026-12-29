// pico_mic.c - the microphone source (see pico_mic.h).
#include "pico_mic.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/structs/m33.h"

#include "live.h"
#include "mic_proc.h"
#include "pico_adc.h"
#include "voice_ram.h"

// State (names sort after the render code's .bss objects; see pico_adc.c).
static struct {
    pmic_cfg_t cfg;
    bool on;                             // holds the ADC (between start and stop)
    mp_t mp;
    mp_ptt_t ptt;
    bool keyed;                          // debounced PTT (always true without `ptt`)
    uint32_t presses;
    uint64_t rd;                         // absolute ADC read position
    uint64_t lost;                       // samples lost to ADC ring overruns
    uint32_t overruns;
    uint64_t fill_cyc;                   // cycles in mic_fill (IRQs taken out)
    uint32_t fill_calls;
    uint32_t meter_t0_us;
    uint32_t t0_us;
} s_zz_mic;

static inline uint32_t cyc(void) { return m33_hw->dwt_cyccnt; }

// pv_src fill: ADC ring -> PCM ring (pico_voice.c), in the pump's thread time.
static uint32_t VOICE_RAM_FUNC mic_fill(int16_t *ring, uint32_t mask, uint32_t in, uint32_t space) {
    uint32_t t0 = cyc(), irq0 = live_irq_cycles32();
    if (s_zz_mic.cfg.ptt) {
        // GPIO22 low = pressed; samples once per ms, debounced, safe across the timer wrap
        bool k = mp_ptt_update(&s_zz_mic.ptt, !gpio_get(PMIC_PTT_GPIO), time_us_32());
        if (k != s_zz_mic.keyed) {
            s_zz_mic.keyed = k;
            s_zz_mic.presses += k;
            mp_gate(&s_zz_mic.mp, k);
        }
    }
    uint64_t lost0 = s_zz_mic.lost;
    uint32_t n = adcpos_take(adc_src_now(), &s_zz_mic.rd, ADCM_RING_N, ADCM_TAKE_MARGIN, ADCM_TAKE_KEEP,
                             &s_zz_mic.lost);
    if (s_zz_mic.lost != lost0) s_zz_mic.overruns++;
    if (n > space) n = space;
    if (n) {
        mp_process(&s_zz_mic.mp, adc_src_ring(), ADCM_RING_N - 1u, (uint32_t)s_zz_mic.rd, ring, mask, in, n);
        s_zz_mic.rd += n;
    }
    uint32_t irq1 = live_irq_cycles32();
    s_zz_mic.fill_cyc += cyc() - t0 - (irq1 - irq0);
    s_zz_mic.fill_calls++;
    return n;
}

static void mic_stop(void) {
    if (!s_zz_mic.on) return;
    s_zz_mic.on = false;
    adc_src_release();
    if (s_zz_mic.cfg.ptt) {              // back to the reset state (pull-down, no function)
        gpio_set_pulls(PMIC_PTT_GPIO, false, true);
        gpio_deinit(PMIC_PTT_GPIO);
    }
}

bool pmic_start(const pmic_cfg_t *c) {
    pv_src_stop();                       // a previous microphone mode (calls mic_stop)
    mic_stop();
    memset(&s_zz_mic, 0, sizeof s_zz_mic);
    s_zz_mic.cfg = *c;
    if (!adc_src_acquire()) return false;
    s_zz_mic.on = true;
    if (c->ptt) {
        gpio_init(PMIC_PTT_GPIO);
        gpio_set_dir(PMIC_PTT_GPIO, GPIO_IN);
        gpio_pull_up(PMIC_PTT_GPIO);
    }
    mp_init(&s_zz_mic.mp, !c->ptt);      // PTT: gate closed until a press
    s_zz_mic.keyed = !c->ptt;
    m33_hw->demcr |= M33_DEMCR_TRCENA_BITS;
    m33_hw->dwt_ctrl |= M33_DWT_CTRL_CYCCNTENA_BITS;
    s_zz_mic.rd = adc_src_now();         // start with fresh samples
    s_zz_mic.t0_us = s_zz_mic.meter_t0_us = time_us_32();
    return pv_src_start(&c->o, PMIC_LEAD, mic_fill, mic_stop, PMIC_START_MS);
}

bool pmic_active(void) { return s_zz_mic.on && pv_src_active(); }

static double dbfs(double v) { return v > 0.0 ? 20.0 * log10(v / 32768.0) : -999.0; }

void pmic_print_status(void) {
    mp_t *m = &s_zz_mic.mp;
    uint32_t now = time_us_32();
    double win = 1e-6 * (double)(now - s_zz_mic.meter_t0_us);
    double el = 1e-6 * (double)(now - s_zz_mic.t0_us);
    double rms = m->nmeter ? sqrt((double)m->sumsq / m->nmeter) : 0.0;
    double clk = (double)clock_get_hz(clk_sys);
    printf("  mic: ADC%u GPIO%u at %u S/s; level since last status (%.1f s): peak %.1f dBFS, rms %.1f "
           "dBFS (re int16 full scale); peak since start %.1f dBFS; clips %lu, conversion errors %lu, "
           "ADC overruns %lu (%llu samples lost), DC %.1f codes\n", ADCM_INPUT, ADCM_GPIO, ADCM_RATE, win,
           dbfs(m->peak), dbfs(rms), dbfs(m->peak_hold), (unsigned long)m->clips, (unsigned long)m->errors,
           (unsigned long)s_zz_mic.overruns, (unsigned long long)s_zz_mic.lost, m->dc / 65536.0);
    printf("  mic: PTT %s; ADC ring handling %.3f%% of core 0 (%.1f cycles/sample, %lu passes; inside "
           "the voice thread load), %llu samples conditioned\n",
           !s_zz_mic.cfg.ptt ? "off (always transmitting the input)"
                             : s_zz_mic.keyed ? "ENABLED, keyed (GPIO22 held low)" : "ENABLED, released (zero envelope)",
           el > 0.0 ? 100.0 * (double)s_zz_mic.fill_cyc / (el * clk) : 0.0,
           m->n ? (double)s_zz_mic.fill_cyc / (double)m->n : 0.0, (unsigned long)s_zz_mic.fill_calls,
           (unsigned long long)m->n);
    if (s_zz_mic.cfg.ptt) printf("  mic: %lu presses since start\n", (unsigned long)s_zz_mic.presses);
    mp_meter_reset(m);
    s_zz_mic.meter_t0_us = now;
}
