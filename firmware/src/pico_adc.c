// pico_adc.c - free-running ADC0 into a chained-DMA ring (see pico_adc.h).
#include "pico_adc.h"

#include <inttypes.h>
#include <stdio.h>

#include "pico/stdlib.h"
#include "hardware/adc.h"
#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "hardware/sync.h"

#include "voice_ram.h"

static_assert((ADCM_RING_N & (ADCM_RING_N - 1u)) == 0, "ADC ring: a power of 2");
static_assert(ADCM_TAKE_KEEP < ADCM_RING_N - ADCM_TAKE_MARGIN, "ADC ring: keep < N - margin");

// State. The names sort after the render code's .bss objects (the linker sorts .bss by
// alignment, then name), so adding them moves none of those.
static uint16_t s_zz_adc_ring[ADCM_RING_N] __attribute__((aligned(4)));
static struct {
    int data_ch, ctrl_ch;                // claimed at the first start (-1: not yet)
    bool claimed;
    uint32_t users;
    bool running;
    uint64_t t0_us;                      // START_MANY
    uint64_t last;                       // last adc_src_now() (monotonic)
    uint32_t fifo_over;
    int32_t dev_max;                     // max |timer estimate - DMA position| (samples)
    uint32_t dev_bad;                    // positions with |dev| > N/4 (clock mismatch)
    uint32_t starts;
    volatile uint16_t *ring_start;       // the control channel's source word
    uint32_t pad[2];                     // layout only: s_buffer (output.c) keeps its SRAM banks
} s_zz_adc;

const volatile uint16_t *adc_src_ring(void) { return s_zz_adc_ring; }

static void dma_stop(void) {
    // Datasheet 12.6.8.3 / RP2350-E5 (as output.c): clear EN on both, abort both at once.
    hw_clear_bits(&dma_hw->ch[s_zz_adc.data_ch].al1_ctrl, DMA_CH0_CTRL_TRIG_EN_BITS);
    hw_clear_bits(&dma_hw->ch[s_zz_adc.ctrl_ch].al1_ctrl, DMA_CH0_CTRL_TRIG_EN_BITS);
    dma_hw->abort = (1u << s_zz_adc.data_ch) | (1u << s_zz_adc.ctrl_ch);
    while (dma_hw->abort) tight_loop_contents();
}

static bool adc_start(void) {
    if (!s_zz_adc.claimed) {
        int d = dma_claim_unused_channel(false), c = dma_claim_unused_channel(false);
        if (d < 0 || c < 0) {
            if (d >= 0) dma_channel_unclaim((uint)d);
            if (c >= 0) dma_channel_unclaim((uint)c);
            return false;
        }
        s_zz_adc.data_ch = d;
        s_zz_adc.ctrl_ch = c;
        s_zz_adc.claimed = true;
    }
    adc_init();                          // resets the block, EN, waits for READY
    adc_gpio_init(ADCM_GPIO);             // NULL function, no pulls, IE cleared (RP2350-E9)
    adc_select_input(ADCM_INPUT);
    adc_set_round_robin(0);
    adc_hw->div = ADCM_DIV_INT << ADC_DIV_INT_LSB;   // FRAC 0: 1024 cycles, no dithered pacing
    adc_fifo_setup(true, true, 1, true, false);     // FIFO, DREQ at 1, error flag in bit 15
    adc_fifo_drain();
    adc_hw->fcs = adc_hw->fcs | ADC_FCS_OVER_BITS | ADC_FCS_UNDER_BITS;   // RW fields kept, W1C flags cleared

    s_zz_adc.ring_start = s_zz_adc_ring;
    dma_channel_config d = dma_channel_get_default_config((uint)s_zz_adc.data_ch);
    channel_config_set_transfer_data_size(&d, DMA_SIZE_16);
    channel_config_set_read_increment(&d, false);
    channel_config_set_write_increment(&d, true);
    channel_config_set_dreq(&d, DREQ_ADC);
    channel_config_set_chain_to(&d, (uint)s_zz_adc.ctrl_ch);
    dma_channel_configure((uint)s_zz_adc.data_ch, &d, s_zz_adc_ring, &adc_hw->fifo, ADCM_RING_N, false);
    dma_channel_config c = dma_channel_get_default_config((uint)s_zz_adc.ctrl_ch);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_32);
    channel_config_set_read_increment(&c, false);
    channel_config_set_write_increment(&c, false);
    dma_channel_configure((uint)s_zz_adc.ctrl_ch, &c, &dma_hw->ch[s_zz_adc.data_ch].al2_write_addr_trig,
                          &s_zz_adc.ring_start, 1, false);
    dma_channel_start((uint)s_zz_adc.data_ch);   // waits for the ADC's DREQ

    uint32_t irq = save_and_disable_interrupts();
    s_zz_adc.t0_us = time_us_64();
    adc_run(true);
    restore_interrupts(irq);
    s_zz_adc.last = 0;
    s_zz_adc.fifo_over = 0;
    s_zz_adc.dev_max = 0;
    s_zz_adc.dev_bad = 0;
    s_zz_adc.starts++;
    s_zz_adc.running = true;
    return true;
}

static void adc_stop(void) {
    s_zz_adc.running = false;
    adc_run(false);
    while (!(adc_hw->cs & ADC_CS_READY_BITS)) tight_loop_contents();   // conversion in flight
    dma_stop();
    adc_fifo_setup(false, false, 0, false, false);
    adc_fifo_drain();
    hw_clear_bits(&adc_hw->cs, ADC_CS_EN_BITS);
}

bool adc_src_acquire(void) {
    if (s_zz_adc.users == 0 && !adc_start()) return false;
    s_zz_adc.users++;
    return true;
}

void adc_src_release(void) {
    if (s_zz_adc.users == 0) return;
    if (--s_zz_adc.users == 0) adc_stop();
}

// Absolute samples written: the timer's estimate picks the lap of the DMA write index.
// SRAM: the microphone pump calls it on every working pass.
uint64_t VOICE_RAM_FUNC adc_src_now(void) {
    if (!s_zz_adc.running) return s_zz_adc.last;
    uint64_t t = time_us_64();
    uint32_t w = (uint32_t)(dma_hw->ch[s_zz_adc.data_ch].write_addr - (uintptr_t)s_zz_adc_ring) >> 1;
    int32_t dev;
    uint64_t a = adcpos_abs(adcpos_est(t - s_zz_adc.t0_us), w & (ADCM_RING_N - 1u), ADCM_RING_N, &dev);
    int32_t ad = dev < 0 ? -dev : dev;
    if (ad > s_zz_adc.dev_max) s_zz_adc.dev_max = ad;
    if (ad > (int32_t)(ADCM_RING_N / 4u)) s_zz_adc.dev_bad++;
    if (a < s_zz_adc.last) a = s_zz_adc.last;   // never backwards
    s_zz_adc.last = a;
    return a;
}

static uint32_t fifo_over(void) {
    if (s_zz_adc.running && (adc_hw->fcs & ADC_FCS_OVER_BITS)) {
        adc_hw->fcs = (adc_hw->fcs & ~ADC_FCS_UNDER_BITS) | ADC_FCS_OVER_BITS;   // RW kept, OVER (W1C) cleared
        s_zz_adc.fifo_over++;
    }
    return s_zz_adc.fifo_over;
}

void adc_print_status(void) {
    if (!s_zz_adc.running) return;
    uint64_t n = adc_src_now();
    printf("  adc: %" PRIu64 " samples, DMA laps %" PRIu64 ", FIFO overflows %lu, position check: max "
           "|timer - DMA| %ld samples, mismatches %lu\n", n, n / ADCM_RING_N, (unsigned long)fifo_over(),
           (long)s_zz_adc.dev_max, (unsigned long)s_zz_adc.dev_bad);
}
