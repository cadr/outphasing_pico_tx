// output.c - HSTX output on GPIO12/13 (raw DDR, clk_hstx = 144 MHz -> 288 MS/s per pin,
// 40 samples per 7.2 MHz cycle), fed by DMA from the slot ring (see output_start_ring).
#include "output.h"

#include "pico/stdlib.h"
#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/structs/busctrl.h"
#include "hardware/structs/hstx_ctrl.h"
#include "hardware/structs/hstx_fifo.h"

static_assert(OUTPUT_MAX_WORDS % OUTPUT_WORD_MULTIPLE == 0, "buffer size must be a multiple of 5 words");

// Slot ring + stream FIFO (.bss, main striped SRAM).
static uint32_t s_buffer[OUTPUT_MAX_WORDS] __attribute__((aligned(4)));

static int s_data_ch = -1;
static int s_ctrl_ch = -1;

static bool s_running = false;
static void (*volatile s_slot_done)(void) = NULL;

uint32_t *output_buffer(void) { return s_buffer; }
bool output_is_running(void) { return s_running; }

// ---------------------------------------------------------------------------
// Pins

static void pads_fast(uint pin) {
    gpio_set_drive_strength(pin, GPIO_DRIVE_STRENGTH_12MA);
    gpio_set_slew_rate(pin, GPIO_SLEW_RATE_FAST);
    gpio_disable_pulls(pin);
}

// Both pins: SIO, output, low. Set the SIO output value and direction BEFORE
// switching FUNCSEL, so the pin goes straight from the engine to a driven low
// (gpio_init would make it an input first, leaving it briefly hi-Z).
static void pins_low_sio(void) {
    for (uint pin = PIN_BRANCH_A; pin <= PIN_BRANCH_B; ++pin) {
        gpio_put(pin, 0);
        gpio_set_dir(pin, GPIO_OUT);
        gpio_set_function(pin, GPIO_FUNC_SIO);   // also clears pad ISO
        pads_fast(pin);
    }
}

static void pins_to_hstx(void) {
    for (uint pin = PIN_BRANCH_A; pin <= PIN_BRANCH_B; ++pin) {
        gpio_set_function(pin, GPIO_FUNC_HSTX);   // FUNCSEL 0, also clears pad ISO
        pads_fast(pin);
    }
}

// ---------------------------------------------------------------------------
// Init

static void __not_in_flash_func(dma_irq0_handler)(void) {
    if (s_data_ch < 0 || !dma_channel_get_irq0_status((uint)s_data_ch)) return;
    dma_channel_acknowledge_irq0((uint)s_data_ch);
    void (*cb)(void) = s_slot_done;
    if (cb) cb();
}

void output_init(void) {
    pins_low_sio();

    s_data_ch = dma_claim_unused_channel(true);
    s_ctrl_ch = dma_claim_unused_channel(true);

    // Bus priority: DMA_R and DMA_W high, so the DMA wins arbitration against the
    // CPUs at the SRAM banks (its reads of s_buffer are the critical path).
    // RP2350-E27 (datasheet D.3.1): at the FASTPERI/APB arbiters these bits are
    // mis-wired. DMA_W actually prioritises DMA *reads* there, and DMA write priority
    // at FASTPERI (where the HSTX FIFO lives) follows the PROC0 bit. We deliberately
    // do NOT set PROC0: it would also raise core 0 to DMA's level at the SRAM banks,
    // and the CPU barely touches FASTPERI while streaming (only one HSTX FIFO STAT
    // read per `status` command, never a tight loop), so DMA writes there are
    // uncontended anyway.
    busctrl_hw->priority = BUSCTRL_BUS_PRIORITY_DMA_W_BITS | BUSCTRL_BUS_PRIORITY_DMA_R_BITS;

    hstx_ctrl_hw->csr = 0;

    // Slot IRQ (enabled per channel only while the ring plays).
    irq_set_exclusive_handler(DMA_IRQ_0, dma_irq0_handler);
    irq_set_enabled(DMA_IRQ_0, true);
}

// ---------------------------------------------------------------------------
// Stop

void output_stop(void) {
    // Pins first, so whatever the engines do while stopping is not visible.
    pins_low_sio();

    // Abort recipe from datasheet 12.6.8.3 / erratum RP2350-E5: aborting a channel
    // can re-trigger it or fire its CHAIN_TO, so first clear EN on both channels,
    // then abort both in a single write and wait until the abort register reads 0.
    hw_clear_bits(&dma_hw->ch[s_data_ch].al1_ctrl, DMA_CH0_CTRL_TRIG_EN_BITS);
    hw_clear_bits(&dma_hw->ch[s_ctrl_ch].al1_ctrl, DMA_CH0_CTRL_TRIG_EN_BITS);
    dma_hw->abort = (1u << s_data_ch) | (1u << s_ctrl_ch);
    while (dma_hw->abort) tight_loop_contents();
    dma_channel_set_irq0_enabled((uint)s_data_ch, false);
    dma_channel_acknowledge_irq0((uint)s_data_ch);
    s_slot_done = NULL;

    // HSTX: EN=0 flushes the shift register but not the FIFO. Drain leftover words
    // by running HSTX briefly with the pins on SIO (8 words x 8 clocks), then stop.
    if (hstx_ctrl_hw->csr & HSTX_CTRL_CSR_EN_BITS) {
        for (int i = 0; i < 1000 && !(hstx_fifo_hw->stat & HSTX_FIFO_STAT_EMPTY_BITS); ++i)
            tight_loop_contents();
    }
    hstx_ctrl_hw->csr = 0;

    s_running = false;
}

// ---------------------------------------------------------------------------
// Start
//
// Crossbar: CSR SHIFT=2, N_SHIFTS=8. In HSTX cycle j (0..7) the shift register holds
// word >>> 2j; BIT0 outputs bit 2j (P, first) then 2j+1 (N) = branch A samples 2j,
// 2j+1; BIT1 outputs bits 16+2j, 17+2j = branch B samples 2j, 2j+1.
//
// DMA: data_ch: 32-bit, slot -> HSTX FIFO, paced by DREQ_HSTX, TRANS_COUNT =
// slot_words, IRQ0 at each slot end, CHAIN_TO ctrl_ch; ctrl_ch copies ptrs[i] ->
// data_ch AL3_READ_ADDR_TRIG, reading ptrs with an address ring of OUTPUT_RING_SLOTS
// words, so it walks the slot table forever. The FIFO (8 words = 64 HSTX clocks) covers
// the few-cycle reload latency.

uint32_t __not_in_flash_func(output_read_addr)(void) {
    return dma_hw->ch[s_data_ch].read_addr;
}

bool output_start_ring(uint32_t *const *ptrs, uint32_t slot_words, void (*slot_done)(void)) {
    output_stop();
    if (slot_words == 0 || slot_words % OUTPUT_WORD_MULTIPLE ||
        ((uintptr_t)ptrs & (OUTPUT_RING_PTRS_ALIGN - 1u)))
        return false;

    hstx_ctrl_hw->csr = 0;
    hstx_ctrl_hw->bit[0] = (0u << HSTX_CTRL_BIT0_SEL_P_LSB) | (1u << HSTX_CTRL_BIT0_SEL_N_LSB);  // 0x100
    hstx_ctrl_hw->bit[1] = (16u << HSTX_CTRL_BIT0_SEL_P_LSB) | (17u << HSTX_CTRL_BIT0_SEL_N_LSB); // 0x1110
    for (int i = 2; i < 8; ++i) hstx_ctrl_hw->bit[i] = 0;

    dma_channel_config c = dma_channel_get_default_config((uint)s_data_ch);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_32);
    channel_config_set_read_increment(&c, true);
    channel_config_set_write_increment(&c, false);
    channel_config_set_dreq(&c, DREQ_HSTX);
    channel_config_set_chain_to(&c, (uint)s_ctrl_ch);
    channel_config_set_high_priority(&c, true);
    dma_channel_configure((uint)s_data_ch, &c, &hstx_fifo_hw->fifo, ptrs[0], slot_words, false);

    dma_channel_config k = dma_channel_get_default_config((uint)s_ctrl_ch);
    channel_config_set_transfer_data_size(&k, DMA_SIZE_32);
    channel_config_set_read_increment(&k, true);
    channel_config_set_write_increment(&k, false);
    channel_config_set_ring(&k, false, 6u);   // 2^6 = 64 bytes = OUTPUT_RING_SLOTS pointers
    channel_config_set_high_priority(&k, true);
    dma_channel_configure((uint)s_ctrl_ch, &k, &dma_hw->ch[s_data_ch].al3_read_addr_trig,
                          &ptrs[1], 1, false);

    s_slot_done = slot_done;
    dma_channel_acknowledge_irq0((uint)s_data_ch);
    dma_channel_set_irq0_enabled((uint)s_data_ch, true);

    dma_channel_start((uint)s_data_ch);
    for (int i = 0; i < 1000 && !(hstx_fifo_hw->stat & HSTX_FIFO_STAT_FULL_BITS); ++i)
        tight_loop_contents();
    hstx_ctrl_hw->csr = (8u << HSTX_CTRL_CSR_N_SHIFTS_LSB)   // 8 shifts per word
                      | (2u << HSTX_CTRL_CSR_SHIFT_LSB)      // rotate right 2 per cycle
                      | HSTX_CTRL_CSR_EN_BITS;               // = 0x00080201
    pins_to_hstx();

    s_running = true;
    return true;
}
