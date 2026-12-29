// HardFault handler and its reset breadcrumb (fault.h).
//
// Stack guards (firmware/CMakeLists.txt PICO_USE_STACK_GUARDS=1): the SDK sets
// MSPLIM to the bottom of each core's stack (core 0: __StackBottom, the bottom of
// SCRATCH_Y, in runtime_init; core 1: s_core1_stack, in core1_wrapper at every
// multicore_launch_core1_with_stack). An instruction or an exception entry that
// would move sp below MSPLIM raises a stack-limit UsageFault (CFSR.STKOF); the
// UsageFault handler is not enabled, so it escalates to this HardFault handler.
// MSPLIM checks only sp, not ordinary stores, so the stack painting below sp
// (live.c) is unaffected.
//
// The handler uses no stack at all (naked, registers only: sp may sit at the limit
// with no frame written) and runs from RAM. It records 'HF'|core, CFSR and the stacked
// PC in watchdog scratch 1..3 (kept across a watchdog reset; scratch 0 is the stall
// crumb, the SDK uses 4..7) and forces an immediate watchdog reset of the whole chip
// (PSM WDSEL as the SDK's watchdog_enable sets it), which lands in the normal boot state.
// At boot, fault_capture() takes the record and the greeting / `status` print the NOTE.
#include "fault.h"

#include <stdio.h>

#include "hardware/regs/addressmap.h"
#include "hardware/regs/m33.h"
#include "hardware/regs/psm.h"
#include "hardware/regs/sio.h"
#include "hardware/regs/watchdog.h"
#include "hardware/structs/watchdog.h"

#define FAULT_MAGIC 0x48460000u   // 'H' 'F' in the upper half, core number below

// The naked handler below spells these as literals.
_Static_assert(PPB_BASE + M33_CFSR_OFFSET == 0xE000ED28u, "CFSR address");
_Static_assert(SIO_BASE + SIO_CPUID_OFFSET == 0xD0000000u, "SIO CPUID address");
_Static_assert(WATCHDOG_BASE == 0x400D8000u && WATCHDOG_SCRATCH1_OFFSET == 0x10u &&
               WATCHDOG_SCRATCH2_OFFSET == 0x14u && WATCHDOG_SCRATCH3_OFFSET == 0x18u &&
               WATCHDOG_CTRL_OFFSET == 0u, "watchdog registers");
_Static_assert(WATCHDOG_CTRL_TRIGGER_BITS == 0x80000000u, "watchdog trigger bit");
_Static_assert(PSM_BASE + REG_ALIAS_SET_BITS + PSM_WDSEL_OFFSET == 0x4001A008u, "PSM WDSEL set alias");
_Static_assert((PSM_WDSEL_BITS & ~(PSM_WDSEL_ROSC_BITS | PSM_WDSEL_XOSC_BITS)) == 0x01FFFFF3u,
               "PSM WDSEL bits");
_Static_assert(WATCHDOG_BASE + REG_ALIAS_SET_BITS == 0x400DA000u, "watchdog set alias");

// Overrides the SDK's weak isr_hardfault (crt0.S: bkpt, i.e. lockup without a debugger).
void __attribute__((naked, used, section(".time_critical.isr_hardfault"))) isr_hardfault(void) {
    __asm volatile(
        "ldr   r0, =0xE000ED28      \n"   // SCB CFSR (which fault: STKOF is bit 20)
        "ldr   r1, [r0]             \n"
        "ldr   r0, =0xD0000000      \n"   // SIO CPUID: core number
        "ldr   r2, [r0]             \n"
        "ldr   r0, =0x48460000      \n"   // FAULT_MAGIC
        "orrs  r2, r2, r0           \n"
        "tst   lr, #4               \n"   // EXC_RETURN.SPSEL: frame on MSP or PSP
        "ite   eq                   \n"
        "mrseq r3, msp              \n"
        "mrsne r3, psp              \n"
        "ldr   r3, [r3, #24]        \n"   // stacked PC (stale if no frame was written)
        "ldr   r0, =0x400D8000      \n"   // watchdog
        "str   r2, [r0, #0x10]      \n"   // scratch 1: magic | core
        "str   r1, [r0, #0x14]      \n"   // scratch 2: CFSR
        "str   r3, [r0, #0x18]      \n"   // scratch 3: stacked PC
        "ldr   r0, =0x4001A008      \n"   // PSM WDSEL (set alias): reset all but the oscillators
        "ldr   r1, =0x01FFFFF3      \n"
        "str   r1, [r0]             \n"
        "ldr   r0, =0x400DA000      \n"   // watchdog CTRL (set alias)
        "mov   r1, #0x80000000      \n"   // TRIGGER: reset now
        "str   r1, [r0]             \n"
        "1: b  1b                   \n"
        ".ltorg                     \n");
}

static uint32_t s_core, s_cfsr, s_pc;
static bool s_valid;

void fault_capture(void) {
    uint32_t tag = watchdog_hw->scratch[1];
    s_valid = (tag & 0xFFFF0000u) == FAULT_MAGIC && (watchdog_hw->reason & WATCHDOG_REASON_FORCE_BITS);
    s_core = tag & 0xFFFFu;
    s_cfsr = watchdog_hw->scratch[2];
    s_pc = watchdog_hw->scratch[3];
    watchdog_hw->scratch[1] = watchdog_hw->scratch[2] = watchdog_hw->scratch[3] = 0;
}

void fault_print_note(void) {
    if (!s_valid) return;
    if (s_cfsr & M33_CFSR_UFSR_STKOF_BITS)
        printf("NOTE: last reset was forced by the HardFault handler: core %lu STACK OVERFLOW "
               "(stack limit, CFSR 0x%08lx, stacked pc 0x%08lx)\n",
               (unsigned long)s_core, (unsigned long)s_cfsr, (unsigned long)s_pc);
    else
        printf("NOTE: last reset was forced by the HardFault handler: core %lu fault "
               "(CFSR 0x%08lx, stacked pc 0x%08lx)\n",
               (unsigned long)s_core, (unsigned long)s_cfsr, (unsigned long)s_pc);
}
