// voice_ram.h - SRAM placement of the on-Pico voice path's hot code and tables.
//
// On the Pico the voice chain (decimator, Weaver, angle stage, pump, stream push) runs from SRAM, not through the 16 KB XIP cache it would otherwise share
// with USB, the console and the main loop (core 0 falls behind
// then). The SDK's `.after_data.<group>`
// sections are copied to RAM at boot and are placed AFTER every `.time_critical`
// section, so the render kernels (rtgen_*_m33, live.c, rtgen.c) keep their SRAM
// addresses. Only .bss moves up (by the size of this code and its tables).
//
// Core 0 only: none of this is reachable from core 1.
#ifndef VOICE_RAM_H
#define VOICE_RAM_H

#define VOICE_RAM_FUNC __attribute__((section(".after_data.voice_code")))
#define VOICE_RAM_DATA __attribute__((section(".after_data.voice_data")))

#endif
