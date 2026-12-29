cmake_minimum_required(VERSION 3.13)

set(PICO_BOARD pico2_w)   # the radio is not linked and stays off

include(pico_sdk_import.cmake)

project(outphasing_pico_tx C CXX ASM)
set(CMAKE_C_STANDARD 11)

pico_sdk_init()

# Firmware version shown on the console (scripts/build.sh re-runs configure on every build).
set(LINC_FW_GIT "unknown")
find_package(Git QUIET)
if (GIT_FOUND)
    execute_process(
        COMMAND ${GIT_EXECUTABLE} describe --always --dirty --tags
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
        OUTPUT_VARIABLE _git_desc
        RESULT_VARIABLE _git_rc
        ERROR_QUIET OUTPUT_STRIP_TRAILING_WHITESPACE)
    if (_git_rc EQUAL 0 AND NOT _git_desc STREQUAL "")
        set(LINC_FW_GIT "${_git_desc}")
    endif()
endif()

# Keep this order: it is the order of the time-critical code in SRAM, and the speed of the
# render kernels depends on their addresses.
set(LINC_SOURCES
    src/main.c
    src/output.c
    src/rtgen.c
    src/live.c
    src/fault.c
    src/band.c
    src/band_select.c
    src/band_table.c
    src/voice_weaver.c
    src/voice_angle.c
    src/voice_tx.c
    src/pico_voice.c
    src/mic_proc.c
    src/pico_adc.c
    src/pico_mic.c
)
set(LINC_SOURCES_LAST src/rtgen_k2_ram.c)

add_executable(outphasing_pico_tx ${LINC_SOURCES} src/rtgen_m33.S ${LINC_SOURCES_LAST})
target_include_directories(outphasing_pico_tx PRIVATE src)

# Warnings for our own sources only (SDK sources are compiled into the same target).
set_source_files_properties(${LINC_SOURCES} ${LINC_SOURCES_LAST} PROPERTIES COMPILE_OPTIONS "-Wall;-Wextra;-Wshadow;-Wdouble-promotion")

target_compile_definitions(outphasing_pico_tx PRIVATE
    # 144 MHz clk_sys from runtime init: 12 MHz x 120 = 1440 MHz VCO, /5 /2.
    # (clk_peri and clk_hstx follow clk_sys.) Keep the four values consistent, and equal
    # to the default anchor of src/band_table.c.
    SYS_CLK_HZ=144000000
    PLL_SYS_VCO_FREQ_HZ=1440000000
    PLL_SYS_POSTDIV1=5
    PLL_SYS_POSTDIV2=2
    LINC_FW_GIT="${LINC_FW_GIT}"
    # Core 0's stack: all of SCRATCH_Y (4 KB). It carries thread mode plus the render, USB
    # and DMA IRQs. Core 1 has its own 2 KB array at the bottom of SCRATCH_X (live.c).
    PICO_STACK_SIZE=0x1000
    PICO_CORE1_STACK_SIZE=0
    # An overflow of either stack is a HardFault, and src/fault.c resets the chip.
    PICO_USE_STACK_GUARDS=1
)

target_link_libraries(outphasing_pico_tx
    pico_stdlib
    hardware_adc
    hardware_clocks
    hardware_dma
    hardware_resets
    hardware_watchdog
    pico_multicore
)

# Layout padding (main.c, rtgen_k2_ram.c): nothing references it, so ask the linker to keep it.
target_link_options(outphasing_pico_tx PRIVATE
    LINKER:--undefined=linc_layout_pad1 LINKER:--undefined=linc_layout_pad2)

pico_set_program_name(outphasing_pico_tx "outphasing_pico_tx")
pico_set_program_description(outphasing_pico_tx "Push-to-talk LINC/outphasing SSB transmitter: HSTX on GPIO12/13")
pico_set_program_version(outphasing_pico_tx "${LINC_FW_GIT}")

pico_enable_stdio_usb(outphasing_pico_tx 1)
pico_enable_stdio_uart(outphasing_pico_tx 0)

pico_add_extra_outputs(outphasing_pico_tx)
