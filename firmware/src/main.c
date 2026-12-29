// main.c - push-to-talk SSB transmitter on a Raspberry Pi Pico 2 W (RP2350).
//
// Boots straight into microphone mode: ADC0 (GPIO26) -> voice chain -> two constant-
// envelope square waves on GPIO12 (branch A) and GPIO13 (branch B), whose sum is the
// SSB signal (LINC / outphasing). It transmits only while GPIO22 is held to GND.
// The USB serial console is optional (type `help`).
#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "pico/stdlib.h"
#include "pico/stdio_usb.h"
#include "hardware/clocks.h"
#include "hardware/resets.h"
#include "hardware/watchdog.h"
#include "hardware/structs/watchdog.h"

#include "band.h"
#include "fault.h"
#include "live.h"
#include "output.h"
#include "pico_adc.h"
#include "pico_mic.h"
#include "pico_voice.h"

#ifndef LINC_FW_GIT
#define LINC_FW_GIT "unknown"
#endif
#define LINC_FW_VERSION "outphasing_pico_tx (git " LINC_FW_GIT ")"

#define LINE_MAX          96
#define LIVE_MAX_TOTAL_HZ 88000.0   // |tone| + |offset| at 7.2 MHz: block table range (rtgen.h);
                                    // scales with the window rate (live_max_total_hz)
// Watchdog: fed by the main loop. It only fires if core 0 thread mode stops running
// (interrupts stuck off, or the render IRQ starving it); the reboot lands in the
// normal boot state (microphone mode, silent until the button is pressed).
#define WATCHDOG_MS       8000u
// Stall breadcrumb: a 250 ms repeating timer (IRQ) checks the thread-mode heartbeat;
// if it is older than STALL_CRUMB_US it writes WD_CRUMB_STALL to watchdog scratch 0
// (kept across a watchdog reset; the SDK uses scratch 4..7). The watchdog REASON bits
// alone are not proof of a hang: a picotool reboot also leaves them set.
#define STALL_CRUMB_US    3000000u
#define WD_CRUMB_STALL    0x5354414cu   // "STAL"

// Layout only: keeps the render kernels (the SRAM code after it, whose speed depends on
// its addresses) where they were when the timing was measured on hardware.
const uint32_t __attribute__((section(".time_critical.layout_pad"))) linc_layout_pad1[23] = { 0 };

// What is being transmitted (kept while `off`, so `on` can resume it).
typedef enum { MODE_MIC, MODE_TONE } mode_kind_t;
static struct {
    mode_kind_t kind;
    pmic_cfg_t mic;         // MODE_MIC
    double hz, level;       // MODE_TONE: offset from the carrier, amplitude 0..1
} s_mode = { MODE_MIC, { { true, false }, true }, 0.0, 0.0 };   // LSB, clip, push-to-talk

// |tone| + |offset| limit at the current window rate (the per-window step range of
// the block table is fixed, so the limit in Hz scales with the anchor).
static double live_max_total_hz(void) { return LIVE_MAX_TOTAL_HZ * (rtgen_fc_hz() / RTGEN_FC_HZ); }

static double carrier_hz(void) { return band_now_fc_hz() + live_offset_hz(); }

static void print_playing(void) {
    if (!output_is_running()) {
        printf("OUTPUT OFF (GPIO12/13 driven low). `on` resumes the last mode.\n");
        return;
    }
    if (s_mode.kind == MODE_TONE)
        printf("TONE %+.1f Hz from the carrier %.1f Hz, level %.3f\n", s_mode.hz, carrier_hz(), s_mode.level);
    else
        printf("MIC %s, %s, %s; carrier %.1f Hz\n", s_mode.mic.o.lsb ? "LSB" : "USB",
               s_mode.mic.o.linear ? "linear" : "clip",
               s_mode.mic.ptt ? "push-to-talk (GPIO22 to GND)" : "OPEN (always transmitting)", carrier_hz());
}

// Start whatever s_mode describes. If it cannot start, the output stays off.
static void apply_mode(void) {
    live_stop();
    bool ok = s_mode.kind == MODE_TONE ? live_start_tone(s_mode.hz, s_mode.level) : pmic_start(&s_mode.mic);
    if (!ok) {
        printf("ERROR: could not start\n");
        live_stop();
    }
}

// ---------------------------------------------------------------------------
// Clocks

static void clocks_setup(void) {
    // clk_sys is already 144 MHz from runtime init (SYS_CLK_HZ & PLL_SYS_* compile
    // definitions). Configure clk_hstx explicitly = clk_sys / 1, so the hardware
    // and the SDK's bookkeeping (clock_get_hz) agree. HSTX is held in reset around
    // the aux-mux change because the mux can glitch (datasheet 8.1.3.2).
    reset_block_mask(RESETS_RESET_HSTX_BITS);
    clock_configure_undivided(clk_hstx, 0, CLOCKS_CLK_HSTX_CTRL_AUXSRC_VALUE_CLK_SYS,
                              clock_get_hz(clk_sys));
    unreset_block_mask_wait_blocking(RESETS_RESET_HSTX_BITS);
}

// ---------------------------------------------------------------------------
// Watchdog, heartbeat and reset reason

static volatile uint32_t s_heartbeat_us;
static repeating_timer_t s_stall_timer;
static uint32_t s_boot_wd_reason, s_boot_crumb;

// Feed the watchdog and the stall detector. Every loop on core 0 calls this.
static void keepalive(void) {
    watchdog_update();
    s_heartbeat_us = time_us_32();
}

// Core 0 work of every main-loop pass: keepalive, core 0's share of the RF generation,
// and the voice chain.
static void background(void) {
    keepalive();
    live_poll_timed();
    pv_poll();
}

static bool stall_timer_cb(repeating_timer_t *t) {
    (void)t;
    // Set while stalled, cleared once thread mode runs again (so a stall that
    // recovered cannot later be blamed for a picotool reboot).
    watchdog_hw->scratch[0] = (time_us_32() - s_heartbeat_us > STALL_CRUMB_US) ? WD_CRUMB_STALL : 0u;
    return true;
}

static void reset_reason_capture(void) {
    s_boot_wd_reason = watchdog_hw->reason;
    s_boot_crumb = watchdog_hw->scratch[0];
    watchdog_hw->scratch[0] = 0;
    fault_capture();
}

static void print_reset_note(void) {
    fault_print_note();
    if ((s_boot_wd_reason & WATCHDOG_REASON_TIMER_BITS) && s_boot_crumb == WD_CRUMB_STALL)
        printf("NOTE: last reset was by the watchdog: core 0 thread mode had stalled (firmware hang)\n");
}

// ---------------------------------------------------------------------------
// Commands

static void cmd_help(void) {
    printf("Commands (case-insensitive):\n"
           "  help              this text\n"
           "  status            mode, levels, load and error counters\n"
           "  version           firmware version\n"
           "  mic [lsb|usb] [clip|linear] [ptt|open]\n"
           "                    transmit the microphone; default lsb clip ptt (as at power-up).\n"
           "                    clip: speech leveler + clipper; open: transmit without the button\n"
           "  tone <hz> <level> test tone at carrier + hz (0 = carrier), level 0..1: transmits at once\n"
           "  tune <hz>         7000000..7300000 or 14000000..14350000 (not kept over a power cycle)\n"
           "  off | on          stop the output, GPIO12/13 low | resume the last mode\n");
}

static void cmd_status(void) {
    printf("%s\n", LINC_FW_VERSION);
    print_reset_note();
    print_playing();
    if (!live_running()) return;
    live_print_status();
    if (s_mode.kind == MODE_MIC && pmic_active()) {
        pv_print_status();
        pmic_print_status();
        adc_print_status();
    }
}

static bool str_ieq(const char *a, const char *b) {
    while (*a && *b) {
        if (tolower((unsigned char)*a) != tolower((unsigned char)*b)) return false;
        ++a; ++b;
    }
    return *a == *b;
}

// Split off the next space-separated token (NUL-terminates it); NULL if none left.
static char *next_token(char **p) {
    while (isspace((unsigned char)**p)) ++*p;
    if (!**p) return NULL;
    char *tok = *p;
    while (**p && !isspace((unsigned char)**p)) ++*p;
    if (**p) *(*p)++ = '\0';
    return tok;
}

static void cmd_mic(char *p) {
    pmic_cfg_t c = { { true, false }, true };
    char *t;
    while ((t = next_token(&p)) != NULL) {
        if (str_ieq(t, "lsb")) c.o.lsb = true;
        else if (str_ieq(t, "usb")) c.o.lsb = false;
        else if (str_ieq(t, "clip")) c.o.linear = false;
        else if (str_ieq(t, "linear")) c.o.linear = true;
        else if (str_ieq(t, "ptt")) c.ptt = true;
        else if (str_ieq(t, "open")) c.ptt = false;
        else {
            printf("usage: mic [lsb|usb] [clip|linear] [ptt|open]\n");
            return;
        }
    }
    s_mode.kind = MODE_MIC;
    s_mode.mic = c;
    apply_mode();
    print_playing();
}

static void cmd_tone(char *p) {
    double v[2];
    for (int i = 0; i < 2; ++i) {
        char *t = next_token(&p), *end = NULL;
        v[i] = t ? strtod(t, &end) : (double)NAN;
        if (!t || *end || !isfinite(v[i])) {
            printf("usage: tone <hz from the carrier, |hz| <= 50000> <level 0..1>\n");
            return;
        }
    }
    if (next_token(&p) || fabs(v[0]) > 50000.0 || v[1] < 0.0 || v[1] > 1.0) {
        printf("usage: tone <hz from the carrier, |hz| <= 50000> <level 0..1>\n");
        return;
    }
    if (fabs(v[0]) + fabs(live_offset_hz()) > live_max_total_hz()) {
        printf("ERR |tone| + |carrier offset| must be <= %.0f Hz\n", live_max_total_hz());
        return;
    }
    s_mode.kind = MODE_TONE;
    s_mode.hz = v[0];
    s_mode.level = v[1];
    apply_mode();
    print_playing();
}

// tune <hz>: PLL_SYS to the nearest clock anchor (band.c), the residual as live offset.
static void cmd_tune(char *p) {
    char *tok = next_token(&p), *end = NULL;
    double f = tok ? strtod(tok, &end) : (double)NAN;
    if (!tok || *end || next_token(&p) || !isfinite(f) || !band_hz_ok(f)) {
        printf("usage: tune <hz>  (%.0f..%.0f or %.0f..%.0f); now %.1f Hz\n", BAND_MIN_HZ, BAND_MAX_HZ,
               BAND20_MIN_HZ, BAND20_MAX_HZ, carrier_hz());
        return;
    }
    const uint32_t idx = band_select(f);
    const bool was_running = output_is_running();
    live_stop();                       // core 1 parked, DMA aborted, HSTX off, pins low
    band_retune_t r;
    const bool ok = band_retune(idx, &r);
    live_clock_changed();
    if (ok) live_set_offset(f - band_fc_hz(&band_anchors[idx]));   // <= 16.7 kHz << rtgen_nco_max_hz()
    live_prepare_table();              // band change: rebuild the block table
    if (!ok) printf("ERR PLL_SYS did not lock; %s\n", r.fell_back ? "back on 144 MHz" : "clk_sys left on 48 MHz");
    printf("carrier %.1f Hz\n", carrier_hz());
    if (was_running) apply_mode();     // same mode, new clock
    print_playing();
}

static void handle_line(char *line) {
    // Split into lowercase command and (trimmed) argument.
    char *cmd = line;
    while (isspace((unsigned char)*cmd)) ++cmd;
    char *arg = cmd;
    while (*arg && !isspace((unsigned char)*arg)) { *arg = (char)tolower((unsigned char)*arg); ++arg; }
    if (*arg) *arg++ = '\0';
    while (isspace((unsigned char)*arg)) ++arg;
    for (char *e = arg + strlen(arg); e > arg && isspace((unsigned char)e[-1]); ) *--e = '\0';

    if (*cmd == '\0') return;
    if (!strcmp(cmd, "help") || !strcmp(cmd, "?")) cmd_help();
    else if (!strcmp(cmd, "status")) cmd_status();
    else if (!strcmp(cmd, "version")) printf("%s\n", LINC_FW_VERSION);
    else if (!strcmp(cmd, "mic")) cmd_mic(arg);
    else if (!strcmp(cmd, "tone")) cmd_tone(arg);
    else if (!strcmp(cmd, "tune")) cmd_tune(arg);
    else if (!strcmp(cmd, "off")) { live_stop(); print_playing(); }
    else if (!strcmp(cmd, "on")) { apply_mode(); print_playing(); }
    else printf("unknown command '%s' (try `help`)\n", cmd);
}

// Non-blocking line reader with echo and backspace.
static void serial_poll(void) {
    static char line[LINE_MAX];
    static size_t len = 0;
    int c;
    while ((c = getchar_timeout_us(0)) != PICO_ERROR_TIMEOUT) {
        if (c == '\r' || c == '\n') {
            if (c == '\r' || len > 0) {   // treat CRLF as one line end
                printf("\n");
                line[len] = '\0';
                handle_line(line);
                len = 0;
                printf("> ");
            }
        } else if (c == 0x08 || c == 0x7f) {
            if (len > 0) { --len; printf("\b \b"); }
        } else if (isprint(c) && len < LINE_MAX - 1) {
            line[len++] = (char)c;
            putchar(c);
        }
    }
}

// ---------------------------------------------------------------------------

int main(void) {
    reset_reason_capture();
    band_init();        // bookkeeping only: the boot anchor (144 MHz, 7.200 MHz)
    clocks_setup();
    stdio_init_all();   // USB CDC; output is dropped if no host is connected
    output_init();
    live_init();
    apply_mode();       // microphone, push-to-talk
    keepalive();
    add_repeating_timer_ms(250, stall_timer_cb, NULL, &s_stall_timer);
    watchdog_enable(WATCHDOG_MS, true);

    bool was_connected = false;
    while (true) {
        background();
        serial_poll();
        uint32_t ov_under, ov_slots;
        if (live_take_overload(&ov_under, &ov_slots))
            printf("\nOVERLOAD: %lu of %lu RF slots underran; output off, `on` retries.\n> ",
                   (unsigned long)ov_under, (unsigned long)ov_slots);
        if (pv_take_overload_note())
            printf("\nVOICE OVERLOAD: the voice chain fell behind real time (see `status`).\n> ");

        // Greet a terminal when it connects (boot messages are usually missed).
        bool connected = stdio_usb_connected();
        if (connected && !was_connected) {
            printf("\n%s\n", LINC_FW_VERSION);
            print_reset_note();
            print_playing();
            printf("Type `help` for commands.\n> ");
        }
        was_connected = connected;
    }
}
