# outphasing_pico_tx

A push-to-talk SSB voice transmitter for 40 m on a Raspberry Pi Pico 2 W. Two square waves
from GPIO12 and GPIO13 are summed by resistors to make the signal (LINC / outphasing), so
the only other parts are a microphone board and a button.

> **Bench use only.** The output is unfiltered square-wave RF. Use a dummy load or an
> attenuator, never an antenna. Going on air needs a low-pass filter and an amateur licence.

## Wiring

| From | To |
|---|---|
| GPIO12 (pin 16) | 330 Ω 1 % → sum node |
| GPIO13 (pin 17) | 330 Ω 1 % → sum node |
| Sum node | 1 nF C0G → 50 Ω dummy load, or 30 dB attenuator → analyser / receiver |
| GND (pin 18) | Ground of the load or attenuator |
| MAX9814 mic board (Adafruit 1713) VDD | 3V3 (pin 36) |
| MAX9814 GND | AGND (pin 33) |
| MAX9814 OUT | GPIO26 (pin 31) |
| MAX9814 GAIN | MAX9814 GND (50 dB gain) |
| Push button | GPIO22 (pin 29) to GND (pin 28) |

Keep the two resistors and their leads short and matched.

## Build

Needs an Apple Silicon Mac with git and [mise](https://mise.jdx.dev), which installs the
pinned tools. From this folder:

```sh
mise trust
mise run setup      # toolchain and Pico SDK, once
scripts/build.sh    # -> build/outphasing_pico_tx.uf2
```

On another system, install Pico SDK 2.3.1 and Arm GCC 15.2, set `PICO_SDK_PATH`, and run
`cmake -S firmware -B build && cmake --build build`.

## Flash

Hold BOOTSEL while plugging in the Pico, then:

```sh
scripts/flash.sh
```

Or copy `build/outphasing_pico_tx.uf2` to the `RP2350` drive.

## Use

Hold the button to transmit: lower sideband on 7.200 MHz. It starts by itself at power-up;
no computer is needed.

For other settings, open the USB serial port (`screen /dev/cu.usbmodem*`) and type `help`.
For example, `tune 7150000` changes frequency and `mic usb` changes sideband, until the next
power cycle.

Note, this is condensed (using AI) from a larger project I was working on.  
The other code works, but I haven't run this code here.
