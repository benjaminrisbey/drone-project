# The Lucid H7: the plan

The drone's flight controller is a TBS Lucid H7: an STM32H743, four times the Nucleo's speed,
with two IMUs. Our firmware doesn't run on it yet: so far a first program blinks its LEDs
([step 1](#step-1-build-and-blink)), which it does on the board. This page is what we know about
the board and the order to do the work in.

What's there so far is its folder, `firmware/bsp/lucid_h7/`: the build settings
(`board.cmake`), the linker script, OpenOCD's config, the pins (`board.hpp`), the clock set-up
(`board.cpp`) and the blink program (`blink.cpp`); and the first two of the chip's six drivers,
`gpio.cpp` and `time.cpp` in `firmware/chip/stm32h7/`.

!!! warning "Mostly not tested on the board"
    Everything here comes from Betaflight's and ArduPilot's files for this board, checked against
    each other and against ST's manuals. Where they disagree, or only one says it, the page says
    so. Treat each pin as unproven until the self-test has passed on it. Proven so far, by the
    blink program: the two LEDs' pins, the crystal and the clock set-up.

## What's different from the Nucleo

| | Nucleo-F411RE | Lucid H7 |
|---|---|---|
| Chip | STM32F411, Cortex-M4, 100 MHz | STM32H743, Cortex-M7, 400 MHz (480 on newer chips) |
| Registers | F4's | H7's: the serial ports, SPI, flash and clocks all differ, so a new `chip/stm32h7/` |
| Clock | 8 MHz from the ST-Link | Its own 8 MHz crystal. The power supply must be set up before the PLL |
| RAM | One block | Several. DMA can't reach the fastest one, where our variables go, so DMA buffers go in another (`.dma_buffers` in the linker script) |
| Fault handler | `chip/stm32f4/fault.cpp` | The same code: Cortex-M7 faults the same way. Its record sits in DTCM, which the data cache never holds, so it is in RAM before the restart |
| Flash | 512 KiB, one bank | 2 MiB in two banks. The settings sit in the second, so saving doesn't stop the program |
| IMU | ICM-42688 on a breadboard | Two MPU6000s on the board: the driver is written (`devices/mpu6000.cpp`), and untested |
| Motors | One timer for all four | Two timers, two motors each, so two DMA bursts |
| Timer clock | 100 MHz | 200 MHz: a DShot600 bit is 333 counts |
| Settings link | The ST-Link's serial port | The board's USB port: needs a USB driver. A spare serial port first |
| Battery | None | Voltage and current, through the ADC |
| Debugger | On the board | The Nucleo's ST-Link, wired to the SWD pads |

## The pins

| What | Pins | Notes |
|---|---|---|
| LEDs | PE3 (blue), PE4 (green) | Lit when the pin is **low** |
| Beeper | PA15 | Sounds when high |
| 9 V supply | PC13 | **Must be driven high, or the VTX gets no power** |
| IMU 1 | SPI1: PA5 SCK, PA6 MISO, PD7 MOSI; PC15 CS; PB2 data ready | |
| IMU 2 | SPI4: PE12 SCK, PE13 MISO, PE14 MOSI; PE11 CS; PE15 data ready | Unused at first. Hold its CS high |
| Receiver | USART6: PC6 TX, PC7 RX | The default in both firmwares. Check which pads ours is soldered to |
| VTX | USART3: PD8 TX, PD9 RX | |
| Motors 1, 2 | PB0, PB1 | TIM3 channels 3 and 4 |
| Motors 3, 4 | PA0, PA1 | TIM5 channels 1 and 2 |
| Battery voltage | PC0 | The battery's voltage divided by 11 |
| Battery current | PC1 | 25 mV per amp |
| USB | PA11, PA12 | |
| Other chip-selects | PB12 (OSD), PD4, PE2 | Held high by their pull-ups, not driven: see below |
| microSD | PC8 to PC12, PD2 | For flight logs, later |

Betaflight and ArduPilot each have two more targets with "Lucid H7" in the name, `V3` and `OEM`.
They are for newer boards, not ours: the motors are on other pins, and in place of the OSD chip
there is a second processor, whose serial output is wired to PB12. Driving PB12 high on one of
those would set two outputs against each other, which is why `board::init()` only pulls it high.
Everything else the blink program touches is the same on all three. The firmware a board comes
with names its target, and ours was Betaflight's `TBS_LUCID_H7`: the original board.

## The order

Each step ends with something to see. Propellers off throughout.

1. **Build and blink.** The presets, `chip/stm32h7/gpio.cpp` and `time.cpp`, and the clock
   set-up in `board.cpp`: voltage scale, PLL to 400 MHz, flash wait states, bus dividers.
   **Done,** 16 December 2026, flashed over USB ([how](#step-1-build-and-blink)): the blue LED
   blinks 60 times in a minute by a stopwatch, and the green one stays lit.
2. **A serial port,** `uart.cpp`, and the self-test's console on it. Then the
   [fault handler](index.md#when-the-program-crashes), `fault.cpp`, with a first `motors.cpp`
   that has only `stop_now()`: from here on, a crash says where it happened. *Done when* the
   self-test prints its clock line and its fault handler check passes.
3. **SPI and the IMU,** `spi.cpp` and the pin interrupt in `system.cpp`. *Done when* the
   self-test finds the MPU6000 (identity `0x68`), reads 1 g at rest and counts 1000 data-ready
   pulses a second. Then measure which way round the chip sits, and set `kImuAxes`.
4. **The receiver** on its port. *Done when* the settings page shows the radio's channels.
5. **Motors,** the rest of `motors.cpp`: two timers, two DMA bursts, and `stop_now()` for both.
   *Done when* the self-test's DShot and stop checks pass with no frame wrong, as on
   [the Nucleo](4-the-nucleo.md#what-the-self-test-found).
6. **Settings in flash,** the rest of `system.cpp`. *Done when* a saved setting survives a
   power cut.
7. **The battery,** a small ADC driver. *Done when* the settings page shows the pack's voltage
   to within 0.1 V of a multimeter.
8. **The bench checks:** each motor's place and direction (the settings page's
   motor test spins one at a time), the IMU's signs, tilt by hand in angle mode.
9. **USB** for the settings link, last: it's the biggest driver and nothing else waits for it.

## Step 1: build and blink

No battery; propellers off. Before the first flash,
[copy what's on the board](#keeping-a-way-back).

**Over USB,** with nothing soldered. The chip's own loader takes a program through the board's
USB port: hold the BOOT button while plugging the cable in, check that the loader answers, and
send the program.

```bash
cmake --preset firmware-lucid-debug
cmake --build --preset firmware-lucid-debug
dfu-util -l
dfu-util -a 0 -s 0x08000000 -D build/firmware-lucid-debug/firmware/drone_blink.bin
```

`dfu-util -l` should list `Internal Flash` at `0x08000000`. Always give `-a 0`: the loader's
other target is the option bytes. Then unplug, and plug in again without the button: the program
starts.

**Over SWD,** for when a debugger is needed: every flash is one command, and a crashed program
can be looked into. The Nucleo's ST-Link does it. Take both jumpers off the Nucleo's CN2, which
disconnects its ST-Link from the Nucleo's own chip, and wire its CN4 header to the Lucid's SWD
pads, the four beside the USB socket on the side that faces the sky (CN4's pins are in ST's
manual for the Nucleo, UM1724):

| CN4 pin | Lucid pad | |
|---|---|---|
| 1 | 3V3 | The ST-Link only measures this voltage: it doesn't power the Lucid |
| 2 | CLK | |
| 3 | GND | |
| 4 | DIO | |

Power the Lucid from its own USB port, so both boards are plugged into the computer.

```bash
cmake --build --preset firmware-lucid-debug --target flash-blink
```

The LEDs are three in a row on the face with the USB socket, at the opposite edge. With the
board mounted in the drone that face points down, and they are hard to see: look from the side.

| LED | Shows |
|---|---|
| Blue | Half a second on, half a second off. Count a minute of it against a stopwatch: 60 blinks |
| Green, lit | The clocks came up as planned: 400 MHz, from the crystal |
| Green, 1 flash every two seconds | The crystal didn't start: the chip is on its internal oscillator |
| Green, 2 flashes | The CPU isn't at 400 MHz: the regulator or the PLL didn't come up |
| Green, 3 flashes | The CPU's cycle counter and the microsecond timer disagree: a clock divider isn't what `time.cpp` assumes |

When the SWD wires are on, read [the chip's revision](#to-check-on-the-board).

What writing it settled:

- **Microseconds are counted on TIM2,** the H743's other 32-bit timer: TIM5 drives motors 3
  and 4. The beeper's pin can be one of TIM2's outputs, so it can't be given a tone that way: it
  is a plain on-off pin, which is all a buzzer that makes its own tone needs.
- **A board without all six chip drivers builds a program of its own**
  ([how](2-adding-a-board.md#a-chip-family)), so nothing had to be stubbed.
- **`board::init()` sets the pins that can't wait,** before it touches the clocks: the beeper
  off (its pin has a pull-up after reset), every chip-select high, and the 9 V supply on. With
  the VTX wired up, that powers it: aerial on first.
- **The power supply is the chip's own regulator,** the LDO. The H743 has no other built in,
  and both firmwares choose it.

Still to decide: when to turn the CPU's caches on. They are off, which costs speed. The
instruction cache is safe to turn on; the data cache needs the DMA buffers' memory marked as not
cached first (the linker script says how).

## To check on the board

- **Which serial port the receiver is on.** Not written down when the drone was built.
- **How each MPU6000 is turned.** Betaflight and ArduPilot agree they're upside down and disagree
  about the rest.
- **The data-ready pins,** PB2 and PE15: only Betaflight lists them.
- ~~**The crystal:** that it starts, and that it is 8 MHz.~~ Checked by the blink program: its
  green LED is lit, so the crystal starts and the PLL locks to it, and its blue LED keeps time
  with a stopwatch, so the crystal is 8 MHz and the CPU is at 400.
- **The chip's revision,** which decides 400 or 480 MHz: read `DBGMCU_IDCODE` over SWD (`0x1003`
  in the top half is the older one, `0x2003` the newer). We run at 400 MHz, which both allow.

    ```bash
    openocd -f firmware/bsp/lucid_h7/openocd.cfg -c init -c "mdw 0x5C001000" -c shutdown
    ```
- **The 9 V switch's sense:** that PC13 high really is "on".
- **The current sensor's scale,** against a known load.
- **The fault record after a power cut.** The H7's RAM has error correction, and start-up reads
  the record before anything has written to it: check that a power cut gives "no fault", not a
  crash at start-up.

## Keeping a way back

Our firmware goes on through the SWD pads and overwrites what's there. Nothing we flash can stop
the board being flashed again. The loader that the BOOT button starts is in the chip's ROM, and
the only thing that can switch it off or lock the chip is its option bytes, which neither our
programs nor the flash command write.

Before the first flash, copy the chip's whole flash to a file: the firmware it came with, and
its settings. With the BOOT button held while plugging in:

```bash
dfu-util -a 0 -s 0x08000000:0x200000 -U lucid-before.bin
```

Keep the file somewhere outside the repository. The same way puts it back, exactly as it was:

```bash
dfu-util -a 0 -s 0x08000000 -D lucid-before.bin
```

Over SWD, the same two are:

```bash
openocd -f firmware/bsp/lucid_h7/openocd.cfg -c init -c halt -c "dump_image lucid-before.bin 0x08000000 0x200000" -c resume -c shutdown
openocd -f firmware/bsp/lucid_h7/openocd.cfg -c "program lucid-before.bin 0x08000000 verify reset exit"
```

Without that file, hold the BOOT button while plugging in, then flash Betaflight from its
configurator, or ArduPilot's `with_bl.hex` with a DFU tool. The settings don't come back that
way, so save them first (Betaflight's `diff all`, ArduPilot's parameter file).

Two things that look like a dead board and aren't:

- **The board doesn't show up over USB** while our firmware is on it: there is no USB driver
  until step 9. The configurators won't see it.
- **OpenOCD can't reach the chip.** A program that has crashed badly can do that. Hold BOOT
  while plugging in: the ROM's loader runs instead of the program, and SWD works again.

## Where this came from

- Betaflight's target:
  [`configs/TEBS/TBS_LUCID_H7/config.h`](https://github.com/betaflight/config/blob/master/configs/TEBS/TBS_LUCID_H7/config.h)
- ArduPilot's board file:
  [`hwdef/TBS_LUCID_H7/hwdef.dat`](https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_HAL_ChibiOS/hwdef/TBS_LUCID_H7/hwdef.dat)
- ST's reference manual RM0433 (clocks, power, memory, DMA) and datasheet DS12110 (which pin can
  do what)
- The working behind this page, with a source for every pin, the clock set-up step by step and
  the DMA request numbers:
  [`research-notes.md`](https://github.com/benjaminrisbey/drone-project/blob/main/firmware/bsp/lucid_h7/research-notes.md)
  in the board's folder
