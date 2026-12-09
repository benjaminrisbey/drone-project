# The Lucid H7: the plan

The drone's flight controller is a TBS Lucid H7: an STM32H743, four times the Nucleo's speed,
with two IMUs. Our firmware doesn't run on it yet. This page is what we know about the board and
the order to do the work in.

What's there so far is its folder, `firmware/bsp/lucid_h7/`: the build settings
(`board.cmake`), the linker script, OpenOCD's config and the pins (`board.hpp`). Nothing builds
them until the chip's drivers exist.

!!! warning "Not tested on the board"
    Everything here comes from Betaflight's and ArduPilot's files for this board, checked against
    each other and against ST's manuals. Where they disagree, or only one says it, the page says
    so. Treat each pin as unproven until the self-test has passed on it.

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
| Other chip-selects | PB12 (OSD), PD4, PE2 | Hold high |
| microSD | PC8 to PC12, PD2 | For flight logs, later |

Betaflight has two more targets with "Lucid H7" in the name, `V3` and `OEM`. They are for newer
boards with the motors on other pins: not ours.

## The order

Each step ends with something to see. Propellers off throughout.

1. **Build and blink.** Add the presets, `chip/stm32h7/gpio.cpp` and `time.cpp`, and the clock
   set-up in `board.cpp`: power supply, voltage scale, PLL to 400 MHz, flash wait states, bus
   dividers. *Done when* the blue LED blinks once a second and a stopwatch agrees.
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

## To decide before starting

What the code as it stands would trip over:

- **A microsecond timer.** The F4's `time.cpp` counts microseconds on TIM5, and on the Lucid
  TIM5 drives motors 3 and 4. Pick another 32-bit timer (TIM2 is the H7's other one) before
  step 1, or step 5 breaks the clock.
- **A program small enough for step 1.** The build compiles all six chip files and `main.cpp`,
  which needs every `board.hpp` constant, including a `kSettingsUart` the Lucid's doesn't have
  yet. Either stub the chip files that don't exist yet, or build a blink-only program first.
- **Pins to drive at start-up.** Nothing drives PC13 (the 9 V supply, `kVtxPower`), IMU 2's
  chip-select (`kImu2Cs`) or the other chip-selects (`kUnusedChipSelects`) yet: the Lucid's
  `board::init()` must.
- **The power supply.** `board.cmake` already sets `USE_PWR_LDO_SUPPLY`, so ST's start-up code
  chooses the LDO; check that against the board before writing step 1's power set-up.

## To check on the board

- **Which serial port the receiver is on.** Not written down when the drone was built.
- **How each MPU6000 is turned.** Betaflight and ArduPilot agree they're upside down and disagree
  about the rest.
- **The data-ready pins,** PB2 and PE15: only Betaflight lists them.
- **The chip's revision,** which decides 400 or 480 MHz: read `DBGMCU_IDCODE` over SWD (`0x1003`
  in the top half is the older one). Start at 400 MHz, which both allow.
- **The 9 V switch's sense:** that PC13 high really is "on".
- **The current sensor's scale,** against a known load.
- **The fault record after a power cut.** The H7's RAM has error correction, and start-up reads
  the record before anything has written to it: check that a power cut gives "no fault", not a
  crash at start-up.

## Going back to Betaflight

Our firmware goes on through the SWD pads and overwrites what's there. Betaflight goes back on
over USB: hold the BOOT button while plugging in, and flash it from its configurator. That
bootloader is in the chip's ROM and can't be erased. Save Betaflight's settings (`diff all`)
before the first switch.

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
