# The Lucid H7: the plan

The drone's flight controller is a TBS Lucid H7: an STM32H743 at 400 MHz, with two IMUs. Our
firmware runs on it, on the bench: it answers the settings link over the board's own USB socket
([step 9](#step-9-usb)), measures its battery's voltage
([step 7](#step-7-the-battery)) and reads the receiver ([step 4](#step-4-the-receiver)). It
has armed there with the propellers off, and its motors turn at the idle
([how that went](#armed-with-no-propellers)). It has never flown, and the bench checks
(step 8) aren't finished. Before it came a first program that blinks
the LEDs
([step 1](#step-1-build-and-blink)) and a self-test that checks each driver
([step 2](#step-2-the-self-test-over-usb)). This page is what we know about the board and the
order to do the work in.

What's there so far is its folder, `firmware/bsp/lucid_h7/`: the build settings
(`board.cmake`), the linker script, OpenOCD's config, the pins (`board.hpp`), the clock set-up
(`board.cpp`), the blink program (`blink.cpp`), the self-test (`selftest.cpp`), the page of
memory it reports on (`report.cpp`), the motor outputs (`motors.cpp`) and the battery's voltage
(`battery.cpp`); and the chip's drivers in
`firmware/chip/stm32h7/`: `fault.cpp`, `gpio.cpp`, `spi.cpp`, `system.cpp`, `time.cpp` and
`uart.cpp`, the six every chip needs, `usb.cpp`, for this board's settings link, which is
its USB socket ([step 9](#step-9-usb)), and `adc.cpp`, for the converter that measures the
battery ([step 7](#step-7-the-battery)).

!!! warning "Mostly not tested on the board"
    Everything here comes from Betaflight's and ArduPilot's files for this board, checked against
    each other and against ST's manuals. Where they disagree, or only one says it, the page says
    so. Treat each pin as unproven until the self-test has passed on it. Proven so far: the two
    LEDs' pins, the crystal and the clock set-up, by the blink program; and by the self-test, the
    chip's revision, USART6 inside the chip (not its pads), the fault handler, the way into and
    out of the chip's USB loader, both IMUs with their buses and chip-selects, the first IMU's
    data-ready pin, the four motor pins with their timers, saving to the settings' flash
    sector, the USB socket, as the serial port the settings link is on, and the converter that
    measures the battery, against the chip's own reference voltage. And, by the flight
    firmware with a 6S pack plugged in, the battery pin's scale, against a multimeter.

## The pins

| What | Pins | Notes |
|---|---|---|
| LEDs | PE3 (blue), PE4 (green) | Lit when the pin is **low** |
| Beeper | PA15 | Sounds when high |
| 9 V supply | PC13 | **Must be driven high, or the VTX gets no power** |
| IMU 1 | SPI1: PA5 SCK, PA6 MISO, PD7 MOSI; PC15 CS; PB2 data ready | |
| IMU 2 | SPI4: PE12 SCK, PE13 MISO, PE14 MOSI; PE11 CS; PE15 data ready | Unused at first. Hold its CS high |
| Receiver | USART6: PC6 TX, PC7 RX | The default in both firmwares, and where ours is soldered |
| VTX | USART3: PD8 TX, PD9 RX | |
| Motors 1, 2 | PB0, PB1 | TIM3 channels 3 and 4 |
| Motors 3, 4 | PA0, PA1 | TIM5 channels 1 and 2 |
| Battery voltage | PC0 | The battery's voltage divided by 11. Input 10 of ADC3 |
| Battery current | PC1 | 25 mV per amp. Input 11 of ADC3. The firmware doesn't read it yet |
| USB | PA11, PA12 | |
| Other chip-selects | PB12 (OSD), PD4, PE2 | Held high by their pull-ups, not driven: see below |
| microSD | PC8 to PC12, PD2 | SDMMC1, four data lines: [the flight log](index.md#the-flight-log) |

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
2. **The self-test and the fault handler.** A serial port driver, `uart.cpp`. The
   [fault handler](index.md#when-the-program-crashes), `fault.cpp`, with a first `motors.cpp`
   that has only `stop_now()`: from here on, a crash says where it happened. And a self-test
   whose report comes back [over the USB cable](#step-2-the-self-test-over-usb), with nothing
   soldered. *Done when* the self-test prints its clock line and its fault handler check passes.
   **Done,** 16 December 2026: all six checks pass on the board, in the debug build and the
   release build ([what they found](#what-the-first-runs-found)).
3. **SPI and the IMU,** `spi.cpp` and the pin interrupt in `system.cpp`. *Done when* the
   self-test finds the IMU, reads 1 g at rest and counts a data-ready pulse for every sample
   (1000 a second then, [8000 now](#the-control-loop-runs-at-8-khz)). Then
   measure which way round the chip sits, and set `kImuAxes`. **Done,** 16 December 2026: the
   three checks pass on the board ([what they found](#step-3-spi-and-the-imus)), and the
   chips' directions are [measured](#which-way-round-the-imus-sit).
4. **The receiver** on its port. *Done when* the settings page shows the radio's channels.
   Put off until the receiver was wired, and done after step 9, since it shows on the settings
   link. **Done,** 17 December 2026: the receiver is on USART6, and every stick and both
   switches reach the firmware over their whole travel
   ([what it showed](#step-4-the-receiver)).
5. **Motors,** the rest of `motors.cpp`: two timers, two DMA bursts, and `stop_now()` for both.
   *Done when* the self-test's DShot and stop checks pass with no frame wrong. **Done,** 17 December 2026: the six
   checks pass on the board, in the debug build and the release build
   ([what they found](#step-5-the-motors)). Not yet with a motor turning: that is step 8. A
   powered ESC has since beeped that it armed on the firmware's "stop"
   ([in step 7](#step-7-the-battery)).
6. **Settings in flash,** the rest of `system.cpp`. *Done when* a saved setting survives a
   power cut. **Done,** 17 December 2026: the self-test saves, reads back and mends a
   spoiled sector on the board, in the debug build and the release build, and a saved record
   came through a power cut unchanged ([what it found](#step-6-settings-in-flash)).
7. **The battery,** a small ADC driver. *Done when* the settings page shows the pack's voltage
   to within 0.1 V of a multimeter. **Done,** 17 December 2026: the converter passes the
   self-test on the board, in the debug build and the release build, and with a 6S pack
   plugged in the settings page read 23.85 V where the multimeter read 23.9 V on the pack
   ([what it found](#step-7-the-battery)). The meter shows only tenths at that voltage, so
   this is as close as it can say. **Not explained:** with the board already on USB when the
   battery goes in, the ESC holds notes of its own start-up tune without end; with the
   battery in first it starts as it should. Until that is understood, the battery goes in
   before the USB cable.
8. **The bench checks:** each motor's place and direction (the settings page's
   motor test has a slider for each), the IMU's signs, tilt by hand in angle mode.
   **Started,** 17 December 2026: the gyro agrees with the accelerometer, in sign and in
   size, and each output drives the motor it should
   ([what was found](#step-8-the-bench-checks)). **All four motors turned clockwise,** so
   two had to be reversed in the ESC. The firmware can now ask an ESC for that, and motors 2
   and 3 were reversed from the settings page ([how](#reversing-a-motor)): both turn
   anticlockwise now, and still did after the power had been off and on, and 1 and 4 turn
   clockwise as before. So every motor is in its place and turns the way the firmware
   expects. **Armed for the first time,** the same day, the motors ran away
   ([why](#armed-with-no-propellers)). The controller was changed for it, and with the change
   on the drone they turn slowly when armed. Not done: the controller's push against a tilt.
9. **USB** for the settings link. Planned last, as the biggest driver. **Moved up to follow
   step 6:** steps 7, 8 and 4 all show their results on the settings page, which reaches this
   board over USB. *Done when* the settings page shows the board's settings. **Done,**
   17 December 2026: the flight firmware runs on the board and answers the settings link over
   USB, in the debug build and the release build, and the settings page connects to it, shows
   its settings, and writes and saves them ([what it showed](#step-9-usb)).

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

`dfu-util` comes with each of the project's tool set-ups. On Linux it also needs a udev rule to
reach the loader without root, or `dfu-util -l` says `Cannot open DFU device 0483:df11` instead
of listing it. Ubuntu's and Arch's `dfu-util` packages bring the rule with them. Nix's doesn't,
and `scripts/udev/70-drone-project.rules` has it too (the file says how to install it).

**Over SWD,** for when a debugger is needed: every flash is one command, and a crashed program
can be looked into. Wire an ST-Link to the Lucid's SWD pads, the four beside the USB socket on
the side that faces the sky:

| ST-Link | Lucid pad | |
|---|---|---|
| VDD (target voltage) | 3V3 | The ST-Link only measures this voltage: it doesn't power the Lucid |
| SWCLK | CLK | |
| GND | GND | |
| SWDIO | DIO | |

Power the Lucid from its own USB port, so both it and the ST-Link are plugged into the computer.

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

- **The instruction cache is on,** switched on last in `board::init()`. Without it every
  instruction is fetched from flash, three bus cycles a read at this speed; with it the code
  that is running is where the CPU has it at once. It holds only code read from flash, so
  nothing has to be kept in step with it: no DMA touches what it holds, and the one part of
  flash the firmware writes, the settings' sector, has no code in it. A restart switches it
  off, which is how the jump to the chip's loader finds it.

Measured on the board on 20 December 2026, the same firmware with the cache off and on: the
slowest control step in 20 s, disarmed, went from 60 to 47 µs, and the one step that is slow,
the step a flight log begins in, from 357 to 180 µs. In the self-test (the debug
build), reading the settings' sector went from 9.2 to 6.2 ms and a DShot600 frame, with the
work of building it, from 56 to 46 µs. What waits for hardware didn't move: a battery reading,
35 µs; 32 KiB from the card, 3.1 ms. The self-test passed all 24 of its checks with the cache
on, the fault handler's and the three that erase and write the settings' sector among them, and
the firmware still restarted into the chip's loader when asked.

- **The data cache is on too,** switched on after it. It holds what the CPU reads from
  flash: constants, and the numbers the compiler keeps beside the code. Nothing else of the
  firmware's is in memory it caches: the variables and the stack are in DTCM, which no cache
  stands in front of.
- **What changes without the CPU writing it is never cached.** Two stretches of memory are
  marked so, with the chip's memory protection unit, before the cache goes on: AXI SRAM, where
  the buffers are that DMA and the card's controller read and write (`.dma_buffers`), and the
  settings' sector of flash, which a save erases and writes. Cached, the CPU would read what a
  buffer held before the card's data arrived, and the check after a save would read the sector
  as it was. So no driver cleans or empties the cache round a transfer: no memory that would
  need it is ever in the cache. The card's driver refuses a buffer that isn't in
  `.dma_buffers`.
- **Nothing is stored to memory that is cached.** That matters on this chip: its Cortex-M7 can
  lose a store to cached "write-through" memory (ST's errata sheet ES0392, 2.1.1), and flash is
  written by storing to its addresses. The settings' sector being out of the cache puts the
  firmware clear of it.

It is worth little here, because so little of what the firmware reads is cached memory. The
same day, with the data cache on as well: the slowest step, disarmed, 47 to 44 µs; the step a
flight log begins in, 180 to 153 µs; reading the settings' sector in the self-test, 6.2 to
5.4 ms; a DShot600 frame, 46 to 44 µs. A log written over 10 s, armed from the radio, went
through `blackbox_decode` with no frame missing. The self-test
passed all 26 of its checks, the two new ones among them: `caches` reads the set-up back, and
`SD card, its buffers` has a buffer outside `.dma_buffers` refused, and reads the card's first
block into a buffer the CPU had just filled, to see that the block shows at once.

Betaflight switches both caches on as well, after setting up its regions, and leaves its AXI
SRAM buffers cached, each user doing its own cache maintenance (`memprot_stm32h7xx.c`).

### The control loop runs at 8 kHz

Since 20 December 2026 the gyro chip gives a sample 8000 times a second, not 1000, and the
firmware runs a whole control step for each: read the IMU, the flight controller, the motors'
frame. It is the rate Betaflight runs this chip and its own loop at on an H7.

- **The chip is set up as Betaflight sets it up** (`accgyro_spi_icm426xx.c`): gyro and
  accelerometer both at 8 kHz, the chip's last filter at "low latency", the 258 Hz anti-alias
  filters as before, and the data-ready pulse 8 µs long with nothing holding the pin off
  after it, which the datasheet asks for at 4 kHz and above. The driver reads each back, the
  rate among them: a chip left at 1 kHz would be flown eight times too slowly.
- **The rate has one home,** the IMU driver's `kSampleHz`. The loop takes its step from it,
  tells the flight controller (`loop_dt`, and 8000 readings for the second its gyro
  calibration averages), and nothing in the flight controller counts steps for time.
- **What was once a step is still once a millisecond:** a frame of the flight log (every
  eighth step, and the log's header says so, as Betaflight's does: `P interval:1/8`), and a
  frame of a motor's direction change, which the ESC took at that pace on the bench.
- **A step is 125 µs, and takes 49.** The loop goes round at least once between two steps,
  so nothing in it may take long. The log's header, a tenth of a millisecond of text, was
  built by the step that armed; it is now built ahead, between steps, while disarmed.
- **The filters are where they were:** the gyro's at 60 Hz, D's at 50 Hz. Betaflight's are
  higher, with notch filters beside them that we don't have. Raising ours waits for a flight
  log, which records the gyro before its filter, to show what the motors put on it.

Measured on the board that day, on USB, nothing on the motor outputs:

| | |
|---|---|
| Data-ready pulses in 200 ms (self-test) | 1591: 7955 a second, the chip's own clock being 0.6 % slow |
| Control steps a second, from an armed log's loop count and times | 7955 |
| A step | 49 µs at most disarmed; 70 µs the step that arms (155 µs at 1 kHz, building the header) |
| Steps missed in 20 s disarmed, the settings link being asked ten times a second | 0 of 160 000 |
| An armed log of 21 s | 20 978 frames, each 8 steps and 1005 or 1006 µs after the last: no step late |
| Motor frames skipped in those 21 s, a frame a step | 0 of 168 000 |
| DShot600 frames 125 µs apart (self-test) | 16 000, each high for exactly its bits |

- **Disarmed, reading the card holds the steps up,** as it always has: a read waits a
  millisecond or two for the card, which was a step or two and is now ten. Listing the logs
  missed 10 steps, reading a 420 KB log back 862, and getting the next log ready after a
  flight about 100. None of it happens armed, and the settings page's count of missed steps
  now counts them.
- **Not proven:** how it flies. The simulator flies the same controller at 1 kHz and at 8 kHz
  and can't tell them apart (a 200 °/s roll reads 208.0 and 207.4 °/s after 0.3 s), which says
  the controller doesn't care what the step is, and nothing about a real quad's motors and
  noise.

## Step 2: the self-test, over USB

No battery; propellers off. Nothing to solder.

A self-test would usually print its report on a serial port. The Lucid has none to hand: its
serial ports are solder pads, and its USB socket needs
a driver of ours, which came last ([step 9](#step-9-usb)) and which a self-test shouldn't lean
on. But the chip's ROM holds a program that does speak USB,
the loader that the BOOT button starts, and it can read the chip's memory out as well as write
it. So the self-test (`selftest.cpp`)

1. writes its report into a page of RAM kept for that: the top 8 KiB of DTCM, `.report` in the
   linker script, which start-up neither clears nor copies (`report.cpp`);
2. restarts the chip into the loader (`board::restart_into_loader()`);
3. and the computer reads the page out with `dfu-util`, the tool that sent the program.

One command does all of it:

```bash
cmake --build --preset firmware-lucid-debug --target selftest
```

The board must be in its loader to begin with: the first time, hold BOOT while plugging in the
cable. The script behind the target, `scripts/run-selftest-dfu.sh`, sends the program, reads it
back to compare, starts it, waits for the board to come back, and prints the report. It fails if
a check failed. A board that holds the self-test ends up in the loader every time it is powered,
so the next run needs no button; run the script with no argument to read the report of the run
that power-up made. A board that is running the flight firmware needs no button either: the
script asks it to restart into the loader ([step 9](#sending-the-firmware)). Afterwards the
board holds the self-test, until the firmware is sent again.

| Line | Checks |
|---|---|
| `chip` | The chip's identity register: an H743, and which revision (V may run at 480 MHz) |
| `caches` | Both of the CPU's caches are on, and the memory protection unit marks AXI SRAM (the DMA's buffers) and the settings' sector as never cached. It also times 8 KiB of flash read twice, for what the data cache is worth |
| `USB loader` | The loader is where `restart_into_loader()` looks for it, with a stack in RAM and code in ROM |
| `clock` | 400 MHz from the crystal; 100 ticks of the millisecond count take 100 000 us and 40 000 000 CPU cycles, to one part in a thousand |
| `serial port` | The receiver's port, USART6, at 420 000 baud, hears 256 bytes it sends itself, in order, with none lost: its TX line is joined to its receiver inside the chip |
| `motors stop now` | After `stop_now()`, no motor pin goes high. There are no motor outputs to stop yet (step 5) |
| `fault handler` | Makes a real fault. The board restarts, and the record says where the fault was and what kind |

If the self-test itself crashes, the report ends with where: `The self-test crashed here: PC
0x...`.

How the board gets into the loader without the button, in `board.cpp`: `restart_into_loader()`
leaves a mark in RAM and restarts the chip, and `board::init()`, finding the mark before it has
touched anything, jumps to the loader's first instruction, as the chip would have with BOOT held.
The loader's address, `0x1FF09800`, is the one Betaflight jumps to on this chip. It is the same
loader either way: nothing here writes the option bytes, and the BOOT button works whatever our
program does.

The other direction needs care too. When the loader starts a program it has just been sent, it
jumps to it with its own clocks and its USB port still running. `board::init()` sees the USB
clock on and restarts the chip once, so that a program always starts from reset.

The report's page is kept out of the stack's way. (Since 18 December 2026 the stack is at the
bottom of DTCM, so that one that runs out faults rather than writing over anything:
`stm32h743.ld` says how.)

### What the first runs found

The report from the board, 16 December 2026 (the debug build; the release build's differs only
in the cycle count and the fault's address):

```text
Self-test, TBS-LUCID-H7, firmware 0.1.0
chip: device 0x450, revision V (0x2003): may run at 480 MHz  [PASS]
USB loader: its stack starts at 0x240044A8, its code at 0x1FF09AC1  [PASS]
clock: 400000000 Hz, from the board's 8 MHz crystal; 100 ticks took 100000 us and 39999898 CPU cycles  [PASS]
serial port: 256 of 256 bytes heard back at 420000 baud, in order, 0 lost  [PASS]
motors stop now: motor pins high in the 10 ms after stop_now(): none  [PASS]
fault handler: the board restarted; the record says PC 0x08002420 (where the fault was made), in the main loop, CFSR 0x00010000, HFSR 0x40000000  [PASS]
6 passed, 0 failed.
```

- **The chip is revision V,** the newer one: 480 MHz is allowed. We stay at 400 for now; going
  up needs a higher regulator setting and more flash wait states
  ([the notes](https://github.com/benjaminrisbey/drone-project/blob/main/firmware/bsp/lucid_h7/research-notes.md),
  section 8).
- **The loader hands RAM back,** not only flash, and it keeps its own stack in the AXI SRAM
  (`0x240044A8`), well away from the report's page in DTCM. The page came back exactly as
  written, zeros included.
- **The loader starts a program by itself** when `dfu-util` asks it to ("leave"), so a run takes
  no button and no replugging. The self-test ran four times in a row that way.
- **A write of less than a whole word can be lost at a restart.** The first run's report came
  back without the last two characters of its last line. The H743's RAM keeps an
  error-correcting code for each 32-bit word, so to change one byte the chip must read the
  word, change it and write it back, and it puts that off: the write waits inside the chip until
  later ones push it through, and a restart loses any still waiting (ST describes it in
  [a FAQ](https://community.st.com/t5/stm32-mcus/faq-stm32-sram-backup-sram-content-is-not-preserved-after-reset/ta-p/861433)
  and its application note AN5342). The report was written a byte at a time, and its last two bytes were
  written just before the restart. A whole word goes in at once: the fault record, written in
  words, had arrived intact. So everything that must outlive a restart is now written as whole
  32-bit words: the report's page (`report.cpp`), the fault record, written a second time word
  by word in case the compiler ever writes it otherwise (`chip/stm32h7/fault.cpp`), and the marks
  in `.noinit`. **Anything new that has to survive a restart on this chip must do the same.**
- **USART6 works inside the chip,** at the receiver's 420 000 baud. That says nothing yet about
  its pads, PC6 and PC7, or about what is soldered to them.

## Step 3: SPI and the IMUs

No battery; propellers off. Run it as [step 2](#step-2-the-self-test-over-usb) says; the
self-test has three more lines.

| Line | Checks |
|---|---|
| `IMU 1` | The IMU the firmware flies on, on SPI1: its identity register, then half a second of readings, which at rest should add up to 1 g with the gyro under 5 degrees a second. Printed along the chip's own axes, and as `kImuAxes` turns them into the quad's |
| `IMU 1 interrupt` | Its data-ready pin, PB2, as an interrupt: 1600 pulses in 200 ms |
| `IMU 2` | The second IMU, on SPI4, which the firmware doesn't use yet: the same identity and readings, through `kImu2Axes` |

What was written for it:

- **`chip/stm32h7/spi.cpp`.** The H7's SPI has FIFOs, and a transfer has to be started as well
  as enabled. Started once and given no length, the bus clocks whenever a byte is waiting to
  go: write a byte, wait for the one that came back. Its data registers must be read and written a byte at a
  time: a 32-bit write queues four bytes.
- **SPI1's clock is not its bus's.** SPI1 to SPI3 run from the PLL's Q output, 100 MHz, which
  `clocks.hpp` now works out from the PLL's registers; SPI4 runs from APB2, also 100 MHz.
- **`chip/stm32h7/system.cpp`,** with the pin interrupts only. The settings in flash are step 6.

What the runs found, 16 December 2026, the same in the debug and the release build. This one
was made with the drone lying right side down:

```text
IMU 1: identity register reads 0x47: ICM-42688-P. Along the chip's X, Y, Z: accelerometer 0.99, -0.13, 0.05 g (1.00 g in all), gyro -0.54, 0.97, 0.13 deg/s. As forward, right, down: -0.13, -0.99, 0.05 g (level and still it should read 0, 0, -1)  [PASS]
IMU 1 interrupt: 1591 data-ready pulses in 200 ms (1600 at 8000 a second)  [PASS]
IMU 2: identity register reads 0x47: ICM-42688-P. Along the chip's X, Y, Z: accelerometer 0.12, 0.99, 0.11 g (1.00 g in all), gyro -0.93, -0.70, 0.24 deg/s. As forward, right, down: -0.12, -0.99, 0.11 g (level and still it should read 0, 0, -1)  [PASS]
```

- **The IMUs are ICM-42688-Ps, not MPU6000s.** Lucids were built with either, and we had
  assumed the other. The first run, with the MPU6000 driver, failed on both chips' identity,
  `0x47` where an MPU6000 says `0x68`. A driver for the ICM-42688-P was already written;
  `board.hpp` now names it. These runs are the first that driver has made on a chip. It needed
  no change: the chip takes its set-up, which is read back, and gives 1 g and the 1000 samples
  a second it was set up for then.
- **Both buses and both chip-selects work.**
- **PB2 is the first IMU's data-ready pin,** which only Betaflight's file said.
- **The second IMU's Z reads about 0.07 g high,** in every pose: level it shows about 0.94 g
  where the first shows 1.00. Inside what the check allows, and the firmware doesn't use that chip
  yet; to be dealt with before it does.
- **Since these runs, the driver switches the chip's AFSR off** (18 December 2026). That is a
  setting the datasheet doesn't describe, on after reset, which moves the gyro between two
  ranges at about 100 deg/s and holds its output still for a millisecond or two each time.
  ArduPilot traced crashes to it, and it and Betaflight both switch it off. The driver reads
  the setting back, so if it doesn't hold, the IMU lines fail and the firmware won't arm. Run
  on the board the same day: both IMU lines pass ([after the audit](#after-the-audit)).
- **And sets the chip's anti-alias filters to 258 Hz** (18 December 2026), as Betaflight does.
  The chip samples far faster than it hands samples out, and these filters come before it
  brings the samples down, so less of the motors' noise folds back to look like slow
  movement. The driver reads all six registers back. Both IMU lines pass with them.

### Which way round the IMUs sit

An accelerometer at rest reads +1 g along whichever of its axes points up. So the drone was put
in three poses, and the self-test run in each. Along each chip's own X, Y, Z:

| The drone | IMU 1 | IMU 2 | So |
|---|---|---|---|
| Level, on its feet | -0.03, 0.07, **-1.00** | -0.06, -0.03, **-0.94** | Both chips' Z points down |
| Nose down | -0.15, **-0.98**, -0.18 | **0.97**, -0.15, -0.11 | IMU 1's Y points forward; IMU 2's X points back |
| Right side down | **0.99**, -0.12, -0.05 | 0.11, **0.99**, 0.02 | IMU 1's X points left; IMU 2's Y points left |

That is `kImuAxes` and `kImu2Axes` in `board.hpp`: forward, right, down are IMU 1's Y, -X, Z
and IMU 2's -X, -Y, Z. What says the measurement is sound:

- **The third pose was predicted from the first two.** A chip's axes are right-handed, so two
  of them fix the third: IMU 1's X had to point left, and it did. `board.hpp` now checks as it
  compiles that each map is a turn and not a mirror image (`fw::is_rotation`), on both boards.
- **The two chips agree.** Through their own maps they read the same in each pose, to 0.01 g
  forward and right. They sit a quarter-turn apart, as Betaflight's and ArduPilot's files both
  have them.

The maps are for the board as it is mounted in our drone: turn it in the frame and they change.
Not measured here: the gyro's signs. Its axes are the accelerometer's, by the chip's data
sheet, so the same map should serve. It does: [watched in step 8](#the-gyro-by-hand).

## Step 4: the receiver

A RadioMaster RP3 (ExpressLRS), soldered to USART6, sending
[CRSF](../protocols/1-crsf.md) at 420,000 baud. The driver and the parser were already
[proven with this receiver](../protocols/index.md#how-far-its-been-checked) on the bench, and
needed no change. Checked in the drone on 17 December 2026 with `scripts/bench/rc_check.py`,
which reads the live data and ticks off each control once it has been seen at both ends:

- **The receiver runs from USB power alone,** so this needs no battery.
- **With the radio off the firmware says so:** no channels, and "won't arm: no radio link".
- **Every control arrived, over its whole travel:** roll 995 to 2011, pitch, throttle and yaw
  989 to 2011, ARM at 1000 and 2000, and MODE at 1000, 1503 and 2000. They are on channels 1
  to 6 in that order, roll, pitch, throttle, yaw, ARM, MODE, which is what the firmware expects.
- **Switching the radio off took the link down, and on brought it back,** 13 s later, with no
  step missed.
- **It arms.** With the link up, the throttle down and ARM switched on, the firmware armed and
  the motors turned. [How they turned](#armed-with-no-propellers) is in step 8.

Failsafe with the motors turning was checked the next day: [with the receiver](#with-the-receiver).

## Step 5: the motors

No battery; propellers off. The flight controller stays plugged into the ESC. Run it as
[step 2](#step-2-the-self-test-over-usb) says; the self-test has seven lines for the motors.

| Line | Checks | How |
|---|---|---|
| `motors stop now` | What the fault handler does first: every motor pin goes low and stays low. Before the outputs have ever been started, while PWM runs, and as DShot frames go on being started | Reads the pins |
| `DShot on the pins` | The right frame comes out of the right pin, first bit first, and the line ends low | Sends one frame 10 000 times slower and reads the pins |
| `DShot command on the pins` | A [command](../protocols/2-dshot.md#commands) for one motor's ESC ("turn the reversed way", for motor 2) comes out of that motor's pin, and "stop" out of the other three. Added with [step 8](#the-motors-one-at-a-time) | The same, with the frame that changing a motor's direction sends |
| `DShot beacon on the pins` | The [lost-model finder's](index.md#the-lost-model-finder) beep, DShot's "beacon 1", comes out of all four pins | The same, with the beacon's frame |
| `DShot600`, `DShot300` | Every frame at real speed is high for as long as its bits add up to, within a timer tick a bit, with random throttle on all four motors | A second timer counts only while a motor's output is high |
| `DShot600, paced` | The same with frames 79 µs apart, close to the loop's 125 µs, not back to back | The same second timer |
| `DShot, a frame that never ends` | The outputs [start afresh](../protocols/2-dshot.md) when a frame never finishes. TIM3 is told to stop asking its DMA, so a frame's stream stays on for ever. A frame asked for 100 µs later is only skipped; one asked for a millisecond later starts the outputs afresh, once, and it and the 200 after it are right. Added 19 December 2026 | The same second timer, on motor 1 |
| `PWM` | Pulses of 1000 to 2000 µs, every 2500 µs | The same second timer |

What this board needs:

- **Two timers, so two of everything.** Motors 1 and 2 are on TIM3 and motors 3 and 4 on TIM5,
  each with a DMA stream and a buffer of its own. `write()` sets both up and then starts one
  after the other, so the second pair's frame begins some tens of nanoseconds after the first's.
- **The buffers sit in other memory.** DMA can't reach DTCM, where the rest of our variables
  are, so the two buffers are in AXI SRAM (`.dma_buffers` in the linker script). That memory
  isn't zeroed when the program starts, so `init()` does it.
- **Any DMA stream serves any request.** A multiplexer in front of each stream (DMAMUX1) is told
  which: request 27 is TIM3's update event, 59 is TIM5's.
- **Two timers to measure with.** TIM1 counts while one of TIM3's outputs is high, and TIM8
  while one of TIM5's is. Both have 16 bits, which holds a DShot frame's pulses; for PWM they
  count ten ticks a microsecond.

!!! warning "What reaches the ESC"
    The self-test sends the ESC "stop" (a DShot frame of 0, and PWM's 1000 µs pulse), and two
    DShot frames slowed 10 000 times, with pulses of 6 and 12 ms that no ESC protocol accepts.
    Everything at real speed, with throttle in it, is made with the pins switched away from the
    timers. The board runs the self-test each time it is powered, for as long as it holds it:
    so no battery while it does, and propellers off.

What the first runs found, 17 December 2026:

```text
motors stop now: PWM pulsing on M1 M2 M3 M4; high after stop_now(), with the clocks still off, PWM or 20 DShot frames: none; timers stopped  [PASS]
DShot on the pins: M1 0x0000, M2 0x5104, M3 0x9BEC, M4 0xFFEE: read back from the pins, slowed 10000 times  [PASS]
DShot600: 20000 frames, 0 us apart: time high within 0 .. 0 ticks of the bits sent; a frame takes 32 us  [PASS]
DShot600, paced: 2000 frames, 900 us apart: time high within 0 .. 0 ticks of the bits sent; a frame takes 32 us  [PASS]
DShot300: 8000 frames, 0 us apart: time high within 0 .. 0 ticks of the bits sent; a frame takes 60 us  [PASS]
PWM: M1 1000.00, M2 1250.00, M3 1500.00, M4 2000.00 us; one every 2500 us  [PASS]
```

- **No frame wrong,** in either build, on the first run. That is the release build above; in
  the debug build a DShot600 frame takes 57 µs and a DShot300 frame 85, well inside the loop's
  millisecond.
- **The four pins are the motors' pins, in order.** Each read back the frame sent to its
  motor.
- **The pins read back right with the ESC plugged in and not powered:** it doesn't hold the
  lines down.
- **`stop_now()` is safe before the outputs exist.** It writes to the timers and the DMA with
  their clocks still off, which the chip ignores: a fault early in start-up can't fault again
  there.

Not tested here: a powered ESC, or a motor. (A powered ESC has since armed on the firmware's
"stop": [step 7](#step-7-the-battery).) Which motor is on which output, and which way each
turns, is step 8.

## Step 6: settings in flash

No battery; propellers off. Nothing to solder.

The settings are kept in the flash's last sector: 128 KiB at `0x081E0000`, sector 7 of the
second bank. `chip/stm32h7/system.cpp` now has the two functions `hal/system.hpp` asks every
chip for: `settings_flash()`, the sector as it reads now, and `settings_flash_write()`, which
erases it and writes a record at its start.

What this chip's flash needs:

- **Three locks, and a save opens one.** Each of the H7's two banks has a lock and a key of
  its own, and the option bytes have a third. The program is in bank 1 and the settings in
  bank 2. A save unlocks bank 2 and locks it again, so nothing in the driver can erase or write
  the program, or change the option bytes.
- **The program keeps running through a save.** Bank 2 is erased while the CPU runs from
  bank 1, so interrupts are served for the second it takes.
- **Flash is written 32 bytes at a time,** a "flash word", and each flash word keeps an
  error-correcting code of its own. It can be written once after an erase. So the driver
  erases, checks that every flash word of the sector reads as erased, writes, and reads the
  whole sector back.
- **A flash word whose bits and code don't match can't be read.** The flash answers with a
  bus error, which the CPU takes as a fault.

!!! warning "A power cut during a save"
    ST's manual doesn't promise what the sector holds if the chip loses power or is reset
    during an erase or a write, and a flash word left half done is one that can't be read. The
    firmware reads its settings as it starts, so without care that is a board that faults at
    every start, until the sector is erased from outside. Betaflight has no handling for it;
    ArduPilot's bootloader looks for such words and erases the sector.

    Our driver reads the sector first with that one fault ignored. A sector with such a word in
    it counts as holding no settings: the firmware starts on the defaults, and its next save
    erases the sector, which mends it. What a power cut during a save can cost is the saved
    settings, not the board.

The self-test has three lines for it:

| Line | Checks | Runs |
|---|---|---|
| `settings flash` | Where the sector is, that the option bytes don't write-protect it, that every flash word of it can be read, and that all three locks are on. It also prints what the sector holds | Every time. Reads only |
| `settings save` | A record with every setting changed is saved, then a record of the defaults over it. Each time the sector holds that record and nothing else, and it reads back as the same settings. A write bigger than the sector is refused. The millisecond count keeps time through a save. The locks are on again afterwards | Only when asked |
| `settings, a bad flash word` | Eight flash words at the far end of the sector are written a second time without an erase, which makes what a save cut short can leave. Reading them makes no fault, the sector counts as holding nothing, and a save mends it | Only when asked |

The last two erase the sector, so they would wipe saved settings. They run only when the sector
holds a request for them, and only this puts one there, through the loader, erasing the sector
to do it:

```bash
scripts/run-selftest-dfu.sh --try-saving build/firmware-lucid-debug/firmware/drone_selftest.bin
```

They leave a record of the default settings, which the firmware reads as it would read none.

What the runs found, 17 December 2026 (the release build):

```text
settings flash: 128 KiB at 0x081E0000, bank 2's sector 7, not write-protected, every flash word of it readable (3157 us to read them all); both banks and the option bytes locked, holding a request to try saving  [PASS]
settings save: a record of 122 bytes with 27 of 27 settings changed: saved, the sector holding it and nothing else, and read back as the same settings (990 ms). Over it, a record of the defaults: saved, the sector holding it and nothing else, and read back as the same settings (978 ms, record CRC 0x6FF70320). A write one byte bigger than the sector: refused, the record kept. Through the first save the millisecond count read 1001 ms and the timer 1001: interrupts were served. Both banks and the option bytes locked afterwards  [PASS]
settings, a bad flash word: 8 flash words written a second time with no erase between (the flash's status after: 0x00010000). Read with the fault ignored: 5 refused, 3 handed over with one bit corrected. The first refusal: CFSR 0x00008200, fault address 0x081FFF00, the flash's status 0x04010000 at read 1 of it, the flash word it blames at 0x081FFF00. The sector then counted as holding nothing. A save mended it: every flash word readable, the defaults' record read back (record CRC 0x6FF70320). Both banks and the option bytes locked afterwards  [PASS]
17 passed, 0 failed.
```

- **All 17 pass,** in the debug build and the release build. With no request, the
  self-test has 15 checks, and says the save wasn't tried.
- **A save takes a second:** 0.98 to 0.99 s in the release build, 1.02 s in the debug build.
  ST's data sheet gives 1.1 s for the erase, 2.2 s at most, and at least 10 000 erases in the
  sector's life.
- **Reading the sector with the fault ignored takes 3 ms** (10 in the debug build). The
  firmware does it once, as it starts.
- **Five of the eight spoiled words were refused.** The CPU's record, `0x00008200`, is a bus
  fault with the address known, and the address is the word's own. The flash's flag and the
  word it blames agree.
- **The other three were handed over as "one bit corrected",** with wrong bits. With that much
  wrong, the code can take the damage for a single bad bit. The flash's own check isn't the
  last word, then: the CRC in the settings record is.
- **The flash's own flag can come late.** In one run of the release build the flash's status,
  read straight after a refused read, didn't have its flag up yet, though the CPU's record
  did. The driver takes either one as a refusal.
- **Read from outside the program too.** The chip's loader reads the sector out
  (`dfu-util -a 0 -s 0x081E0000:131072 -U file`): the record, with a CRC-32 that a computer
  agrees with, then `0xFF` to the end, the eight spoiled words included.

- **A saved record comes through a power cut.** With the record the save checks leave in the
  sector, the board was unplugged for ten seconds and plugged in again without the button. The
  self-test it ran as it powered up found the record, with the same CRC:

    ```text
    settings flash: 128 KiB at 0x081E0000, bank 2's sector 7, not write-protected, every flash word of it readable (10073 us to read them all); both banks and the option bytes locked, holding saved settings (0 of 27 away from their defaults; record CRC 0x6FF70320)  [PASS]
    ```

    And the sector read out through the loader before the cut and after it is the same, byte
    for byte. The record is one of the default values, so that nothing the checks leave behind
    changes how the firmware flies. To repeat it: run the save checks, copy the sector out,
    unplug, plug in, run `scripts/run-selftest-dfu.sh` with no argument, and copy the sector
    out again.

Not tested:

- **A real power cut during a save.** The self-test makes the damage another way, by writing
  flash words twice.
- ~~**The flight firmware's own save** on this board.~~ Done in
  [step 9](#the-firmware-on-the-board), over the settings link.
- **The data cache.** The settings' sector is memory it never holds
  ([Step 1](#step-1-build-and-blink)), so what is read back after a save is what the flash
  holds. (When this step was written the cache was off, and the driver had a line to empty it
  over the sector that had never run. It is gone.)

## Step 7: the battery

Propellers off. No battery for the self-test. A battery only for the comparison at the end,
and in before the USB cable ([why](#with-a-battery)). Nothing to solder.

The battery reaches the chip on pin PC0 through a divider on the board, which leaves an
eleventh of its voltage: a 6S pack's 25.2 V is 2.3 V at the pin, inside the 3.3 V the chip can
measure. The chip measures the pin with an analog-to-digital converter, and the firmware
multiplies by 11 again. That 11 is Betaflight's and ArduPilot's figure for this board. A
multimeter agrees with it at 2.56 V, and at a 6S pack's 23.9 V to 0.05 V.

Three new files for it:

- **`chip/stm32h7/adc.cpp`,** the converter's driver, behind `hal/adc.hpp`. A reading is
  started and collected later, or waited for, which takes 33 us.
- **`bsp/lucid_h7/battery.cpp`,** the board's battery, behind `hal/battery.hpp`: which pin,
  what scale, and when to read. A reading every 10 ms, started on one pass of the main loop
  and collected on a later one, so the loop never waits for the converter.
- **`fw/battery.hpp`,** in the part of the firmware that also builds for the PC: the scale and
  the smoothing (each reading moves the figure an eighth of the way), with unit tests.

What the driver has to get right on this chip:

- **Which converter.** The chip has three. ADC3 is the only one that can also read the chip's
  own reference voltage and its temperature sensor, and PC0 reaches all three, so ADC3 does
  everything. (Betaflight and ArduPilot read the pin with ADC1 and keep ADC3 for the inside
  of the chip.)
- **Its clock.** The bus's 200 MHz divided by 4, and on this chip's revision, V, halved once
  more inside the converter: 25 MHz. A setting called BOOST has to match that speed. Both the
  halving and BOOST differ on the older revision Y, which the driver refuses to run on, because
  we have none to try. (Betaflight's comment on its own line for this says 50 MHz: it leaves
  the halving out.)
- **A reading is a share of the chip's supply,** not a voltage. Full scale is whatever the
  board's 3.3 V regulator gives, and regulators differ by a per cent or two. So the driver
  measures the supply too. The chip has a reference voltage inside it, about 1.2 V, which
  doesn't move with the supply, and the factory's reading of it at exactly 3.3 V is stored in
  the chip. Read the reference now, compare, and the supply follows. The firmware does that as
  it starts and once a second after.
- **It calibrates itself at every start,** which takes 7 ms: its offset, and how evenly its
  steps are spaced (its linearity).
- **Its control register has bits that are commands.** They read as 1 while what they started
  is going on, so setting another bit the usual way (`|=`) would give the command again. Every
  write leaves them 0 but the one meant, as ST's own driver does.
- **One bit of its configuration is left as a reset leaves it.** The faults ST lists for this
  converter (ES0392, 2.9) are all about a second kind of conversion, which that bit keeps
  switched off, and nothing here uses.

If the converter doesn't start, or the supply it measures at start-up isn't between 3.0 and
3.6 V, or a reading never comes, the firmware reports 0 mV, "not measured", for the rest of that
run: no voltage, not a wrong one. After start-up a supply reading outside that range is left
out, and the battery's readings go on being scaled by the last one that was believed.

The self-test has one line for it, `battery`, which runs before the motor lines:

| Checks | How |
|---|---|
| The converter starts, 50 times over | Each start is a reset and a new calibration. One that fails now and then would be easy to miss |
| It measures right | Against the two things inside the chip whose right answers are known. The supply must come out within 5 % of 3.3 V, with the reference's 64 readings within 1 % of each other, and the chip between 5 and 90 °C |
| The firmware's own reading agrees | `battery.cpp` is started and polled for 0.3 s, as the main loop polls it, and must land within 0.1 V of the figure worked out from the raw readings |
| No battery is plugged in | The pin must read under 5.5 V of battery |

**The self-test now keeps its own rule.** It has always been run with no battery. If the
`battery` line finds one, the six motor lines after it send nothing to the motor pins, say
`not run: a battery is connected`, and fail.

What the runs found, 17 December 2026 (the release build):

```text
battery: converter at 25000000 Hz; started 50 times, 0 failed, the slowest 6873 us; calibration 977; a reading takes 33 us; reference reads 24127 (24118 .. 24136), so the supply is 3306 mV; chip at 33.52 C; voltage pin 233 mV (233 .. 234), a battery of 2563 mV; current pin 0 mV; the firmware reads 2563 mV  [PASS]
17 passed, 0 failed.
```

- **All 17 pass,** in two runs of the debug build and four of the release build. The
  self-test has 17 checks now, and 19 with `--try-saving`.
- **The supply is 3.305 to 3.306 V.** The reference read 24 114 to 24 145 of 65 535 over
  every run.
- **The chip is at 33 to 34 °C,** which is believable for one that has just started in a room.
  The factory's hot reading was taken at 130 °C on this revision and 110 °C on the older one;
  ArduPilot's code uses 110 for both.
- **A start takes 6.9 ms and a reading 33 us** (34 to 35 in the debug build). ST's data sheet
  gives 165 010 of the converter's clock periods for the calibration, 6.6 ms, and a reading is
  819 periods, 32.8 us.
- **No start failed, of 650.** One line of the driver is a precaution borrowed from
  Betaflight, whose code says, with a question mark, that ADC3 sometimes fails to calibrate
  without it. It moves the converters' other clock input, which this driver doesn't convert
  with, from a PLL the board never starts to an oscillator that is running. With the line,
  400 starts; without it, 150; none failed either way. (The other 100 are the next line's.)
  It stays because it costs nothing, not because the board showed a need.
- **The linearity half of the calibration changes nothing we can see.** Tried without it,
  twice: a start takes 0.3 ms in place of 6.9, and the reference, the supply and the battery's
  pin read the same. ST's note on this converter (AN5354) would rather the factory's linearity
  values were loaded from the chip than measured at our clock speed; Betaflight and ArduPilot
  do neither. The driver keeps measuring them. Only two voltages were compared, 0.23 V and
  1.2 V, and a pack puts 1 to 2.3 V on the pin.
- **The battery's pin reads 0.233 V with no battery,** which is 2.56 V of battery, and steady:
  233 to 234 mV in every run. The board is powered from the USB socket then, so that is where
  it comes from: most likely the socket's 5 V reaching the battery's wires backwards through
  one of the board's regulators. Nobody has traced it. A multimeter on those wires reads the
  same, further down this section.
  The first run failed this line for it, when "no battery" meant under 1 V. It now means
  under 5.5 V: more than a USB socket can put there, and less than a two-cell pack has unless
  it is ruined.
- **The current pin reads 0 mV.** The ESC makes that signal, and has no power.
- **The motor lines' refusal works on the board.** Tried once, with the limit lowered to 2 V
  on purpose: `battery` failed, each of the six motor lines said `not run: a battery is
  connected`, and the rest of the report came back as usual, 10 passed and 7 failed.

Then the firmware, over the settings link (the release build, no battery):

```text
LIVE > t=56115 ms, disarmed, won't arm: no radio link, flags: angle mode  [0.3 ms]
  attitude [1.2, 0.0, -0.1] deg, gyro [0.1, 0.0, 0.0] deg/s, targets [0.0, 0.0, 0.0]
  motors [0.0, 0.0, 0.0, 0.0] %, battery 2555 mV, slowest step 56 us, missed 0, channels []
```

- **It reports the same 2.56 V:** 2544 to 2563 mV over 30 samples. So with no battery plugged
  in, the settings page shows about 2.6 V, not 0, and its last digit moves: 2.54 to 2.56.
- **A multimeter agrees, at that one voltage.** With only the USB cable in, an XL830L on its
  20 V range read 2.56 to 2.57 V across the battery's plug, while the settings page showed
  2.54 to 2.56 V. The page's figure moved the same with the probes on and off. So the two
  are within 0.03 V. The meter's last digit is 0.4 % of this reading, so this can't show an
  error in the 11 smaller than about 1 %, and 1 % of a 6S pack is 0.25 V. It doesn't stand
  in for the battery.
- **No step missed in 40 s,** in each of four runs.
- **A save doesn't upset it.** The loop stands still for the second a save takes; the voltage
  was reported again straight after one.
- **Each way it can fail ends in 0 mV, and in nothing worse.** Three builds made wrong on
  purpose: one never switches the converter's regulator on, one works the supply out as
  2.5 V, and one switches the converter off five seconds after start. The first two reported
  0 mV from the start. The third reported 2.56 V until 5.0 s and 0 mV from 5.5 s on. In all
  three the firmware ran on, disarmed, with no step missed.
- **The slowest step moves from build to build, and the battery isn't why.**
  [Step 9](#the-firmware-on-the-board)'s build showed 52 us. This step's first build showed
  62 to 64; with the battery's poll taken out of the loop, 56; with the poll moved to once a
  step, 62; and the final build, which has the poll and differs from the first only in a few
  lines that run once at start-up, 56. The battery isn't read inside a step, and no build
  changed a step's own code. The CPU's caches were off then, and without them a program's
  speed depends on where each build happens to put its code in flash, which is the likely
  cause and hasn't been shown. (The instruction cache has been on since
  [20 December](#step-1-build-and-blink).) A step has 1000 us.

### With a battery

Six plug-ins of a 6S pack on 17 December 2026, with the flight firmware and the propellers
off. The last is the one this step is done by:

- **A battery.** One was first plugged in on 17 December 2026: a 6S pack that read
  23.9 V on the multimeter, through a smoke stopper, with the flight firmware running and the
  propellers off. The quad gave one loud, unbroken tone at once. The motors weren't seen to
  twitch, the smoke stopper showed nothing, and the battery was pulled within seconds. The
  board stayed on USB throughout without restarting. What made the tone wasn't known
  then. It wasn't the beep commands: disarmed, the firmware sends the ESC "stop". By the code the
  beeper's pin is held low from start-up, which Betaflight's and ArduPilot's files both give
  as silent, but no check has ever looked at that pin on the board, and whether a beeper has
  power on USB alone isn't known either. The quad has no beeper that a photograph of it
  shows, and the smoke stopper is a bare 1 A resettable fuse with no light or sounder.
- **The battery again, with the voltage logged** 50 times a second over the settings link,
  for 6.6 s through the same fuse. The firmware's figure climbed to 23.82 V within 0.8 s and
  stayed between 23.81 and 23.83 V, but for one dip to 23.59 V from 1.5 to 2.0 s after the
  plug went in. After that it didn't move by more than 16 mV. The board didn't restart and
  missed no step. So the fuse never tripped and nothing drew a heavy current. The multimeter
  had read 23.9 V on the pack alone, 0.08 V more; the fuse's own resistance is some of that,
  and the meter shows tenths there and is good to about 0.3 V. This time the motors were seen
  to twitch and heard to beep, and a steady sound went on besides. An ESC beeps its motors
  once when it starts and again when it arms, a second after it first reads "stop"; the
  voltage can't say which of the two the dip was.
- **A third time, for 73.5 s, with the sound recorded.** The voltage began at 23.82 V and
  drifted down to 23.73 V, with no dip like the second time's; the board didn't restart and
  missed no step. A 5.5 s video's sound holds two unbroken tones and their harmonics, at
  585.4 Hz and 925.7 Hz, each steady to within about 2 dB when its level is taken every 2 ms.
  So it is a tone, not a beeping. The ESC's firmware, AM32, makes a beep by slowing its
  24 kHz motor PWM by a whole number (`Src/sounds.c` in its public source), and its start-up
  tune is three notes of 0.2 s: 24000/56, 24000/41 and 24000/26, which are 429, 585.4 and
  923 Hz. The first tone's twelfth harmonic measures 7024.38 Hz, where twelve times 24000/41
  is 7024.39; the second is 0.3 % above the top note. So the ESC makes the sound: a held
  note of its start-up tune from each of its chips that is sounding. An ESC beeps by pulsing
  current through its motor's windings, which is the likely path here too, but nobody has
  felt a motor for it, and by ear the sound seems to come from the stack in the middle.
  Nothing was plugged into the battery's balance lead, so it isn't a battery alarm.
- **What that points at, and hasn't been shown:** some of the ESC's four chips stopped
  part-way through their tune. In AM32's source the tune plays with interrupts off and before
  the watchdog is started, so a chip that stops there is never restarted, and its motor's PWM
  keeps the note it was on. Why one would stop isn't known. All three plug-ins were made
  with the board already on USB, which puts 2.56 V on the battery's rail: perhaps enough to
  half-run the ESC's chips before the battery arrives. Its owner recalls no such tone with
  Betaflight on the board. A beep is weak by design (AM32 caps its duty at 33 parts in
  2000), and over the 73 s the voltage sagged by under 0.1 V through the 1 A fuse.
- **A fourth time, from nothing:** the battery and the USB cable both out for ten seconds,
  then the battery alone, through the fuse, filmed. The sound is the start-up tune's three
  notes in order (429, 585 and 923 Hz, from 4.3 to 5.2 s into the video, the first of them
  twice), then 1.0 s later three more (296, 338 and 585 Hz, from 6.2 to 6.6 s), then nothing
  for the 7.8 s the recording goes on. At the held tones' pitches the level is back in the
  noise. The second three are AM32's arming beep (`playInputTune`), which its source plays
  once it has read a throttle of zero for a second. So the ESC took the firmware's "stop"
  frames and armed: the first sign from a powered ESC that it reads the firmware's DShot.
  There is no voltage log: the board wasn't on USB.
- **So the held tone goes with the order of plugging in.** Three plug-ins with the board
  already on USB gave it; the one start from nothing didn't. That is one trial, and the
  reason isn't shown. Until it is, the battery goes in first and the USB cable after, and if
  the battery comes out, the USB cable comes out too before the battery goes back.
- **A fifth time, with the settings page:** the battery and the USB cable both in, through
  the fuse, and no held tone. The page showed 23.77 V. The multimeter, on the pack once it
  was unplugged, showed 23.9 V. That is 0.13 V apart, just outside the 0.1 V this step asks
  for, with two things in it that this run can't tell apart: the fuse's drop, and the meter,
  which shows only tenths on that range and is good to about 0.3 V. The page also read about
  0.01 V under the same meter at 2.56 V, which is 0.4 %; 0.13 V in 23.9 V is 0.5 %.
- **A sixth time, with no fuse:** the battery first and then the USB cable, and no held
  tone. The page showed 23.85 V. The multimeter, on the pack once it was unplugged, showed
  23.9 V. That is 0.05 V apart, inside the 0.1 V this step is done by. Against the fifth
  time's 23.77 V, the fuse had been taking about 0.08 V. The meter shows only tenths on that
  range and is good to about 0.3 V: so the page agrees with this meter, and neither is shown
  right to 0.05 V.

Not done yet:

- **Why a battery plugged in with the board on USB freezes the ESC** under this firmware,
  when its owner recalls none of it under Betaflight, where USB first is the usual order.
- **The current.** The self-test reads PC1; the firmware doesn't, and the live data has no
  field for it.

## Step 8: the bench checks

Propellers off. No battery for the gyro. A battery for the motors, and in before the USB
cable ([why](#with-a-battery)).

### The gyro, by hand

The drone on a desk, on USB alone and disarmed, with the attitude and the gyro read from the
live data about 50 times a second while it was tipped three ways by hand and set back each time
(17 December 2026). For each movement, the gyro's readings added up, beside the change in
the attitude:

| The movement | The gyro, added up | The attitude |
|---|---|---|
| Right side down, and back | +75.1 and -74.6 deg about x | Roll +75.3 and -75.3 deg |
| Tipped one way in pitch, and back | -29.0 and +29.3 deg about y | Pitch -29.1 and +28.9 deg |
| Tipped the other way, and back | +30.6 and -30.0 deg about y | Pitch +30.4 and -30.3 deg |
| Nose lifted, and back (a second go) | +16.4 and -16.3 deg about y | Pitch +16.2 and -16.4 deg |
| Turned flat on the desk, and back | +39.1 and -40.3 deg about z | Yaw +39.0 and -40.4 deg |

- **The gyro agrees with the accelerometer about roll and pitch, in sign and in size.** Held
  still, the attitude's roll and pitch come from the accelerometer, whose map was
  [measured in step 3](#which-way-round-the-imus-sit). The gyro's readings, added up over a
  movement, come to the same angle within 1 deg, each way on both axes. So the map serves the
  gyro too, as the chip's data sheet said, and the gyro's scale is right.
- **The accelerometer reads 1.012 g lying still,** 20 December 2026, over an 11 s log with no
  motors on the board (the readings 0.002 g apart, one from the next). The
  [estimate](../flight-controller/index.md) trusts the accelerometer less the further its
  filtered reading is from 1 g, and not at all 0.05 g away, so that 1.2 % costs it a quarter
  of its trust before anything shakes it. Since 21 December 2026 the firmware can measure the
  accelerometer's level and take it off
  ([CALIBRATE](3-settings-link.md#the-accelerometers-level)), which puts a level quad's
  reading at 1 g. How hard the motors shake it isn't known: that waits for a flight.
- **Measuring the accelerometer's level, on the board,** 21 December 2026, out of its frame,
  on USB. Lying flat on the desk it read roll 1.8° and pitch -0.7°. CALIBRATE answered
  "measured" after 999 ms with offsets of -0.012, -0.032 and -0.012 g (the last is the 1.2 %
  above), and the board then read 0.0° and 0.0°. Five settings changed, the three offsets and
  the two trims, which went from 2.4° and -1.4° to 0; the live view said "unsaved", and no
  step was missed. Propped at 37° of roll it answered "not level" after 999 ms and changed
  nothing. Turned in the hand, the gyro reading 60 to 90 °/s, it answered "moved" at once and
  changed nothing. Nothing was saved: this was the bare board on a desk, and the measurement that
  counts is the one made with it in the frame, the quad standing on a level surface.
- **Asked for its right side down, the drone read positive roll,** which is what the firmware
  means by it.
- **Nose lifted reads as positive pitch.** The first go held a tilt each way and no note of
  which was which, so the nose alone was lifted again: pitch went from -2.5 to 13.7 deg.
- **Yaw has only the gyro to go by:** nothing else on the board knows which way it faces, so
  the two figures in that row are one measurement. Its sign follows from the other two, since
  the map is a turn and not a mirror image. Asked for a clockwise turn, seen from above, the
  drone read positive.
- **At rest the gyro didn't read zero, so yaw crept:** -0.29, +0.17 and -0.05 deg/s, averaged
  over the 255 s before, in which the drone wasn't touched (three to seven minutes after it
  was plugged in). Roll and pitch didn't move for that, because the accelerometer holds them.
  Yaw has nothing to hold it, and crept 3.0 deg a minute. How far out the gyro was went with
  how the board had been powered up: restarted by a flash with nobody touching it, 0.0, -0.1
  and 0.0 deg/s; after the USB cable was pushed in, +0.30, +0.24 and +0.31, and another time
  +0.02, -0.07 and +0.38, with yaw creeping 22 deg a minute; after the battery was, -0.20,
  -0.24 and -1.21, and yaw crept 30 deg in 25 s.
- **The start-up calibration had taken a second with a hand still on the plug.** It averaged
  the gyro for a second and started again only for a reading 8 deg/s from its average, so it
  took the first second in which the drone wasn't being knocked. A plug going in turns the
  drone more gently than that, and the average kept the turn until the next power-up. It
  wasn't the chip warming: after the battery went in, the 1.21 was there at 25 s and the
  same at 140 s. **Changed:** the second is taken as two halves, which have to agree within
  0.1 deg/s ([`calibration.steady_dps`](../flight-controller/3-settings.md#sensing)), so the
  calibration waits until the drone is still.
- **With that on the drone, the USB cable pushed in by hand leaves the gyro at zero.** The
  same day: the calibration waited until 2.2 s after power-up, with the gyro reading up to
  1.3 deg/s as the hand let go, where it used to finish in the first second. Then at rest,
  over 20 s, the gyro read 0.00, -0.01 and 0.00 deg/s and yaw crept 0.3 deg a minute, where
  it had crept 22.
- **The battery pushed in still left a tenth of a degree a second:** +0.10, +0.04 and +0.11,
  with yaw creeping 7.5 deg a minute, where it had been 1.21 and 72. That is the size of the
  0.1 deg/s the halves may differ by. What was in that second isn't known, since USB goes in
  after the battery: the gentle end of the push, or the ESC's start-up tones shaking the
  frame.
- **The gyro's own bias moves as the board warms.** On that power-up, untouched, it read
  +0.10, +0.04 and +0.11 deg/s 20 to 40 s after the battery went in, and +0.04, +0.08 and
  +0.20 five minutes later, with yaw creeping 12 deg a minute. So no one calibration at
  power-up stays right. **Changed for both:** the calibration goes on whenever the drone is
  disarmed, and each still second replaces the bias. Armed or in failsafe the bias is kept
  as it is.
- **With that on the drone, the battery pushed in leaves the gyro at zero too.** The same
  day: the first calibration finished 5.6 s after power-up, once the USB cable was in as
  well and the hands were off. Then at rest, over 20 s, the gyro read 0.00, 0.00 and
  0.00 deg/s and yaw didn't move. Five minutes later, on the same power-up, it read the
  same, and yaw had moved 0.1 deg in all.
- **Flat on the desk it reads roll 3.9 and pitch -2.2 deg.** The desk, the drone's feet or
  how the board sits in the frame: not looked into. Since 18 December 2026 the settings
  `angle.trim_roll_deg` and `angle.trim_pitch_deg` trim it: on a surface known to be level, set
  them to what the live view reads. Since 21 December 2026 the settings page's **Measure
  level** does it instead, and puts the trims back to 0.
- **No step missed** in the 99 s.

Not done:

- **The controller's push against a tilt.** Disarmed, it aims for no rate and sends the
  motors nothing, so there is nothing to see. It needs the drone armed, with the throttle
  raised once ([why](../flight-controller/4-arming-and-failsafe.md#armed-on-the-ground)).

### The motors, one at a time

Propellers off, the battery in and then the USB cable, and the settings page's motor test, one
slider at a time (17 December 2026). The first time a motor has turned under this firmware.

| Slider | The firmware expects | Seen |
|---|---|---|
| 1 | Rear right, clockwise | Rear right, clockwise |
| 2 | Front right, anticlockwise | Front right, clockwise |
| 3 | Rear left, anticlockwise | Rear left, clockwise |
| 4 | Front left, clockwise | Front left, clockwise |

- **Each output drives the motor the firmware thinks it does.** The pins are in the order of
  Betaflight's file for this board, and the ESC's four outputs sit at the corners Betaflight's
  order gives them.
- **All four turned clockwise, seen from above:** by eye, and again by a piece of tape held
  against each motor, which all four pushed the same way round. A quad needs two each way, so
  motors 2 and 3 had to be [reversed](#reversing-a-motor), and since have been.
- **Four videos, one a motor, agree.** In motor 1's the motor starts and stops, and in each of
  the 11 stops the clip shows in full its spokes can be followed from frame to frame as they
  slow: 12, 9, 8, 7, 5, 3 degrees a frame, clockwise. In the other three the motor turns
  throughout, and its spokes step 21 to 24 degrees clockwise from one frame to the next in
  97 % of the pairs of frames: two turns a second, which is motor 1's speed too. That alone
  isn't proof. The bell's spokes repeat round it, so at 30 frames a second a motor turning the
  other way at a little over twice the speed would look the same.
- **In motor 1's video the motor pulsed:** on for about 0.55 s and off for 0.5 s, a dozen times.
  That is the firmware's half-second hold with a request coming about once a second, not every
  0.1 s. It failed the safe way, with the motor stopped.
- **A hidden page asks once a second,** measured in Chromium 159 with the pretend flight
  controller (17 December 2026). The page waits between requests with a timer, and a browser
  lets a hidden page's timers run only once a second. While the page showed, MOTORS went out
  every 0.1 s: 50 requests in 4.9 s. Behind another tab it went out every 1.0 s: 20 requests in
  19 s, none more than 1 ms early or late. With the half-second hold that is half a second on
  and half a second off, close to the video's 0.55 s and 0.5 s.
- **The page now stops the motor test when it is hidden**
  ([The motor test](../configurator/index.md#the-motor-test)): every slider goes back to 0, one
  request of 0 goes at once, and a note says why. Measured the same way: one request of 0 as
  the tab was hidden, then none in the 20 s behind the other tab, and none once it showed
  again. The firmware's hold is as it was.
- **Not seen on the drone.** Whether the page was hidden while motor 1's video was made isn't
  known, so the hidden page fits the pulse but isn't proven to be its cause. The measurement
  used the pretend flight controller, not a USB port. And no motor has been watched since the
  change: it should stop once when the page is hidden, and stay stopped.
- **Which way a motor turns is kept in the ESC,** not in this firmware. AM32's public source
  takes DShot commands for it: 7 and 8 set the direction and 12 saves it, each acted on once
  it has come six times in a row to an ESC that is armed with its motor stopped.

### Reversing a motor

The firmware had only ever sent throttle. It now has a message for the settings link,
[DIRECTION](3-settings-link.md#a-motors-direction), that tells one motor's ESC which way to
turn and to store it, with those [DShot commands](../protocols/2-dshot.md#commands). Checked
first with no ESC (17 December 2026):

- **The command's frame is right on the pins.** The self-test's new line,
  `DShot command on the pins`, read `0x0110` back from motor 2's pin, which is "turn the
  reversed way" worked out by hand, and "stop" from the other three. On the Lucid, with no
  battery, the whole self-test then read 18 passed, 0 failed.
- **While a change is sent,** the motor test's request comes back as 0 for every motor, and a
  save, another motor's change and the same motor's other direction are each refused.
- **The same change asked for twice** got the same answer and went on as one change.
- **The Lucid holds this firmware,** sent over USB and read back the same.

Then on the drone, the same day: propellers off, the battery in and then the USB cable, and
**Reversed** pressed for motors 2 and 3 on the settings page.

| Motor | The firmware expects | Before | After |
|---|---|---|---|
| 1, rear right | Clockwise | Clockwise | Clockwise: not told anything |
| 2, front right | Anticlockwise | Clockwise | Anticlockwise |
| 3, rear left | Anticlockwise | Clockwise | Anticlockwise |
| 4, front left | Clockwise | Clockwise | Clockwise: not told anything |

- **All four now turn the way the firmware expects,** by eye.
- **The ESC took it.** So TBS's build of AM32 acts on these commands as the public source
  says.
- **A command for one motor reached that motor alone:** 1 and 4 turn as they did.
- **The ESC kept it.** With the battery and the USB cable both out and in again, motors 2 and
  3 still turn anticlockwise.
- **It is in the ESC, not in the flight controller.** Saving on the settings page has no part
  in it, and another firmware on this board would find the motors turning the same ways.

Not noted: whether either motor needed a second press, so whether 2 s of "stop" was long
enough at the first, and whether the ESC played a tone as it stored the setting.

### Armed, with no propellers

Armed for the first time on 17 December 2026: propellers off, the drone on a desk, the
throttle down. The motors should have turned at the idle, 5.5 %. **All four ran away at
once,** loud enough to shake the frame, until ARM was switched off about half a second later.

What was measured afterwards, disarmed, with the motor test running all four at 5.5, 10 and
15 % for three seconds each and the live data read 220 times a second:

| All four at | The gyro's reading moved by | What the rate loop, as it was, would add for that |
|---|---|---|
| 5.5 % | 0.2 deg/s | About 1 % |
| 10 % | 0.4 deg/s | 1 to 3 % |
| 15 % | 0.5 to 0.7 deg/s in roll and pitch, 1.5 in yaw | 1.5 % in roll and pitch, 8 % in yaw |

- **The motors and the ESC are fine.** Each step gave a steady note, and the commands the
  firmware kept were the ones asked for.
- **Shake reaching the gyro isn't enough to cause it.** At the idle it would add 1 %.
- **Armed, the sound was of another kind.** In a phone's recording it was 12 dB louder than
  all four at 15 %, and a roar with no steady note in it, where each steady speed gave clean
  notes. Motors pushed up and down many times a second sound like that.
- **The likely cause is the yaw loop, answered by the rotors' own inertia.** With no
  propellers a motor can't push the frame about roll or pitch, but speeding a rotor up still
  twists the frame the other way. The yaw loop read each twist and corrected it, and with a D
  term and a high P its corrections fed themselves. Air mode then lifts every motor, since a
  correction can only add to the idle.
- **A model of the frame on the desk does the same,** run against the controller's own code:
  the motors swing between the idle and full within a tenth of a second of arming, at 40 to
  50 % on average, once the frame turns more than 75 to 550 deg/s for each unit of yaw demand
  (the range is how quick the bare rotors and the ESC might be). Sums for our bare rotors on
  this frame give 400 to 1000. With the recorded shake and no twist, the model's motors stay
  at 6 %.
- **Not measured on the drone:** what the armed motors were sent. A tool on the settings link
  stops the firmware arming, so nothing recorded it; and the frame's real twist per unit of
  demand is a sum, not a reading. The motor test could measure it, disarmed, by stepping two
  motors up and two down.

What changed for it:

- **Armed, the motors only idle until the throttle is first raised**
  ([Armed, on the ground](../flight-controller/4-arming-and-failsafe.md#armed-on-the-ground)),
  so arming on a bench or on the ground can't start this, whatever the gains.
- **Yaw has no D term and less P**
  ([the rate loop](../flight-controller/3-settings.md#the-rate-loop)). The first gains came
  from a simulator with no rotor inertia and no delay. Given both, it shows them oscillating
  in a hover too.
- **The simulator has the rotors' inertia** ([the motors](../simulator/1-the-quad.md#the-motors)).

**On the drone the same day,** sent with `scripts/flash-dfu.sh` and read back the same:

- **Armed with the throttle down, the motors turn slowly,** where they had run away. That is
  by eye and ear: nothing on the settings link can record it, for the reason above.
- **The board uses the new yaw gains.** Nothing saved on it overrides them.
- **One motor's wire had come off its ESC pad.** It was soldered back on, and all four turn.

Not checked yet: the throttle raised with no propellers. The yaw loop is then still answered
only by the rotors. The model keeps the motors within 1 % of the idle in four cases of five,
and runs them away in the fifth (the quickest rotors, the commands 4 ms late, the strongest
twist). So on the bench, raise the throttle a little at a time with a finger on ARM.

**Before propellers go on,** roll's and pitch's gains were put through the same question, and
came down to about a quarter ([the rate loop](../flight-controller/3-settings.md#the-rate-loop)).
The first ones had the same fault as yaw's: tuned with no delay, and in the simulator 1 ms of
it could set them oscillating. That is from the simulator only: nothing has flown.

## Step 9: USB

No battery; propellers off. Nothing to solder.

The Lucid's USB socket goes straight to the chip, so the chip must be a USB device itself
and say what kind. Ours says "a serial port" (USB's CDC-ACM class). Linux, Windows and macOS
each have a driver for that, and the settings page opens it like any other port. Nothing above
the port changes: `main.cpp` reads and writes bytes.

It is written in two halves:

- **What the device says** is `proto::UsbSerialControl`, in `protocols/`: who it is, what it
  has, and its answer to each request a computer makes of it. There is no chip in it, so it is
  tested on the PC, down to the bytes of the descriptors.
- **Moving the packets** is `firmware/chip/stm32h7/usb.cpp`, behind `hal/usb_serial.hpp`. It
  runs the chip's USB core the way ST's own driver does, with interrupts and no DMA, and has
  the `init`, `read` and `write` that `hal::Uart` has.

A board now says which kind of port its settings link is on:
`using SettingsPort = hal::UsbSerial;` on the Lucid, where a board with a serial-to-USB chip
would say `hal::Uart`
([adding a board](2-adding-a-board.md#a-board)).

What USB needs of the chip that nothing before it did:

- **A 48 MHz clock, right to a quarter of a percent.** The chip has a 48 MHz oscillator, which
  alone isn't that good. A part of the chip made for this, the clock recovery system (CRS),
  trims it: the computer marks every millisecond on the bus, and the CRS counts the oscillator
  between two marks.
- **The transceiver's 3.3 V supply,** which the chip won't use until told to check it is there.
- **Not looking for the cable's 5 V.** The core would wait to see it on PA9 before joining the
  bus, and on this board PA9 is a serial port's pin.

The self-test is a serial port for a few seconds on every run, and has one line for it:

| Line | Checks |
|---|---|
| `USB` | The chip's supply, clock and USB core start. A computer finds the device and sets it up within 3 s. Over the next 50 ms the 48 MHz clock gets a mark every millisecond and stays in step with them. If a program opens the port within 2 s, every byte it sends comes back with its bits turned over, none lost |

Without a program the line passes on the first three. The script can be that program:

```bash
scripts/run-selftest-dfu.sh --try-usb build/firmware-lucid-debug/firmware/drone_selftest.bin
```

It opens the port when it appears and sends bursts of 1 byte to 60 000
(`scripts/bench/usb_echo.py`). The last is sent without reading anything back until the port
will take no more, so both directions have to make the other wait without losing a byte.

On Linux a new serial port belongs to `root` and one group (`dialout` on most distributions,
`uucp` on Arch), and nobody else may open it. `scripts/udev/70-drone-project.rules` gives this
board's port to whoever is sitting at the computer; the file says how to install it.

### What the board showed

- **The computer finds it,** in half a second to a second, as `drone-project TBS-LUCID-H7`
  with the chip's unique number for a serial number. Linux's serial driver takes it and makes
  a port for it (`/dev/ttyACM1` here). The debug build's line, and what
  `lsusb` says:

    ```text
    USB: as 1209:0001, core 4F54330A with 952 words of queue; its supply's check was off until now, found and set up by the computer in 905 ms (address 7, 2 bus resets, 13 requests, 3 of them refused). Its 48 MHz clock is following the computer's: over 50 ms, never more than 55 in 48000 out (46 slow at the end), trim 33 (flags 0x8009). No program opened the port within 2000 ms, so no bytes were tried: scripts/run-selftest-dfu.sh --try-usb sends some  [PASS]
    ```

    ```text
    Bus 003 Device 041: ID 1209:0001 Generic pid.codes Test PID
    ```

    The three refused requests are one, asked three times: Linux asks a full-speed device
    whether it could go faster on another port, and "no" is said by refusing.
- **ST's manual and ST's driver disagree on the CRS's setting, and the driver is right.** The
  CRS is told which signal carries the millisecond marks. The manual's table has this bus as
  source 0 and source 3 as "reserved". ST's driver writes 3 on every revision of the chip but
  the first. With 3, on our revision V, the CRS reports a mark every millisecond and trims by
  them.
- **The clock stays within 0.14 % of the computer's.** USB allows 0.25 %. It doesn't settle
  on one trim: one step of trim moves this chip's oscillator by about 80 parts in 48 000, and
  the CRS steps whenever a count is more than 34 out. At trim 32 the oscillator is about 30
  slow, at 33 about 50 fast, and the CRS goes back and forth between the two. The furthest out
  in any run was 67.
- **The optimised build found a wait that nothing asks for.** The first release build failed
  the check two runs in three: the core's own reset never finished. The debug build never
  failed. The cause was speed. The release build asked for the reset within a tenth of a
  microsecond of switching the core's clock on, before the clock had reached the core. With a
  millisecond's wait between the two it has passed eight runs in eight. ST's driver has no
  such wait and is slow enough not to need one.
- **The chip's errata sheet has a rule for empty packets,** which end every request that
  carries no data back: let go in one step, the chip can send something else in an empty
  packet's place (ES0392, 2.25.7). The driver does it in the sheet's three steps. ST's own
  driver doesn't.
- **The supply check was off when our program started,** in every run, though the chip's
  loader had just used USB. So the driver's own line is what switches it on.
- **The core is version 3.30a,** with 952 words of memory for its queues. The manual says
  1024; the driver uses 272.

- **Bytes get through, both ways, with none lost.** With the permission rule installed,
  `--try-usb` sent 66 175 bytes in 12 bursts and every one came back with its bits turned
  over: in 0.74 s from the debug build and 0.44 s from the release build. The board's count
  and the computer's agree.

### Sending the firmware

The flight firmware is built for the Lucid now. A script sends it through the chip's loader,
reads it back to compare, and starts it:

```bash
cmake --build --preset firmware-lucid-release
scripts/flash-dfu.sh build/firmware-lucid-release/firmware/drone_firmware.bin
```

The board has to be in its loader for that, and the flight firmware doesn't end up there by
itself as the self-test does. So the settings link has a request for it,
[LOADER](3-settings-link.md#the-loader): the firmware answers, sends the motors "stop", and
restarts the chip into the loader. It refuses while armed. Both scripts ask it of a board that
is running the firmware, so going from the firmware to the self-test and back needs no button:

```bash
scripts/run-selftest-dfu.sh build/firmware-lucid-release/firmware/drone_selftest.bin
scripts/flash-dfu.sh build/firmware-lucid-release/firmware/drone_firmware.bin
```

The BOOT button still works whatever is on the board: it is the way in when the firmware
doesn't answer. Neither script will send a file that isn't a program's `.bin`, or one long
enough to reach the settings' sector.

Every STM32's loader looks the same to USB: a radio's or another flight controller's is
`0483:df11` too. So before either script sends anything, it checks that one STM32 is in its
loader, not more, and that its flash is this chip's: 16 sectors of 128 KiB. Two boards with the
same chip it can't tell apart, so it refuses them both: plug in one at a time. And one script has
the board at a time. A second, started meanwhile by anyone on the computer, says who has it and
sends nothing.

`scripts/tests/run.sh` runs both scripts from end to end with no board, against a pretend
`dfu-util`, mostly with the wrong thing plugged in. CI runs it.

### The firmware on the board

No battery, no receiver, propellers off. The debug build first, then the release build:

```text
HELLO > list v1, 27 settings, firmware '0.1.0', board 'TBS-LUCID-H7'  [0.2 ms]
LIVE > t=1106 ms, disarmed, won't arm: no radio link, flags: angle mode  [0.2 ms]
  attitude [3.4, 1.3, 0.0] deg, gyro [0.0, 0.0, 0.0] deg/s, targets [0.0, 0.0, 0.0]
  motors [0.0, 0.0, 0.0, 0.0] %, battery 0 mV, slowest step 51 us, missed 0, channels []
```

- **It starts, finds its IMU and runs its steps,** with none missed in 40 s. The slowest step
  took 52 us in the release build and 157 us in the debug build, of the 1000 us there are.
- **It answers in a fifth of a millisecond.**
- **All 27 settings read back,** at their defaults (`settings_link.py PORT list`).
- **Its own save works.** Setting 3 was set to 60 and saved, which took 1.0 s. After a restart
  it read 60. Then RESET and SAVE: the settings' sector, copied out through the loader, was
  byte for byte what [step 6](#step-6-settings-in-flash) left, a record of the defaults.
- **A save counts as about a thousand missed steps** in the live data. This chip keeps taking
  the IMU's interrupts through the second a save takes, and the loop, waiting for the flash,
  runs no step for any of them. Nothing is flying then: a save is refused unless disarmed. The
  count goes back to 0 only at a restart, so a look at it means more before a save than after.
- **LOADER works:** the loader is on the bus 0.7 to 0.9 s after the request, and the firmware
  answers again 0.7 to 1.0 s after the loader is told to start it. Five times out of five by
  hand, and each time a script needed it.
- **The board's clock runs 0.10 % fast.** Over 40 s the board counted 39 ms more than the
  computer did (`settings_link.py PORT watch 40`), and at the same rate in three shorter runs.
  That is the clock everything but USB is
  timed by, made from the 8 MHz part on the chip's HSE pins. A crystal is rarely more than
  0.005 % out, so that part may be a ceramic resonator, which nobody has checked. Nothing in
  the firmware minds a thousandth: a step's length is measured by the same clock as the gyro's
  rate, and the serial ports and DShot allow far more. USB would mind most, at 0.25 %, and its
  clock is the other oscillator, trimmed by the computer.

- **The settings page works with it.** In a browser, with the release build on the board:
  **Connect over USB** found the board and showed its settings, and a Write and then a Save
  both went through. So the browser's own way to a serial port, Web Serial, reaches this
  board as the bench script does.

Not done yet:

- **Any computer but this one,** which runs Linux. Windows and macOS have the same kind of
  driver, and neither has seen the board.

The pair of numbers the board gives the computer, `1209:0001`, is for testing at home: it is
one of sixteen that [pid.codes](https://pid.codes/1209/0001/) keeps for that, it isn't unique
to us, and firmware given to anyone else needs a pair of its own.

## After the audit

An audit on 18 December 2026 changed the firmware in several places that only the board could
check: the IMU's set-up, a watchdog, the stack's place in RAM, the flash driver, SPI. The same
day, with no battery and the propellers off, on USB alone, from Betaflight 2026.6.2, which
was on the board then (copied out first, flash and settings, to
`lucid-betaflight-2026-12-18.bin`):

- **The self-test passed, the release build:** 18 of 18, and 20 of 20 with `--try-saving
  --try-usb`. Both IMU lines pass with AFSR switched off and read back. The fault handler's
  line passes with the stack at the bottom of DTCM. The saves pass with the flash driver
  feeding the watchdog.
- **With both options the report outgrows its 4 KiB page,** and loses its last line
  ("20 passed, 0 failed"), so the script says the self-test didn't finish. Every line before
  it had its `[PASS]`. Not new: the `DShot command` line made the report that long. The page
  is 8 KiB since, at `0x2001E000`.
- **The flight firmware runs:** list version 2 with 29 settings, 40 s with no step missed, the
  slowest step 54 us (51 to 56 before), and the board's clock never went back, so the watchdog
  never restarted it.
- **The first build missed 40 steps at every start.** Starting the watchdog waited for it to
  take its settings, which follows its own clock as it was divided before; the chip's loader
  divides it the most, so 40 ms, with the IMU's interrupt already on. The wait was taken out
  (`chip/stm32h7/system.cpp` says why that is safe), and since then 0.
- **With no receiver the live view showed acro,** because the channels read 1500 us until the
  first frame, which the new MODE switch reads as acro. The receiver's driver now has no
  channels until then, which read as angle mode.
- **A save went through with the watchdog running:** 1.0 s, the clock carried on, and the
  steps it held up counted as missed, as a save's always have.
- **Betaflight's tune** ([below](#betaflights-tune)) was set over the settings link, saved,
  and read back the same after a restart.
- **The level trims:** on a desk its owner had checked was level, 30 readings of the live view
  over 4.5 s all read roll 2.4 and pitch -1.4 deg. Those are the trims now, saved. (The 3.9 and
  -2.2 of [17 December](#the-gyro-by-hand) were on a surface nobody had checked.)
- **With a battery,** a 6S pack at 25.03 V, in before the USB cable: the ESC played its
  start-up tune and its arming beeps, and no held tone. Each motor was then run alone at 5 %
  for 4 s, in order, over the settings link's MOTORS: each was in its place and turned its way,
  1 and 4 clockwise, 2 and 3 anticlockwise. The pack read 24.98 V after, and no step was missed.

Later the same day, on USB alone again, after three more changes: both IMUs' anti-alias filters
set to 258 Hz as Betaflight sets them (`devices/icm42688.cpp`), the report's page grown to
8 KiB, and Betaflight's "Actual" rates, which added six settings:

- **The self-test passed, 20 of 20,** with `--try-saving --try-usb`, and its report ended with
  "20 passed, 0 failed" again. Both IMU lines pass with the six filter registers read back.
- **The flight firmware lists 35 settings.** The saved settings began again from the defaults
  (the self-test's saving leaves those). Betaflight's tune, now with its rates, and the trims
  were set again and saved. After a restart all 35 read back as set, and the firmware ran with
  no step missed, the slowest 55 us.

## With the receiver

18 December 2026, with the receiver on USART6 and the Boxer bound to it, propellers off. The
battery was out (USB alone) except for the last check. Reading the live view holds arming for
2 s, and until the ARM switch is next off. So for each arming check the computer stayed quiet
while the switch was flipped, and read the result afterwards.

- **The receiver:** `scripts/bench/rc_check.py` saw every stick reach both ends (989 to
  2011 us), ARM send 1000 and 2000, and the mode switch 1000, 1503 and 2000. It saw the link
  drop and come back with the radio switched off and on. Roll right, pitch forward and yaw
  right each read high. The mode switch's 1000 end is angle mode.
- **ARM on at power-up:** not armed ("ARM switch not turned off first").
- **Throttle up:** not armed, and still not armed when the throttle came down with ARM on.
- **Tilted** about 46°: "won't arm: tilted". ARM switched on while tilted didn't arm, nor did
  putting it down level with ARM still on.
- **A normal arm:** armed, all four motors at the idle, 5.5 %.
- **Which way it pushes,** armed with the throttle at half and the quad held by hand. In angle
  mode, 32° right side down asked for -150 deg/s of roll ((32.3 - 2.4 trim) x 5) and pushed the
  right side up. 30° nose down asked for +145 deg/s, nose up, and pushed the nose up. Turned
  88° clockwise, it pushed anticlockwise. In acro, rolled and pitched by hand, it pushed back on
  both.
- **Failsafe:** armed in acro at about 60 % throttle, then the radio switched off. Failsafe
  came at once and cut the throttle, and the quad disarmed 1.0 s later. With the battery in and
  the throttle down, armed in angle mode, the motors idled, stopped about a second after the
  radio went off, and stayed stopped when it came back with ARM still on. The computer was
  quiet throughout, so that was the firmware's own rule.
- **Held on the desk, the I terms build up.** At half throttle on the desk, the smallest error
  (a level 1° off, the gyro's 0.2 deg/s of drift) is never put right. So the I terms grow to
  their limits within a minute or so, and the motors spread from idle to 100 %. Failsafe cuts
  the throttle but keeps them, so in that test the motors went to 5.5, 14, 24 and 77 %, not all
  to the idle. In the air the quad would move, and they wouldn't build up like that. Betaflight
  clears them while the throttle is low until it has first passed 25 % (`fc/core.c`), and ours
  does too since ([the rate loop's settings](../flight-controller/3-settings.md#the-rate-loop)).
  Here the throttle had passed 25 %, so they were kept, as Betaflight would keep them.
- **A movement during the gyro's calibration:** once, plugged in while being handled, the gyro
  calibrated 0.8 deg/s off in yaw, and the yaw estimate crept. Unplugged and plugged in again
  with the quad still, 0.2. (This build didn't yet go on calibrating while disarmed, as the
  controller now does: a still second later puts such a start right.)
- **The battery on the radio,** once the firmware sent it
  ([telemetry](../protocols/1-crsf.md#telemetry)): with the pack in, Telemetry → Discover new
  on the Boxer found RxBt, Curr, Capa and Bat%.
  The board read 24.96 V, and the radio showed RxBt 25.0 V and Bat% 86 (6 cells counted). So
  the flight controller's TX reaches the receiver, and ExpressLRS passes the frame on. The quad
  has no beeper, so the low-battery alarm is the radio's.

## The flight log, runaway and beacon

19 December 2026, propellers off, after three more features: runaway takeoff prevention, the
lost-model finder, and the flight log on the microSD card.

- **The card:** the self-test's new `SD card` line started it in 188 ms: a SanDisk 32 GB
  ("SK32G"), with a partition table whose first partition is FAT32 (type `0x0C`, from block
  8192, 32 KiB clusters). 32 KiB read in 3.1 ms, about 10 MB/s. `DShot beacon on the pins`
  read the beacon's frame, `0x0033`, back from all four pins. 20 of 20 passed.
- **A log:** armed on the desk for 31 s with the sticks moving, battery out. `LOG00001.BFL`,
  1.1 MB, came off over USB in 4.3 s (262 kB/s), and Betaflight's `blackbox_decode` read all
  30 527 frames: none missing (the loop count never skips), 36 bytes a frame, the sticks and
  rates as they were moved, the disarm by the switch, and a clean end. The steps came 1004 µs
  apart on average, the IMU's own clock, 0.4 % slow, as the self-test also finds.
- **Runaway takeoff:** armed in acro at a quarter throttle, the roll stick full over, and the
  quad then rolled slowly by hand: it disarmed at once, and the live view said "won't arm:
  runaway takeoff" until ARM was switched off. Its log, `LOG00002.BFL`, shows why: a push of
  about 1.4 on roll (P 1.0, I at its 0.4 limit) as the gyro passed 15 deg/s, then the disarm,
  reason 6, runaway takeoff.
- **The lost-model finder:** with the battery in and the radio switched off, the motors beeped
  about twice a second, and stopped once it was back on.

## Betaflight's tune

Before our firmware, the Lucid had Betaflight 2026.6.2 on it. Its saved settings (a `diff`,
taken 18 December 2026) left the PIDs and rates at Betaflight's defaults, so the tune here is
Betaflight's default one. The quad hadn't flown on it then. The plan is to fly and tune it on
Betaflight first, and then bring that tune here the same way. It is in our settings' units in
[`betaflight-tune.txt`](https://github.com/benjaminrisbey/drone-project/blob/main/firmware/bsp/lucid_h7/betaflight-tune.txt),
which the file itself works out from Betaflight's own scales. To use it: on the settings page,
**Restore** that file, then **Write** and **Save**. It sets only the rate loop's gains and
limits, its feedforward, I-term relax and throttle PID attenuation, the sticks' smoothing, angle
mode's strength and limit, and the rates. The filters, idle and level trims stay as they are.

The firmware's own defaults are now the same numbers
([the rate loop](../flight-controller/3-settings.md#the-rate-loop)): Betaflight's default gains
and limits, with feedforward, I-term relax, throttle PID attenuation and the sticks' smoothing
as Betaflight does them. The first defaults were tuned only in the simulator, with I terms three
to six and a half times weaker. Feedforward is at half of Betaflight's, in the defaults and in
the file, until there is a D max to damp it or a flight to judge it by.

It still won't feel quite like Betaflight, which also has D max, anti-gravity and an RPM
filter, and lighter filters because of that last one. The rates are the same:
our firmware has Betaflight's "Actual" rates, the same curve and numbers
([the rates](../flight-controller/3-settings.md#the-rates)), 70 °/s per unit of stick near the
centre and 670 °/s at full stick by default. Angle mode reads its sticks through them too, as
Betaflight's does.

On the board on 21 December 2026, on USB with nothing on the motor outputs, armed for 27 s with
the sticks moved by hand:

| | |
|---|---|
| The radio's frames, from when the logged sticks change | every 4 ms: 250 a second |
| The smoothing's cut-off that fits the logged setpoint best | 94 Hz, which is what 250 frames a second and a factor of 30 come to |
| The biggest jump in one logged frame | 334 of a stick's 1000, and 122 °/s of setpoint |
| F for each °/s² the setpoint moved (roll, pitch) | 0.0068 and 0.0072 thousandths of full correction: under the gains' 0.0083 and 0.0086, as the averaging and the limit near full stick make it |
| F in angle mode, the sticks still | 0 |
| I's growth while the setpoint moved 15 to 30 °/s away from its slow average (roll) | half of what the error alone would give, and all of it on yaw, which has no relax |
| A step, at most | 48 µs disarmed, 80 µs armed (70 µs before these were added), of 125 µs |
| Steps late while armed | none: 26 462 frames, each 1005 or 1006 µs after the last |

Not seen there: throttle PID attenuation, since D has nothing to work on with the board lying
still, and feedforward in angle mode, where the sticks weren't moved.

The saved settings were the 35 from before these, in the older record that went by place
([worth knowing](index.md#worth-knowing)). The firmware loaded them as "partly loaded", each
value as it was, with the seven new settings at their defaults.

What else the diff says:

- **Angle mode is the MODE switch down** (`aux 1 1 1 900 1200`), and acro the middle and up.
  The firmware and both simulators read the switch that way now (`fc::mode_from_switch()`).
- **ARM is above 1700 µs** in Betaflight, and above 1500 µs in ours. The switch sends 2000.
- **Its accelerometer was calibrated** (`acc_calibration = -58,95,19`): offsets of about
  0.03 and 0.05 g, the same size as the 3.9° and -2.2° the desk showed
  ([the gyro, by hand](#the-gyro-by-hand)). The axes differ from ours, so measure ours afresh
  with the settings page's **Measure level** rather than carry these over.
- **It sent bidirectional DShot,** for the RPM filter. Ours sends plain DShot, which the ESC has
  armed on.

## To check on the board

- ~~**Which serial port the receiver is on.** Not written down when the drone was built.~~
  [USART6](#step-4-the-receiver): its channels arrive there.
- ~~**How the IMU is turned,** in the drone as built: which of the chip's axes points forward,
  right and down.~~ [Measured](#which-way-round-the-imus-sit) for both IMUs, from gravity.
- ~~**The gyro's signs.** They follow from the accelerometer's by the chip's data sheet, and
  haven't been watched.~~ [Watched](#the-gyro-by-hand): moved by hand, the gyro agrees with
  the accelerometer within 1 deg.
- **The data-ready pins,** PB2 and PE15: only Betaflight lists them. PB2 is checked (the
  self-test's `IMU 1 interrupt` line). PE15, the second IMU's, isn't.
- ~~**The crystal:** that it starts, and that it is 8 MHz.~~ Checked by the blink program: its
  green LED is lit, so the crystal starts and the PLL locks to it, and its blue LED keeps time
  with a stopwatch, so the crystal is 8 MHz and the CPU is at 400. Measured more finely since:
  [0.10 % fast](#the-firmware-on-the-board), which is a lot for a crystal.
- ~~**The chip's revision,** which decides 400 or 480 MHz.~~ Checked by the self-test's `chip`
  line, which reads `DBGMCU_IDCODE`: `0x2003` in the top half, revision V, the newer one
  (`0x1003` is the older, Y). We run at 400 MHz, which both allow.
- **The 9 V switch's sense:** that PC13 high really is "on".
- ~~**The battery's scale,** 11: the settings page's voltage against a multimeter's, with a
  battery plugged in.~~ [Compared](#with-a-battery): 23.85 V against 23.9 V on a 6S pack.
- **The current sensor's scale,** against a known load.
- **The motor test with the page hidden.** Spin a motor from the settings page, then switch to
  another tab. It should stop once and stay stopped, and the page should say why when it shows
  again. So far only [measured in a browser](#the-motors-one-at-a-time), with the pretend
  flight controller.
- **What came in on 18 December 2026.** Run on the board the same day
  ([what it showed](#after-the-audit)): ~~the watchdog~~, ~~AFSR off~~, ~~the settings, 29 of
  them~~, ~~the stack's move~~, and later ~~the anti-alias filters~~, ~~the report's 8 KiB
  page~~, ~~the settings, 35 of them~~. Still to do:
    - **An IMU that stops.** The steps should go on from the millisecond tick, with the LED's
      double blink, the live view's sensor fault and `g_imu_silent_steps` counting. Nothing on
      the bench can stop it on purpose yet.
    - ~~**Arming refused when tilted** more than 25°, with the live view saying "tilted".~~
      [Checked](#with-the-receiver), as were the other arming checks.
    - ~~**Failsafe with the throttle down:** propellers off, armed with the throttle up, switch
      the radio off. The motors should drop to the idle, and stop 1 s after that.~~
      [Checked](#with-the-receiver): disarmed 1.0 s after the link dropped.
- ~~**The fault record after a power cut.**~~ The H7's RAM has error correction, and start-up
  reads the record, and the other marks kept in `.noinit`, before anything has written to them.
  Checked 16 December 2026: the board was unplugged and plugged in again without the button, and
  `scripts/run-selftest-dfu.sh` with no argument read back the report of the run that power-up
  made: whole, six passes, and no fault found. So reading RAM that nothing has written since
  power-up gives "no fault", not a crash at start-up. To repeat it, do the same.

## Keeping a way back

Our firmware goes on over USB or through the SWD pads, and overwrites what's there. Nothing we
flash can stop the board being flashed again. The loader that the BOOT button starts is in the chip's ROM, and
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

- **Betaflight's and ArduPilot's configurators don't see the board** while our firmware is on
  it. It shows up over USB as something of ours: a serial port named `TBS-LUCID-H7`, for a few
  seconds while the self-test runs and for good under the flight firmware. (After the
  self-test has run it shows up as the chip's loader, `STM32 BOOTLOADER`: that is the self-test
  handing its report over.) To flash theirs, get the board into its loader first: hold BOOT
  while plugging in, or `scripts/bench/settings_link.py PORT loader`.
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
