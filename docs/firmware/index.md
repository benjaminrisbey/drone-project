# How the firmware works

The firmware is the program on the microcontroller. A thousand times a second it reads the IMU,
runs the [flight controller](../flight-controller/index.md) and sends its four motor commands to
the ESC. In between it listens to the radio receiver and answers
[the settings page](3-settings-link.md).

It runs on [ST's Nucleo-F411RE on the breadboard](4-the-nucleo.md), and on the bench on the
drone's own [Lucid H7 flight controller](5-lucid-h7.md), where it hasn't flown yet.

The code is in
[`firmware/`](https://github.com/benjaminrisbey/drone-project/tree/main/firmware) and
[`protocols/`](https://github.com/benjaminrisbey/drone-project/tree/main/protocols).

## The loop

```mermaid
flowchart LR
    imu["IMU"] -->|"SPI, 1000 samples a second"| step["One step:<br>FlightController"]
    receiver["Receiver"] -->|CRSF| step
    step -->|DShot| esc["ESC"]
    page["Settings page"] <-->|MSP| step
```

After start-up, `main()` goes round one loop for ever:

1. **The receiver.** Take the bytes that have arrived, find the
   [CRSF](../protocols/1-crsf.md) frames in them and keep the newest channels. No good frame for
   250 ms means the radio link is lost.
2. **The battery.** Keep its voltage up to date: the live data reports it.
3. **The settings page.** Take its bytes. When they complete a request, answer it.
4. **A step, if the IMU has a new sample.** Read the sample, turn the channels into sticks, run
   `FlightController::update`, and send the motor commands as one
   [DShot](../protocols/2-dshot.md) frame.

The IMU sets the pace. It raises its data-ready pin for every sample, and that interrupt notes
the time and sets a flag for the loop.

Interrupt handlers only move bytes and set flags. Each serial port's handler puts received bytes
in a queue and sends queued bytes, so the loop never waits for a serial port. Everything else
happens in the loop, so nothing in the flight controller has to be safe against interruption.

## Start-up

1. **Reset.** ST's start-up code sets the stack pointer, turns the floating-point unit on, copies
   the starting values of global variables from flash into RAM, and runs the constructors of
   global objects.
2. **Clocks.** The chip starts on a slow internal clock. The board's `init()` switches it to its
   full speed, then `hal::time_init()` starts the microsecond counter and the millisecond tick.
3. **Motors.** The outputs start, sending "stop", so the ESC sees a valid signal early.
4. **What the last run left.** If it ended in a [crash](#when-the-program-crashes), the fault
   handler's record is taken from RAM, for the settings page to ask about.
5. **Settings.** The saved settings are read from flash. If there are none, or they were saved by
   a firmware with a different list of settings, the defaults are used.
6. **Serial ports,** then **the battery,** then **the IMU:** its identity is checked and it is set
   up for 1000 samples a second.

## Where things are

| Path | What's in it |
|---|---|
| `protocols/` | [The formats on the wires](../protocols/index.md), as plain C++: CRSF, MSP, DShot and their checksums, and what a USB serial port answers the computer |
| `firmware/core/` | The firmware's logic that needs no hardware: the list of settings, the settings link, the settings as kept in flash, channels into sticks, IMU counts into units, the battery's readings into volts, the motor test's rules, the frames that set which way a motor turns, the record a crash leaves |
| `firmware/app/main.cpp` | The program: start-up and the loop |
| `firmware/hal/` | What the program needs from any chip: pins, time, serial ports (a UART, or USB), SPI, pin interrupts, the settings' flash, motor outputs, the ADC and the battery, the fault handler's record. Headers, and `spi_device.cpp`, which works the same on any chip |
| `firmware/chip/<family>/` | Those headers' code for one family of chips, written to the chip's registers, and its fault handler |
| `firmware/devices/` | Drivers for chips on the board: the two IMUs, the receiver |
| `firmware/bsp/<board>/` | One board: its pins (`board.hpp`), clock set-up, motor outputs, battery, linker script and self-test |

`protocols/` and `firmware/core/` also build for the PC, where their unit tests run them (in
`protocols/tests/` and `firmware/tests/`). The rest only builds for the microcontroller, and each
board's [self-test](4-the-nucleo.md#the-self-test) checks it on the chip.

ST's register definitions and start-up code (CMSIS) are downloaded at build time.

## What has run on real hardware

All of it builds and passes its unit tests, but only some has met the real part. As of
17 December 2026:

| Part | On the Nucleo |
|---|---|
| Clock, time, serial ports, settings in flash, fault handler | Proven: the [self-test](4-the-nucleo.md#the-self-test) passes, and saved settings survive a restart |
| Settings link | Proven: the settings page over the ST-Link's USB, every message |
| Motor test | Proven over the settings link, with nothing on the motor pins: held at 15 %, ends half a second after the last request, and SAVE ends it |
| A motor's direction | Proven as far as the pins, with no ESC: both boards' self-tests read the command's frame back from them, and over the Nucleo's settings link a change lasts 2.1 s with no step missed. On the Lucid the ESC took it for two motors, and kept it over a power cut |
| Receiver | Proven with the real RP3 ([how far](../protocols/index.md#how-far-its-been-checked)), and in the drone on the Lucid's USART6: [every control over its whole travel](5-lucid-h7.md#step-4-the-receiver) |
| DShot | Proven on the pins by the self-test. **Never with a real ESC or motor** |
| IMU (ICM-42688) | **Never run** on the Nucleo: the module hasn't arrived, and `kImuAxes` is a guess until it has. The driver is proven on the Lucid, which has two of the chip |
| Lucid H7 | Proven: its first program runs on the board, at 400 MHz from the crystal, and keeps time with a stopwatch; and its [self-test](5-lucid-h7.md#step-2-the-self-test-over-usb) passes there: the clock, a serial port inside the chip, the fault handler, both of its IMUs, which answer and read 1 g the right way round, the first one's data-ready pin, DShot and PWM on its four motor pins, never with the ESC powered, saving settings to its flash, where a record came through a power cut, its USB socket as a serial port, and the converter that measures its battery, against the chip's own reference voltage. The flight firmware runs there on the bench, disarmed, the settings page reads, writes and saves its settings over that socket, and it reports its battery's voltage, which a multimeter agrees with to 0.05 V on a 6S pack. A powered ESC arms on its "stop" frames, and the settings page's motor test has turned each motor, propellers off: every output drives the motor it should. All four turned clockwise, so motors 2 and 3 were reversed in the ESC from the settings page, which the ESC kept over a power cut: all four now turn the way the firmware expects. Its gyro agrees with its accelerometer when the drone is tilted by hand ([step 8](5-lucid-h7.md#step-8-the-bench-checks)). **It has never armed there:** [the plan](5-lucid-h7.md) |

When something new first works on the bench, change this table.

## What the LED says

| LED | Meaning |
|---|---|
| Slow blink, once a second | Disarmed |
| On | Armed |
| Fast flicker | Failsafe: the radio link is lost |
| Two short blinks a second | No IMU answered at start-up |

## Worth knowing

- **No IMU, no motors.** If the IMU doesn't answer at start-up, the millisecond tick paces the
  steps instead, 1000 a second, and every step counts as a sensor fault, so the motors stay
  stopped. The settings link and the receiver still work, so the settings page can show what is
  wrong.
- **Interrupts, most urgent first:** the IMU's data-ready pin (priority 1), the receiver's
  serial port (3), the settings link's (5, on the Nucleo's serial port) and the millisecond tick
  (6). The Lucid's settings link is USB, at 7, after the tick. The receiver's port is the fast
  one: its queue overflows if the bytes wait too long.
- **Saving stops the loop for a second or two,** and DShot frames with it. On the Nucleo the
  interrupts pause too: its chip can't fetch code from flash while it erases a sector. The
  Lucid's chip erases the other bank of its flash and goes on serving interrupts. The timers don't
  stop: a motor timer on PWM goes on sending its last pulses, so saving sends "stop" first, and
  settings can only be saved while disarmed.
- **Saved settings belong to one list of settings.** The record in flash is a marker (`DRST`),
  a hash of every setting's name in order, the count, the values and a CRC-32
  (`settings_store.hpp`). Add, remove, rename or reorder a setting and the next firmware ignores
  what was saved and starts on the defaults: say so in the release notes.
- **A tool on the link keeps the quad disarmed.** After each request from the settings page the
  firmware won't arm for 2 s, and then only once the ARM switch has been off. The end of the
  wait can't arm the quad by itself.
- **A step's time is measured.** Each step is given the time since the last sample, kept between
  0.5 and 4 ms in case a sample goes missing.
- **Time comes from one counter.** A hardware timer counts microseconds, and the millisecond
  count follows it, so the second lost to a save isn't lost from the clock.
- **The motor test spins motors while disarmed.** The settings page's
  [motor test](3-settings-link.md#the-motor-test) sends values straight to the motors, at most
  15 % and for half a second a request. It needs neither the IMU nor the radio, so it works on a
  bare board. Disarmed, the gyro goes on being calibrated, and motors turning steadily can
  pass for stillness: the bias may follow whatever they do to the frame, and is put right in
  the second after they stop.

## When the program crashes

A crash is a *fault*: the CPU meets something it can't do (an instruction it doesn't have, an
address with nothing there, a jump through a broken function pointer) and runs the fault
handler, in `firmware/chip/<family>/fault.cpp`. ST's own handler only loops for ever, and that
is dangerous: the CPU stops, but the motor timer runs on by itself, so with PWM the motors keep
their last speed. Ours

1. **stops the motors** first: every motor pin becomes a plain output held low
   (`hal::Motors::stop_now()`);
2. **writes down what the chip says went wrong:** the address of the instruction that faulted,
   what was running, and the fault status registers. It keeps them in RAM that start-up doesn't
   clear;
3. **restarts the chip,** which comes back disarmed with the motors stopped.

The next run picks the record up at start-up, and the settings page asks for it
([FAULT](3-settings-link.md#faults)) and says what happened and where. Start-up clears it as it
reads it, so it lasts until the next reset; in the debugger it is `g_fault_record`. A power cut
loses it, because RAM keeps nothing without power: the record carries a marker and a check sum,
so what's left in RAM after power-up isn't taken for a fault. The self-test makes a fault on
purpose and checks the record. On the Lucid's chip the record has to be written a whole word at
a time to be there after the restart: [its page](5-lucid-h7.md#what-the-first-runs-found) says
why.

Only the hard fault handler is ours. The other fault handlers aren't switched on, so every
fault ends up there, but an interrupt with no handler of its own, or an NMI, still goes to ST's
`Default_Handler`, which loops for ever with the timers running. Nothing in our code turns one
on.

To find the line, give the address to `addr2line` with the build that was on the board:

```bash
arm-none-eabi-addr2line -e build/firmware-nucleo-debug/firmware/drone_firmware.elf 0x08001234
```

To stop in the debugger instead of restarting, `break HardFault_Handler` before `continue`.

In the air, a crash means a fall either way: the restart can't arm the quad again. What the
handler buys is on the bench: the motors stop, and you find out where it went wrong.

## Rules

- **No vendor HAL.** The code writes the chip's registers through ST's CMSIS header.
- **No heap and no `printf`.** The build leaves the C library's system calls out on purpose, so
  code that needs them fails to link instead of quietly adding a heap. A link error naming
  `_sbrk`, `_write` or `_fstat` means something pulled one in.
- **No virtual destructors.** One would bring `operator delete`, and the heap with it. An
  interface that drivers implement has a protected destructor instead.
- **Hardware code stays thin.** Anything that can be tested without the chip goes in `protocols/`
  or `firmware/core/`, with a unit test.
- Everything that runs on the microcontroller keeps to the rules in
  [CONTRIBUTING](https://github.com/benjaminrisbey/drone-project/blob/main/CONTRIBUTING.md#code-style).
