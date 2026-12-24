# How the firmware works

The firmware is the program on the microcontroller. Eight thousand times a second (once for
each sample the IMU gives) it reads the IMU,
runs the [flight controller](../flight-controller/index.md) and sends its four motor commands to
the ESC. In between it listens to the radio receiver and answers
[the settings page](3-settings-link.md).

It runs on the drone's own [Lucid H7 flight controller](5-lucid-h7.md), on the bench: it hasn't
flown yet.

The code is in
[`firmware/`](https://github.com/benjaminrisbey/drone-project/tree/main/firmware) and
[`protocols/`](https://github.com/benjaminrisbey/drone-project/tree/main/protocols).

## The loop

```mermaid
flowchart LR
    imu["IMU"] -->|"SPI, 8000 samples a second"| step["One step:<br>FlightController"]
    receiver["Receiver"] -->|CRSF| step
    step -->|DShot| esc["ESC"]
    page["Settings page"] <-->|MSP| step
```

After start-up, `main()` goes round one loop for ever:

1. **The receiver.** Take the bytes that have arrived, find the
   [CRSF](../protocols/1-crsf.md) frames in them and keep the newest channels. No good frame for
   250 ms means the radio link is lost.
2. **The battery.** Keep its voltage up to date: the live data reports it. A reading that
   doesn't come is given up and the next asked for; with none for half a second the voltage
   is 0 until one comes. Just after a frame of
   channels, at most ten times a second, send it back through the receiver for the radio
   ([telemetry](../protocols/1-crsf.md#telemetry)).
3. **The flight log.** Move its writing to the microSD card on, without waiting for the card
   ([the flight log](#the-flight-log)).
4. **The settings page.** Take its bytes. When they complete a request, answer it.
5. **A step, if the IMU has a new sample.** Read the sample, turn the channels into sticks
   (with the count of channel frames so far, by which the controller
   [smooths them](../flight-controller/3-settings.md#the-sticks)), run
   `FlightController::update`, and send the motor commands as one
   [DShot](../protocols/2-dshot.md) frame. Armed, add the step to the flight log, in memory.

The IMU sets the pace. It raises its data-ready pin for every sample, and that interrupt notes
the time and sets a flag for the loop.

If the IMU stops raising it, the millisecond tick takes over: three ticks without a sample, and
the tick starts the steps itself, with no reading. So the steps never stop with the IMU. The
controller treats each as a sensor fault: it flies on the last good reading for 20 ms, then
stops the motors, and the ARM switch and failsafe keep working. The IMU takes over again with
its next sample.

A reading whose bytes are all `0xFF`, or all `0x00`, is a sensor fault too. That is what the
bus reads when the IMU's data line has come loose or its supply has gone, and decoded it would
be a gyro at rest on every axis, which the controller would otherwise fly on
(`fw::imu_bytes_plausible`, called by the IMU's driver).

Each step feeds the chip's **watchdog**. If no step runs for 250 ms, the watchdog restarts the
chip, which comes back disarmed with the motors stopped. Nothing else feeds it. A save is taken
a step at a time and never waits for the flash. The loop reads the microSD card for 75 ms a
pass at most, and refuses a read asked for after that, so a card that is slow, or holds
something that isn't a file system, can't stop the steps. A watchdog restart leaves no
fault record, but the chip notes what restarted it, and the settings page says so
([What didn't start](3-settings-link.md#what-didnt-start)).

Interrupt handlers only move bytes and set flags. Each serial port's handler puts received bytes
in a queue and sends queued bytes, so the loop never waits for a serial port. Everything else
happens in the loop, so nothing in the flight controller has to be safe against interruption.

## Start-up

1. **Reset.** ST's start-up code sets the stack pointer, turns the floating-point unit on, copies
   the starting values of global variables from flash into RAM, and runs the constructors of
   global objects.
2. **Clocks.** The chip starts on a slow internal clock. The board's `init()` switches it to its
   full speed, then `hal::time_init()` starts the microsecond counter and the millisecond tick.
3. **Motors.** The outputs start, sending "stop", so the ESC sees a valid signal early. Whether
   this part and each one below started is kept, for the settings page to ask about
   ([What didn't start](3-settings-link.md#what-didnt-start)). So is whether step 2 got the
   chip to the board's full speed, from its crystal: if not, the firmware runs on, to say so,
   but won't arm.
4. **What the last run left.** If it ended in a [crash](#when-the-program-crashes), the fault
   handler's record is taken from RAM, for the settings page to ask about. And the chip's own
   note of why it restarted is taken, which is all a watchdog restart leaves.
5. **Settings.** The saved settings are read from flash. If there are none, or they were saved by
   a firmware with none of this list's settings, or they are damaged, the defaults are used.
   If they were saved from a different list, the settings both have are loaded. Which of those
   it was is kept too. Damaged, it won't arm until settings have been saved again.
6. **Serial ports,** then **the battery,** then **the microSD card:** it is started, its FAT32
   volume found, and the first log readied, a fifth of a second in all (half a second at most:
   the loop finishes what is left). Then **the IMU:** its
   identity is checked and it is set up for 8000 samples a second.

## Where things are

| Path | What's in it |
|---|---|
| `protocols/` | [The formats on the wires](../protocols/index.md), as plain C++: CRSF, MSP, DShot and their checksums, and what a USB serial port answers the computer |
| `firmware/core/` | The firmware's logic that needs no hardware: the list of settings, the settings link, the settings as kept in flash, channels into sticks, IMU counts into units, the battery's readings into volts and its cells and percentage for the radio, the motor test's rules, the frames that set which way a motor turns, when the motors beep to be found, the flight log and the FAT32 it is written with, the record a crash leaves |
| `firmware/app/main.cpp` | The program: start-up and the loop |
| `firmware/hal/` | What the program needs from any chip: pins, time, serial ports (a UART, or USB), SPI, pin interrupts, the settings' flash, motor outputs, the ADC and the battery, the microSD card, the fault handler's record. Headers, and `spi_device.cpp`, which works the same on any chip |
| `firmware/chip/<family>/` | Those headers' code for one family of chips, written to the chip's registers, and its fault handler |
| `firmware/devices/` | Drivers for chips on the board: the two IMUs, the receiver |
| `firmware/bsp/<board>/` | One board: its pins (`board.hpp`), clock set-up, motor outputs, battery, linker script and self-test |

`protocols/` and `firmware/core/` also build for the PC, where their unit tests run them (in
`protocols/tests/` and `firmware/tests/`). The rest only builds for the microcontroller, and each
board's [self-test](5-lucid-h7.md#step-2-the-self-test-over-usb) checks it on the chip.

ST's register definitions and start-up code (CMSIS) are downloaded at build time.

## What has run on real hardware

All of it builds and passes its unit tests, but only some has met the real part. As of
17 December 2026:

| Part | On the Lucid H7 |
|---|---|
| Clock and time | Proven: its first program runs at 400 MHz from the crystal and keeps time with a stopwatch, and its [self-test](5-lucid-h7.md#step-2-the-self-test-over-usb) checks the clock |
| Serial ports | Proven inside the chip by the self-test, and USART6 with the receiver |
| Settings in flash | Proven: the self-test saves to the settings' sector, where a record came through a power cut, and the settings page saves over USB |
| Fault handler | Proven: the self-test makes a fault on purpose and reads the record after the restart |
| Settings link | Proven: the settings page reads, writes and saves its settings over the board's USB socket |
| Motor test | Proven, propellers off: the settings page's motor test has turned each motor, and every output drives the motor it should |
| A motor's direction | Proven: the self-test reads the command's frame back from the pins, and the ESC took it for motors 2 and 3 and kept it over a power cut. All four now turn the way the firmware expects |
| DShot | Proven on the pins by the self-test, and with the ESC powered: it arms on the "stop" frames, and turns the motors in the motor test |
| IMU (ICM-42688) | Proven: both answer and read 1 g the right way round, the first one's data-ready pin interrupts, and its gyro agrees with its accelerometer when the drone is tilted by hand ([step 8](5-lucid-h7.md#step-8-the-bench-checks)) |
| Battery | Proven: its voltage agrees with a multimeter to 0.05 V on a 6S pack |
| Receiver | Proven in the drone, on USART6: [every control over its whole travel](5-lucid-h7.md#step-4-the-receiver), and the link's loss and return ([with the receiver](5-lucid-h7.md#with-the-receiver)) |
| Battery telemetry | Proven: with a 6S pack at 24.96 V the Boxer showed RxBt 25.0 V and Bat% 86 ([with the receiver](5-lucid-h7.md#with-the-receiver)) |
| Arming and failsafe | Proven on the bench, propellers off: the motors at the idle until the throttle is raised ([armed with no propellers](5-lucid-h7.md#armed-with-no-propellers)), the arming checks, the motors' pushes, and failsafe ([with the receiver](5-lucid-h7.md#with-the-receiver)) |
| Runaway takeoff prevention | Proven on the bench: full stick, the quad turned by hand, and it disarmed ([the flight log, runaway and beacon](5-lucid-h7.md#the-flight-log-runaway-and-beacon)) |
| Lost-model finder | Proven: with the battery in and the radio off, the motors beeped, and stopped when it came back |
| microSD card | Proven: a 32 GB SanDisk card starts, reads at about 10 MB/s, and holds the logs |
| Flight log | Proven on the bench: two logs written, downloaded over USB at 260 kB/s, and every frame read by Betaflight's decoder |
| Flight | **It has never flown:** [the plan](5-lucid-h7.md) |

When something new first works on the bench, change this table.

## What the LED says

| LED | Meaning |
|---|---|
| Slow blink, once a second | Disarmed |
| On | Armed |
| Fast flicker | Failsafe: the radio link is lost |
| Two short blinks a second | No IMU readings: none answered at start-up, or it has stopped |
| Three short blinks a second | It won't arm because of how it started: the motor outputs or the clock didn't start, or the saved settings were found damaged and none have been saved since ([What didn't start](3-settings-link.md#what-didnt-start)). Or the settings port didn't start, so the page can't say what is wrong |

## The flight log

From arming to disarming, every control step goes into a file on the microSD card, in
Betaflight's log format ([Blackbox](../protocols/4-blackbox.md)), so Blackbox Explorer opens it:
the sticks and the rates they asked for, the gyro before and after its filter, the
accelerometer as it was read (before the estimate's filter, so the log shows how hard the motors
shake it), the PID terms, the motors and the battery, a thousand times a second: every eighth
control step. A file a
flight, named as Betaflight names its, `LOG00001.BFL` and up, in the card's top folder; at the
end, why it disarmed.

To get them off the card, disarmed, over the quad's USB:

```bash
python3 scripts/bench/settings_link.py /dev/ttyACM0 logs           # what is on the card
python3 scripts/bench/settings_link.py /dev/ttyACM0 log 3 LOG3.BFL # copies log 3, ~260 kB/s
```

Then open the file in [Blackbox Explorer](https://blackbox.betaflight.com). The settings page
shows "Flight log: writing" while one is being written.

How it is written, so that the steps never wait for the card (`fw/fat32.hpp`):

- **The card is FAT32,** as cards up to 32 GB come. A bigger one comes as exFAT, which this can't
  use: format it FAT32 first.
- **While disarmed, the next log is readied:** its name, an entry in the folder, a run of free
  clusters in a row for its data, and copies of the sectors it will change. That is a hundred
  or so sectors to read, each a wait of a millisecond or two for the card, so the loop reads
  one each time round and carries on between them: the receiver, the settings page and the ARM
  switch are answered as usual. A sample that comes during a read still waits for it, and
  counts as missed. A card whose folder or FAT doesn't make sense is given up on, not read for
  ever: no folder is longer than 4096 sectors.
- **The card's volume is found the same way,** a sector each time round, three at most
  (`fw::VolumeFinder`). A card that is slow to answer only makes this take longer. Read all at
  once, as it was, the three shared one pass's 75 ms of reading: a first read of 75 ms had
  the next refused, which was taken for a card with no volume, and there was no log until the
  next start-up. And when a pass's reading time is used up, readying waits for the next pass
  for the same reason.
- **A volume whose two FATs aren't kept alike is used only if the first is the one in use.**
  FAT32 lets a volume say that only one of them is kept up. Ours reads the first, so a volume
  that says the second is in use is treated as a card with no volume.
- **The room is looked for through the whole card, if need be.** From where the card says its
  first free cluster is, or after the last log, the first run of 256 free clusters or more is
  taken (8 MiB with 32 KiB clusters, three minutes and more), up to 8192 of them. Only a card
  with no such run anywhere gets its longest shorter one. Each cluster's entry in the FAT is
  looked at once at most, so the looking ends: 7600 or so sectors on a full 32 GB card. A card
  that **Betaflight** has logged to is why it has to go that far: Betaflight keeps the card's
  largest free block in a file of its own, `FREESPAC.E`. On the bench's 32 GB card, after
  Betaflight had run with it in, the first 4 GiB was taken from near the start, and the room
  for our logs was after that.
- **While armed, nothing waits.** Each step's frame goes into 128 KiB of memory, three seconds of
  log, and the loop sends it on to the card 32 KiB at a time, the card's own controller and DMA
  moving the bytes. A card can stop to tidy itself for a quarter of a second now and then; the
  memory covers that, and a frame that finds it full is left out and counted. The next is
  written whole, after an event that says logging resumed, so the log reads on however many
  were left out ([why it needs saying](../protocols/4-blackbox.md#numbers)).
- **A log that uses up its room is full.** It takes no more frames, each is counted as left
  out, and the settings page says "full" ([Live data](3-settings-link.md#live-data)). It is
  ended as any log is on disarming, and the next is readied.
- **Every second the file's records are brought up to date:** its chain of clusters in both
  FATs, then its size in the folder, always after the data. So a battery pulled in flight leaves
  a log a second or so short, never a broken file system.
- **Of the FAT's sectors, the highest is written first.** A record that takes the chain into
  the FAT's next sector writes two. The new clusters are marked taken, and chained to their
  end, before the sector that joins them to the file. A cut between the two then leaves a few
  clusters taken that no file uses, which any repair tool frees. The other way round, it left
  the file's chain leading into clusters the FAT still called free, where the next log would
  have gone: in a test log that crosses into a new FAT sector three times, a cut after any of
  6 of its writes did that.
- **Once its second has gone, a record goes before more data.** Data first, a card slow enough
  to have 16 sectors always waiting (they come in 0.22 s; SD allows a write 0.25 s) never got a
  record: its folder went on saying 0 bytes, and a pulled battery left no file. Such a card now
  keeps its file up to date and may leave frames out instead, which the page counts.
- **A write the card doesn't take is sent again.** The driver stops the write, asks the card
  its state until it is ready for data again, and says it failed; the writer then sends the same
  sectors again, which leaves the card as if the first had worked. After four failures in a row
  the log is given up: it keeps what its folder entry last said, and the frames after that are
  left out and counted. The settings page shows both counts
  ([Live data](3-settings-link.md#live-data)).
- **A log ends when the quad disarms,** and the next is readied once it is on the card, a moment
  later. A quad armed again within that moment flies without a log. After a log that was given
  up the next is readied all the same.
- **A card that stops answering is started again.** A card pulled out says nothing, and so
  does one whose supply dipped for a moment: it starts over by itself and forgets the address
  it was given. While disarmed, once a second, the card is asked its state. One that doesn't
  answer, twice, is lost, and the page says "no card". Its start-up is then begun again, at
  once and every two seconds for as long as it fails, a command each time round the loop, so
  the loop never waits the second a card may take to start. Once it has, its volume is found
  and the next log readied. A card put in after start-up is found the same way. The page
  counts the restarts (`fw/card_watch.hpp`). While armed none of this runs: a card that goes
  in flight ends that flight's log, and is started again after the disarm.

## The lost-model finder

The quad has no buzzer, so its motors beep instead, as Betaflight's DShot beacon does
(`fw/beacon.hpp`). Disarmed with the radio link lost, every motor's ESC beeps about twice a
second: after a crash, switch ARM off, then the radio, and follow the sound. Each beep is one
frame of DShot's [beacon command](../protocols/2-dshot.md#commands) to all four motors, in place
of that step's "stop", and the ESC needs the battery to play it.

It waits 5 s after power-up, and 1.2 s after the motors last ran, and keeps quiet while a tool
talks on the settings link, as Betaflight's does while its configurator is connected. So the
settings page silences it at the desk, but a quad on the bench with a battery in and the radio
off, and no settings page, beeps.

Betaflight has two triggers for it, both off by default: the link lost, and a "beeper" switch on
the radio. Ours has the first, always on.

## Worth knowing

- **No IMU, no motors.** If the IMU doesn't answer at start-up, the millisecond tick paces the
  steps instead, 1000 a second, and every step counts as a sensor fault, so the motors stay
  stopped. The settings link and the receiver still work, so the settings page can show what is
  wrong.
- **Interrupts, most urgent first:** the IMU's data-ready pin (priority 1), the receiver's
  serial port (3), the millisecond tick (6) and the settings link's USB (7). The receiver's port
  is the fast one: its queue overflows if the bytes wait too long.
- **The settings link takes at most 64 bytes a pass of the loop,** so a computer that never
  stops sending can't hold up the steps. USB makes it wait for the rest.
- **A USB bus reset can hold the loop up for a few milliseconds.** The USB interrupt waits for
  the core to empty its queues and stop its endpoints, a millisecond at most each, as ST's
  driver waits (longer, in fact). It only happens with a computer on the cable, never in the
  air, and the steps go on afterwards with `dt` held to 4 ms.
- **An SPI transfer that times out empties the bus's queues,** so a byte left over can't put
  every later IMU reading out by one.
- **The program is held to flash bank 1,** so that a save, which erases a sector of bank 2,
  never stalls code that is running. The linker script says so, and a program that outgrows the
  bank fails to link.
- **Saving takes a second or two, and the loop goes on through it.** The chip erases the
  other bank of its flash by itself, so the save is a row of small steps (`hal/system.hpp`,
  `settings_flash_begin` and `settings_flash_step`): start the erase, see whether it is over,
  write a flash word, read it all back. The loop takes one step each time round, a tenth of a
  millisecond at the most, and the control steps, the motors' frames and the settings link all
  carry on. SAVE's answer comes when the save has ended. Until then every change is refused, a
  second SAVE too, and the quad won't arm. Settings can only be saved while disarmed. Measured
  on the Lucid on 19 December 2026 with `scripts/bench/save_check.py`: a save answered after
  1.0 s, 49 LIVE requests answered in between (the slowest in 0.7 ms), and no step missed.
- **Saved settings go by name.** The record in flash is a marker (`DRS2`), a count, then for
  each setting a hash of its name and its value, and a CRC-32 (`settings_store.hpp`). A new
  firmware gives each saved value to the setting of that name, wherever it now is in the list.
  So a setting that is added starts at its default, one that is taken out is dropped, and the
  rest keep what was saved; the settings page says when only part was loaded. A setting that is
  renamed counts as taken out and added: say so in the release notes. The record before this
  one (`DRST`) went by place, and is still read if it was saved from the same list, or from this
  list before settings were added at its end: those keep their defaults.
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

The NMI handler and the other fault handlers (memory, bus, usage) run the same code. Those
three aren't switched on, so every fault comes to the hard fault handler anyway. They and the
NMI are there in case something does switch them on later. An NMI's record has CFSR and HFSR
as they were, usually 0. An interrupt with no handler of its own still goes to ST's
`Default_Handler`, which loops for ever with the timers running. It can't be replaced, because
ST's start-up code doesn't make it weak. Nothing in our code turns on an interrupt that has no
handler. Either way the watchdog restarts the chip within 250 ms.

**A stack that runs out faults too,** rather than writing over the variables. On the Lucid the
stack is at the bottom of RAM, so it runs out into addresses where nothing is. The fault
handler then starts the stack again before it does anything else, and its record has a PC of 0
and CFSR's stacking-error bit. If the CPU can't even save its registers to take the fault, it
stops, and the watchdog restarts it.

To find the line, give the address to `addr2line` with the build that was on the board:

```bash
arm-none-eabi-addr2line -e build/firmware-lucid-debug/firmware/drone_firmware.elf 0x08001234
```

It has to be the `.elf` of that very build: for a release, the one attached to it. Every build
keeps its line numbers there, the release build too. They aren't in the `.bin` that is flashed,
which is the same with them or without.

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
