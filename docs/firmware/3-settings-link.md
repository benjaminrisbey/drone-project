# The settings link

How the settings page and the firmware talk over USB, agreed on 8 December 2026.
[The settings page](../configurator/index.md) speaks it on one end and the firmware on the
other, in `firmware/core/`:

| Header | What it holds |
|---|---|
| `settings_link.hpp` | `SettingsLink`, which answers the messages |
| `settings.hpp` | The list of settings: names, units, limits |
| `live_data.hpp` | LIVE's reply, field by field |
| `motor_test.hpp` | The motor test's rules: the 15 % cap and the half-second hold |
| `fault_report.hpp` | The fault handler's record, and FAULT's reply |
| `start_up.hpp` | Which parts of the board didn't start, and STARTUP's reply |

They use MSP, the packet format Betaflight uses with its app, with messages of our own. MSP
brings a checksum the firmware needs anyway (the radio's CRSF protocol uses the same one), and
text for the goggles' screen would be MSP too.

## Packets

Every message is one packet of MSP version 2:

| Part | Bytes | Value |
|---|---|---|
| Start | 2 | `$X` |
| Direction | 1 | `<` a request, `>` its reply, `!` a refusal |
| Flag | 1 | 0 |
| Message | 2 | Its number |
| Size | 2 | How many bytes of data follow, at most 128 |
| Data | size | The message's fields |
| Checksum | 1 | CRC-8/DVB-S2 (polynomial `0xD5`, starting at 0) over the flag, message, size and data |

- Numbers are little-endian, and `f32` is a 32-bit float.
- Text is a length byte, then that many ASCII characters.
- Asking who's there is `24 58 3C 00 00 50 00 00 7D`.
- A packet with a wrong checksum, or a size over 128, is dropped.
- How the code writes and reads them: [MSP, with the settings page](../protocols/3-msp.md).

## Rules

- **The page asks and the firmware answers**, one request at a time. The answer carries the
  same message number: a reply, or a refusal with no data when the firmware doesn't know the
  message, can't use the value (a setting that doesn't exist, a value that isn't a number,
  MOTORS without four values, DIRECTION for a fifth motor), or won't do it now. A packet that
  is a reply or a refusal gets no answer at all.
- **No answer in 250 ms** and the page asks once more, then counts the link as broken.
  Measuring the accelerometer may take 3 s. Saving may take 15 s: the firmware answers when
  the save has ended, whichever way, and its flash driver gives one up after about 11 s at the
  very most. A page that asked again sooner, while the save still ran, would be refused for
  that, and the save stored all the same.
- **Every request is safe to send twice.** A message sets a value; it never adds to one.
- **HELLO first.** The page stops if that's refused or the version isn't one it knows.
- **Changes are in memory until saved.** A changed setting takes effect at once, and is kept
  over a restart only after SAVE.
- **Nothing changes unless disarmed.** SET, SAVE, RESET, MOTORS, DIRECTION, CALIBRATE and
  LOADER are refused while armed or in failsafe.
- **Nothing changes during a save.** SAVE's reply comes when the settings are stored, a second
  or two later. Until then those seven are refused, and the firmware won't arm. Everything
  that only reads (HELLO, LIVE, SETTING and the rest) is answered as usual.
- **A save that failed leaves nothing stored,** since storing starts by erasing. LIVE then says
  the settings are unsaved until a save works, even if they are the ones saved before.
- **Nor while the accelerometer is measured.** CALIBRATE's reply comes when the measurement
  has ended, a second later, and the same holds until then.
- **No arming while a tool is talking.** The firmware won't arm for 2 s after it answers any
  request, whatever the page does, and after that only once the ARM switch has been off. SAVE's
  and CALIBRATE's answers come late, and the 2 s start from them.
- **The motor test stops by itself.** Each MOTORS request holds for 0.5 s, so the page repeats
  it while a motor should turn, and a page that stops asking stops the motors.

## Messages

Our numbers start at `0x5000`, which neither Betaflight nor INAV uses, so their tools can't
mistake our firmware for theirs.

| Number | Name | Request | Reply |
|---|---|---|---|
| `0x5000` | HELLO | nothing | `u8` version of this list (4), `u16` how many settings, the firmware's version as text, the board's name as text |
| `0x5001` | LIVE | nothing | One sample of [live data](#live-data) |
| `0x5002` | FAULT | nothing | `u8` 1 if the run before this start ended in a [fault](#faults), else 0; then seven `u32`: PC, LR, xPSR, CFSR, HFSR, MMFAR, BFAR, as the fault handler read them (all 0 after no fault) |
| `0x5003` | STARTUP | nothing | `u16` the parts of the board that didn't start, a bit each; `u8` what became of the saved settings; `u8` why the chip restarted. See [what didn't start](#what-didnt-start). From version 3 of the list |
| `0x5010` | SETTING | `u16` which setting, from 0 | `u16` which setting, `f32` value, `f32` lowest, `f32` highest, `f32` default, its name as text, its unit as text |
| `0x5011` | SET | `u16` which setting, `f32` value | `u16` which setting, `f32` the value kept: one outside the limits is moved to the nearest limit |
| `0x5012` | SAVE | nothing | nothing, once the settings are stored |
| `0x5013` | RESET | nothing | nothing: every setting is back at its default, in memory |
| `0x5020` | MOTORS | 4 × `u16` motors 1 to 4, in 0.1 % | 4 × `u16` the values used: one over 15.0 % is held at 15.0 %. See [the motor test](#the-motor-test) |
| `0x5021` | DIRECTION | `u8` which motor, from 0; `u8` 0 for the ESC's normal way, 1 for its reversed way | the same two bytes: the firmware has started telling the ESC. See [a motor's direction](#a-motors-direction) |
| `0x5022` | CALIBRATE | nothing | `u8` how the measurement ended, once it has: 0 measured, 1 the quad moved, 2 it wasn't level. See [the accelerometer's level](#the-accelerometers-level). From version 4 of the list |
| `0x5030` | LOADER | nothing | nothing; a tenth of a second later the firmware stops, and the chip restarts into its own loader. See [the loader](#the-loader) |
| `0x5040` | LOGS | `u16` the first wanted, from 0 | `u16` how many flight logs the card has, `u8` how many follow (at most 12), then each one's `u32` number and `u32` size. See [the flight logs](#the-flight-logs) |
| `0x5041` | LOG_READ | `u32` a log's number, `u32` where in it | `u32` where, then its bytes from there, at most 120: none at its end |

The firmware lists the settings it has, so the page keeps no list of its own: a new setting in
the firmware shows up on the page. The names follow `fc::Config`'s, such as `rates.roll.kp`
([Settings](../flight-controller/3-settings.md)), with `roll`, `pitch` and `yaw` for a vector's
`x`, `y` and `z` (`rates.max_rate_dps.roll`, `rates.center_dps.roll`, `rates.expo.roll`).
Every setting is a number.

The page treats a refused FAULT as "no fault". No firmware it talks to refuses it: one from
before FAULT has an older version of the list, and the page stops at HELLO.

A reply about a setting starts with the setting's number, so a reply that arrives late can't be
taken for the next setting's.

## Live data

LIVE's reply, field after field. Angles and rates have the signs on
[Frames, units and signs](../flight-controller/1-conventions.md).

| Field | Type | Unit |
|---|---|---|
| Time since start | `u32` | ms |
| State | `u8` | 0 disarmed, 1 armed, 2 failsafe |
| Why it won't arm | `u8` | 0 nothing, 1 no radio link, 2 gyro calibrating, 3 ARM switch off, 4 throttle up, 5 ARM switch not turned off first, 6 a tool is talking, 7 tilted, 8 sensor fault, 9 disarmed by runaway takeoff prevention (7 to 9 from version 2 of the list), 10 [how it started](#what-didnt-start) stops it: a part it can't fly without didn't start, or its saved settings were lost (from version 3) |
| Flags | `u8` | bit 0 radio link up, 1 angle mode, 2 sensor fault, 3 holds settings it hasn't saved, 4 writing a flight log (the flight log field below is then 3) |
| Roll, pitch, yaw | 3 × `i16` | 0.1° |
| Gyro roll, pitch, yaw | 3 × `i16` | 0.1 °/s |
| Rate target roll, pitch, yaw | 3 × `i16` | 0.1 °/s |
| Motors 1 to 4 | 4 × `u16` | 0.1 % |
| Battery | `u16` | mV |
| Slowest step | `u16` | µs |
| Missed steps | `u16` | steps |
| Flight log | `u8` | 0 no card, 1 getting ready, 2 ready, 3 writing, 4 finishing, 5 the card couldn't be read or has no room, 6 the card failed, 7 the log is full. From version 3 of the list, as the five fields below are |
| Log frames left out | `u16` | frames |
| Log writes sent again | `u16` | writes |
| Card restarts | `u16` | times the card was started again |
| Motor frames skipped | `u16` | frames |
| Motor output restarts | `u16` | times |
| Channel count | `u8` | how many follow |
| Channels | count × `u16` | µs, channel 1 first, as the radio sent them |

A field the board can't measure is 0: the battery's on a board with no way to measure it, and on
the Lucid if its converter didn't start. It is also 0 while the converter's readings have
stopped coming, for half a second or more: the firmware goes on asking, and the voltage comes
back when a reading does. The radio is sent 0 V for as long. Slowest step, missed steps and
the card's restarts and the two motor counts count from start-up, the log's two counts from the
start of a log, and all
stop at 65 535. The channel count
is 0 until the first channels frame arrives from the receiver.

The flight log field says where the log on the microSD card is:

| Value | Meaning |
|---|---|
| 0 | No card, or no FAT32 volume on it. While disarmed the firmware tries to start a card every two seconds, so one put in is found |
| 1 | The next log's place on the card is being found, a sector each time round the loop. Arming now flies without a log |
| 2 | Ready: arming starts a log |
| 3 | A log is being written |
| 4 | Disarmed, and what is left of the log is being written |
| 5 | The card couldn't be read, its top folder is full, or it has no room. No log on this card: until a restart, or another card is put in |
| 6 | The card failed while a log was being written: a write went wrong four times in a row. That log has ended, and holds what its folder entry says. The next is got ready once the quad is disarmed |
| 7 | The log being written is full: it has used up the room it was given on the card, and takes no more frames. It is ended on disarming as any log is, and the next is got ready |

"Log frames left out" counts the frames the log being written, or the last one, went without:
the card was too slow to make room for them, had failed, or the log was full. "Log writes sent again" counts the
writes the card didn't take, each of which was sent again
([the flight log](index.md#the-flight-log)): a card that makes this count is on its way out, or
loose in its slot. "Card restarts" counts the times the firmware has started the card again
since its own start-up, because the card had stopped answering or wasn't in: 0 unless a card
was put in, taken out, or lost its supply for a moment. The two motor counts are the
DShot output's ([DShot](../protocols/2-dshot.md)). A frame is skipped when it is asked for while
the one before is still going out, which the firmware's loop never does. The outputs are started
afresh when a frame is still going out long after it should have ended, because the DMA or its
timer has stopped: without that every later frame would be skipped. Both should stay 0, and a
restart count that isn't is worth reporting.

Checked on the Lucid on 19 December 2026, on USB alone, with a build made to go wrong twice.
Its converter was switched off from 8 s to 11 s after start-up: the battery read 0 from 8.5 s
and its voltage again at 11.2 s. And one frame's DMA stream was left with nothing asking it for
a word, 9 s after start-up: within a few steps the restart count was 1, no frame was skipped,
and no step was missed through either. The flight log read "ready" with the card in.

The flight log's states were seen on the Lucid on 20 December 2026, on USB alone, armed from the
radio with nothing on the motor outputs. Twelve logs written by the firmware as it is read back
and went through Betaflight's `blackbox_decode` with no frame missing. One had been given 42
clusters, all that an earlier firmware found on a card whose first 4 GiB was taken, and stopped
taking frames 38 s in. A build made to cut card writes off then wrote two more. The 5th write
was cut off once: it was sent again and the log went on. The 40th was cut off four times: the
state went to 6 with 4 writes sent again, that log kept its first 4.9 s whole, and after a
disarm the next log was readied and written whole. No step was missed. And a build that gave a
log half a MiB of room: the state went to 7 after 14.4 s of frames, the count of frames left
out rose from there, and on disarming the log ended as any other (524 112 bytes, read back
whole) and the next was readied.

The card's restarts were seen the same day, with the card pulled out of its slot by hand.
Disarmed: the state went to 0 within a second, no step was missed in the 14 s the card was out,
and 30 ms after it was back and started the state was 2, with 1 restart counted. Armed and
writing a log, twice: the state went to 6 a second after the card was pulled, with 3 writes
sent again and no step missed; after the disarm it went to 0; and with the card back in, to 2.
Each of the two logs cut off that way holds its frames up to the second before the pull, none
missing (6.9 s and 22.9 s of them), the logs already on the card read back byte for byte as
before, and the two logs armed for afterwards are whole. Finding the volume and the next
log's place again costs two or three missed steps, as any reading of the card does while
disarmed. The self-test's `SD card, started again` started the card a second time, a step at a
time, in 14 ms: 9 steps sent a command, and the longest took 583 µs.

The page stops with an error on a state, a "why it won't arm" or a flight log number it doesn't
know, so a new one needs both sides changed, and a new
[version of the list](../configurator/index.md#changing-it).

The time since start goes back only when the firmware has restarted. The page takes that as a
restart and closes the link, because the settings may be the saved ones again.

## What didn't start

At start-up the firmware starts each part of the board in turn, and keeps whether each one
worked (`fw/start_up.hpp`), what became of the saved settings, and why the chip restarted.
STARTUP's reply is that record. It is about this run's start, so it
can't change while connected, and it is answered armed or not.

The first field has a bit for each part, 1 if it didn't start:

| Bit | Part | What then doesn't work |
|---|---|---|
| 0 | The motor outputs | Nothing reaches the ESC. **It won't arm:** LIVE's "why it won't arm" is 10 until a restart |
| 1 | The settings port | This link. The page can't be told, so [the LED](index.md#what-the-led-says) says it |
| 2 | The receiver's port | No frames from the radio: no radio link |
| 3 | The battery's measurement | LIVE's battery is 0, and the radio is sent 0 V |
| 4 | The IMU's bus | No IMU readings: a sensor fault |
| 5 | The IMU | It didn't answer as the chip it should be: a sensor fault |
| 6 | The IMU's data-ready pin | No sample is ever announced: a sensor fault |
| 7 | The clock | The chip isn't running at the board's speed from its crystal, so nothing is timed as it was tested: at the chip's own 64 MHz a control step takes longer than the time between two. **It won't arm:** LIVE's "why it won't arm" is 10 until a restart. From version 5 of the list |

Only the motor outputs and the clock block arming by themselves. Each of the others already
stops the quad in its own way, shown in the last column. The microSD card isn't here: a quad
flies without one.

The second field says what became of the settings kept in flash:

| Value | Meaning |
|---|---|
| 0 | Loaded |
| 1 | Nothing has been saved yet: the flash is erased. The defaults are in use |
| 2 | A good record, saved by a firmware with a different list of settings, and none of it is for a setting this firmware has. The defaults are in use |
| 3 | Damaged, or the flash couldn't be read. The defaults are in use. **It won't arm** until a SAVE has worked in this run: LIVE's "why it won't arm" is 10 until then |
| 4 | Partly loaded: a good record from a firmware with a different list. The settings it has values for are loaded, and the rest of this firmware's are at their defaults |

Saved values go by each setting's name, so a firmware that adds a setting still loads the rest
([Worth knowing](index.md#worth-knowing)).

**Damaged settings stop it arming** because the pilot didn't choose the defaults: the tune, the
rates and the accelerometer's level are gone, and it would fly without them. The usual cause is
the power going during a save, which erases the settings' part of the flash before writing it
again. Saving, with the defaults or with a backup loaded, is the pilot choosing, and lets it
arm. This field goes on saying 3 until the next start, since it is about how this run began.
Two things it can't catch: a cut that leaves the flash wholly erased reads as 1, nothing saved
yet, as a new board does; and a record for another list (2) is taken for a change of firmware,
which the pilot made.

The third field says why the chip restarted into this run, as the chip itself noted it:

| Value | Meaning |
|---|---|
| 0 | The chip named no cause. So it is after the chip's own loader started the firmware, as every flash over USB does: the loader clears the chip's note |
| 1 | Power came on |
| 2 | Its reset pin was pulled: a button, or a debugger |
| 3 | The firmware asked: after a [crash](#faults), or on its way to [the loader](#the-loader) |
| 4 | **The watchdog:** no control step ran for 250 ms, and the watchdog restarted the chip. A loop that has stopped going round leaves no other trace |
| 5 | A brown-out: the supply fell too low to run on, without going off |

When the chip notes more than one, the one that says the most is sent: the watchdog before the
firmware's asking, before power coming on, before a brown-out, before the pin.

Checked on the Lucid on 19 December 2026. A build made to stop its loop once, five seconds
after starting, was restarted by the watchdog a quarter of a second later and came back with 4
here and no fault for FAULT to tell of. A record written with two settings missing loaded as 4
in the second field, with those two at their defaults and the other 33 as saved. The record
from before records went by name loaded whole.

The page shows a notice for any part that didn't start, for saved settings that are 2, 3 or 4,
and for a restart by the watchdog or a brown-out. It stops with an error on a bit or a value it
doesn't know, which is why the clock's bit made the list version 5.

## Faults

When the program crashes, its fault handler stops the motors, writes down what the chip says
went wrong, and restarts the program ([When the program crashes](index.md#when-the-program-crashes)).
FAULT's reply is what it wrote down, as the chip's registers held it:

| Register | What it holds |
|---|---|
| PC | The address of the instruction that faulted. `arm-none-eabi-addr2line -e drone_firmware.elf 0x08001234` names its line |
| LR | Where the function that faulted would have returned to: an address in its caller |
| xPSR | What was running, in its lowest 9 bits: 0 the main loop, 15 the millisecond tick, 16 + n the chip's interrupt n |
| CFSR | What went wrong: a bit for each kind of fault, below |
| HFSR | Bit 30, FORCED: a fault of another kind was passed on to the hard fault handler. All of ours are, because the other fault handlers aren't switched on |
| MMFAR, BFAR | The address it tried to reach, if CFSR's bit 7 (for MMFAR) or bit 15 (for BFAR) is set. Otherwise they hold nothing useful. On a Cortex-M4 they are one register |

CFSR's bits, from Arm's *Cortex-M4 Devices Generic User Guide* (section 4.3.10):

| Bit | Name | What happened |
|---|---|---|
| 0 | IACCVIOL | An instruction was fetched from an address that can't hold code |
| 1 | DACCVIOL | A read or write that the memory protection forbids |
| 3 | MUNSTKERR | Restoring the registers at the end of an exception broke the memory protection |
| 4 | MSTKERR | Saving the registers for an exception broke the memory protection: the stack has probably overflowed |
| 5 | MLSPERR | Saving the floating-point registers for an exception broke the memory protection (that save is put off until the handler's first floating-point instruction) |
| 8 | IBUSERR | An instruction was fetched from an address with nothing there |
| 9 | PRECISERR | A read or write of an address with nothing there. PC is the instruction, BFAR the address |
| 10 | IMPRECISERR | A write to an address with nothing there, noticed late: PC is a little past the instruction |
| 11 | UNSTKERR | Restoring the registers at the end of an exception failed |
| 12 | STKERR | Saving the registers for an exception failed: the stack has probably overflowed |
| 13 | LSPERR | Saving the floating-point registers for an exception failed (that save is put off until the handler's first floating-point instruction) |
| 16 | UNDEFINSTR | An instruction the chip doesn't have |
| 17 | INVSTATE | A jump to an address without its lowest bit set: usually a broken function pointer |
| 18 | INVPC | A return from an exception went wrong |
| 19 | NOCP | A floating-point instruction with the floating-point unit off |
| 24 | UNALIGNED | A read or write at an address that isn't a multiple of its size, by an instruction that can't (such as LDRD) |
| 25 | DIVBYZERO | A division by zero, if the chip is set to trap them. Ours isn't: it gives 0 |

## The motor test

MOTORS spins the motors a little with the quad disarmed, to check each motor's place and
direction with the propellers off. The settings page's motor test sends
it.

- **Each request holds its values for 0.5 s.** The page sends it again every 0.1 s while a
  motor should turn, so a page that is closed, crashes or loses its cable stops the motors
  within half a second.
- **A value over 15.0 % is held at 15.0 %:** enough to see which way a motor turns, and well
  under what lifts the quad if a propeller was left on.
- **Disarmed only.** It's refused while armed or in failsafe, and ends if the quad arms. (It
  can't arm meanwhile anyway: a tool is talking.)
- **SAVE ends it** before it erases the flash: a save has always ended the test, and the page
  counts on it. (The program doesn't stop for the erase: a save is done a step at a time.)
  So does [DIRECTION](#a-motors-direction).
- **LIVE's motors are what the motors are sent,** test or not.

## A motor's direction

Which way a motor turns is a setting its ESC keeps, not the flight controller. DIRECTION has
the firmware tell one motor's ESC, with the DShot
[commands](../protocols/2-dshot.md#commands) "turn the normal way" or "turn the reversed way",
then "store your settings". The settings page's motor test sends it, with the propellers off.

The reply comes at once, and the telling takes 2.1 s, a frame a millisecond. That goes by the
clock, not by a count of control steps: every eighth of the IMU's 8000 steps a second sends a
frame, and every one of the 1000 the firmware makes when it has no IMU:

| For | Every motor is sent | But that motor |
|---|---|---|
| 2 s | Stop | |
| 10 frames | Stop | The direction |
| 10 frames | Stop | Store your settings |
| 0.1 s | Stop | |

- **The 2 s is for the motor to come to rest.** An ESC takes a command only with its motor
  stopped, and one the motor test was turning a moment ago is still coasting. 2 s is a guess at
  the longest that lasts.
- **The ESC answers nothing,** so neither the firmware nor the page knows which way a motor is
  set, or whether a change took. Spin the motor to see. (AM32's public source has the ESC play
  a tone once it has stored its settings. Whether ours does hasn't been noted.)
- **It ends the motor test,** and until it's done MOTORS is answered with every value 0.
- **Nothing cuts it short but arming.** SAVE and LOADER are refused until it's done: both stop
  the program, and half a change could leave the ESC turning the new way without having stored
  it. (It can't arm meanwhile anyway: a tool is talking.)
- **One at a time.** A DIRECTION for another motor or the other way is refused until it's done.
  The same one again gets the same reply and changes nothing, so it's still safe to send twice.
- **DShot only.** A board whose outputs are PWM refuses it: PWM has no commands.

## The accelerometer's level

An accelerometer chip reads a few hundredths of a g when it should read none, and a flight
controller is never mounted quite level in its frame. Both make a quad that is standing level
read as tilted, and angle mode then holds that tilt. CALIBRATE has the firmware measure it:
with the quad standing level and still, it averages the accelerometer for a second and takes
1 g straight up away. What is left goes into the three settings `accel.offset_g.x`, `.y` and
`.z`, and comes off every reading from then on
([the flight controller](../flight-controller/3-settings.md#sensing)). This is Betaflight's
accelerometer calibration.

- **The reply comes when the measurement has ended,** a second after the request, with how:

    | Byte | It ended | What changed |
    |---|---|---|
    | 0 | Measured | The three offsets are in use, and `angle.trim_roll_deg` and `angle.trim_pitch_deg` are 0 |
    | 1 | The quad moved: the gyro read more than 5 °/s, or the accelerometer jumped 0.1 g from its average | Nothing |
    | 2 | It wasn't level: an offset came out past 0.2 g, which is 11.5° of tilt | Nothing |

- **The trims go to 0** because they made up for the same thing: they were set to what the
  estimate read with the quad level, and it now reads 0. Betaflight's calibration clears its
  trims too.
- **Betaflight averages whatever comes.** Ours refuses a measurement it can tell is wrong, so
  that a quad picked up in that second doesn't fly on what it read then.
- **In memory until SAVE,** as every change is. A restart without saving brings back the
  offsets and trims from before.
- **Refused, with nothing started,** while armed or in failsafe, with no IMU, before the gyro
  has its bias after power-up (it is what "still" is told by), and during a save or a
  [direction change](#a-motors-direction).
- **It ends the motor test:** a turning motor shakes the accelerometer.
- **It can't arm meanwhile,** and if it somehow did, the measurement is dropped and the
  request refused: nothing changes while armed.
- **One position can't tell the chip's error from the mounting's,** so the offsets hold both.
  For a tilt of a few degrees, taking an offset off is as good as turning the reading.
- `scripts/bench/settings_link.py PORT calibrate` asks it by hand.

## The loader

The Lucid's chip has a loader in its ROM that takes a new program over USB. The BOOT button
starts it, held while the cable goes in. LOADER starts it with no button: the firmware answers,
stops, and restarts the chip into the loader. `scripts/flash-dfu.sh` and
`scripts/run-selftest-dfu.sh` ask it of a board that is running the firmware, and
`scripts/bench/settings_link.py PORT loader` asks it by hand. The settings page never does.

- **Disarmed only,** as every change is.
- **The reply comes first.** The firmware queues it, ends the motor test if one is running,
  sends the motors "stop", and waits a tenth of a second for the computer to collect the reply.
  Then it restarts.
- **The board leaves the link.** Its serial port goes, and the loader takes its place on the
  same cable as another USB device (`0483:df11`), about 0.7 s after the request. The loader
  drives no motor pin, and an ESC that hears nothing keeps its motors stopped.
- **What isn't saved is lost,** as at any restart.
- **Only on a board with such a loader on the settings link's cable.** A board says so in its
  `board.hpp` (`kHasLoader`). A board without one refuses LOADER.
- **A firmware from before LOADER refuses it too,** as it does any message it doesn't know
  (DIRECTION as well). So LOADER didn't change the list's version. (That changes for what an
  older page would stop on: a new reason not to arm, or a new part that didn't start.)
- **Getting back** is starting a program from the loader: send one (`scripts/flash-dfu.sh`), or
  unplug the board and plug it in again.

## The flight logs

LOGS and LOG_READ copy [the flight logs](index.md#the-flight-log) off the microSD card. Both are
refused with no card, while armed, and while a log is still being written, and when answering
would take more reading than the loop allows in one pass (75 ms: a folder of many hundreds of
files, or a card that has gone slow). LOGS lists them in the card's order, a dozen a reply; LOG_READ reads one from where it is asked to, 120 bytes a reply,
and an empty reply says the log has ended. The firmware remembers where in the card it read last,
so reading straight through costs the card one read for each 512 bytes: about 260 kB/s. A read
from more than 4096 clusters past the last one (128 MiB on a card with 32 KiB clusters) is
refused part of the way there: asking again goes on from where that stopped.

The settings page doesn't ask for them yet: `scripts/bench/settings_link.py` does
(`logs`, `log N FILE`).

## Where it runs

On the Lucid H7, its own USB socket, which goes straight to the chip. The firmware is a USB
serial port itself there ([how](5-lucid-h7.md#step-9-usb)), and the speed a program sets on it
means nothing.

## Testing both sides

The page's tests and the firmware's tests check the same example packets, in
`firmware/tests/settings_link/packets.txt`. A mistake both sides share would pass any test
where one side only talks to itself, and fixed packets catch it.

`scripts/check-settings-link.sh` goes further, with no board: it builds the firmware's link into
a small program for the PC and runs the settings page's own code against it. CI runs it
whenever either side changes, so a change that only one side got doesn't get merged.
