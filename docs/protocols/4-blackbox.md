# Blackbox, onto the card

Betaflight's flight log format, "blackbox": what Blackbox Explorer opens, and what Betaflight's
own decoder, `blackbox_decode`, reads. Ours writes it from arming to disarming, a frame every
control step, to the microSD card ([the flight log](../firmware/index.md#the-flight-log)). The
code is `blackbox.hpp`; which of the flight controller's numbers go where is the firmware's,
`fw/flight_log.hpp`.

## A log

A log is text header lines, then binary frames.

```text
H Product:Blackbox flight data recorder by Nicholas Sherlock
H Data version:2
H I interval:256
H P interval:1/8
H Field I name:loopIteration,time,axisP[0],axisP[1],axisP[2],axisI[0],...
...
H Firmware revision:drone-project 0.1.0 (as Betaflight 4.5.0) TBS-LUCID-H7
H rollPID:45,80,30
...
```

The first two lines are how a reader finds where a log starts. The `Field` lines name each frame's
fields, whether each is signed, and for each frame type how it is predicted and encoded, so a
reader needs nothing else to read the frames. The rest describe the quad: the revision string,
which Blackbox Explorer reads the units from (it finds "Betaflight 4.5.0" anywhere in it), the
motors' range, the accelerometer's 1 g, the loop time, and the settings in Betaflight's own
numbers.

Each frame is a letter, then its fields:

| Letter | Frame | Ours |
|---|---|---|
| `I` | A main frame on its own: every field, whole | Every 32nd main frame, and the first |
| `P` | A main frame as the change from the frames before it | The others |
| `S` | The slow fields: armed, the flight mode, failsafe and the link | At the start, and when they change |
| `E` | An event | "Logging resumed" (`14`) before the first frame after some were left out; the disarm (`15`), with why (`4` the switch, `1` failsafe, `6` runaway takeoff); then the end of the log (`255`) |

## Numbers

Each field is a variable-length number: 7 bits a byte, the lowest first, the top bit set on every
byte but the last. So 300 (`1 0010 1100`) is `AC 02`. A signed one is zig-zagged first, its sign
moved to the bottom bit: 0, −1, 1, −2 become 0, 1, 2, 3, so a small change either way stays one
byte.

Betaflight has cleverer encodings, which pack small changes several to a byte. We use only these
two, and in a P frame write each field as its change from the frame before, except two: the loop
count, which the reader adds to itself, so it isn't written at all (it adds the control steps
between two frames, which the header's `P interval:1/8` says is eight: our board runs 8000
steps a second and logs every eighth; `I interval:256` is the same 32 frames between I frames,
counted in steps); and the time, written
against a straight line through the last two frames' times, which a steady loop hits exactly. A
frame comes to about 38 bytes, as Betaflight's do, 37 kB a second at a thousand frames a second.

The reader keeps two frames of history: after an I frame both are that frame, after a P frame
the last two. The encoder keeps the same, and every 32-bit field wraps as the reader's does, the
time at 2³² µs included. A frame the firmware had to leave out (no room, the card being slow)
would leave the two out of step, so it is never encoded: the next one that fits is an I frame.

Before that I frame goes a "logging resumed" event, with the frame's loop count and time. A
reader takes a jump of 5000 steps or 10 seconds between two main frames for damage, and
`blackbox_decode` then reads no frame after it: at eight steps a frame that is 625 frames left
out, a little over half a second. The event tells it the jump was meant, as Betaflight's own
does when its logging is switched back on. Without it, a log whose card stalled for four
seconds had all of the flight after the stall on the card, and none of it read.

## The fields

The fields Betaflight logs by default, in its names and units:

| Fields | What | Units |
|---|---|---|
| `loopIteration`, `time` | Steps since arming; the step's time | µs |
| `axisP`, `axisI`, `axisD`, `axisF` | The rate loop's terms, roll, pitch, yaw | 1000 is the mixer's whole range. `axisF` is the feedforward term |
| `rcCommand` | The sticks | Roll, pitch, yaw −500 to 500; throttle 1000 to 2000 |
| `setpoint` | The rates asked for, then the throttle, both after the sticks' smoothing (`rcCommand` is before it) | °/s; 0 to 1000 |
| `vbatLatest` | The battery | 0.01 V |
| `gyroADC`, `gyroUnfilt` | The gyro after its filter, and before | °/s |
| `accSmooth` | The accelerometer, less its level offsets and before its filter | 2048 is 1 g |
| `motor` | What each motor was sent | DShot's 48 to 2047, 0 stopped |

The slow fields are Betaflight's too. `flightModeFlags` is, despite its name, which of
Betaflight's mode switches ("boxes") are on, a bit for each in the order of its list
(`boxId_e`, `fc/rc_modes.h`), and Blackbox Explorer names the bits by the list of the
Betaflight version the header gives. So ours sets 4.5's: bit 0 `ARM` while armed (in failsafe
too), bit 1 `ANGLE` in angle mode, and bit 6 `FAILSAFE` in failsafe. `failsafePhase` is 1 in
failsafe, and the two `rx` fields say whether the radio link is up.

They are on Betaflight's axes, so that a log of ours and one of Betaflight's read alike: its z
points up where ours points down, and its y left where ours points right. So pitch and yaw rates
and terms change sign, as do the accelerometer's y and z, and its yaw stick reads negative to the
right.

## Checking it

`protocols/tests/test_blackbox.cpp` checks the bytes by hand, and reads frames back as
`parser.c` does, random ones and wrapping ones. `scripts/check-flight-log.sh` goes further: a
simulated flight logged onto a FAT32 image, read back by a FAT reader of its own, and decoded by
Betaflight's `blackbox_decode`, which must read every frame, the disarm and a clean end. One of
its flights has a card that takes nothing for six seconds, so that some 2700 frames are left
out: the decoder must read every frame on both sides of the gap.

## Worth knowing

- **`blackbox_decode` shows the battery ten times too high,** and some other units its own way:
  it takes the version only from a revision that *starts* with "Betaflight". The numbers in the
  file are right; Blackbox Explorer reads them as Betaflight 4.5's.
- **`blackbox_decode` names the flight mode bits by an older list** than Blackbox Explorer
  uses for a 4.5 log: its `ANGLE_MODE` is our armed bit, and its `HORIZON_MODE` our angle mode.
  Blackbox Explorer shows `ARM`, `ANGLE` and `FAILSAFE`. This was checked against both
  programs' source; no log of ours has been opened in Blackbox Explorer yet.
- **No date.** The quad has no clock, so the header's start time is Betaflight's "none",
  `0000-01-01`.
