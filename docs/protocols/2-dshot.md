# DShot, to the ESC

The ESC (electronic speed controller) turns each motor at the speed the flight controller asks
for, and DShot is how it asks: a digital frame on each motor's signal wire, once a control step,
so 8000 times a second on our board.

Older ESCs read a pulse whose length was the throttle, 1000 to 2000 µs ("PWM"). Each measured it
a little differently, so each had to be calibrated. A DShot frame is a number with a checksum:
the ESC reads exactly what was sent, and throws away a frame that arrives damaged.

## A frame

16 bits, the most significant first:

| Bits | What |
|---|---|
| 15 to 5 | The value, 0 to 2047 |
| 4 | Asks the ESC to report back on its telemetry wire. 0 from us with a throttle, 1 with a [command](#commands) |
| 3 to 0 | The checksum: bits 15 to 4 in three 4-bit pieces, XORed together |

| Value | Means |
|---|---|
| 0 | Stop |
| 1 to 47 | [Commands](#commands) to the ESC, such as beeps and spin direction |
| 48 to 2047 | Throttle, from the lowest to flat out |

A value of 1046, worked through:

```text
1046 in 11 bits              100 0001 0110
and the telemetry bit, 0     1000 0010 1100       = 0x82C
the checksum                 0x8 ^ 0x2 ^ 0xC      = 0x6
the frame                    1000 0010 1100 0110  = 0x82C6
```

`dshot_throttle()` turns the flight controller's command for a motor, 0 to 1, into a value: 0
stops the motor, and anything above 0 is spread over 48 to 2047, so 0.5 is 1048.
`dshot_frame()` then adds the telemetry bit and the checksum, holding a value above 2047 at 2047.

## Bits as pulses

Every bit has a slot of the same length, and starts it high. How long it stays high says which
bit it is:

| | DShot600 | DShot300 |
|---|---|---|
| Bits a second | 600 000 | 300 000 |
| A slot | 1.67 µs | 3.33 µs |
| A 1: high for 3/4 of the slot | 1.25 µs | 2.5 µs |
| A 0: high for 3/8 of it | 0.625 µs | 1.25 µs |
| A frame's 16 bits | 26.7 µs | 53.3 µs |

Both boards use DShot600, as Betaflight does on our ESC (`kMotorProtocol` in each board's
`board.hpp`). DShot300 is the same at half the speed.

A timer makes the pulses. In PWM mode its output goes high at the start of each period and low
when the count reaches a compare value, so one period is one slot, and the compare value is that
bit's pulse. `dshot_timing()` works the counts out from the timer's clock, rounding down:

| Timer clock | Speed | A slot | A 1 | A 0 |
|---|---|---|---|---|
| 200 MHz (the Lucid H7 at 400 MHz) | DShot600 | 333 counts | 249 | 124 |
| 200 MHz (the Lucid H7 at 400 MHz) | DShot300 | 666 | 499 | 249 |

A frame needs a new compare value every slot, every 1.67 µs. That's too fast for code, so the
DMA writes them, from a buffer of pulse widths that `dshot_pulses()` fills.

## Four motors at once

On the Lucid H7 two timers drive the motors, two each, a channel a motor: motors 1 and 2 on
TIM3, 3 and 4 on TIM5. At the end of each slot a timer's DMA burst writes both its channels'
next widths, so its buffer holds its two motors' widths for slot 0, then for slot 1, and so on:
slot k of the timer's motor m is `buffer[k * 2 + m]`. `dshot_pulses()` writes one motor's frame
into every second place, its `stride`:

```cpp
for (std::size_t m = 0; m < 4; ++m) {
    Buffer& buffer = m < 2 ? g_tim3_buffer : g_tim5_buffer;
    (void)proto::dshot_pulses<std::uint32_t>(frames[m], timing, std::span{buffer}.subspan(m % 2), 2);
}
```

Two slots of 0 follow the 16, and hold the lines low until the next frame. On the wire a frame
is 19 timer periods: the first is silent while the DMA loads slot 0, then the 16 bits, then the
two of 0. `dshot_pulses()` writes only the 16 bits, and returns false, writing nothing, if the
buffer is too short for them: the slots of 0 stay as the buffer started, at 0. The timers and
the DMA are set up in `firmware/bsp/lucid_h7/motors.cpp`
([step 5](../firmware/5-lucid-h7.md#step-5-the-motors)).

The timers are stopped while a frame is set up. The first DShot output left its
timer running between frames: on the pins, slowed down, every frame was right, but at real speed
about one frame in fifteen was wrong. The DMA could start rewriting the pulse widths just before
a period ended, and the motors got half of one slot's widths and half of the next. An ESC
throws such a frame away, so the motor would still have turned, on fewer commands than were
sent.

## Commands

The values 1 to 47 aren't throttle: each tells the ESC to do something. We send four: three to
change which way a motor turns
([A motor's direction](../firmware/3-settings-link.md#a-motors-direction)), and one to beep, to
find a lost quad by ([the lost-model finder](../firmware/index.md#the-lost-model-finder)):

| Value | Tells the ESC | Its frame |
|---|---|---|
| 1 | Beep: the first of its five beacon tones | `0x0033` |
| 7 | Turn the normal way | `0x00FF` |
| 8 | Turn the reversed way | `0x0110` |
| 12 | Store its settings, so they outlast a power cut | `0x0198` |

"Normal" and "reversed" are the ESC's own two settings. Which of them is clockwise depends on
how the motor's three wires are soldered.

- **The telemetry bit is 1 in a command.** BLHeli_S ignores a command without it, and
  Betaflight's list of commands says it must be set. AM32, on our ESC, takes it either way.
- **Only with the motor stopped.** An ESC ignores a command while its motor is turning, and
  AM32 goes by the motor itself, not by what it was last sent: one that is still coasting counts
  as turning.
- **Several times in a row.** AM32 acts on the sixth of the same command running, and a frame
  of anything else starts the count again. So one damaged frame can't change a setting. We send
  each ten times, a millisecond apart, as Betaflight does. A beacon is the exception, since it
  changes nothing: AM32 plays it on one frame, and one is what Betaflight and we send.
- **A command is also a stop:** the ESC takes its throttle as 0.

`Motors::write_command()` sends one motor a command and the other three "stop", in one frame,
and `write_command_to_all()` the same command to all four. The self-test reads both back from
the pins (`DShot command on the pins`, `DShot beacon on the pins`).

What AM32 does with a command is read from its public source (`Src/dshot.c`), not from the
build TBS put on our ESC. Ours has taken 8 and 12 as that source says: two motors
[reversed, and stayed so](../firmware/5-lucid-h7.md#reversing-a-motor).

## Never 0 while armed

While armed, the mixer keeps every motor at least at the idle, `motor_idle`
([Arming](../flight-controller/4-arming-and-failsafe.md#arming)). Its default, 0.055, goes out as
158, the same value Betaflight sends at its default idle. So the motors keep turning with the
throttle down, and a correction never has to start a stopped motor in flight. With the idle set
to 0, an armed motor still gets 48, the lowest throttle, as on Betaflight. A 0, and so a stop
frame, goes out only while disarmed, and while the IMU's readings have been bad for longer than
20 ms ([A bad sensor reading](../flight-controller/4-arming-and-failsafe.md#a-bad-sensor-reading)).

## Not done yet

- **Bidirectional DShot.** The ESC can answer every frame on the same wire with its motor's
  speed, which an RPM filter uses to take motor noise out of the gyro. It needs the signal and
  the checksum inverted, and the pin turned round after each frame to hear the answer.
- **The other commands,** such as the other beacon tones, and turning the motors both ways for
  flying upside down.

## Worth knowing

- **Anything that isn't above 0 stops the motor,** NaN included, so a fault can't spin one.
- **48 is the lowest throttle.** Whether a motor turns at all that low depends on the ESC, which
  is why the idle sits above it.
- **The ESC sees a stop frame at start-up,** before the loop starts, then one every step while
  disarmed, when the flight controller's commands are all 0 (the
  [motor test](../firmware/3-settings-link.md#the-motor-test) and a
  [change of direction](#commands) aside). An ESC won't turn a motor until it has had a steady
  run of them.
- **One frame per step.** If the last frame is still going out, the new one is skipped and
  counted (`Motors::skipped()`). A DShot600 frame is on the wire for 27 µs, so in a 125 µs
  step it shouldn't happen (DShot300's 53 µs fits too).
- **A frame that never ends doesn't end the frames.** The DMA streams switch themselves off as
  a frame ends, and a new frame waits for that. If they are still on 500 µs after a frame
  began, it isn't going out any more: the DMA or its timer has stopped. The driver then sets
  both timers and both streams up again, as at start-up, sends the new frame, and counts it
  (`Motors::restarts()`). Otherwise every later frame would be skipped, and the ESC, hearing
  nothing, would stop the motors. Nothing is known to cause it, and the self-test makes it
  happen on purpose. The settings page shows both counts
  ([Live data](../firmware/3-settings-link.md#live-data)).
