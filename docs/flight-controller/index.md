# How the flight controller works

`flight_core` is the flight controller's brain. Every step (eight thousand times a second, in the
simulators and in the firmware on our board) it takes one reading from the IMU (the gyro and the accelerometer) and the pilot's sticks, and gives back four motor
commands. It has no hardware code in it, so the same files run in the unit tests, in both
simulators and in the firmware: what we tune in the simulator is what flies.

The code is in
[`flight_core/`](https://github.com/benjaminrisbey/drone-project/tree/main/flight_core), with
its headers in `include/fc/`.

## One step

```mermaid
flowchart TD
    imu["IMU reading"] --> cal["Gyro calibration"]
    cal --> filter["Gyro filter"]
    cal --> est["Attitude estimate"]
    imu -->|accelerometer| est
    sticks["Sticks"] --> shaper["Smoothing and feedforward"]
    shaper --> angle["Angle loop"]
    est --> angle
    angle -->|angle mode| rate["Rate loop"]
    shaper -->|acro mode| rate
    filter --> rate
    rate --> mixer["Mixer"]
    mixer --> arming["Arming and failsafe"]
    sticks --> arming
    arming --> motors["4 motor commands"]
```

| Stage | What it does | Header |
|---|---|---|
| Stick shaping | Before the step, the caller holds roll, pitch and yaw within -1 to +1. In the step, the rates curve (Betaflight's "Actual" rates) makes the centre of the stick gentle. Then the radio's readings, a few hundred a second, are [smoothed](3-settings.md#the-sticks) into something the 8 kHz loop can follow, and their speed is worked out for feedforward | `rc.hpp`, `stick_shaper.hpp` |
| Gyro calibration | Averages the gyro over a second of sitting still at start-up, and takes that bias off every reading. Still means no knock, and the second's two halves agreeing. While the quad is disarmed, each later still second replaces the bias | `attitude.hpp` |
| Gyro filter | A 60 Hz low-pass filter that takes motor vibration out of the gyro | `filter.hpp` |
| Attitude estimate | Works out which way is up by blending the gyro (quick, but drifts) with the accelerometer (noisy, but knows where down is) | `attitude.hpp` |
| Angle loop | Angle mode only: the sticks set a tilt, and the tilt error sets how fast to rotate | `angle.hpp` |
| Rate loop | A PID controller for each axis drives the measured rotation rate to the rate asked for, with feedforward pushing as the stick moves. The I terms wait out quick stick moves, and D comes down as the throttle goes up | `rate_controller.hpp`, `pid.hpp` |
| Mixer | Turns the throttle and the roll, pitch and yaw corrections into four motor commands | `mixer.hpp` |
| Arming and failsafe | Keeps the motors off unless armed, and takes over when the radio link is lost | `arming.hpp` |

`flight_controller.hpp` holds the `FlightController`, which runs them each step: see
[Using it in code](2-using-it.md). Arming is drawn last because it decides what reaches the
motors, but the code works it out second, straight after the gyro, so the rest of the step
knows the state:

- **Disarmed:** the estimate goes on (trusting the accelerometer more, as the quad sits still),
  but the loops and the mixer are skipped and all four motors get 0.
- **Armed, before the throttle is first raised:** the rate loop is skipped and all four motors
  get the idle ([Armed, on the ground](4-arming-and-failsafe.md#armed-on-the-ground)).
- **Failsafe:** the sticks are swapped for "level, throttle down" in angle mode before the
  angle loop sees them.
- **A bad sensor reading:** the last good reading stands in for it for up to 20 ms; after that
  the rest of the step is skipped
  ([A bad sensor reading](4-arming-and-failsafe.md#a-bad-sensor-reading)).

The estimate starts once the calibration is done, from the tilt the accelerometer reads then,
so it is right from the start even on a slope.

## The two modes

The MODE switch picks one: down is angle, the middle and up are acro, as Betaflight is set up on
our quad (`fc::mode_from_switch()`).

- **Acro:** the sticks set how fast the quad rotates, up to 670° a second. Centre them and it
  stops turning, but stays tilted.
- **Angle:** the sticks set a tilt, up to 55°, and the quad levels itself when they're let go.
  The yaw stick still sets a rate.

## Worth knowing

- **The D term works on the gyro reading, not the error,** so a flick of the stick doesn't kick
  the motors. What answers the flick is feedforward, which works on the smoothed sticks.
- **The gains are Betaflight's defaults,** in our units, with half its feedforward
  ([why](3-settings.md#the-rate-loop)).
- **The I term holds still below 5 % throttle** and clears when the motors are off, so it can't
  wind up on the ground and flip the quad on take-off.
- **When the motors run out of room, attitude beats throttle, and roll and pitch beat yaw.**
  Roll and pitch shrink together, so the quad still turns the way it was asked, only slower.
- **Once the throttle has been raised, air mode is on until the quad is disarmed.** At zero
  throttle a correction still raises the motors on one side above the idle, so the quad keeps
  control with the throttle down. Back on the ground and still armed, a stick held over in acro
  lifts one side.
- **Yaw is mostly the rotors' inertia,** not the props' drag, for anything quick, which is why
  yaw has [no D term](3-settings.md#the-rate-loop).
- **Armed, no motor stops.** Each gets at least the idle, so none has to start again from
  standstill in flight. The one exception is a step with a
  [bad sensor reading](4-arming-and-failsafe.md#a-bad-sensor-reading).
- **Angle mode rights an upside-down quad the short way round,** rolling whichever way is
  nearer to level.
- **The accelerometer is ignored in hard turns and flips,** when it's wrong about where down is.
- **The accelerometer is filtered before the estimate uses it,** at 25 Hz, as Betaflight's is.
  With the motors running, most of what it reads is vibration, far bigger than the tilt's share
  of gravity. Read sample by sample it would almost never be trusted, and the estimate would be
  left to the gyro, which drifts: a fifth of a degree a second is 12° in a minute.
- **The accelerometer's level offsets come off first,** before the filter: what it reads beyond
  1 g straight up with the quad standing level, measured once and kept as a
  [setting](3-settings.md#sensing). Without them a level quad reads as tilted by a few
  degrees, and angle mode holds that tilt.
- **A long dash in angle mode leans a little further than asked.** A quad that tilts and speeds
  away reads close to 1 g along its own mast, which says "level", and that pulls the estimate
  towards level: about 3° in the simulator, over 4 s. Any estimate made from a gyro and an
  accelerometer alone has this, Betaflight's too; it goes as the quad stops speeding up.
- **Heading drifts slowly,** because there's no compass.
- **Angle mode is for flying the right way up.** Its angles stop making sense with the nose
  pointing straight up or down.
