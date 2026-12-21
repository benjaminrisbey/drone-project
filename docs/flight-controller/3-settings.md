# Settings

Every gain and limit is in one struct, `fc::Config` in `flight_controller.hpp`. These are its
defaults. The headers are the source of truth: when a default changes there, change it here in
the same pull request.

## Flying

| Setting | Default | What it does |
|---|---|---|
| `rates.max_rate_dps` | 670 °/s on each axis | Full stick in acro. In angle mode, the yaw rate at full stick |
| `rates.center_dps` | 70 °/s on each axis | How fast the rate grows at the centre of the stick, per unit of stick |
| `rates.expo` | 0 on each axis | 0 to 1: pushes the rise from the centre rate to the full one out towards the ends of the stick |
| `angle.max_tilt_deg` | 55° | Full stick in angle mode, and the most tilt any command may ask for |
| `angle.kp` | 6 | °/s of rotation asked for per degree of tilt error: levels the quad well inside a second |
| `angle.max_rate_dps` | 300 °/s | The fastest angle mode will rotate to reach its tilt |
| `angle.trim_roll_deg`, `angle.trim_pitch_deg` | 0° | The roll and pitch the estimate reads with the quad standing level, which angle mode then holds as level. Stand the quad on a level surface, read its attitude on the settings page's live view, and set these to it |
| `angle.takeoff_throttle` | 0.25 | After arming, angle mode levels with a share of its force in proportion to the throttle, until the throttle first reaches this; then in full until it disarms. [Why](4-arming-and-failsafe.md#arming) |

## The rate loop

One set of gains for each axis, in `rates.roll`, `rates.pitch` and `rates.yaw`. A correction
goes up on some motors and down on the others, so on one axis alone about ±0.47 already spreads
them from the idle to full; past that, [the mixer](index.md#worth-knowing) scales it down.

| Setting | Roll and pitch | Yaw | What it does |
|---|---|---|---|
| `kp` | 0.0012 | 0.0030 | P: correction per °/s of error |
| `ki` | 0.0030 | 0.0070 | I: correction per °/s of error, for each second it lasts |
| `kd` | 0.000016 | 0 | D: correction per °/s² of change in the gyro reading |
| `i_limit` | 0.15 | 0.15 | The most the I term can reach |
| `output_limit` | 1.0 | 1.0 | The most the three terms together can ask for. 0 means no limit |
| `d_cutoff_hz` | 50 Hz | 50 Hz | Low-pass filter on the D term, set up from each step's real `dt`. 0 turns it off |

Below `rates.i_throttle_min`, 0.05, the I terms hold still. Before take-off (until the throttle
first reaches `angle.takeoff_throttle`, 0.25) they are cleared instead, as Betaflight's are until
its air mode starts. Armed on the ground with the throttle part way up, they grow with nothing to
put right, and bringing the throttle back down lets go of that.

**Yaw has no D and less P.** Most of a quad's quick yaw is the rotors' own inertia: speeding a
rotor up turns the body the other way at once
([the simulated quad](../simulator/1-the-quad.md#the-motors)). So a yaw correction is answered
straight away, and a D term, or much more P, sets yaw oscillating as soon as the commands reach
the rotors a few milliseconds late, as on a real quad they do. Betaflight's default has no D on
yaw either.

- **The first yaw gains** (P 0.0100, D 0.000150) were tuned on a simulator with neither the
  rotors' inertia nor any delay. With both, 2 ms was enough: yaw swung at 20° a second in a
  hover. On the bench with no propellers they
  [ran the motors away](../firmware/5-lucid-h7.md#armed-with-no-propellers).
- **These hold** with the commands 3 ms late, and with the rotors' inertia doubled, the motors
  twice as quick and 4 ms: a test for each in `sim/tests/test_acro_loop.cpp`.
- **Yaw is the slow axis for it.** A step gets three quarters of the way in 20 ms and takes the
  I term to finish, a few percent over for the first second.

**Roll and pitch are set for room, not speed.** Two things eat a loop's room, and the simulator
is kind about both:

- **Delay.** The simulator has none but the rotors' lag. On a real quad the commands reach the
  rotors a few milliseconds late: the gyro chip's own filter, then the ESC. Our guess for ours
  is 1.5 to 3 ms, and it is a guess: nothing has measured it.
- **How hard a demand turns the quad.** The simulated quad's numbers are estimates from a parts
  list. And thrust goes as rotor speed squared, so the same demand turns any quad harder the
  more throttle it has: 3.2 times harder at full throttle than in our hover.

**The first gains** (P 0.0050, D 0.000060) passed the step test with no delay. Flown in the
simulator with delay added, they oscillated with 5 ms of it on the simulated quad, and with 1 ms
on a quick one: motors twice as quick, a frame twice as easy to turn. In the same units they
were 3.5 times Betaflight's default P for a 5-inch quad and nearly 4 times its D.

What these gains do. Each is a test in `sim/tests/test_acro_loop.cpp` or `test_angle_mode.cpp`,
and each fails on the first gains:

- **They hold in a hover** with the commands 4 ms late, on both quads, and tilting and
  levelling in angle mode on the quick one.
- **They hold with the throttle open** on our quad at full throttle with 3 ms, and on the
  quick one at 60 % with 2 ms.
- **A 200 °/s step still settles** with the commands 4 ms late, overshooting 19 %.

And what they cost, and don't do:

- **They are slower.** On time, a 200 °/s step overshoots 14 % and settles in 0.2 s, where the
  first gains settled in 0.03 s.
- **They don't hold on the quick quad at full throttle:** flown there with 2 ms of delay, it
  oscillates. That needs the gains to come down as the throttle goes up, which Betaflight does
  (its TPA) and this controller doesn't yet.
- **They are close to Betaflight's defaults:** its D, and a little under its P (0.0014). Our
  60 Hz gyro filter is heavier than Betaflight's and uses up more of the room.
- **More D isn't safer here.** It steadies the hover and costs room at high throttle, where
  the loop is quick enough for D to be most of it.

None of this has flown on the real quad.

`angle.max_rate_dps` limits roll and pitch only: in angle mode, yaw still turns at up to
`rates.max_rate_dps`.

## The rates

The three `rates` settings above are Betaflight's "Actual" rates, with the same numbers
Betaflight shows (its center sensitivity, max rate and expo) and the same curve
(`fc::actual_rate_dps()` in `rc.hpp`). For a stick `x`, -1 to +1:

```text
rate = center x + (max - center) |x| (x^5 expo + x (1 - expo))
```

The defaults are Betaflight's: a quarter stick asks for 55 °/s, half for 185 and full for 670.
With `center_dps` equal to `max_rate_dps` the rate is a straight line, and `expo` does nothing.

Angle mode reads roll and pitch through the same curve, as Betaflight's does: the stick asks for
the tilt `max_tilt_deg` times its rate over the rate at full stick. Half stick then asks for
185 / 670 of the tilt limit, about 15° by default.

## Sensing

| Setting | Default | What it does |
|---|---|---|
| `loop_dt` | 0.001 s | The step the gyro filter is set up for: 1 kHz. The firmware sets its IMU's rate instead, 0.000125 s on our board, and the simulators step at the same |
| `gyro_cutoff_hz` | 60 Hz | Low-pass filter on the gyro, for the rate loop. 0 turns it off |
| `sensor_hold_s` | 0.02 s | How long a bad IMU reading is flown through on the last good one before the motors stop ([A bad sensor reading](4-arming-and-failsafe.md#a-bad-sensor-reading)) |
| `calibration.samples` | 1000 | Gyro readings averaged at start-up, as two halves: 1 s at 1 kHz. It counts readings, so at another rate change it with `loop_dt`: the firmware and the simulators set 8000. While disarmed, every later still second is averaged the same way and replaces the bias |
| `calibration.motion_threshold_dps` | 8 °/s | A reading this far from the average means the quad was knocked: calibration starts again |
| `calibration.steady_dps` | 0.1 °/s | The two halves' averages must agree this closely. Further apart, the quad was still being moved, too gently to be a knock: the earlier half is dropped and the later one waits for the next |
| `attitude.kp` | 0.2 | How hard the accelerometer pulls the estimate towards "down" in flight: a 5 s time constant |
| `attitude.kp_fast` | 5.0 | The same while disarmed, so the estimate settles in 0.2 s before take-off. Disarmed, the estimate also ignores `accel_max_rate_dps` and learns no bias |
| `attitude.ki` | 0.01 | How fast the estimate learns a gyro bias the calibration missed |
| `attitude.ki_max_error` | 0.1 | It only learns while the error is small, about 6° |
| `attitude.max_bias_dps` | 5 °/s | The most bias it will learn |
| `attitude.accel_cutoff_hz` | 25 Hz | Low-pass filter on the accelerometer, before the estimate uses it: two first-order filters in a row, as Betaflight's `acc_lpf_hz`. 0 turns it off |
| `attitude.accel_band_g` | 0.05 g | The filtered accelerometer is trusted fully at exactly 1 g, and not at all this far from it. Betaflight trusts it fully out to 0.1 g and not at all past that |
| `attitude.accel_max_rate_dps` | 50 °/s | The accelerometer is trusted less the faster the quad rotates, on all three axes together (yaw included), and not at all from this rate up |

## Arming

| Setting | Default | What it does |
|---|---|---|
| `arming.throttle_low` | 0.05 | Arming needs the throttle below this. Once armed, the loops [wait](4-arming-and-failsafe.md#armed-on-the-ground) for it to reach this |
| `arming.failsafe_hold_s` | 1.0 s | How long [failsafe](4-arming-and-failsafe.md#failsafe) flies level before stopping the motors |
| `arming.max_tilt_deg` | 25° | Arming needs the quad within this of level: Betaflight's `small_angle` |

## Motors

| Setting | Default | What it does |
|---|---|---|
| `motor_idle` | 0.055 | While armed, the least any motor is given, so every motor keeps turning even with the throttle down. Betaflight's default idle, 5.5 %. At 0, an armed motor still gets DShot's lowest throttle, never "stop" |

## Changing them

- **In flight:** `set_config()` takes new `rates`, `angle`, `gyro_cutoff_hz` and `motor_idle`.
  Everything else is fixed when the controller is made.
- **Tuning the rate loop:** P first, then D, then I, flying the simulator after each change. The
  step-response test in `sim/tests/test_acro_loop.cpp` must still pass, and so must its tests
  with the commands arriving late, on the quick quad and with the throttle open: the simulator
  alone has no delay and one hover, so it lets through gains a real quad can't hold.
- **On the real quad,** start from Betaflight's tune for it, converted into these units:
  [Betaflight's tune](../firmware/5-lucid-h7.md#betaflights-tune). That is Betaflight's default
  tune for now; the quad is to fly and be tuned on Betaflight first. The defaults above were
  tuned only in the simulator. Betaflight's tune has about the same P and D on roll and pitch,
  half the P on yaw, and I terms three to six times stronger, with more room.
