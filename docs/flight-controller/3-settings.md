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
| `angle.trim_roll_deg`, `angle.trim_pitch_deg` | 0° | The roll and pitch the estimate reads with the quad standing level, which angle mode then holds as level. Stand the quad on a level surface, read its attitude on the settings page's live view, and set these to it. Measuring the accelerometer's level (`accel_offset_g`, [below](#sensing)) does the same job better and puts these back to 0 |
| `angle.takeoff_throttle` | 0.25 | After arming, angle mode levels with a share of its force in proportion to the throttle, until the throttle first reaches this; then in full until it disarms. [Why](4-arming-and-failsafe.md#arming). Keep it below the throttle the quad hovers at: [failsafe](4-arming-and-failsafe.md#failsafe) levels by the highest throttle the flight has had |

## The rate loop

One set of gains for each axis, in `rates.roll`, `rates.pitch` and `rates.yaw`. A correction
goes up on some motors and down on the others, so on one axis alone about ±0.47 already spreads
them from the idle to full; past that, [the mixer](index.md#worth-knowing) scales it down.

| Setting | Roll | Pitch | Yaw | What it does |
|---|---|---|---|---|
| `kp` | 0.00144 | 0.00151 | 0.00144 | P: correction per °/s of error |
| `ki` | 0.0196 | 0.0205 | 0.0196 | I: correction per °/s of error, for each second it lasts |
| `kd` | 0.000016 | 0.000018 | 0 | D: correction per °/s² of change in the gyro reading |
| `kf` | 0.0000083 | 0.0000086 | 0.0000083 | F, feedforward: correction per °/s² of change in the rate the sticks ask for |
| `i_limit` | 0.4 | 0.4 | 0.32 | The most the I term can reach |
| `output_limit` | 0.5 | 0.5 | 0.4 | The most the four terms together can ask for. 0 means no limit |
| `d_cutoff_hz` | 50 Hz | 50 Hz | 50 Hz | Low-pass filter on the D term, set up from each step's real `dt`. 0 turns it off |

And three for the loop as a whole:

| Setting | Default | What it does |
|---|---|---|
| `rates.i_throttle_min` | 0.05 | Below this throttle the I terms hold still |
| `rates.iterm_relax_cutoff_hz` | 15 Hz | I-term relax: how quick a stick move has to be for the I terms to wait it out. 0 turns it off |
| `rates.tpa_rate`, `rates.tpa_breakpoint` | 0.65, 0.35 | Throttle PID attenuation: above the breakpoint throttle, D comes down in a straight line, to 35 % of itself at full throttle. A rate of 0 turns it off |

**The gains are Betaflight's defaults** for a 5-inch quad (2026.6.2: P 45, 47, 45; I 80, 84, 80;
D 30, 34, 0), brought into our units with Betaflight's own scales. They are what the quad was
set up with on Betaflight, and what
[its tune file](../firmware/5-lucid-h7.md#betaflights-tune) works out. The limits are
Betaflight's too: its PID sum stops at half the mixer's range on roll and pitch and 0.4 on yaw,
and the I term at 80 % of that. The settings page takes a P gain up to 0.008 and a D gain up to
0.00013, which is where Betaflight's own limit of 250 falls, and an I gain up to 0.05. Each is
under ten times its default, so a decimal point that slips a place is refused. The parts of
Betaflight's rate loop that go with the gains are here as well, with its numbers:

- **I-term relax.** Betaflight's I gain is strong: six times what we had. During a quick stick
  move the error is only the quad not having got there yet, and an I term that takes it all in
  carries the quad on past. So while the rate asked for is changing quickly (by 40 °/s or more
  against its own 15 Hz average) the I terms on roll and pitch gather nothing, and less in
  proportion below that. In the simulator a flick overshoots 16 % with it and 40 % without. In
  angle mode the 40 is 8, so the I terms wait longer.
- **Throttle PID attenuation (TPA).** Thrust goes as rotor speed squared, so the same motor
  command turns the quad harder the more throttle there is, and a D that is right in the hover
  is too much flat out. In the simulator it is what holds a quad twice as quick as ours at 80 %
  throttle with the commands 2 ms late (6 °/s of wobble against 30 to 50). On our own quad it
  costs a little damping flat out: 4 °/s with the commands 3 ms late against 2.
- **Feedforward (F).** P, I and D answer an error: the quad has to be behind before they push.
  F pushes as the stick moves, in proportion to how fast the rate it asks for is changing
  ([the sticks](#the-sticks)). Roll and pitch get none in angle mode.

**Feedforward is half of Betaflight's.** Its default (F 120, 125, 120: 0.0000165, 0.0000172,
0.0000165 in our units) on its own, with no P, I or D, takes the simulated quad to within 1 %
of a rate asked for over a tenth of a second, which says the units are right. But beside the
PIDs, which push too, a stick flicked to 200 °/s in 40 ms then overshoots 23 %, and 36 % with
the commands 4 ms late. Betaflight damps that flick with a D that rises for quick moves (D max
40 and 46) and with lighter filters, and we have neither yet. Half of it overshoots 16 %, no
more than none does, and the quad still follows a moving stick a sixth more closely. When D max
is built, or a flight says otherwise, it should come up.

Below `rates.i_throttle_min` the I terms hold still. Before take-off (until the throttle first
reaches `angle.takeoff_throttle`, 0.25) they are cleared instead, as Betaflight's are until its
air mode starts. Armed on the ground with the throttle part way up, they grow with nothing to
put right, and bringing the throttle back down lets go of that.

**Yaw has no D.** Most of a quad's quick yaw is the rotors' own inertia: speeding a rotor up
turns the body the other way at once
([the simulated quad](../simulator/1-the-quad.md#the-motors)). So a yaw correction is answered
straight away, and a D term, or much more P, sets yaw oscillating as soon as the commands reach
the rotors a few milliseconds late, as on a real quad they do.

- **The first yaw gains** (P 0.0100, D 0.000150) were tuned on a simulator with neither the
  rotors' inertia nor any delay. With both, 2 ms was enough: yaw swung at 20° a second in a
  hover. On the bench with no propellers they
  [ran the motors away](../firmware/5-lucid-h7.md#armed-with-no-propellers).
- **These hold** with the commands 3 ms late, and with the rotors' inertia doubled, the motors
  twice as quick and 4 ms: a test for each in `sim/tests/test_acro_loop.cpp`.
- **Yaw is the slow axis.** A stick flicked to 200 °/s overshoots 10 % and takes the I term
  0.43 s to finish.

**What the gains are checked against.** Two things eat a loop's room, and the simulator is kind
about both:

- **Delay.** The simulator has none but the rotors' lag. On a real quad the commands reach the
  rotors a few milliseconds late: the gyro chip's own filter, then the ESC. Our guess for ours
  is 1.5 to 3 ms, and it is a guess: nothing has measured it.
- **How hard a demand turns the quad.** The simulated quad's numbers are estimates from a parts
  list. And thrust goes as rotor speed squared, so the same demand turns any quad harder the
  more throttle it has: 3.2 times harder at full throttle than in our hover.

**The first roll and pitch gains** (P 0.0050, D 0.000060) passed a step test with no delay.
Flown in the simulator with delay added, they oscillated with 5 ms of it on the simulated quad,
and with 1 ms on a quick one: motors twice as quick, a frame twice as easy to turn. They were
3.5 times Betaflight's P and nearly 4 times its D.

What Betaflight's gains do in the simulator. Each is a test in `sim/tests/test_acro_loop.cpp`
or `test_angle_mode.cpp`:

- **They hold in a hover** with the commands 4 ms late, on both quads, and tilting and
  levelling in angle mode on the quick one.
- **They hold with the throttle open** on our quad at full throttle with 3 ms, and on the
  quick one at 60 % and, with TPA, at 80 % with 2 ms.
- **A stick flicked to 200 °/s** (moved there over 40 ms, through a radio sending 150 frames a
  second) overshoots 16 % on roll and 14 % on pitch and is within 5 % from 0.18 s after the
  stick set off. With the commands 4 ms late: 26 % and 0.19 s.

And what they don't do:

- **They don't hold on the quick quad at full throttle:** flown there with 2 ms of delay, it
  oscillates, with TPA or without.
- **Our filters are heavier than Betaflight's** (60 Hz on the gyro, 50 Hz on D) and use up
  more of the room. Betaflight can afford lighter ones because its RPM filter takes the
  motors' noise out first, and we have none.
- **More D isn't safer here.** It steadies the hover and costs room at high throttle, where
  the loop is quick enough for D to be most of it.

Still not built, of what Betaflight's default tune has: D max, anti-gravity, its limit on the
I term while the motors are at their ends, the low-pass on yaw's P, and the RPM and dynamic
notch filters.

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

## The sticks

The radio sends the sticks in frames, 50 to 1000 a second depending on the link, and the loop
runs 8000 times a second. Flown as they arrive, the rate asked for would be a staircase, and
every step of it a kick to the motors. So, as in Betaflight:

| Setting | Default | What it does |
|---|---|---|
| `sticks.smoothing_factor` | 30 | How heavily the sticks are smoothed: Betaflight's `rc_smoothing_auto_factor`. 0 is the lightest |

- **The caller counts the radio's frames** in `RcInput::frame`, and the controller takes the
  sticks in once for each. It measures how often they come (`state().rc_frames_hz`): gaps
  between 0.95 and 65.5 ms count, one odd gap is ignored, and three in a row far off the same
  way move the measure there at once.
- **The rates asked for and the throttle are smoothed** by three low-pass filters in a row,
  with a cut-off of 1.5 / (1 + factor / 10) times the frames a second and never under 15 Hz:
  56 Hz for a 150 Hz radio at the default. There, a stick's jump comes out as a smooth rise, half
  way in 4 ms.
- **Feedforward is worked out from one frame to the next,** as Betaflight works its own out
  for a CRSF radio: the speed of the rate asked for, averaged over two frames and smoothed,
  with a boost while it is speeding up. A stick that is only trembling (moving less than 1.4 %
  of its throw a frame) gets as little as an eighth of it. Towards full stick it is held back as the stick
  nears its end, so it doesn't push the quad past the rate it can be asked for. Yaw's also
  holds a push for the first tenths of a second of a turn, which is when the rotors' inertia
  has stopped helping and the I term hasn't caught up.
- **A caller that doesn't count** (leaves `frame` alone) is read 100 times a second. If
  counted frames stop, the sticks are read anyway after 65.5 ms, so a feedforward push can't
  be left standing.
- **The switches and the link aren't smoothed,** and neither are arming's own checks of the
  throttle. In failsafe the command is level with the throttle down at once, with no
  feedforward.

## Sensing

| Setting | Default | What it does |
|---|---|---|
| `loop_dt` | 0.001 s | The step the gyro filter is set up for: 1 kHz. The firmware sets its IMU's rate instead, 0.000125 s on our board, and the simulators step at the same |
| `gyro_cutoff_hz` | 60 Hz | Low-pass filter on the gyro, for the rate loop. 0 turns it off |
| `sensor_hold_s` | 0.02 s | How long a bad IMU reading is flown through on the last good one before the motors stop ([A bad sensor reading](4-arming-and-failsafe.md#a-bad-sensor-reading)) |
| `accel_offset_g` | 0 g on each axis | What the accelerometer reads beyond 1 g straight up with the quad standing level and still. Taken off every reading before the filter and the estimate see it, as Betaflight's `acc_calibration` is. Held within 0.2 g, and one that isn't a number counts as 0. `AccelCalibrator` measures it, and the firmware's settings link asks for that ([CALIBRATE](../firmware/3-settings-link.md#the-accelerometers-level)) |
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

- **In flight:** `set_config()` takes new `rates`, `angle`, `sticks`, `gyro_cutoff_hz`,
  `motor_idle` and `accel_offset_g`. Everything else is fixed when the controller is made.
- **Tuning the rate loop:** P first, then D, then I, then F, flying the simulator after each
  change. The flick test in `sim/tests/test_acro_loop.cpp` must still pass, and so must its
  tests with the commands arriving late, on the quick quad and with the throttle open: the
  simulator alone has no delay and one hover, so it lets through gains a real quad can't hold.
- **On the real quad,** start from Betaflight's tune for it, converted into these units:
  [Betaflight's tune](../firmware/5-lucid-h7.md#betaflights-tune). That is Betaflight's default
  tune for now, and so are the defaults above; the quad is to fly and be tuned on Betaflight
  first, and its own numbers then go into both.
