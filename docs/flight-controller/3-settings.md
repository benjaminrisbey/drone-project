# Settings

Every gain and limit is in one struct, `fc::Config` in `flight_controller.hpp`. These are its
defaults. The headers are the source of truth: when a default changes there, change it here in
the same pull request.

## Flying

| Setting | Default | What it does |
|---|---|---|
| `rates.max_rate_dps` | 670 °/s on each axis | Full stick in acro. In angle mode, the yaw rate at full stick |
| `angle.max_tilt_deg` | 55° | Full stick in angle mode, and the most tilt any command may ask for |
| `angle.kp` | 6 | °/s of rotation asked for per degree of tilt error: levels the quad well inside a second |
| `angle.max_rate_dps` | 300 °/s | The fastest angle mode will rotate to reach its tilt |

## The rate loop

One set of gains for each axis, in `rates.roll`, `rates.pitch` and `rates.yaw`. A correction
goes up on some motors and down on the others, so on one axis alone about ±0.47 already spreads
them from the idle to full; past that, [the mixer](index.md#worth-knowing) scales it down.

| Setting | Roll and pitch | Yaw | What it does |
|---|---|---|---|
| `kp` | 0.0050 | 0.0100 | P: correction per °/s of error |
| `ki` | 0.0030 | 0.0030 | I: correction per °/s of error, for each second it lasts |
| `kd` | 0.000060 | 0.000150 | D: correction per °/s² of change in the gyro reading |
| `i_limit` | 0.15 | 0.15 | The most the I term can reach |
| `output_limit` | 1.0 | 1.0 | The most the three terms together can ask for. 0 means no limit |
| `d_cutoff_hz` | 50 Hz | 50 Hz | Low-pass filter on the D term, set up from each step's real `dt`. 0 turns it off |

Yaw's gains are higher because the props' drag turns the quad far more weakly than their thrust
rolls and pitches it. Below `rates.i_throttle_min`, 0.05, the I terms hold still.

`angle.max_rate_dps` limits roll and pitch only: in angle mode, yaw still turns at up to
`rates.max_rate_dps`.

## Sensing

| Setting | Default | What it does |
|---|---|---|
| `loop_dt` | 0.001 s | The step the gyro filter is set up for: 1 kHz |
| `gyro_cutoff_hz` | 60 Hz | Low-pass filter on the gyro, for the rate loop. 0 turns it off |
| `calibration.samples` | 1000 | Gyro readings averaged at start-up: 1 s at 1 kHz. It counts readings, so at another rate change it with `loop_dt` |
| `calibration.motion_threshold_dps` | 8 °/s | A reading this far from the average means the quad moved: calibration starts again |
| `attitude.kp` | 0.2 | How hard the accelerometer pulls the estimate towards "down" in flight: a 5 s time constant |
| `attitude.kp_fast` | 5.0 | The same while disarmed, so the estimate settles in 0.2 s before take-off. Disarmed, the estimate also ignores `accel_max_rate_dps` and learns no bias |
| `attitude.ki` | 0.01 | How fast the estimate learns a gyro bias the calibration missed |
| `attitude.ki_max_error` | 0.1 | It only learns while the error is small, about 6° |
| `attitude.max_bias_dps` | 5 °/s | The most bias it will learn |
| `attitude.accel_band_g` | 0.05 g | The accelerometer is trusted fully at exactly 1 g, and not at all this far from it |
| `attitude.accel_max_rate_dps` | 50 °/s | The accelerometer is trusted less the faster the quad rotates, on all three axes together (yaw included), and not at all from this rate up |

## Arming

| Setting | Default | What it does |
|---|---|---|
| `arming.throttle_low` | 0.05 | Arming needs the throttle below this |
| `arming.failsafe_hold_s` | 1.0 s | How long [failsafe](4-arming-and-failsafe.md#failsafe) flies level before stopping the motors |

## Motors

| Setting | Default | What it does |
|---|---|---|
| `motor_idle` | 0.055 | While armed, the least any motor is given, so every motor keeps turning even with the throttle down. Betaflight's default idle, 5.5 %. At 0, an armed motor can stop |

## Changing them

- **In flight:** `set_config()` takes new `rates`, `angle`, `gyro_cutoff_hz` and `motor_idle`.
  Everything else is fixed when the controller is made.
- **Tuning the rate loop:** P first, then D, then I, flying the simulator after each change. The
  step-response test in `sim/tests/test_acro_loop.cpp` must still pass.
