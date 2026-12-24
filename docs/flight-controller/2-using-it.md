# Using it in code

For whoever calls the flight controller: both simulators and the firmware.

```cpp
#include <fc/flight_controller.hpp>

fc::FlightController controller; // with the default settings, fc::Config

// Every step: here 1,000 times a second, as fc::Config's loop_dt has it unless told otherwise.
const fc::MotorOutputs motors = controller.update(imu, rc, 0.001F);
```

In CMake, link `drone::flight_core`. `update()` never allocates memory, throws or waits, so it
can run inside the firmware's control loop.

## What goes in

| Argument | What it holds |
|---|---|
| `fc::ImuSample imu` | `gyro_dps` and `accel_g` in the [body frame](1-conventions.md#axes), and the time `t_us`. Give both as they're read: the calibration takes the gyro's bias off, and the accelerometer's level offsets come off inside (`accel_offset_g`) |
| `fc::RcInput rc` | `roll`, `pitch` and `yaw` from -1 to +1 and `throttle` from 0 to 1, after stick shaping; `arm_switch`; `mode`; `link_ok`; `frame`, a count of the radio's readings. (`rth_switch` isn't used) |
| `float dt` | Seconds since the last step |

## What comes out

- **`fc::MotorOutputs`:** four commands from 0 to 1, in [motor order](1-conventions.md#motors).
  All four are 0 unless armed, and while armed none is below `motor_idle`, except in a step
  with a [bad sensor reading](4-arming-and-failsafe.md#a-bad-sensor-reading), which gets 0.
  Armed, all four sit at `motor_idle` until the
  [throttle is first raised](4-arming-and-failsafe.md#armed-on-the-ground).
- **`controller.state()`:** what the step saw and decided, for a display, telemetry or a log:

| Field | What it holds |
|---|---|
| `arm_state`, `arm_block` | Disarmed, armed or failsafe, and [what's stopping it arming](4-arming-and-failsafe.md#arming) |
| `throttle_raised` | The throttle has been raised since arming, so the loops are correcting |
| `failsafe_s` | Seconds in failsafe so far |
| `mode` | The mode flown: failsafe always flies angle mode |
| `calibrated`, `gyro_bias_dps` | Whether the start-up calibration is done, and the bias it last measured: while disarmed, each still second measures it again |
| `imu_fault` | The last sample had a NaN or an infinity in it. The controller flies on the last good one for 20 ms, then gives the motors 0 |
| `gyro_raw_dps` | The gyro after calibration, before the filter |
| `gyro_dps` | The gyro after calibration and the filter: what the rate loop sees |
| `accel_g` | The accelerometer less its level offsets, before any filter |
| `attitude`, `accel_trust` | The attitude estimate, and how far it trusted the accelerometer this step, 0 to 1 |
| `command` | The tilt, yaw rate and throttle asked for (in failsafe: level, throttle down) |
| `rate_setpoint_dps`, `pid` | The rates aimed for, and each axis's P, I, D and F terms |
| `rc_frames_hz` | How often the radio's readings come, as measured from `RcInput::frame`: 100 until it has been |
| `motors` | The motor commands, as returned |

## The caller's jobs

1. **Call `update()` every step,** with the real time since the last one. The gyro filter is set
   up for the step in `Config::loop_dt`, 1 ms unless you give another. At another rate give
   `calibration.samples` too, a second's worth of readings: the firmware flies at 8 kHz with
   `loop_dt` 125 µs and 8000 samples.
2. **Keep the quad still at power-up.** The gyro calibrates once it has been still for a
   second, and nothing arms until it has. Disarmed, it calibrates again each second it sits
   still, so give it a second of stillness before arming too.
3. **Pass roll, pitch and yaw as the radio gives them,** within -1 to +1, and keep the throttle
   within 0 to 1: the controller doesn't check. The sticks' feel comes from
   [the rates](3-settings.md#the-rates), in the controller. The simulator and the firmware
   take out no deadband, as Betaflight doesn't by default. A worn radio whose sticks don't
   centre can have one with `fc::stick_to_command(raw, deadband, 0)` from `rc.hpp`.
4. **Clear `link_ok` when the radio link is lost.** [Failsafe](4-arming-and-failsafe.md#failsafe)
   depends on it.
5. **Count the radio's readings in `RcInput::frame`:** add one each time new sticks arrive, and
   pass the same sticks and count until the next. The controller takes the sticks in once for
   each, measures how often they come, and sets its
   [smoothing and feedforward](3-settings.md#the-sticks) by that. Left alone, it reads the
   sticks 100 times a second.
6. **Tune in flight with `set_config()`.** It takes new rates, angle-loop settings, the sticks'
   smoothing, gyro cut-off, `motor_idle` and the accelerometer's level offsets, and the
   controllers keep what they've built up. Everything else in the [settings](3-settings.md)
   is fixed when the controller is made.
7. **Measure the accelerometer's level with `fc::AccelCalibrator`,** if your accelerometer is
   a real one. `start()` it with the quad standing level and still, then `add()` each step's
   accelerometer reading as the IMU gave it, the controller's `state().gyro_raw_dps` and the
   step's time, while disarmed. After a second its `state()` is `Done`, with `offset_g()` to
   put in `Config::accel_offset_g`, or `Moved` or `NotLevel`, with nothing to use. The
   firmware does this when its settings link is asked
   ([CALIBRATE](../firmware/3-settings-link.md#the-accelerometers-level)); the simulators'
   accelerometers have no offsets and don't.
