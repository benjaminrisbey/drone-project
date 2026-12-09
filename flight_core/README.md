# flight_core

The flight controller's brain, as a plain C++20 library. Every step it takes one IMU reading and
the pilot's sticks, and returns the four motor commands. It has no hardware, operating-system or
graphics code, so the same sources build for the unit tests, the simulators and the firmware.

```cpp
#include <fc/flight_controller.hpp>

fc::FlightController controller; // every gain and limit at its default (fc::Config)

// Once per loop, 1000 times a second:
const fc::MotorOutputs motors = controller.update(imu_sample, rc_input, 0.001F);
// controller.state() says what the step saw and decided: arming, attitude, PID terms...
```

## Where things are

The headers are in `include/fc/`, their code in `src/`. Roughly in the order the sticks and the
IMU reading pass through them:

| Header | What it does |
|---|---|
| `rc.hpp` | Stick shaping (clamp, deadband, expo), used where the radio is read, before the sticks reach `update()` |
| `flight_controller.hpp` | `FlightController`: runs one whole step. `Config` holds every gain and limit, `State` what the last step saw and decided |
| `attitude.hpp` | Gyro calibration at start-up, and the attitude estimate (a Mahony filter fusing the gyro and the accelerometer) |
| `filter.hpp` | First-order low-pass filters, for the gyro and the D term |
| `arming.hpp` | Arming and failsafe: when the motors may run, and what happens when the radio link is lost |
| `sticks.hpp` | The sticks as demands about the body axes: the one place the pitch stick's sign flips |
| `angle.hpp` | Angle mode: the sticks set a tilt, and the quad levels itself when they are let go |
| `rate_controller.hpp`, `pid.hpp` | The rate loop: three PIDs drive the rotation rates to their setpoints |
| `mixer.hpp` | Throttle, roll, pitch and yaw demands become four motor commands |

And what they are built from:

| Header | What it holds |
|---|---|
| `types.hpp` | The data passed in and out: `ImuSample`, `RcInput`, `MotorOutputs`, `Vec3` |
| `interface.hpp` | `AttitudeCommand`, the command the angle loop flies |
| `vec3.hpp`, `quaternion.hpp` | Vector and quaternion maths |
| `quad_layout.hpp` | Where the motors sit and which way they spin: the mixer and the simulator both use it |
| `math.hpp`, `version.hpp` | Degree and radian conversions; the library's version |

## Before you change it

- The design (frames, units and signs, the control loops, settings, arming and failsafe) is on the
  wiki's [Flight controller](https://benjaminrisbey.github.io/drone-project-old/design/flight-controller/)
  page. Signs are the easiest thing to get wrong: read
  [Frames, units and signs](https://benjaminrisbey.github.io/drone-project-old/design/flight-controller/#frames-and-units)
  first.
- This code also runs on the microcontroller: see the rules in
  [CONTRIBUTING.md](../CONTRIBUTING.md#code-style).
- Names carry their units: `_deg`, `_rad`, `_dps` (degrees per second), `_rps` (radians per
  second), `_g`, `_hz`, `_s`, `_us`.

## Tests

The tests are in [`tests/flight_core/`](../tests/flight_core), each file named after what it
tests. After building (see the [README](../README.md#building-and-testing)), run one group by its
tag:

```bash
build/host-debug/tests/flight_core_tests "[arming]"
```
