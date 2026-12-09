# Using it in code

For whoever calls the flight controller: the simulators today, the firmware next.

```cpp
#include <fc/flight_controller.hpp>

fc::FlightController controller; // with the default settings, fc::Config

// Every step, 1,000 times a second:
const fc::MotorOutputs motors = controller.update(imu, rc, 0.001F);
```

In CMake, link `drone::flight_core`. `update()` never allocates memory, throws or waits, so it
can run inside the firmware's control loop.

## What goes in

| Argument | What it holds |
|---|---|
| `fc::ImuSample imu` | `gyro_dps` and `accel_g` in the [body frame](1-conventions.md#axes), and the time `t_us`. Give the gyro as it's read: the calibration takes its bias off |
| `fc::RcInput rc` | `roll`, `pitch` and `yaw` from -1 to +1 and `throttle` from 0 to 1, after stick shaping; `arm_switch`; `mode`; `link_ok`. (`rth_switch` isn't used) |
| `float dt` | Seconds since the last step |

## What comes out

- **`fc::MotorOutputs`:** four commands from 0 to 1, in [motor order](1-conventions.md#motors).
  All four are 0 unless armed, and while armed none is below `motor_idle`.
- **`controller.state()`:** what the step saw and decided, for a display, telemetry or a log.
  It has whether the quad is armed and what's stopping it, the mode flown, the attitude estimate,
  the rates aimed for, each PID term and the motor commands.

## The caller's jobs

1. **Call `update()` every step,** with the real time since the last one. The gyro filter is set
   up for the step in `Config::loop_dt`, 1 ms.
2. **Keep the quad still for the first second.** The gyro calibrates then, and nothing arms
   until it has.
3. **Shape the sticks first** with `fc::stick_to_command()` from `rc.hpp`. The simulator uses a
   deadband of 0.03 and an expo of 0.7.
4. **Clear `link_ok` when the radio link is lost.** [Failsafe](4-arming-and-failsafe.md#failsafe)
   depends on it.
5. **Tune in flight with `set_config()`.** It takes new rates, angle-loop settings and gyro
   cut-off, and the controllers keep what they've built up. Everything else in the
   [settings](3-settings.md) is fixed when the controller is made.
