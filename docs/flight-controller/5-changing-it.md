# Changing it

Before you change the code:

- **Read [Frames, units and signs](1-conventions.md).** A wrong sign is the easiest bug to
  write here.
- **It also runs on the microcontroller,** so it keeps to the rules for that code in
  [CONTRIBUTING](https://github.com/benjaminrisbey/drone-project/blob/main/CONTRIBUTING.md#code-style).
- **If your change makes a page here wrong,** such as a default, a sign or an arming rule, fix
  the page in the same pull request.

## Where things are

| Folder | What's in it |
|---|---|
| `flight_core/include/fc/` | The headers: what the rest of the project uses |
| `flight_core/src/` | The code behind them |
| `flight_core/tests/` | The unit tests, each file named after what it tests |

Each stage of a step has a header of its own, listed on [How it works](index.md#one-step). The
others are what the stages are built from:

| Header | What it holds |
|---|---|
| `types.hpp` | What goes in and out of a step: `ImuSample`, `RcInput`, `MotorOutputs`, `Vec3` |
| `sticks.hpp` | `stick_demand()`: the sticks as a demand about each body axis |
| `interface.hpp` | `AttitudeCommand`: the tilt, yaw rate and throttle the angle loop flies |
| `quad_layout.hpp` | Where the motors sit and which way they spin |
| `vec3.hpp`, `quaternion.hpp` | Vector and quaternion maths |
| `math.hpp` | Degree and radian conversions |
| `version.hpp` | The library's version |

## Tests

After [building](https://github.com/benjaminrisbey/drone-project#building-and-testing), run the
unit tests from the repository's top folder, all of them or one group by its tag:

```bash
build/host-debug/tests/flight_core_tests
build/host-debug/tests/flight_core_tests "[arming]"
```

The tags say what each test is about: `[rc]`, `[mixer]`, `[rate controller]` and so on.

A change can pass every unit test and still fly badly. The simulator's tests catch that: they
fly the flight controller on the simulated quad, in acro, in angle mode and through a failsafe.
Run them with `build/host-debug/tests/sim_tests`, or everything with `ctest --preset host-debug`,
as CI does.
