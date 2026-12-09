# How the simulator works

The simulator is one physics library, `sim_core`, and two windows onto it: the raylib window, for
tuning and checking the flight controller, and the Unreal game, the good-looking one. In both, and
in the tests, the real [flight controller](../flight-controller/index.md) flies the simulated
quad, compiled in and called every step, so what we tune in the simulator is what flies. A
[test](https://github.com/benjaminrisbey/drone-project/blob/main/sim/tests/test_controller_in_sim.cpp)
checks that a second copy of the controller, fed the same readings, sends the same motor commands
step for step.

The code is in
[`sim/core/`](https://github.com/benjaminrisbey/drone-project/tree/main/sim/core),
[`sim/raylib/`](https://github.com/benjaminrisbey/drone-project/tree/main/sim/raylib) and
[`sim/unreal/`](https://github.com/benjaminrisbey/drone-project/tree/main/sim/unreal), and the
tests in [`sim/tests/`](https://github.com/benjaminrisbey/drone-project/tree/main/sim/tests).

## One step

```mermaid
flowchart TD
    quad["The quad"] --> imu["IMU model"]
    imu -->|IMU sample| fc["Flight controller, through the link"]
    sticks["Sticks"] --> fc
    fc -->|4 motor commands| motors["Motors"]
    motors -->|4 thrusts| body["Body, on the ground or a floor"]
    body --> foliage["Foliage"]
    foliage --> map["Collisions with the map"]
    map --> next["The quad, 1 ms later"]
```

| Stage | What it does | Header |
|---|---|---|
| [IMU model](1-the-quad.md#the-imu) | Reads the quad's motion as a real gyro and accelerometer would, bias and noise included | `imu_model.hpp` |
| [Flight controller](3-using-it.md#the-link-to-the-flight-controller) | `flight_core` itself, behind an `FcLink`: the IMU sample and the sticks in, four motor commands out | `fc_link.hpp` |
| [Motors](1-the-quad.md#the-motors) | Each rotor's speed follows its command with a lag; thrust goes with speed squared, less as the quad climbs | `motor.hpp` |
| [Body](1-the-quad.md#the-body) | Thrust, drag and gravity move and turn the quad, which stands on the flat ground or a floor (within 45° of level) | `quad.hpp` |
| [Foliage](2-what-it-hits.md#foliage) | Slows and shakes the quad in leaves and bushes | `foliage.hpp` |
| [Collisions](2-what-it-hits.md#on-contact) | Pushes the quad out of anything in the map it has flown into, and bounces it off | `world.hpp`, `surfaces.hpp` |

`step()`, in `simulation.hpp`, runs these in order. A window runs the steps through a `SimRunner`,
in `sim_runner.hpp`: see [each frame](3-using-it.md#each-frame).

## The fixed step

Every step is exactly 1 ms, the flight controller's own loop time: 1,000 steps a second whatever
the frame rate, so 16 or 17 a frame at 60 frames a second. See
[the fixed step](3-using-it.md#the-fixed-step).

## The two windows

| | [The raylib window](4-raylib-window.md) | [The Unreal simulator](5-unreal.md) |
|---|---|---|
| For | Tuning and checking `flight_core`, with its numbers on screen | Flying in a real-looking scene, seen from behind or from the quad's own camera (FPV) |
| Runs | Natively, not in the dev container; CMake builds it. Its radio mappings are for Linux so far | Unreal Engine 5.9; it reads the radio only on Linux so far |
| Map | Six hoops on flat ground, made in code as a `World` of triangles: no [edges](2-what-it-hits.md#edges), [floors](2-what-it-hits.md#floors) or [foliage](2-what-it-hits.md#foliage) | The Arena, a downloaded sample scene on water: the level's own collision, with floors, foliage and edges 1,150 m out, past which the quad goes back to its start |

## Worth knowing

- **Nothing crashes.** The quad bounces off whatever it hits and flies on. A hit that would have
  crashed a real quad is only reported: the raylib window shows it for 3 s, the Unreal game not
  at all ([hard hits](2-what-it-hits.md#hard-hits)). Leaving the Arena's edges puts the quad back
  on the pad, and the Unreal game says so for 3 s.
- **No radio, no flying.** No key flies the quad. With no radio the link counts as lost, so the
  quad won't arm ([the radio](3-using-it.md#the-radio)).
- **The noise repeats.** The IMU's noise and the foliage shake come from our own seeded random
  numbers: the same flight gets the same noise every run, and the draws match on Linux and
  Windows ([the IMU](1-the-quad.md#the-imu)).
- **The Unreal project doesn't build from this repository yet.** Its build files still use the
  paths of an older folder layout: see [The Unreal simulator](5-unreal.md).

## The pages

- **[The simulated quad](1-the-quad.md):** the model, and how far to trust it.
- **[What the quad hits](2-what-it-hits.md):** maps, floors, foliage and hard hits.
- **[Using it in code](3-using-it.md):** driving the simulation from a window or a test.
- **[The raylib window](4-raylib-window.md):** how it's built, and where to change it.
- **[The Unreal simulator](5-unreal.md):** the Unreal project, and how it builds our libraries.
- **[Changing it](6-changing-it.md):** the rules, where things are, and the tests.
