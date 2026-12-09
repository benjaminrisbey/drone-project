# Changing it

Before you change the code:

- **`sim_core` has no window, joystick or engine code in it,** because both windows and the
  tests run it. What only one window needs goes in `sim/raylib/` or `sim/unreal/`. Code in
  `sim/unreal/Source/` uses Unreal's names (`ADroneQuad`, `FVector`, `int32`), as its tools
  expect; its `.clang-tidy` turns the repository's naming check off there.
- **Unreal compiles all of `sim_core`'s `.cpp` files as one file**
  ([why](5-unreal.md#our-libraries-in-unreal)), so no two of them may define the same file-local
  name (in an anonymous namespace, as `static` or as a namespace-scope `const`), and a `#define`
  in one reaches the files after it.
- **Unreal compiles `sim_core` without RTTI, and without exceptions outside the editor,** so no
  `dynamic_cast`, `typeid`, `try` or `throw`. A `try` that works in
  the editor breaks the packaged game.
- **Adding a `.cpp` file to `sim_core` or taking one out** means changing
  [Unreal's wrapper](https://github.com/benjaminrisbey/drone-project/blob/main/sim/unreal/Source/DroneSimCore/Private/Generated/sim_core.cpp)
  by hand for now: see the warning on [The Unreal simulator](5-unreal.md).
- **Nothing checks the one-file and no-RTTI, no-exceptions rules yet.** Until the Unreal build works from this
  repository ([the warning](5-unreal.md)), neither CMake nor CI compiles `sim_core` the way
  Unreal does, so a break shows only in an Unreal build.
- **Unreal code includes `sim_core`'s headers after its own,** so they can't use a name Unreal
  defines as a macro, such as `check`, `verify` or `PI`.
- **Use our own random numbers,** `sim::Random`: the standard library's distributions turn the
  same seed into different numbers on GCC and MSVC, and the tests must come out the same on CI's
  Linux and Windows.
- **If your change makes a page here wrong,** fix the page in the same pull request.

## Where things are

| Folder | What's in it |
|---|---|
| `sim/core/include/sim/` | `sim_core`'s headers: what the windows and the tests use |
| `sim/core/src/` | The code behind them |
| `sim/raylib/` | [The raylib window](4-raylib-window.md) |
| `sim/unreal/` | [The Unreal project](5-unreal.md), with `bridge/`, the one part CMake tests |
| `sim/tests/` | `sim_tests` and the helpers its files share |
| `sim/tests/raylib/`, `sim/tests/unreal/` | Tests of each window's frame conversions |

Each stage of a step has a header of its own, listed on
[How the simulator works](index.md#one-step). `Quad`, the body and its four motors stepped
together, is in `motor.hpp`, not `quad.hpp`. The other headers run the steps or feed them:

| Header | What it holds |
|---|---|
| `sim_runner.hpp` | `SimRunner`, which runs the steps for a window |
| `step_clock.hpp` | `StepClock`, `kStepDt` and `kMaxFrameTime`: [the fixed step](3-using-it.md#the-fixed-step) |
| `simulation.hpp` | `SimState`, which holds everything a step moves on, and `step()` |
| `radio.hpp` | `rc_input_from_axes()` and `AxisLayout` |
| `random.hpp` | `Random`, our own random numbers |
| `rate_counter.hpp` | `RateCounter` |

## Tests

`sim_tests` tests each part on its own, and flies the real flight controller on the simulated
quad as a pilot would. To write one, start from the helpers on
[Using it in code](3-using-it.md#in-tests).

After [building](https://github.com/benjaminrisbey/drone-project#building-and-testing), run them
from the repository's top folder, all of them or one group by its tag:

```bash
build/host-debug/tests/sim_tests
build/host-debug/tests/sim_tests "[angle mode]"
```

| Tests | Tags |
|---|---|
| Flights | `[acro]`, `[angle mode]`, `[failsafe]`, `[estimate]`, `[filtered loop]`, `[controller_in_sim]` |
| Hitting things, alone and in flight | `[bounce]`, `[floors]`, `[foliage]` |
| The other parts | Named after the part: `[quad]`, `[motor]`, `[imu]`, `[mixer on quad]` and so on |
| The windows' frames | `[to_screen]` (raylib), `[unreal_frames]` (Unreal) |

`ctest --preset host-debug` runs them with every other test, as CI does. `[unreal]` marks the acro
test that saves the numbers [Unreal's automation test](5-unreal.md#tests) checks its build against.
