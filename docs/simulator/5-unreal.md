# The Unreal simulator

The Unreal project flies the same quad in a real-looking scene: our own `flight_core` and
`sim_core`, as in the [raylib window](4-raylib-window.md),
on [the same fixed step](index.md#the-fixed-step). The game's one level, the Arena, is a free
Epic sample scene on water.

The code is in
[`sim/unreal/`](https://github.com/benjaminrisbey/drone-project/tree/main/sim/unreal). Its
[README](https://github.com/benjaminrisbey/drone-project/blob/main/sim/unreal/README.md) covers
[installing](https://github.com/benjaminrisbey/drone-project/blob/main/sim/unreal/README.md#install-the-engine),
[building](https://github.com/benjaminrisbey/drone-project/blob/main/sim/unreal/README.md#build),
[playing](https://github.com/benjaminrisbey/drone-project/blob/main/sim/unreal/README.md#open-it-and-press-play),
[the radio](https://github.com/benjaminrisbey/drone-project/blob/main/sim/unreal/README.md#the-radio),
[the tests](https://github.com/benjaminrisbey/drone-project/blob/main/sim/unreal/README.md#check-it-without-opening-the-editor),
[adding to the Arena](https://github.com/benjaminrisbey/drone-project/blob/main/sim/unreal/README.md#adding-to-the-arena)
and [what each file and folder is](https://github.com/benjaminrisbey/drone-project/blob/main/sim/unreal/README.md#whats-here).

!!! warning "It doesn't build from this repository yet"
    Its build files still use the paths of the layout it came from, and the fix needs a machine
    with Unreal. What's out of date:

    - `DroneSimCore.Build.cs` and the [wrappers](#our-libraries-in-unreal) look for our sources
      in old folders, and give no include path to `sim/core/include/sim` or
      `sim/unreal/bridge/include`, which our Unreal code includes by bare name (`"radio.hpp"`,
      `"unreal_frames.hpp"`).
    - `sim/unreal/cmake/UnrealWrappers.cmake`, which writes the wrappers, isn't in this
      repository's CMake build, and CI has no step for it. So the README's `unreal_wrappers`
      checks don't run, and nothing but an Unreal build catches a break of the
      [rules](6-changing-it.md) for code Unreal compiles.
    - `AcroStepTest.cpp`'s `NewestCodeFile()` looks in `sim/src` and `tests/sim`.
    - The README still says `unreal/...`, `tests/sim/` and `sim/models`, puts Catch2's numbers
      in `Saved/Catch2/` (they land in `build/<preset>/unreal/Saved/`), and describes
      `Scripts/make_arena_map.py`, which wasn't brought across: the Arena can't be rebuilt from
      this repository.

## Our libraries in Unreal

The `DroneSimCore` module compiles `flight_core` and `sim_core` from source: Unreal can't link what
CMake builds, as on Linux it brings its own clang and C++ library. In `Private/Generated/`, a
wrapper for each library `#include`s all its `.cpp` files, so each compiles as one file
([what that asks of our code](6-changing-it.md)).

**The game calls our code through one class, `FDroneSimulation`** (`Public/DroneSimulation.h`),
which wraps a [`sim::SimRunner`](3-using-it.md). In the editor each module is a library of its
own, and others can call only functions marked with its `_API` macro: ours aren't,
`FDroneSimulation` is. Our headers' types and inline functions work anywhere.

## The game module

`DroneSim` never moves the quad: it shows what the simulation did.

| Class | What it does |
|---|---|
| `UDroneSimSubsystem` | The step loop: each frame, before physics, it reads the radio and runs the steps due. The rest draw its [snapshot](3-using-it.md#each-frame) |
| `ADroneQuad` | The quad on screen, its turning props, and its cameras: the chase camera 2.5 m behind and 0.9 m up with a 60° vertical field of view, and the FPV camera 6 cm ahead of the middle with 80° |
| `ADroneSimPlayerController` | The keys: C changes the camera, R puts the quad back on the pad, disarmed |
| `ADroneSimHud` | The overlay: only what the pilot needs |
| `ADroneSimGameMode` | Every level's game mode: puts the quad, the keys and the overlay together |
| `UDroneSimSettings`, `URadioSettings` | Project Settings, under Game: the FPV camera's tilt, 0 to 60° (25° unless changed, when it's written to `Config/DefaultGame.ini`), and each radio's axes (`Config/DefaultRadio.ini`), where another radio goes |
| `FRadioSource` | The radio, read as a joystick through SDL3 on Linux (none on Windows yet), or a test's sticks. It takes the newest joystick `DefaultRadio.ini` lists, or failing that the newest that isn't a gamepad, and looks again every second |
| `ADroneMapCollision` | In each level, hands the simulation its collision, edges and flat-ground depth (by default 50 m out and 10 m down; in the Arena, the edges are 1,150 m out, where the water ends, and the flat ground is the water) |
| `FUnrealSurfaces` | That collision as [`sim::Surfaces`](2-what-it-hits.md#surfaces): whatever blocks the Drone collision channel |
| `FLevelTrees` | The trees and plants `ADroneMapCollision` lists by mesh path: wood is solid, leaves and bushes soft, grass flown through. Not in a packaged game |
| `ADroneWater` | The Arena's water out to the horizon |

## Our frames to Unreal's

Unreal works in centimetres with Z up; we work in metres, North-East-Down
([Axes](../flight-controller/1-conventions.md#axes)). With the pad at Unreal's origin and north
along its X,
[`unreal_frames.hpp`](https://github.com/benjaminrisbey/drone-project/blob/main/sim/unreal/bridge/include/sim/unreal_frames.hpp),
a header-only library in `bridge/`, mirrors z and turns metres into centimetres. CMake tests it
([`sim/tests/unreal/`](https://github.com/benjaminrisbey/drone-project/tree/main/sim/tests/unreal)).

## Tests

`DroneSim.Core.AcroStepMatchesCatch2` checks that Unreal's build of our code flies as CMake's
does, against 90 numbers `sim_tests` saves from six acro steps. For now they land in
`build/<preset>/unreal/Saved/`, not `sim/unreal/Saved/`, so the test fails until the file is
copied across. The others check the game, in `TestField` (an empty test level) or the
Arena, and the radio code.

## What Git keeps

- **Unreal's assets, in Git LFS** (`sim/unreal/.gitattributes`): run `git lfs install` once, and
  `git lfs pull` if you cloned before that.
- **Not the Paragon pack:** the Arena is built from Epic's free Paragon pack, several gigabytes,
  which each of us gets from Fab, Epic's asset store. `Scripts/third_party.py` copies it into
  `Content/ThirdParty/`, which Git ignores
  ([how](https://github.com/benjaminrisbey/drone-project/blob/main/sim/unreal/Content/ThirdParty/README.md)).
  Without it, the Arena's tests skip.
