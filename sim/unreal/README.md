# Simulator in Unreal Engine

The simulator with Unreal Engine drawing the world: the quad flying round a real scene, to show
the project off at the end of a demonstration. Testing and data stay in the raylib window
(`sim/raylib/`), which is light enough for any machine. The physics and the flight controller are
our own C++ from `sim/core/` and `flight_core/`, the files the raylib window is built from,
stepped 8000 times a second at any frame rate; Unreal shows the result and reads the radio.

**Status:** the quad flies in the Arena, the game's one level: Epic's Paragon sample scene on water
that runs out to the horizon. The quad turns its props at the rotor speeds, two cameras follow it,
and the Boxer flies it as a joystick over USB or Bluetooth. Automation tests check that Unreal's
build of our libraries flies exactly as CMake's does, and that the game shows what they compute.
The screen shows only what the pilot needs, and there are no menus or settings.

New here? [The setup guide](../../docs/simulator/6-unreal-setup.md) goes from a fresh install to
flying, step by step.

## Install the engine

We all use **Unreal Engine 5.9**: the preview for now, then 5.9.0 once it's out, all moving at
once. `DroneSim.uproject` names the version, so the editor knows which engine opens it.

**Linux.** Download the 5.9 Linux build from
[unrealengine.com/linux](https://www.unrealengine.com/linux) (sign in with an Epic account) and
unzip it to `~/UnrealEngine/5.9-preview`; the commands below assume that folder. It takes about
80 GB. It brings its own compiler and C++ library, so Unreal needs nothing else installed except
your GPU's Vulkan driver. On a laptop with two GPUs, start the editor on the NVIDIA one with
`prime-run`.

**Windows.** In the Epic Games Launcher: Unreal Engine, Library, the **+** next to Engine
Versions, 5.9, Install. Unreal builds our code with Visual Studio 2022 (17.14) or 2026: install
the "Game development with C++" workload and the Windows 11 SDK (10.0.26100). Unreal checks the
compiler when it builds and says if it won't take yours; the versions it takes are in the engine's
`Engine/Config/Windows/Windows_SDK.json`.

**Git LFS**, on both: `sudo pacman -S git-lfs` on Arch, `git-lfs` in your packages on NixOS. Git
for Windows already has it.

## Get the project

Levels and other assets are stored in Git LFS. Once, in your clone:

```bash
git lfs install   # sets up the hooks that send the assets to GitHub when you push
git lfs pull      # only if you cloned before installing Git LFS: fetches the real files
```

## Build

On Linux, from the repository root (a minute or so the first time, and again after changing
anything in `Source/` or in our libraries):

```bash
~/UnrealEngine/5.9-preview/Engine/Build/BatchFiles/Linux/Build.sh DroneSimEditor Linux Development \
    -Project="$PWD/sim/unreal/DroneSim.uproject" -WaitMutex
```

Close the editor first. Unreal notices any editor running from the same engine, even one open on
another project, and builds for a hot reload instead: the libraries get names like
`libUnrealEditor-DroneSimCore-0001.so`, and the 5.9 preview stops with
`Failed to open file ...importstub.rsp`. To build while an editor is open on another project, add
`-NoHotReloadFromIDE`.

On Windows, open the project (below): it says the `DroneSim` and `DroneSimCore` modules are
missing and offers to build them. Say yes. Or build from PowerShell, in the repository root:

```powershell
& "C:\Program Files\Epic Games\UE_5.9\Engine\Build\BatchFiles\Build.bat" DroneSimEditor Win64 `
    Development -Project="$PWD\sim\unreal\DroneSim.uproject" -WaitMutex
```

## Open it and press Play

The Arena is Epic's Paragon sample scene, which isn't in Git: add the Paragon pack to
`Content/ThirdParty/` first (the README there says how). Without it, the level has no scenery.

On Linux, from the repository root:

```bash
~/UnrealEngine/5.9-preview/Engine/Binaries/Linux/UnrealEditor "$PWD/sim/unreal/DroneSim.uproject"
```

or, in the editor's project browser, **Browse** and pick `sim/unreal/DroneSim.uproject`. On Windows,
double-click `sim\unreal\DroneSim.uproject`.

The first time, the editor compiles shaders for a few minutes (a counter at the bottom right). It
opens on the Arena. Press **Play** (the green arrow in the toolbar, or Alt+P) and you watch the
quad on its start in the chase view, from behind and above it; Esc stops. When you close the editor,
`git status` should be clean. If it isn't, Unreal has changed a setting or an asset, and the
change needs a look before anyone commits it.

To play it without the editor (Esc, then Alt+F4, to quit):

```bash
~/UnrealEngine/5.9-preview/Engine/Binaries/Linux/UnrealEditor "$PWD/sim/unreal/DroneSim.uproject" -game
```

The quad starts on the scene's own start, facing north. It hits the ruins, the rocks and the
trees' wood, as you see it: trunks, branches, stumps and fallen logs. The trees' leaves, and the
ferns, flowers, heather and bushes, are soft: the quad pushes through them, slowed the more the
faster it goes, and shaken a little, but never stopped. It flies through the grass and
the dead leaves. It lands on the water as on the ground. The map is all the water there is:
only where the water ends, 1150 m from the start each way, does the quad go back to the start,
disarmed, as R would put it: switch ARM off and on to fly again.

The trees' wood and leaves are read from their meshes' triangles as play begins. A packaged game
can't read a mesh's triangles unless the mesh allows it (Allow CPU Access), so there the trees
would stop nothing and slow nothing. The game is flown from the editor build, with `-game` as
above.

## Flying

Fly with the Boxer (next section): throttle down and ARM off while the gyro calibrates, a second
and a half after Play, then ARM on. MODE picks angle mode when it's down and acro in the middle or
up, as Betaflight is set up on the real quad. Nothing crashes the quad: it
bounces off whatever it hits, a hard landing too, and flies on. The screen shows only what the
pilot needs, at the top left: that there's no radio, armed or not and what stops it arming, the
mode. The line at the bottom lists the two keys:

| Key | What it does |
|---|---|
| **C** | The camera: chase, FPV |
| **R** | Start again: the quad back on its start, disarmed |

Pausing and the counters are for testing, so they stay in the raylib window. Whatever the frame
rate, the simulation runs 8000 steps a second.

The FPV camera looks 25 degrees up from the quad's level; change that in Project Settings, Game,
Drone Simulator, even while flying (it's saved in `Config/DefaultGame.ini`). Nothing blurs as the
quad moves: motion blur is off, and Project Settings, Engine, Rendering, Default Settings, Motion
Blur turns it on to try.

The mouse stays free: its cursor shows over the game, which never keeps it in the window or locks
it there. Click in the game to give it the keys.

Unreal never moves the quad itself. Every frame, before physics, `UDroneSimSubsystem` reads the
radio and runs the steps the frame paid for; everything on screen is drawn from the snapshot it
keeps, converted to Unreal's frames by `sim::to_unreal()`.

## The radio

The game reads the Boxer as a joystick: over USB (plug it in and pick USB Joystick on the radio's
screen), or over Bluetooth, with its ExpressLRS module's BLE Joystick mode paired with the
computer. Until the game finds it, the top line on the screen says `no radio` and how to connect
it.

Which axis is which stick or switch comes from `Config/DefaultRadio.ini` (Project Settings, Game,
Radio shows the same), one entry for each radio and way of connecting it: over USB the channels
come in turn, over Bluetooth in another order, roll, pitch, ARM, throttle, yaw, MODE. A joystick
the file doesn't list is read with its first entry's axes, and a gamepad is never taken for the
radio. Turning the axes into sticks stays in `sim_core`.

On Linux the game reads the radio through SDL3, the copy Unreal already runs for its windows and
gamepads (`Source/DroneSim/Private/RadioSource.cpp`). On Windows there's no radio: it needs
our own copy of SDL3. Keep the game's window in front while you fly: SDL ignores a stick
moving away from centre while another program has the keyboard.

## Check it without opening the editor

Unreal's own test opens the start-up level, the Arena, and presses Play, with no window:

```bash
~/UnrealEngine/5.9-preview/Engine/Binaries/Linux/UnrealEditor-Cmd "$PWD/sim/unreal/DroneSim.uproject" \
    -ExecCmds="Automation RunTests Project.Maps.PIE" -TestExit="Automation Test Queue Empty" \
    -unattended -nullrhi -nosplash -nosound
grep "Test Completed" sim/unreal/Saved/Logs/DroneSim.log
```

`Result={Success}` is a pass. Go by that line, not the exit code: on Linux the editor exits with 1
even when the test passes.

`DroneSim.Core.AcroStepMatchesCatch2` checks that Unreal's build of our libraries flies exactly
as CMake's does. It flies the six acro step responses from `sim/tests/acro_step.hpp` and compares
90 numbers (overshoot, settling time, and where each step leaves the quad) with the ones Catch2
got from CMake's build. ctest saves Catch2's numbers in the project's `Saved/Catch2/acro_step.txt`,
where the test reads them, so run it first:

```bash
cmake --build --preset host-debug && ctest --preset host-debug
~/UnrealEngine/5.9-preview/Engine/Binaries/Linux/UnrealEditor-Cmd "$PWD/sim/unreal/DroneSim.uproject" \
    -ExecCmds="Automation RunTests DroneSim.Core" -TestExit="Automation Test Queue Empty" \
    -unattended -nullrhi -nosplash -nosound
grep -E "Test Completed|Compared" sim/unreal/Saved/Logs/DroneSim.log
```

Each number has a small tolerance, in case two compilers round the last bit differently, but on
Linux all 90 come out identical. A bigger difference means Unreal's build of our code is wrong,
not the physics. If the test warns that our code changed after Catch2 saved its numbers, run
ctest again.

The rest of our tests check the game itself, and the radio without a radio. To run all of ours
and Unreal's at once:

```bash
~/UnrealEngine/5.9-preview/Engine/Binaries/Linux/UnrealEditor-Cmd "$PWD/sim/unreal/DroneSim.uproject" \
    -ExecCmds="Automation RunTests DroneSim+Project.Maps.PIE" -TestExit="Automation Test Queue Empty" \
    -unattended -nullrhi -nosplash -nosound
grep "Test Completed" sim/unreal/Saved/Logs/DroneSim.log
```

| Test | What it checks |
|---|---|
| `DroneSim.FirstFlight.StepsPerSecond` | 8000 steps a second with the frame rate held at 30, 60 and 144, and with no limit |
| `DroneSim.FirstFlight.QuadShowsTheSnapshot` | In flight, the quad stands and faces as the simulation has it, in Unreal's frames; each prop sits at its motor, stands still while the simulation is paused and turns again when it runs on; each camera looks from where it should |
| `DroneSim.FirstFlight.LeavingTheMap` | Flown east past the map's edge, the quad goes back on the pad, disarmed, and stays disarmed until ARM goes off and on |
| `DroneSim.FirstFlight.Keys` | C and R do their jobs, pressed through the player's input |
| `DroneSim.FirstFlight.Overlay` | The screen says only what the pilot needs: no radio, armed or not and what stops it arming, the mode; dropped from 6 m, the quad hits the ground hard enough to have crashed a real quad and bounces, and the screen stays as it was |
| `DroneSim.LevelCollision.GateBar` | With Unreal's collision (`FUnrealSurfaces`), a gate's bar, a box the test places, bounces the quad back at 2 m/s and at 4 m/s, leaving it where the sums say, and only the hit at 4 m/s is reported as one that would have crashed a real quad |
| `DroneSim.LevelCollision.SameContacts` | Beside and under a gate's bars, Unreal's collision finds the overlap the sums give: the ball's radius less its gap from the face, straight out from the face, and the same along the diagonal off an edge |
| `DroneSim.LevelCollision.Floors` | Dropped onto a roof, gently or from 2 m, the quad bounces and comes to rest on it, the drop from 2 m reported as a hard hit on a floor; on a 30 degree slope it bounces a few centimetres down and sits there without sliding; and it falls through a box set to ignore the Drone channel |
| `DroneSim.LevelCollision.Plants` | On a tree and plants made for the test, a tree's wood is its triangles as drawn: a trunk or a stick stops or bounces off the quad thrown at it, never letting it through, and lets one by that misses; a twig among the leaves doesn't; the leaves and a bush slow the quad dropped or thrown through them, which gets through, having hit nothing hard; grass changes nothing |
| `DroneSim.Arena.SitsOnStart` | The quad starts on the scene's own start and stays there, on the ground, with the level's own collision as its map |
| `DroneSim.Arena.WoodAndLeaves` | The scene's trees and plants ignore the Drone channel; the trees' wood is where Unreal's own traces find bark, and a pine's trunk, a pine's branch and a fallen log each stop or bounce off the quad thrown at them; the trees' leaves, the bushes, ferns, flowers and heather are soft, not the grass or the dead leaves; dropped through a hill tree's crown, the quad falls out underneath, slowed, having hit nothing hard |
| `DroneSim.Radio.LayoutsFromConfig` | `DefaultRadio.ini`'s axes for the Boxer over USB and over Bluetooth, and for a joystick it doesn't list |
| `DroneSim.Radio.UsbAndBluetoothFlyTheSame` | The same sticks give the same input either way |
| `DroneSim.Radio.SdlJoysticks` | (Linux) SDL's virtual joysticks stand in for the Boxer: over USB, then over Bluetooth, unplugged, and next to a gamepad; and a joystick the file doesn't list |

The flight and collision tests play the test field with sticks they set themselves, about a minute
in all. The game never shows the test field: it's the tests' own level, empty and in Git, so they
run without the Paragon pack, and each puts in the boxes or meshes it needs. The Arena's tests need
the pack, and skip with a warning without it. The radio tests need no radio; with a radio or
gamepad plugged in, `SdlJoysticks` skips the checks that need none.

## Flying it with the Boxer: a checklist

The tests can't hold the sticks. After changing the game or the radio, fly it:

- [ ] **Over USB:** plug the Boxer in and pick USB Joystick. The `no radio` line goes.
- [ ] Throttle down, ARM off: `calibrating the gyro: keep still`, then
      `ARM on, throttle down, to arm`. ARM on: `armed`.
- [ ] Every stick moves the quad the right way, in each camera view: roll right banks right, pitch
      forward dips the nose and flies forward, yaw right turns it clockwise seen from above,
      throttle up climbs.
- [ ] **Angle mode** (MODE down; the screen says which mode it gives): take off and hover, then let go of
      the right stick, and the quad levels itself. Full roll or pitch leans it 55 degrees and no
      further. Fly round the ruins in the chase view.
- [ ] **Acro mode** (MODE in the middle): the sticks set rotation rates, and with them centred the quad holds its
      attitude. Roll and flip it, and fly between the trees in FPV.
- [ ] In FPV, the camera's tilt (Project Settings, Game, Drone Simulator) changes the view at once.
- [ ] **Over Bluetooth:** pair the module's BLE Joystick and pull the USB cable. Everything above
      flies the same. Above all, the throttle is on the throttle stick, not on ARM.
- [ ] Switch the radio off in a hover: `radio link lost: levelling, motors off in ...`, and the quad
      comes down, disarmed.
- [ ] Fly past an edge: `Left the map: back on the pad`, disarmed; ARM off and on to fly again.
- [ ] Fly into the ruins fast, and land hard: the quad bounces off and flies on, and nothing on the
      screen says so. R puts it back on its start, disarmed.
- [ ] Fly into a trunk, a big branch and a fallen log: each bounces the quad off. Fly through a
      tree's leaves and a bush: the quad slows and shakes a little, and gets through.
- [ ] Close the editor: `git status` is clean.

## What's here

| Path | What it is |
|---|---|
| `DroneSim.uproject` | The project: the engine version, our modules, the plugins it uses |
| `Source/DroneSim/` | The game module: the step loop (`UDroneSimSubsystem`), the quad and its cameras (`ADroneQuad`), the keys (`ADroneSimPlayerController`), the screen (`ADroneSimHud`), the radio (`RadioSource`), the map's surfaces (`ADroneMapCollision`), the Arena's water (`ADroneWater`), and their tests (`Private/Tests/`) |
| `Source/DroneSimCore/` | Our own libraries built by Unreal (`Private/Generated/`), the one class the game calls them through (`FDroneSimulation`), and the automation test that checks them (`Private/Tests/`). Below |
| `Source/*.Target.cs` | What can be built: `DroneSimEditor` (the editor with our code) and `DroneSim` (the simulator on its own) |
| `Config/` | Project settings: the start-up level, the renderer, the FPV camera's tilt (`DefaultGame.ini`), the radios (`DefaultRadio.ini`) |
| `Content/Maps/` | Levels: `Arena`, the game's one level, with `Arena_Islet`, which it streams in, and `TestField`, the tests' own |
| `Content/Quad/` | The quad's model, with its materials |
| `Scripts/` | `third_party.py`, which copies in the pack from Fab and checks it |

## What Git keeps

Unreal's assets (`.uasset`, `.umap`) are binary, so they go in Git LFS (`.gitattributes`): the
repository stays small, and Git never tries to merge them as text. Nobody can merge two versions of
one binary file either, and each level is one file, so two of us can't change the same level at
once.

Git ignores (`.gitignore`) what Unreal builds and caches (`Binaries/`, `Intermediate/`, `Saved/`,
`DerivedDataCache/`), the IDE project files it generates, and downloaded packs.

## Downloaded packs

Packs from Fab stay out of Git: they're gigabytes each, and their licence lets us use them in what
we make, not share their files. The one the game uses is Paragon. Each of us adds it free from our
own Fab account into `Content/ThirdParty/`, which Git ignores, and the Arena refers to it there.
`Content/ThirdParty/README.md` says what the pack is and how to copy it in and check it.

## Code

C++ in `Source/` uses Unreal's names and types (`AActor`, `UObject`, `FVector`, `int32`,
`TArray`), as the engine and its tools expect, so the `.clang-tidy` here turns off the
repository's naming check. The layout still comes from the repository's `.clang-format`, through
pre-commit.

## Our libraries in Unreal

The `DroneSimCore` module builds `flight_core` and `sim_core` with Unreal's compiler, from the
same `.cpp` files as CMake. Unreal can't link the libraries our CMake builds: on Linux it brings
its own clang and C++ library. Instead, `Source/DroneSimCore/Private/Generated/` has a wrapper
for each library, `flight_core.cpp` and `sim_core.cpp`, that `#include`s all of the library's
`.cpp` files. CMake writes them from the libraries' source lists (`cmake/UnrealWrappers.cmake`).
After adding a file to either library or taking one out, run

```bash
cmake --build --preset host-debug --target unreal_wrappers
```

and commit what changed in `Private/Generated/`. CI fails if the committed wrappers don't match
the libraries' source lists.

Unreal compiles each library as one file, which our code has to allow for:

- **No two of a library's `.cpp` files can define the same file-local name** (in an anonymous
  namespace, or `static`): in one file, they clash. CMake compiles the wrappers the same way on
  every build (the `unreal_wrappers_objects` target), so a clash shows up there, without Unreal.
- **No exceptions or RTTI.** Unreal builds without RTTI, and its games without exceptions (the
  editor turns them on). CMake compiles the wrappers without either, so a `try` or a
  `dynamic_cast` fails there first.
- **Unreal's warnings apply**, among them `-Wshadow` and `-Wundef`, as errors.

Our `.cpp` files include no Unreal headers. Unreal code includes our headers between
`THIRD_PARTY_INCLUDES_START` and `THIRD_PARTY_INCLUDES_END`, which turns Unreal's extra warnings
off for them, but Unreal's macros (`check`, `verify`, `PI` ...) are still defined there, so our
headers can't use those names.

**Only code in `DroneSimCore` can call our functions.** The editor builds each module as a
library of its own, and only functions marked with a module's `_API` macro can be called from
another module; ours aren't. Other modules can include our headers and use their types and
inline functions. A call from another module into our `.cpp` files doesn't link on Windows, and
on Linux it's worse: it builds, the editor loads it, and the editor dies with
`symbol lookup error` the first time the call runs. So the game module calls our code through
one class in `DroneSimCore` that is marked for it, `FDroneSimulation`
(`Public/DroneSimulation.h`): the simulation's runner, the map's surfaces, the sticks from the
radio's axes, and the few other things the game needs from our `.cpp` files. Other modules still
use our types and inline functions directly, such as `sim::to_unreal()`, which converts every
position and attitude the game draws.

## The levels and the models

- `Content/Maps/Arena` is the game's one level, which the editor opens on and the game starts in
  (`Config/DefaultEngine.ini`): Epic's Paragon sample scene streamed in as it comes, the water
  round it out to the horizon (`ADroneWater`), and `ADroneMapCollision`, which hands the
  simulation the scene's own collision, sorting the trees, whose wood it hits and whose leaves are
  soft, from the plants, soft all through, and the grass it flies through. A Python script run
  inside the editor, `make_arena_map.py`, made it, but the script isn't in Git: change the level
  by hand in the editor (*Adding to the Arena*, below).
- `Content/Maps/TestField`, the tests' own level, was made by hand in the editor, and isn't a
  World Partition level: a player start at the origin, and an `ADroneMapCollision` with the edges
  100 m from the pad each way and the flat ground at the pad's height. There's nothing in it to
  hit.
- The models in `Content/Quad` are imported by hand, through Interchange's glTF importer:
  `SM_Quad`, the quad without its props, and `Prop_001` to `Prop_004`, its props in Betaflight's
  motor order, each with its origin at its hub, where `ADroneQuad` turns it. Unreal's glTF import
  leaves a model facing -Y, so an import turns it a quarter turn about Z (yaw +90 degrees), to
  face north (+X). No collision and no Nanite. `Content/Quad` holds a quad made in Blender.

Unreal draws nothing nearer the camera than 1 cm (`NearClipPlane` in `Config/DefaultEngine.ini`;
its own default is 10 cm): on the pad, the FPV camera is 2 cm off the ground.

## Adding to the Arena

The Arena is four levels loaded together: `Arena` and `Arena_Islet`, ours, and the pack's
`ParagonSample` and `ParagonSample_Daylight`, which `Arena` streams in as they come. These rules
keep the game and its tests working:

- **Where pieces are saved.** New pieces go in `Arena_Islet`, or in a new level of ours in
  `Content/Maps` that `Arena` streams in, Always Loaded; `Arena` is then saved too, as it lists
  the level. That level is made current before anything is placed (Window, Levels, right-click,
  Make Current), and the Foliage brush has Place in Current Level ticked. The pack's own levels
  and assets, everything under `Content/ThirdParty`, are never saved: when the editor offers to
  save one, the answer is Don't Save.
- **Trees.** Any tree from the pack's `KiteDemo/Environments/Trees` and
  `ParagonProps/Agora/Trees` works: the collision takes every mesh under those two folders for a
  tree, its wood hit and its leaves soft. `DroneSim.Arena.WoodAndLeaves` throws the quad at six of
  them by name, so the Arena keeps at least one of each: `ScotsPine_01`, `ScotsPineTall_01`,
  `HillTree_Tall_02`, `Tree_Stump_01`, `SM_FlowerTree_01` and `SM_Vegetation_Debris_002`, a fallen
  log.
- **Plants.** Every mesh under `KiteDemo/Environments/Foliage` is a plant, soft all through, but
  those in its `Grass` and `Leaves` folders, which the quad flies through. A plant from anywhere
  else is solid.
- **What stays out of a level.** No player start, lights, reflection captures or volumes, and no
  water: the scene's water and the Arena's stay as they are. Every piece is Static (Details,
  Mobility): the trees and plants are sorted once, as play begins. Everything stays inside the
  map's edges, 1150 m from the start each way, where the water ends.
- **The water's height.** The water's surface is 155.68 cm below the start: Location Z = -155.68
  in Details. It's the flat ground the quad lands on, so land rises through it.
- **Checking the work.** With the editor closed, `git status --short` lists only the levels meant
  to change, and `python3 sim/unreal/Scripts/third_party.py check` ends `the right size`: Git ignores
  the pack, so only the sizes show a pack file saved by mistake. Then the tests (*Check it without
  opening the editor*, above) all pass, and a flight with `-game` shows the new pieces as the game
  draws them: the editor draws the water differently.
