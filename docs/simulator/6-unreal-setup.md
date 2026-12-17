# Setting up the Unreal simulator

From a computer that has never had the project on it to flying the quad, in order. Most steps link
to [the README](https://github.com/benjaminrisbey/drone-project/blob/main/sim/unreal/README.md),
which says more where you need it. The commands are for Linux, run from the repository's root
folder. The README has the Windows way to install, build and open it, but on Windows the game
doesn't read the radio yet, so the quad can't be flown there.

## 1. Install what it needs

- **Unreal Engine 5.9** (the preview for now).
  - Linux: download it from [unrealengine.com/linux](https://www.unrealengine.com/linux) and unzip
    it to `~/UnrealEngine/5.9-preview`. It takes about 80 GB.
  - Windows: install it from the Epic Games Launcher, along with Visual Studio 2022 and its
    "Game development with C++" workload. [More](https://github.com/benjaminrisbey/drone-project/blob/main/sim/unreal/README.md#install-the-engine).
- **Git** and **Git LFS**, because the levels are stored in Git LFS.
- **Python 3**, for the script that copies the scenery in.
- An up-to-date GPU driver with Vulkan (Linux).

## 2. Get the project

```bash
git clone https://github.com/benjaminrisbey/drone-project.git
cd drone-project
git lfs install
git lfs pull
```

## 3. Get the scenery: the Paragon pack

The Arena is built from Epic's free **Paragon: Agora and Monolith Environment** pack. It's
gigabytes, so it isn't in Git: each of us gets it from Fab with our own Epic account.

1. Claim the pack on
   [Fab](https://www.fab.com/listings/6f401fb5-88b5-41b4-bf1b-62321414e1f0). It's free.
2. In Unreal 5.9, make an empty project to receive it, called `FabStaging`, anywhere *outside*
   this repository. Add the pack to that project from Fab: use the Fab window in the editor, or
   the Epic Games Launcher.
3. Copy the pack into our project and check the copy, giving the path to `FabStaging`:

   ```bash
   python3 sim/unreal/Scripts/third_party.py copy --fab-staging "$HOME/Documents/Unreal Projects/FabStaging"
   python3 sim/unreal/Scripts/third_party.py check
   ```

   `check` should end with `All 2640 files there, the right size: Paragon.`
   [More](https://github.com/benjaminrisbey/drone-project/blob/main/sim/unreal/Content/ThirdParty/README.md).

## 4. Build

Close every Unreal editor first. The first build takes a minute or so:

```bash
~/UnrealEngine/5.9-preview/Engine/Build/BatchFiles/Linux/Build.sh DroneSimEditor Linux Development \
    -Project="$PWD/sim/unreal/DroneSim.uproject" -WaitMutex
```

It should end with `Result: Succeeded`. Build again whenever you pull new code.
[More](https://github.com/benjaminrisbey/drone-project/blob/main/sim/unreal/README.md#build).

## 5. Play

Run the game on its own, without the editor:

```bash
~/UnrealEngine/5.9-preview/Engine/Binaries/Linux/UnrealEditor "$PWD/sim/unreal/DroneSim.uproject" -game
```

Or open the editor and press **Play** (Alt+P):

```bash
~/UnrealEngine/5.9-preview/Engine/Binaries/Linux/UnrealEditor "$PWD/sim/unreal/DroneSim.uproject"
```

On a laptop with two GPUs, put `prime-run` in front of either command, so that it runs on the
NVIDIA GPU.

**The first start is slow.** Unreal compiles its shaders and builds the pack's meshes for your
computer, which can take ten minutes or more. While it builds the meshes, the window may stop
responding, and your desktop may offer to close it: choose **Wait**. Unreal keeps what it built,
so later starts take about a minute.

## 6. Fly

Plug the RadioMaster Boxer in over USB, or pair it over Bluetooth (ExpressLRS BLE Joystick).
Then:

- Put the throttle all the way down, and flip ARM on to arm. If ARM was already on when the game
  started, flip it off and on again.
- The HUD's top-left lines say whether the quad is armed, and if it won't arm, why not.
- Keys: **C** switches between the chase camera and FPV, **R** puts the quad back on its start,
  **Esc** then Alt+F4 quits the game.

[More](https://github.com/benjaminrisbey/drone-project/blob/main/sim/unreal/README.md#flying), and [the radio](https://github.com/benjaminrisbey/drone-project/blob/main/sim/unreal/README.md#the-radio).

## 7. Check it (optional)

These run all of Unreal's tests without opening a window. It takes a few minutes, longer the first
time:

```bash
~/UnrealEngine/5.9-preview/Engine/Binaries/Linux/UnrealEditor-Cmd "$PWD/sim/unreal/DroneSim.uproject" \
    -ExecCmds="Automation RunTests DroneSim+Project.Maps.PIE" -TestExit="Automation Test Queue Empty" \
    -unattended -nullrhi -nosplash -nosound
grep "Test Completed" sim/unreal/Saved/Logs/DroneSim.log
```

Every line should say `Result={Success}`, except one. `DroneSim.Core.AcroStepMatchesCatch2`
compares against numbers from the C++ build's own tests (ctest), and fails until you have
run those.
[More](https://github.com/benjaminrisbey/drone-project/blob/main/sim/unreal/README.md#check-it-without-opening-the-editor).
