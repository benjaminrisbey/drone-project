# drone-project

A quadcopter whose flight-controller firmware we write ourselves in C++, with a PC simulator to
develop it against and a website to change its settings. We measure it against Betaflight on the
same drone.

> **Moving in progress.** This repository is being rebuilt part by part from
> [drone-project-old](https://github.com/benjaminrisbey/drone-project-old), and each part is
> reviewed as it moves. Until a part shows "here" below, work on it in the old repository.

## The parts

| Folder | What it is | Language | Status |
|---|---|---|---|
| `flight_core/` | Flight control that knows nothing about hardware: stabilisation, mixer, filters. Builds for the PC and the microcontroller | C++20 | here |
| `sim/` | Physics of the quad (motors, IMU, world) as a plain library, and a raylib window to fly it in | C++20 | moving next |
| `firmware/` | The STM32 firmware: board support, drivers, scheduler | C++20 | to move |
| `tests/` | Unit tests for everything above (Catch2) | C++20 | moves with each part |
| `configurator/` | The settings website (React, talks to the drone over USB) and the Blender models it shows | TypeScript, Python | to move |
| `docs/` | The wiki: plan, design, hardware, safety | Markdown | to move |

The Unreal simulator lives in its own repository and reuses `flight_core` and the `sim` physics.

## Getting set up

Pick one; they all give the same tools.

- **Nix (NixOS, Linux, macOS):** `nix develop`
- **Dev container (any OS with Docker):** open the folder in VS Code and choose *Reopen in
  Container*
- **Ubuntu 24.04 or WSL2:** `sudo scripts/install-tools-ubuntu.sh`

Then turn on the checks that run before each commit:

```bash
pre-commit install
```

## Building and testing

The C++ parts build with CMake presets. On Linux and macOS:

```bash
cmake --preset host-debug
cmake --build --preset host-debug
ctest --preset host-debug
```

On Windows, use `host-msvc` from a Visual Studio developer prompt. Other presets: `host-asan`
(AddressSanitizer and UBSan) and `host-release` (optimised). clang-tidy, as CI runs it:
`scripts/run-clang-tidy.sh` after configuring `host-debug`.

How to run each other part is added here as it moves in.

## Contributing

Read [CONTRIBUTING.md](CONTRIBUTING.md): how to pick up work, name branches, write commit
messages and get a pull request merged.

## Licence

[MIT](LICENSE).
