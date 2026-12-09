# drone-project

A quadcopter whose flight-controller firmware we write ourselves in C++, with a PC simulator to
develop it against and a website to change its settings. We measure it against Betaflight on the
same drone.

> **Moving in progress.** This repository is being rebuilt part by part from
> [drone-project-old](https://github.com/benjaminrisbey/drone-project-old), and each part is
> reviewed as it moves. All the code has moved in. The old repository's wiki pages on the
> hardware, safety, the roadmap and the project's decisions haven't yet: read them there.

## The parts

| Folder | What it is | Language | Status |
|---|---|---|---|
| `flight_core/` | Flight control that knows nothing about hardware: stabilisation, mixer, filters. Builds for the PC and the microcontroller | C++20 | here |
| `sim/` | The simulator: the quad's physics as a plain library (`core/`), a simple window to fly it in and tune the controller (`raylib/`), and the good-looking Unreal Engine version (`unreal/`) | C++20 | here |
| `protocols/` | The formats on the wires, with no hardware code: CRSF from the radio receiver, MSP to the settings page, DShot to the ESC | C++20 | here |
| `firmware/` | The firmware for the microcontroller: it reads the IMU and the receiver, runs `flight_core` a thousand times a second, drives the ESC and answers the settings page. On the Nucleo-F411RE now; the drone's Lucid H7 is next | C++20 | here |
| `configurator/` | The settings page: plain HTML and TypeScript. It talks to our firmware over USB, or to a pretend flight controller with nothing plugged in | TypeScript | here (new: the old 3D site stays in the old repository) |
| `docs/` | The wiki: short pages on what we're building and how | Markdown | here, being written |

Each part keeps its tests in a `tests/` folder of its own. The other folders at the top are
`cmake/` (CMake's helper files: compiler flags, dependencies, the Arm toolchain), `scripts/`
(setting up a machine and running checks) and `build/` (everything that gets built, the wiki
included, except the settings page, which builds into `configurator/dist/`; neither is in git).

## Getting set up

Pick one; they all give the same tools.

- **Nix (NixOS, Linux, macOS):** `nix develop`
- **Dev container (any OS with Docker):** open the folder in VS Code and choose *Reopen in
  Container*. It can't open the simulator's window or reach a board over USB: run those
  natively.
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

CI configures with `-DDRONE_WARNINGS_AS_ERRORS=ON`, so a warning that passes locally fails
there: add it to see the same. The other options are `DRONE_BUILD_SIM` and `DRONE_BUILD_TESTS`
(both on) and `DRONE_SANITIZERS`, which `host-asan` turns on.

`scripts/check-settings-link.sh` runs the settings page's code against the firmware's, with no
board ([how](docs/firmware/3-settings-link.md#testing-both-sides)).

To fly the simulator with your radio, see [`sim/raylib/README.md`](sim/raylib/README.md):

```bash
./build/host-debug/sim/raylib/drone_sim
```

The firmware builds with the Arm compiler:

```bash
cmake --preset firmware-nucleo-debug
cmake --build --preset firmware-nucleo-debug
```

Flashing it, seeing what it's doing and making a release are on the wiki's
[Building and flashing](docs/firmware/1-building-and-flashing.md) page, and the board's wiring and
self-test on [The Nucleo on the breadboard](docs/firmware/4-the-nucleo.md).

The settings page runs in a browser:

```bash
cd configurator
npm install
npm run dev
```

Open the address it prints and press *Use a pretend flight controller*. `npm test` runs its
tests. More is on the wiki's [settings page](docs/configurator/index.md) page.

## The wiki

The wiki is the Markdown in [`docs/`](docs/), published at
<https://benjaminrisbey.github.io/drone-project/> from `main`. To see your changes while you write:

```bash
zensical serve
```

then open <http://localhost:8000>. How to add a page is in [CONTRIBUTING.md](CONTRIBUTING.md).

## Contributing

Read [CONTRIBUTING.md](CONTRIBUTING.md): how to pick up work, name branches, write commit
messages and get a pull request merged.

## Licence

[MIT](LICENSE).
