# Building and flashing

## Building

From the repository's top folder:

```bash
cmake --preset firmware-lucid-debug
cmake --build --preset firmware-lucid-debug
```

`firmware-lucid-release` is the optimised build, the one releases use; CI builds both. The
files land in `build/<preset>/firmware/`: `drone_firmware.elf` for the debugger, `.bin` and
`.hex` for other flashing tools, and a `.map` of where everything went in memory. The build
prints how full flash and RAM are, and when a pull request changes the firmware, CI's job
summary shows each build's size.

CI builds with `-DDRONE_WARNINGS_AS_ERRORS=ON`; add it to your own configure to see a warning
fail before CI does.

The same build makes `drone_selftest`, the board's
[self-test](5-lucid-h7.md#step-2-the-self-test-over-usb), and `drone_blink`, the first program
it ran: [the Lucid's page](5-lucid-h7.md) says how to flash each and what to look for.

## Flashing

The program goes in through the Lucid's own USB socket, with a script
([how](5-lucid-h7.md#step-9-usb)):

```bash
cmake --build --preset firmware-lucid-release
scripts/flash-dfu.sh build/firmware-lucid-release/firmware/drone_firmware.bin
```

When it's running, [the LED says what state it's in](index.md#what-the-led-says).

With an ST-Link wired to the Lucid's SWD pads ([how](5-lucid-h7.md#step-1-build-and-blink)),
`--target flash`, `flash-selftest` and `flash-blink` write a program through OpenOCD instead.
Those targets exist only if CMake found `openocd` when it configured. If you install OpenOCD
afterwards, configure again (`cmake --preset firmware-lucid-debug --fresh`). The `selftest`
target goes over the USB socket and doesn't need OpenOCD.

On Linux, OpenOCD needs its udev rules to reach the ST-Link without root. Ubuntu's `openocd`
package installs them; on NixOS, add `services.udev.packages = [ pkgs.openocd ];` to the system
configuration.

## Seeing what it's doing

[The settings page](../configurator/index.md) is the quickest way: connect over USB and it shows
the state, why the quad won't arm, the attitude, the radio's channels, the slowest step and how
many steps were missed.

`scripts/bench/settings_link.py` asks the same questions from a terminal, with nothing but
Python:

```bash
scripts/bench/settings_link.py /dev/ttyACM0 live
```

`list` prints every setting, and `watch 10` asks for live data for ten seconds and reports the
slowest step and how well the board's clock keeps time. `logs` lists the flight logs on the
microSD card, and `log 3 LOG3.BFL` copies one off for Blackbox Explorer
([the flight log](index.md#the-flight-log)). Run it with no arguments for the rest.
The port is the Lucid's USB socket. With an ST-Link plugged in first, it's the next one the
computer hands out, `/dev/ttyACM1`.

Three more scripts beside it check things over the settings link:

| Script | What it checks |
|---|---|
| `rc_check.py /dev/ttyACM0 120` | The real receiver. Move every stick to both ends, flip the ARM and mode switches, and switch the radio off and on: it stops when it has seen each channel move and the link drop and come back, or says what it didn't see when the 120 s are up |
| `save_check.py /dev/ttyACM0` | That a save doesn't stop the loop: it sends SAVE and keeps asking for live data meanwhile. LIVE must be answered throughout, a change asked for in between must be refused, and no control step may be missed. It stores the settings in use, as any SAVE does |
| `fault_motors.py /dev/ttyACM0 fault` | Prints what the fault handler wrote down, register by register ([Faults](3-settings-link.md#faults)) |
| `fault_motors.py /dev/ttyACM0 motors --props-off` | The motor test's rules: more than 15 % is held at 15 %, a request holds for half a second, and the motors stop by themselves. `motors-save` checks that saving ends a test |

!!! warning "The motor checks spin the motors"
    With an ESC connected, `motors` and `motors-save` turn the motors at up to 15 %. Propellers
    off. They refuse to start without `--props-off`.

For anything else there's the debugger, through an ST-Link on the SWD pads. Start OpenOCD,
which connects to the board:

```bash
openocd -f firmware/bsp/lucid_h7/openocd.cfg
```

Then, in another terminal, start the debugger (`arm-none-eabi-gdb`, or `gdb-multiarch` on
Ubuntu) on the build you flashed:

```text
arm-none-eabi-gdb build/firmware-lucid-debug/firmware/drone_firmware.elf
(gdb) target extended-remote :3333
(gdb) print g_slowest_step_us
(gdb) print g_imu_who_am_i
(gdb) continue
```

Connecting stops the program, and `continue` runs it on. These globals in `main.cpp` are there
for the debugger:

| Variable | What it holds |
|---|---|
| `g_steps` | Steps run since start-up |
| `g_slowest_step_us` | The slowest step so far, in microseconds |
| `g_missed_steps` | Samples that arrived while the one before was still waiting for its step |
| `g_imu_ok` | Whether the IMU answered at start-up and was set up |
| `g_imu_who_am_i` | What the IMU's identity register read: `0xFF` or `0x00` means nothing answered |
| `g_imu_silent_steps` | Steps the millisecond tick started because the IMU had stopped sending samples: 0 unless it has |

The chip's watchdog stands still while the debugger has the program stopped.

### When it crashes

The fault handler stops the motors and restarts the board, and the settings page then shows
where it crashed ([When the program crashes](index.md#when-the-program-crashes)). To stop at the
crash instead and look around, set a breakpoint on the handler before running on:

```text
(gdb) break HardFault_Handler
(gdb) continue
```

When it stops there, `bt` shows how it got there, and `print/x *(unsigned (*)[8]) $sp` the eight
registers the CPU saved: the seventh is the address of the instruction that faulted.

## Releases

Firmware goes on a quad with its props on only from a release (the
[safety rules](https://github.com/benjaminrisbey/drone-project/blob/main/CONTRIBUTING.md#safety)).
To make one, push a tag like `v0.3.0` on `main`: CI runs the tests, builds
`firmware-lucid-release` and attaches its `.elf`, `.bin` and `.hex` to a GitHub release of that
name. Each file carries the board's name: `drone_firmware-lucid_h7-v0.3.0.bin` is the one
`scripts/flash-dfu.sh` takes.

Not every tag is released. The release stops before it builds anything unless:

- **the tag is the version the code calls itself,** `v` and the `VERSION` in the top
  `CMakeLists.txt`;
- **the tagged commit is on `main`;**
- **CI passed on that commit.**

`scripts/check-release-tag.sh v0.3.0` checks the three, and is what the release runs: run it
yourself before pushing the tag.

Before tagging:

- **Set the version** in the top `CMakeLists.txt` (`project(... VERSION 0.1.0)`) to match the
  tag, in a pull request: the tag goes on the commit that merges. That's the version HELLO and
  the self-test report, not the tag's.
- **If a setting was renamed or taken out,** say in the release notes that its saved value is
  dropped. Settings that are only added, moved or kept need no note: saved values go by name
  ([Worth knowing](index.md#worth-knowing)).
