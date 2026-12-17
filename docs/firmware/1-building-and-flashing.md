# Building and flashing

## Building

From the repository's top folder:

```bash
cmake --preset firmware-nucleo-debug
cmake --build --preset firmware-nucleo-debug
```

`firmware-nucleo-release` is the optimised build, the one releases use; CI builds both. The
files land in `build/<preset>/firmware/`: `drone_firmware.elf` for the debugger, `.bin` and
`.hex` for other flashing tools, and a `.map` of where everything went in memory. The build
prints how full flash and RAM are, and when a pull request changes the firmware, CI's job
summary shows each build's size.

CI builds with `-DDRONE_WARNINGS_AS_ERRORS=ON`; add it to your own configure to see a warning
fail before CI does.

The same build makes `drone_selftest`, the board's
[self-test](4-the-nucleo.md#the-self-test).

The Lucid H7's presets, `firmware-lucid-debug` and `firmware-lucid-release`, build the firmware,
the Lucid's own self-test and `drone_blink`, the first program it ran:
[the Lucid's page](5-lucid-h7.md) says how to flash each and what to look for.

## Flashing

Plug the Nucleo in over USB: its built-in ST-Link does the flashing.

```bash
cmake --build --preset firmware-nucleo-debug --target flash
```

When it's running, [the LED says what state it's in](index.md#what-the-led-says). With nothing
wired to the Nucleo that is two short blinks a second: no IMU.

On Linux, OpenOCD needs its udev rules to reach the ST-Link without root. Ubuntu's `openocd`
package installs them; on NixOS, add `services.udev.packages = [ pkgs.openocd ];` to the system
configuration.

The targets that flash through OpenOCD (`flash`, `flash-selftest`, and the Lucid's
`flash-blink`), and so the Nucleo's `selftest`, exist only if CMake found `openocd` when it
configured. If you install OpenOCD afterwards, configure again
(`cmake --preset firmware-nucleo-debug --fresh`). The Lucid's `selftest` goes over its USB socket
and doesn't need OpenOCD.

The Lucid H7 has no ST-Link. Its program goes in through its own USB socket, with a script
([how](5-lucid-h7.md#step-9-usb)):

```bash
cmake --build --preset firmware-lucid-release
scripts/flash-dfu.sh build/firmware-lucid-release/firmware/drone_firmware.bin
```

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
slowest step and how well the board's clock keeps time. Run it with no arguments for the rest.
The port is the Nucleo's here. The Lucid's own USB socket is the next one the computer hands
out, `/dev/ttyACM1` with both plugged in.

For anything else there's the debugger. Start OpenOCD, which connects to the board:

```bash
openocd -f board/st_nucleo_f4.cfg
```

Then, in another terminal, start the debugger (`arm-none-eabi-gdb`, or `gdb-multiarch` on
Ubuntu) on the build you flashed:

```text
arm-none-eabi-gdb build/firmware-nucleo-debug/firmware/drone_firmware.elf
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
`firmware-nucleo-release` and `firmware-lucid-release`, and attaches each one's `.elf`, `.bin` and
`.hex` to a GitHub release of that name. Each file carries its board's name, so one board's can't
be taken for the other's: `drone_firmware-nucleo_f411re-v0.3.0.bin` is the Nucleo's, and
`drone_firmware-lucid_h7-v0.3.0.bin` the Lucid's (the file `scripts/flash-dfu.sh` takes).

Before tagging:

- **Set the version** in the top `CMakeLists.txt` (`project(... VERSION 0.1.0)`) to match the
  tag. That's the version HELLO and the self-test report, not the tag's.
- **If the list of settings changed,** say in the release notes that saved settings go back to
  their defaults ([why](index.md#worth-knowing)).
