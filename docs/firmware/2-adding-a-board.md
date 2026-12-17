# Adding a board

Every board runs the same program, `firmware/app/main.cpp`. What differs is in two places: the
board's own folder, `firmware/bsp/<board>/`, and its chip family's drivers,
`firmware/chip/<family>/`. The presets choose a board with `DRONE_BOARD`.

## A board

A new board on a chip family we already have needs, in `firmware/bsp/<board>/`:

1. **`board.cmake`**, setting the same `BOARD_*` variables as the Nucleo's: the chip's CMSIS
   family and define, its CPU flags, ST's start-up and system files, the linker script, the
   external clock's frequency, OpenOCD's config, the chip family's folder (`BOARD_CHIP`), the
   board's source files and its self-test's (`BOARD_SELFTEST_SOURCES`), and any defines ST's
   files need (`BOARD_DEFINES`).
2. **A linker script** with the chip's flash and RAM, and one flash sector kept apart for the
   settings (`__settings_start`, `__settings_end`). Flash is erased a whole sector at a time, so
   the program can't share that sector. It also needs a `.noinit` section, which start-up leaves
   alone, for the fault handler's record.
3. **`board.hpp`:** the board's name, as the settings page shows it, and what is wired to which
   pin. The LED and whether it's lit high (`kLed`, `kLedOnHigh`), the settings link's port and
   what kind of port it is (`kSettingsPort`, `SettingsPort`), the receiver's serial port
   (`kReceiverUart`), the IMU's bus, chip-select and data-ready pin, how the IMU is turned
   relative to the quad, which IMU driver to use, the motor pins, their alternate function
   and protocol (`kMotorPins`, `kMotorPinsAf`, `kMotorProtocol`), and whether the chip has a
   loader of its own on the settings link's cable for the firmware to restart into when
   [asked](3-settings-link.md#the-loader) (`kHasLoader`, `restart_into_loader()`). `main.cpp`
   and the board's `motors.cpp` won't build without them.

    The settings port is a serial port (`hal::Uart`) on a board with a serial-to-USB chip
    between it and the computer, as the Nucleo's ST-Link half is. On a board whose USB socket
    goes straight to the chip it is that socket (`hal::UsbSerial`), as on the Lucid. Either has
    the `init`, `read` and `write` that `main.cpp` uses.
4. **`board.cpp`:** `board::init()`, the clock set-up, called first thing in `main()`.
5. **`motors.cpp`:** `hal::Motors` for the board's motor pins. It's the board's, not the chip's,
   because which timer and DMA stream serve those pins differs from board to board. Its
   `stop_now()` is what the fault handler calls first: every motor pin a plain output, held low.
6. **`battery.cpp`:** `hal::Battery`, the pack's voltage in millivolts. The board's too: which
   pin, through what divider, read how often. A board that can't measure its battery has one
   that always says 0, as the Nucleo's does; [the Lucid's](5-lucid-h7.md#step-7-the-battery)
   reads a pin with the chip's converter.
7. **`selftest.cpp`,** if the board is to have a [self-test](4-the-nucleo.md#the-self-test).
   The `selftest` target flashes it with OpenOCD and reads its report from a serial port. A
   board with neither names a script in `scripts/` that does both its own way
   (`BOARD_SELFTEST_RUNNER`), as [the Lucid's](5-lucid-h7.md#step-2-the-self-test-over-usb)
   does over USB.
8. **Two presets** in `CMakePresets.json`, `firmware-<name>-debug` and `firmware-<name>-release`,
   setting `DRONE_BOARD` to the folder's name (the Nucleo's presets are `firmware-nucleo-*`,
   its folder `nucleo_f411re`); then both in the CI firmware job's matrix. The release job,
   `.github/workflows/release.yml`, names each board's release preset and files outright: add
   the new board's beside them, its files named after its folder as the others' are.

## A chip family

A new family, such as the Lucid's STM32H7, also needs:

1. **ST's CMSIS package for the family**, declared next to `cmsis_device_f4` in
   `cmake/Dependencies.cmake`. The H7's, `cmsis_device_h7`, is there already.
2. **`firmware/chip/<family>/`** with the same six files as `stm32f4/`: `gpio.cpp`, `time.cpp`,
   `uart.cpp`, `spi.cpp`, `system.cpp` and `fault.cpp`. They implement the headers in
   `firmware/hal/`, which say what each function must do. It also needs a `clocks.hpp`, which reads the
   bus and timer clocks back from the chip, for the board's `motors.cpp` and `selftest.cpp`. `fault.cpp` is the
   [fault handler](index.md#when-the-program-crashes); bring it up early, because during
   bring-up it is what tells you where the program crashed.

A board whose settings port is the chip's own USB socket needs a seventh, `usb.cpp`, for
`firmware/hal/usb_serial.hpp`. Not every family has one, so the board asks for it by name:
`set(BOARD_CHIP_EXTRAS usb)` in its `board.cmake`. The H7's is written; the F4 has none, because
the Nucleo's USB socket isn't the F411's.

A board that measures its battery with the chip's analog-to-digital converter needs `adc.cpp`,
for `firmware/hal/adc.hpp`, and asks for it the same way: the Lucid's line is
`set(BOARD_CHIP_EXTRAS adc usb)`. The H7's is written; the F4 has none, because the Nucleo has
no battery to measure.

`main.cpp` needs all six, so until they are written the board builds a first program of its own
instead. Its `board.cmake` lists the chip files that exist in `BOARD_CHIP_FILES` and the
program's sources in `BOARD_BLINK_SOURCES`, as [the Lucid's](5-lucid-h7.md) did until its
last driver was in; the build then makes `drone_blink` (and a `flash-blink` target) and leaves
`drone_firmware` out. The drivers
in `devices/` are built once `spi` and `uart` are both on the list, so the board's self-test
can use them. Delete `BOARD_CHIP_FILES` when all six files are in and complete, and `board.hpp`
has everything `main.cpp` asks of it.

Nothing in `app/`, `devices/`, `firmware/core/` or `protocols/` should need to change. If it
does, something about the chip has leaked out of `hal/`: fix it there.
