# Adding a board

Every board runs the same program, `firmware/app/main.cpp`. What differs is in two places: the
board's own folder, `firmware/bsp/<board>/`, and its chip family's drivers,
`firmware/chip/<family>/`. The presets choose a board with `DRONE_BOARD`.

## A board

A new board on a chip family we already have needs, in `firmware/bsp/<board>/`:

1. **`board.cmake`**, setting the same `BOARD_*` variables as the Nucleo's: the chip's CMSIS
   family and define, its CPU flags, ST's start-up and system files, the linker script, the
   external clock's frequency, OpenOCD's config, the chip family's folder (`BOARD_CHIP`) and the
   board's source files.
2. **A linker script** with the chip's flash and RAM, and one flash sector kept apart for the
   settings (`__settings_start`, `__settings_end`). Flash is erased a whole sector at a time, so
   the program can't share that sector. It also needs a `.noinit` section, which start-up leaves
   alone, for the fault handler's record.
3. **`board.hpp`:** the board's name, as the settings page shows it, and what is wired to which
   pin. The serial ports, the IMU's bus, chip-select and data-ready pin, how the IMU is turned
   relative to the quad, which IMU driver to use, and the motor pins.
4. **`board.cpp`:** `board::init()`, the clock set-up, called first thing in `main()`.
5. **`motors.cpp`:** `hal::Motors` for the board's motor pins. It's the board's, not the chip's,
   because which timer and DMA stream serve those pins differs from board to board. Its
   `stop_now()` is what the fault handler calls first: every motor pin a plain output, held low.
6. **`selftest.cpp`,** if the board is to have a [self-test](4-the-nucleo.md#the-self-test).
7. **Two presets** in `CMakePresets.json`, `firmware-<board>-debug` and `firmware-<board>-release`,
   setting `DRONE_BOARD`; then both in the CI firmware job's matrix, and the release one in
   `.github/workflows/release.yml`.

## A chip family

A new family, such as the Lucid's STM32H7, also needs:

1. **ST's CMSIS package for the family**, declared next to `cmsis_device_f4` in
   `cmake/Dependencies.cmake`.
2. **`firmware/chip/<family>/`** with the same six files as `stm32f4/`: `gpio.cpp`, `time.cpp`,
   `uart.cpp`, `spi.cpp`, `system.cpp` and `fault.cpp`. They implement the headers in
   `firmware/hal/`, which say what each function must do. `fault.cpp` is the
   [fault handler](index.md#when-the-program-crashes); bring it up early, because during
   bring-up it is what tells you where the program crashed.

Nothing in `app/`, `devices/`, `firmware/core/` or `protocols/` should need to change. If it
does, something about the chip has leaked out of `hal/`: fix it there.
