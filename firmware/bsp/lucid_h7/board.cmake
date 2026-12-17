# TBS Lucid H7 flight controller (STM32H743, Cortex-M7F, 2 MiB flash, 1 MiB RAM). Ours is the
# original board, with two ICM-42688-P IMUs (SPI1 and SPI4). Debugged over its SWD pads (3V3, DIO, CLK, GND)
# with the Nucleo's ST-Link. LEDs on PE3 (blue) and PE4 (green), both lit when the pin is low.
#
# Being brought up: so far the chip's clocks, pins, timers, serial ports, SPI, pin interrupts and
# fault handler are written, and the board has two programs, one that blinks its LED (blink.cpp)
# and a self-test (selftest.cpp). The plan is on the wiki, docs/firmware/5-lucid-h7.md, and the
# working behind it, with a source for every pin, is research-notes.md beside this file.

set(BOARD_NAME "TBS Lucid H7")

set(BOARD_MCU_FAMILY h7) # selects cmsis_device_h7 in cmake/Dependencies.cmake
set(BOARD_MCU_DEFINE STM32H743xx)
set(BOARD_CPU_FLAGS -mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard)

set(BOARD_STARTUP_FILE startup_stm32h743xx.s)
set(BOARD_SYSTEM_FILE system_stm32h7xx.c)
set(BOARD_LINKER_SCRIPT "${CMAKE_CURRENT_LIST_DIR}/stm32h743.ld")

# The Lucid has an 8 MHz crystal on the HSE input (Betaflight's default, ArduPilot's OSCILLATOR_HZ).
set(BOARD_HSE_VALUE 8000000U)

# Makes ST's start-up code (ExitRun0Mode in system_stm32h7xx.c) choose the LDO power supply and
# wait for it before it copies .data: the H743 doesn't allow writes to RAM until that is done.
set(BOARD_DEFINES USE_PWR_LDO_SUPPLY)

# ST-Link plus the dual-bank STM32H7 target, so OpenOCD can reach the settings' sector in flash
# bank 2. A file of our own, because the flash target passes this value to a single `-f`.
set(BOARD_OPENOCD_CONFIG "${CMAKE_CURRENT_LIST_DIR}/openocd.cfg")

# The chip family's drivers (firmware/chip/<BOARD_CHIP>/). All six files are written. The
# BOARD_CHIP_FILES line stays all the same, because while it is here firmware/CMakeLists.txt
# leaves the flight firmware out, and main.cpp can't be built for this board yet: it asks for
# board::kSettingsUart, and this board's settings link is to be its USB socket, which has no
# driver (step 9 of the plan). Delete the line when board.hpp has that port.
set(BOARD_CHIP stm32h7)
set(BOARD_CHIP_FILES fault gpio spi system time uart)
set(BOARD_SOURCES
    "${CMAKE_CURRENT_LIST_DIR}/board.cpp" "${CMAKE_CURRENT_LIST_DIR}/motors.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/report.cpp"
)

# The board's first program (the `flash-blink` target): see the top of blink.cpp.
set(BOARD_BLINK_SOURCES "${CMAKE_CURRENT_LIST_DIR}/blink.cpp")

# The self-test, and the script in scripts/ that sends it over USB and reads its report back the
# same way (the `selftest` target): see the top of selftest.cpp.
set(BOARD_SELFTEST_SOURCES "${CMAKE_CURRENT_LIST_DIR}/selftest.cpp")
set(BOARD_SELFTEST_RUNNER run-selftest-dfu.sh)
