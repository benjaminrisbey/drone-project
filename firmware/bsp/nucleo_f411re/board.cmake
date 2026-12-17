# ST Nucleo-F411RE development board (STM32F411RE, Cortex-M4F, 512 KiB flash, 128 KiB RAM).
# The board has an ST-Link debugger built in. User LED LD2 is on pin PA5.

set(BOARD_NAME "ST Nucleo-F411RE")

set(BOARD_MCU_FAMILY f4) # selects cmsis_device_f4 in cmake/Dependencies.cmake
set(BOARD_MCU_DEFINE STM32F411xE)
set(BOARD_CPU_FLAGS -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard)

set(BOARD_STARTUP_FILE startup_stm32f411xe.s)
set(BOARD_SYSTEM_FILE system_stm32f4xx.c)
set(BOARD_LINKER_SCRIPT "${CMAKE_CURRENT_LIST_DIR}/stm32f411re.ld")

# The Nucleo's ST-Link feeds the MCU an 8 MHz clock on the HSE input.
set(BOARD_HSE_VALUE 8000000U)

set(BOARD_OPENOCD_CONFIG board/st_nucleo_f4.cfg)

# The chip family's drivers (firmware/chip/<BOARD_CHIP>/), and this board's own sources: its clock
# set-up, its motor outputs, and the battery it can't measure.
set(BOARD_CHIP stm32f4)
set(BOARD_SOURCES
    "${CMAKE_CURRENT_LIST_DIR}/battery.cpp" "${CMAKE_CURRENT_LIST_DIR}/board.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/motors.cpp"
)

# The board's self-test program (the `flash-selftest` target): see the top of selftest.cpp.
set(BOARD_SELFTEST_SOURCES "${CMAKE_CURRENT_LIST_DIR}/selftest.cpp")
