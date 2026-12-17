# Firmware build. Only reached when cross-compiling (firmware-* presets).
# Board-specific values (BOARD_*) come from firmware/bsp/<board>/board.cmake.

enable_language(C ASM)

FetchContent_MakeAvailable(cmsis_core cmsis_device_${BOARD_MCU_FAMILY})
set(_device_dir "${cmsis_device_${BOARD_MCU_FAMILY}_SOURCE_DIR}")

# ST's startup code and clock setup. An OBJECT library so the vector table is always
# linked, and kept separate from our code so our warning flags do not apply to it.
add_library(
  board_support OBJECT
  "${_device_dir}/Source/Templates/gcc/${BOARD_STARTUP_FILE}"
  "${_device_dir}/Source/Templates/${BOARD_SYSTEM_FILE}"
)
target_include_directories(
  board_support SYSTEM PUBLIC "${cmsis_core_SOURCE_DIR}/Include" "${_device_dir}/Include"
)
target_compile_definitions(
  board_support PUBLIC ${BOARD_MCU_DEFINE} HSE_VALUE=${BOARD_HSE_VALUE} ${BOARD_DEFINES}
)

# Everything but main(): the IMU and receiver drivers (devices/), the chip family's drivers behind
# the hal/ interfaces (chip/<family>/: every family has the same six files, and some one more
# that a board asks for by name), and the board's own files (bsp/<board>/). An OBJECT library for the same reason as above: its interrupt handlers,
# the fault handler among them, must be linked even though nothing calls them by name.
#
# A board whose chip family isn't all written yet names the files that are in BOARD_CHIP_FILES
# (bsp/<board>/board.cmake). It gets those and its own files, and no flight firmware: main.cpp
# needs all six, complete. The device drivers sit on an SPI bus or a serial port, so they join
# once both of those are there.
set(_chip_files fault gpio spi system time uart)
set(_device_sources devices/crsf_receiver.cpp devices/icm42688.cpp devices/mpu6000.cpp
                    hal/spi_device.cpp
)
if(DEFINED BOARD_CHIP_FILES)
  set(_chip_files ${BOARD_CHIP_FILES})
  if(NOT ("spi" IN_LIST BOARD_CHIP_FILES AND "uart" IN_LIST BOARD_CHIP_FILES))
    set(_device_sources "")
  endif()
endif()
# A driver that not every chip family has, such as USB for a board whose settings link is the
# chip's own USB socket: the board names it in BOARD_CHIP_EXTRAS.
if(DEFINED BOARD_CHIP_EXTRAS)
  list(APPEND _chip_files ${BOARD_CHIP_EXTRAS})
endif()
list(TRANSFORM _chip_files PREPEND "chip/${BOARD_CHIP}/")
list(TRANSFORM _chip_files APPEND ".cpp")

add_library(firmware_drivers OBJECT ${_device_sources} ${_chip_files} ${BOARD_SOURCES})
# Headers by folder ("hal/uart.hpp", "devices/imu.hpp"), and the board's "board.hpp".
target_include_directories(
  firmware_drivers PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}"
                          "${CMAKE_CURRENT_SOURCE_DIR}/bsp/${DRONE_BOARD}"
)
target_link_libraries(
  firmware_drivers
  PUBLIC drone::fw_core drone::protocols drone::flight_core board_support
  PRIVATE drone::options drone::embedded_rules
)

# `cmake --build --preset <firmware preset> --target flash` writes the firmware to the board.
find_program(OPENOCD_EXECUTABLE openocd)

# A program for the board: <name>.elf for the debugger, .bin and .hex for other flashing tools,
# a .map of where everything went, and a target <flash_target> that writes it to the board.
function(drone_add_firmware_program name flash_target)
  add_executable(${name} ${ARGN})
  set_target_properties(${name} PROPERTIES SUFFIX ".elf")
  target_link_libraries(
    ${name} PRIVATE firmware_drivers board_support drone::options drone::embedded_rules
  )
  # There is deliberately no --specs=nosys.specs here. Without those stub system calls,
  # code that pulls in malloc or printf fails to link ("undefined reference to `_sbrk'")
  # instead of quietly adding a heap and stdio to the firmware.
  target_link_options(
    ${name}
    PRIVATE
    "-T${BOARD_LINKER_SCRIPT}"
    --specs=nano.specs
    -Wl,--gc-sections
    -Wl,--print-memory-usage
    "-Wl,-Map=$<TARGET_FILE_DIR:${name}>/${name}.map"
  )
  set_property(TARGET ${name} APPEND PROPERTY LINK_DEPENDS "${BOARD_LINKER_SCRIPT}")

  add_custom_command(
    TARGET ${name}
    POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${name}> $<TARGET_FILE_DIR:${name}>/${name}.bin
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${name}> $<TARGET_FILE_DIR:${name}>/${name}.hex
    VERBATIM
  )

  if(OPENOCD_EXECUTABLE)
    add_custom_target(
      ${flash_target}
      COMMAND ${OPENOCD_EXECUTABLE} -f ${BOARD_OPENOCD_CONFIG} -c
              "program $<TARGET_FILE:${name}> verify reset exit"
      DEPENDS ${name}
      USES_TERMINAL VERBATIM
    )
  endif()
endfunction()

# The flight-controller firmware, for a board whose chip family has all its drivers.
if(NOT DEFINED BOARD_CHIP_FILES)
  drone_add_firmware_program(drone_firmware flash app/main.cpp)
endif()

# A board that is being brought up has a first program instead, which blinks its LED from the
# clocks and timers written so far (`--target flash-blink`).
if(BOARD_BLINK_SOURCES)
  drone_add_firmware_program(drone_blink flash-blink ${BOARD_BLINK_SOURCES})
endif()

# The board's self-test, if it has one: a second program that checks the drivers against the
# chip itself and prints a report on the serial port (docs/firmware, "The self-test").
if(BOARD_SELFTEST_SOURCES)
  drone_add_firmware_program(drone_selftest flash-selftest ${BOARD_SELFTEST_SOURCES})
endif()

# `--target selftest` flashes the self-test, runs it and prints its report. Flash the firmware
# again afterwards (`--target flash`).
#
# A board with no serial port to the computer names a script of its own in BOARD_SELFTEST_RUNNER,
# which is given the program and does all three.
if(BOARD_SELFTEST_RUNNER AND TARGET drone_selftest)
  add_custom_target(
    selftest
    COMMAND "${PROJECT_SOURCE_DIR}/scripts/${BOARD_SELFTEST_RUNNER}"
            "$<TARGET_FILE_DIR:drone_selftest>/drone_selftest.bin"
    DEPENDS drone_selftest
    USES_TERMINAL VERBATIM
  )
elseif(TARGET flash-selftest)
  add_custom_target(
    selftest
    COMMAND ${CMAKE_COMMAND} -E sleep 2 # the board restarts after flashing
    COMMAND "${PROJECT_SOURCE_DIR}/scripts/run-selftest.sh"
    USES_TERMINAL VERBATIM
  )
  add_dependencies(selftest flash-selftest)
endif()
