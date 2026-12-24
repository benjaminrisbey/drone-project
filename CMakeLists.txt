cmake_minimum_required(VERSION 3.25)

project(
  drone_project
  VERSION 0.1.0
  DESCRIPTION "Quadcopter flight controller"
  LANGUAGES CXX
)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(DRONE_WARNINGS_AS_ERRORS "Treat compiler warnings as errors (CI turns this on)" OFF)
option(DRONE_SANITIZERS "Build host code with AddressSanitizer and UBSan" OFF)
option(DRONE_BUILD_SIM "Build the PC simulator (host builds only)" ON)
option(DRONE_BUILD_TESTS "Build the unit tests (host builds only)" ON)
set(DRONE_BOARD "" CACHE STRING "Firmware board: a folder name under firmware/bsp")

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
include(CompilerOptions)
include(Dependencies)
include(NixCompileCommands)

if(CMAKE_CROSSCOMPILING)
  # The firmware. Every object file needs the same CPU flags, so they're set here, before any
  # target is made.
  if(NOT DRONE_BOARD)
    message(FATAL_ERROR "Set DRONE_BOARD (use a firmware-* preset), e.g. -DDRONE_BOARD=lucid_h7")
  endif()
  include("${CMAKE_CURRENT_SOURCE_DIR}/firmware/bsp/${DRONE_BOARD}/board.cmake")
  add_compile_options(${BOARD_CPU_FLAGS} -ffunction-sections -fdata-sections)
  add_link_options(${BOARD_CPU_FLAGS})
  # Line numbers in every build, the release one too: a crash report gives an address, and
  # addr2line needs them to name its line. They go in the .elf only. The .bin that is flashed
  # is the same with them or without, byte for byte.
  add_compile_options(-g)
  # GCC 15's C++ library checks its own assertions in unoptimised builds, and a failed one prints
  # to stderr and stops: stdio and a heap the firmware doesn't have. The PC builds keep the checks.
  add_compile_definitions(_GLIBCXX_NO_ASSERTIONS)
endif()

# Hardware-independent libraries: built for the PC and for the microcontroller.
add_subdirectory(flight_core)
add_subdirectory(protocols)
add_subdirectory(firmware/core)

if(CMAKE_CROSSCOMPILING)
  add_subdirectory(firmware)
endif()

if(DRONE_BUILD_SIM AND NOT CMAKE_CROSSCOMPILING)
  add_subdirectory(sim)
endif()

if(DRONE_BUILD_TESTS AND NOT CMAKE_CROSSCOMPILING)
  enable_testing()
  FetchContent_MakeAvailable(Catch2)
  if(catch2_SOURCE_DIR)
    # Catch2 was downloaded rather than found on the system: point CMake at its helpers.
    list(APPEND CMAKE_MODULE_PATH "${catch2_SOURCE_DIR}/extras")
  endif()
  include(Catch)

  # Each part keeps its unit tests in a tests/ folder of its own. The test programs all land in
  # one place, build/<preset>/tests/, so they're easy to find and run.
  set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${PROJECT_BINARY_DIR}/tests")
  add_subdirectory(flight_core/tests)
  add_subdirectory(protocols/tests)
  add_subdirectory(firmware/tests)
  if(TARGET sim_core)
    add_subdirectory(sim/tests)
  endif()
endif()
