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
option(DRONE_BUILD_TESTS "Build the unit tests (host builds only)" ON)

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
include(CompilerOptions)
include(Dependencies)
include(NixCompileCommands)

# Hardware-independent libraries: built for the PC and for the microcontroller.
add_subdirectory(flight_core)

if(DRONE_BUILD_TESTS AND NOT CMAKE_CROSSCOMPILING)
  enable_testing()
  add_subdirectory(tests)
endif()
