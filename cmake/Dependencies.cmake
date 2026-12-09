# Third-party dependencies, pinned in one place.
#
# Each one is declared here and only downloaded where it is used
# (FetchContent_MakeAvailable in the subdirectory that needs it).
# FIND_PACKAGE_ARGS means an installed copy (Nix, pacman, vcpkg) is used if it is
# there; otherwise the pinned version is downloaded and built.
#
# Each part of the project adds its own dependencies here when it moves in.

include(FetchContent)

# The raylib simulator window's graphics and joystick input (sim/raylib).
FetchContent_Declare(
  raylib
  GIT_REPOSITORY https://github.com/raysan5/raylib.git
  GIT_TAG 6.2
  GIT_SHALLOW TRUE
  SYSTEM
  FIND_PACKAGE_ARGS 6
)

# Unit tests.
FetchContent_Declare(
  Catch2
  GIT_REPOSITORY https://github.com/catchorg/Catch2.git
  GIT_TAG v3.16.1
  GIT_SHALLOW TRUE
  SYSTEM
  FIND_PACKAGE_ARGS 3
)

# The firmware: Arm's CMSIS core headers, and ST's headers and start-up code for the chip. These
# repositories have no CMake build of their own, so SOURCE_SUBDIR names a folder that doesn't
# exist: the sources are downloaded but not built.
FetchContent_Declare(
  cmsis_core
  GIT_REPOSITORY https://github.com/STMicroelectronics/cmsis-core.git
  GIT_TAG v5.9.0
  GIT_SHALLOW TRUE
  SOURCE_SUBDIR _no_cmake_
)

FetchContent_Declare(
  cmsis_device_f4
  GIT_REPOSITORY https://github.com/STMicroelectronics/cmsis-device-f4.git
  GIT_TAG v2.6.12
  GIT_SHALLOW TRUE
  SOURCE_SUBDIR _no_cmake_
)

# The same for the Lucid H7 flight controller's chip family (firmware/bsp/lucid_h7).
FetchContent_Declare(
  cmsis_device_h7
  GIT_REPOSITORY https://github.com/STMicroelectronics/cmsis-device-h7.git
  GIT_TAG v1.10.8
  GIT_SHALLOW TRUE
  SOURCE_SUBDIR _no_cmake_
)
