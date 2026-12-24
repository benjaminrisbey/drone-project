# Third-party dependencies, pinned in one place.
#
# Each is pinned to a commit, with the tag that commit has in a comment. A tag can be moved to
# other code, and two of these go into the firmware; a commit can't. GIT_SHALLOW still fetches
# only that commit, as long as the tag still points at it.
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
  GIT_TAG 02566453880e06bec97f5b8160fa6fe1e98397ca # 6.2
  GIT_SHALLOW TRUE
  SYSTEM
  FIND_PACKAGE_ARGS 6
)

# Unit tests.
FetchContent_Declare(
  Catch2
  GIT_REPOSITORY https://github.com/catchorg/Catch2.git
  GIT_TAG 08092139210881f01a34e60c5f2fd6afa0ea4024 # v3.16.1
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
  GIT_TAG 1a2f783395dd72778a98ebe7771f36ca1c30a35e # v5.9.0
  GIT_SHALLOW TRUE
  SOURCE_SUBDIR _no_cmake_
)

FetchContent_Declare(
  cmsis_device_h7
  GIT_REPOSITORY https://github.com/STMicroelectronics/cmsis-device-h7.git
  GIT_TAG 277b283ad9ab79ea85ee42920e371b019d7defb0 # v1.10.8
  GIT_SHALLOW TRUE
  SOURCE_SUBDIR _no_cmake_
)
