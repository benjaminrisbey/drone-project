# Third-party dependencies, pinned in one place.
#
# Each one is declared here and only downloaded where it is used
# (FetchContent_MakeAvailable in the subdirectory that needs it).
# FIND_PACKAGE_ARGS means an installed copy (Nix, pacman, vcpkg) is used if it is
# there; otherwise the pinned version is downloaded and built.
#
# Each part of the project adds its own dependencies here when it moves in.

include(FetchContent)

# Unit tests.
FetchContent_Declare(
  Catch2
  GIT_REPOSITORY https://github.com/catchorg/Catch2.git
  GIT_TAG v3.16.1
  GIT_SHALLOW TRUE
  SYSTEM
  FIND_PACKAGE_ARGS 3
)
