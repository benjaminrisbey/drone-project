// Written by cmake/UnrealWrappers.cmake from flight_core's source list: don't edit it.
// After adding a file to flight_core or taking one out, run
//   cmake --build --preset host-debug --target unreal_wrappers
// and commit this file. Unreal compiles it, and so flight_core's own sources, as one translation
// unit.
// clang-format off

// What CMake defines when it compiles each of the library's files.
#define FC_VERSION "0.1.0"

#include "../../../../../../flight_core/src/angle.cpp"
#include "../../../../../../flight_core/src/arming.cpp"
#include "../../../../../../flight_core/src/attitude.cpp"
#include "../../../../../../flight_core/src/filter.cpp"
#include "../../../../../../flight_core/src/flight_controller.cpp"
#include "../../../../../../flight_core/src/mixer.cpp"
#include "../../../../../../flight_core/src/pid.cpp"
#include "../../../../../../flight_core/src/rate_controller.cpp"
#include "../../../../../../flight_core/src/rc.cpp"
#include "../../../../../../flight_core/src/runaway.cpp"
#include "../../../../../../flight_core/src/stick_shaper.cpp"
#include "../../../../../../flight_core/src/version.cpp"
