// Written by cmake/UnrealWrappers.cmake from sim_core's source list: don't edit it.
// After adding a file to sim_core or taking one out, run
//   cmake --build --preset host-debug --target unreal_wrappers
// and commit this file. Unreal compiles it, and so sim_core's own sources, as one translation
// unit.
// clang-format off

#include "../../../../../sim/src/fc_link.cpp"
#include "../../../../../sim/src/foliage.cpp"
#include "../../../../../sim/src/imu_model.cpp"
#include "../../../../../sim/src/motor.cpp"
#include "../../../../../sim/src/quad.cpp"
#include "../../../../../sim/src/radio.cpp"
#include "../../../../../sim/src/random.cpp"
#include "../../../../../sim/src/rate_counter.cpp"
#include "../../../../../sim/src/sim_runner.cpp"
#include "../../../../../sim/src/simulation.cpp"
#include "../../../../../sim/src/step_clock.cpp"
#include "../../../../../sim/src/world.cpp"
