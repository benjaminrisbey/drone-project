// Written by cmake/UnrealWrappers.cmake from sim_core's source list: don't edit it.
// After adding a file to sim_core or taking one out, run
//   cmake --build --preset host-debug --target unreal_wrappers
// and commit this file. Unreal compiles it, and so sim_core's own sources, as one translation
// unit.
// clang-format off

#include "../../../../../core/src/fc_link.cpp"
#include "../../../../../core/src/foliage.cpp"
#include "../../../../../core/src/imu_model.cpp"
#include "../../../../../core/src/motor.cpp"
#include "../../../../../core/src/quad.cpp"
#include "../../../../../core/src/radio.cpp"
#include "../../../../../core/src/random.cpp"
#include "../../../../../core/src/rate_counter.cpp"
#include "../../../../../core/src/sim_runner.cpp"
#include "../../../../../core/src/simulation.cpp"
#include "../../../../../core/src/step_clock.cpp"
#include "../../../../../core/src/world.cpp"
