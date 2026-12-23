# sim_tests: the simulator's tests. sim_core's are here, the raylib window's helpers that need no
# window are in raylib/, and the Unreal bridge's are in unreal/.

add_executable(
  sim_tests
  test_acro_loop.cpp
  test_angle_mode.cpp
  test_bounce.cpp
  test_controller_in_sim.cpp
  test_estimate_in_flight.cpp
  test_failsafe.cpp
  test_fc_link.cpp
  test_filtered_loop.cpp
  test_floors.cpp
  test_foliage.cpp
  test_imu_model.cpp
  test_mixer_on_quad.cpp
  test_motor.cpp
  test_quad.cpp
  test_radio.cpp
  test_random.cpp
  test_rate_counter.cpp
  test_runaway_in_flight.cpp
  test_sim_runner.cpp
  test_step_clock.cpp
  test_surfaces.cpp
  test_world.cpp
  raylib/test_frames.cpp
  unreal/test_unreal_frames.cpp
)
target_link_libraries(
  sim_tests PRIVATE drone::sim_core drone::sim_unreal_bridge drone::options
                    Catch2::Catch2WithMain
)
# The raylib window's headers that need no raylib (scene/frames.hpp), and the helpers the tests in
# subfolders share with the ones here (flight_helpers.hpp).
target_include_directories(
  sim_tests PRIVATE "${PROJECT_SOURCE_DIR}/sim/raylib" "${CMAKE_CURRENT_SOURCE_DIR}"
)
# Where test_acro_loop.cpp saves its numbers for the Unreal build's automation test: the Unreal
# project's own Saved/ folder, where that test reads them. Git ignores it (sim/unreal/.gitignore).
target_compile_definitions(
  sim_tests PRIVATE DRONE_UNREAL_SAVED_DIR="${PROJECT_SOURCE_DIR}/sim/unreal/Saved"
)
catch_discover_tests(sim_tests)
