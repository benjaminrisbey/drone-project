# flight_core_tests: flight_core's unit tests, each file named after what it tests.

add_executable(
  flight_core_tests
  test_accel_calibration.cpp
  test_angle.cpp
  test_arming.cpp
  test_attitude.cpp
  test_filter.cpp
  test_flight_controller.cpp
  test_gyro_calibration.cpp
  test_interface.cpp
  test_math.cpp
  test_mixer.cpp
  test_pid.cpp
  test_pid_d_filter.cpp
  test_quad_layout.cpp
  test_quaternion.cpp
  test_rate_controller.cpp
  test_rc.cpp
  test_runaway.cpp
  test_stick_shaper.cpp
  test_sticks.cpp
  test_vec3.cpp
  test_version.cpp
)
target_link_libraries(
  flight_core_tests PRIVATE drone::flight_core drone::options Catch2::Catch2WithMain
)
catch_discover_tests(flight_core_tests)
