FetchContent_MakeAvailable(Catch2)
if(catch2_SOURCE_DIR)
  # Catch2 was downloaded rather than found on the system: point CMake at its helpers.
  list(APPEND CMAKE_MODULE_PATH "${catch2_SOURCE_DIR}/extras")
endif()
include(Catch)

add_executable(
  flight_core_tests
  flight_core/test_angle.cpp
  flight_core/test_arming.cpp
  flight_core/test_attitude.cpp
  flight_core/test_filter.cpp
  flight_core/test_flight_controller.cpp
  flight_core/test_gyro_calibration.cpp
  flight_core/test_interface.cpp
  flight_core/test_math.cpp
  flight_core/test_mixer.cpp
  flight_core/test_pid.cpp
  flight_core/test_pid_d_filter.cpp
  flight_core/test_quad_layout.cpp
  flight_core/test_quaternion.cpp
  flight_core/test_rate_controller.cpp
  flight_core/test_rc.cpp
  flight_core/test_sticks.cpp
  flight_core/test_vec3.cpp
  flight_core/test_version.cpp
)
target_link_libraries(
  flight_core_tests PRIVATE drone::flight_core drone::options Catch2::Catch2WithMain
)
catch_discover_tests(flight_core_tests)
