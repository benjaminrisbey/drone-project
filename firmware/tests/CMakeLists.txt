# firmware_tests: the unit tests of the firmware's logic that needs no hardware (firmware/core/).
# Like every part's tests they build for the PC only, so the root CMakeLists.txt adds this folder
# itself: firmware/CMakeLists.txt is only reached when cross-compiling.

add_executable(
  firmware_tests
  test_battery.cpp
  test_beacon.cpp
  test_betaflight_tune.cpp
  test_card_watch.cpp
  test_fat32.cpp
  test_fault_report.cpp
  test_flight_log.cpp
  test_live_data.cpp
  test_motor_direction.cpp
  test_motor_test.cpp
  test_rc_and_imu.cpp
  test_settings.cpp
  test_settings_link.cpp
  test_start_up.cpp
)
target_link_libraries(firmware_tests PRIVATE drone::fw_core drone::options Catch2::Catch2WithMain)
# The settings link's example packets, shared with the settings page's tests; and the Lucid H7's
# Betaflight tune, as the settings page loads it.
target_compile_definitions(
  firmware_tests
  PRIVATE DRONE_SETTINGS_PACKETS="${CMAKE_CURRENT_SOURCE_DIR}/settings_link/packets.txt"
          DRONE_BETAFLIGHT_TUNE="${PROJECT_SOURCE_DIR}/firmware/bsp/lucid_h7/betaflight-tune.txt"
)
catch_discover_tests(firmware_tests)

# The program that scripts/check-settings-link.sh runs the settings page's own code against.
add_subdirectory(settings_link)
# And the one scripts/check-flight-log.sh logs a simulated flight with. It flies the simulator,
# so a build without one (-DDRONE_BUILD_SIM=OFF) has none: the configure step failed on it.
if(TARGET sim_core)
  add_subdirectory(flight_log)
endif()
