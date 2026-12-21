# fw_core: the firmware's logic that needs no hardware (the settings table and link, the settings
# record kept in flash, the radio's channels into sticks, IMU counts into units, the battery
# pin's readings into the pack's voltage and what it tells the radio, the motor test's rules, a
# motor's change of direction, the record a crash leaves). Built for the PC too, so the unit tests
# cover it.

add_library(
  fw_core STATIC
  src/battery.cpp
  src/beacon.cpp
  src/card_watch.cpp
  src/fat32.cpp
  src/fault_report.cpp
  src/flight_log.cpp
  src/imu_convert.cpp
  src/live_data.cpp
  src/motor_direction.cpp
  src/motor_test.cpp
  src/rc_mapping.cpp
  src/settings.cpp
  src/settings_link.cpp
  src/settings_store.cpp
)
add_library(drone::fw_core ALIAS fw_core)

target_include_directories(fw_core PUBLIC include)
target_link_libraries(fw_core PUBLIC drone::flight_core drone::protocols)
target_link_libraries(fw_core PRIVATE drone::options drone::embedded_rules)
