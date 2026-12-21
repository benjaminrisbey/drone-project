# flight_core: stabilisation library. No hardware or OS code in here, so the same
# sources build for the simulator, the unit tests and the firmware.

add_library(
  flight_core STATIC
  src/angle.cpp
  src/arming.cpp
  src/attitude.cpp
  src/filter.cpp
  src/flight_controller.cpp
  src/mixer.cpp
  src/pid.cpp
  src/rate_controller.cpp
  src/rc.cpp
  src/runaway.cpp
  src/stick_shaper.cpp
  src/version.cpp
)
add_library(drone::flight_core ALIAS flight_core)

target_include_directories(flight_core PUBLIC include)
target_compile_definitions(flight_core PRIVATE FC_VERSION="${PROJECT_VERSION}")
target_link_libraries(flight_core PRIVATE drone::options drone::embedded_rules)
