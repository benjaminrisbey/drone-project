# sim_core: everything that flies the simulated quad, used by both windows (raylib and Unreal) and
# by the tests. No window, no joystick and no engine in here. Laid out like flight_core: what others
# use in include/sim/ (included as <sim/quad.hpp>), the code behind it in src/.

add_library(
  sim_core STATIC
  src/fc_link.cpp
  src/foliage.cpp
  src/imu_model.cpp
  src/motor.cpp
  src/quad.cpp
  src/radio.cpp
  src/random.cpp
  src/rate_counter.cpp
  src/sim_runner.cpp
  src/simulation.cpp
  src/step_clock.cpp
  src/world.cpp
)
add_library(drone::sim_core ALIAS sim_core)
target_include_directories(sim_core PUBLIC include)
target_link_libraries(sim_core PUBLIC drone::flight_core PRIVATE drone::options)
