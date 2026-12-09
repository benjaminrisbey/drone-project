# drone_sim: the raylib window. Runs natively (not in the dev container): it needs a window and a
# joystick. Its parts, each in a folder of its own:
#   input/   reading the radio as a joystick
#   scene/   the 3D scene: the quad's camera, the ground and the hoops
#   hud/     what's drawn over it: the numbers and the sticks

set(BUILD_EXAMPLES OFF CACHE BOOL "Do not build the raylib examples" FORCE)
FetchContent_MakeAvailable(raylib)

add_executable(
  drone_sim
  main.cpp
  hud/hud.cpp
  hud/numbers.cpp
  hud/sticks.cpp
  hud/style.cpp
  input/joystick.cpp
  scene/scene.cpp
  scene/test_level.cpp
)
# The parts include each other by folder: "hud/style.hpp", "scene/frames.hpp".
target_include_directories(drone_sim PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(drone_sim PRIVATE drone::sim_core drone::options raylib)
