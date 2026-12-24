# drone_sim: the raylib window. Runs natively (not in the dev container): it needs a window and a
# joystick. Its parts, each in a folder of its own:
#   input/   reading the radio as a joystick
#   scene/   the 3D scene: the quad's camera, the ground and the hoops
#   hud/     what's drawn over it: the numbers and the sticks

set(BUILD_EXAMPLES OFF CACHE BOOL "Do not build the raylib examples" FORCE)
FetchContent_MakeAvailable(raylib)
# raylib looks at the first 4 joysticks only, unless it is built to look at more, and a laptop's
# own keyboard, touchpad and touch screen can take three of those places ahead of the radio
# (input/joystick.cpp). 16 is as many as GLFW, which raylib reads them through, can list. Only a
# raylib built here can be told: one found on the computer keeps the number it was built with.
get_target_property(raylib_is_imported raylib IMPORTED)
if(NOT raylib_is_imported)
  target_compile_definitions(raylib PRIVATE MAX_GAMEPADS=16)
endif()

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
