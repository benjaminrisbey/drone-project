# The simulator, in three parts:
#   core/           sim_core: the physics and the step loop, used by both windows and the tests
#   raylib/         drone_sim: the raylib window, a debug tool that runs on any laptop
#   unreal/         the Unreal project, which Unreal builds; CMake only tests the plain C++ headers
#                   it uses from unreal/bridge/

add_subdirectory(core)
add_subdirectory(unreal/bridge)
add_subdirectory(raylib)
