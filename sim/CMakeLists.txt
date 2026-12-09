# The simulator, in three parts:
#   core/           sim_core: the physics and the step loop, used by both windows and the tests
#   raylib/         drone_sim: the raylib window, a debug tool that runs on any laptop
#   unreal/         the Unreal project, which Unreal builds; CMake only tests the plain C++ headers
#                   it uses from unreal/bridge/

add_subdirectory(core)
add_subdirectory(unreal/bridge)
# Unreal's build of flight_core and sim_core: the unreal_wrappers target writes its wrappers, and
# every build compiles the committed ones as Unreal does (unreal/cmake/UnrealWrappers.cmake).
include("${CMAKE_CURRENT_SOURCE_DIR}/unreal/cmake/UnrealWrappers.cmake")
add_subdirectory(raylib)
