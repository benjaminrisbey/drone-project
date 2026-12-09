# sim_unreal_bridge: the plain C++ only the Unreal project uses: our frames turned into Unreal's.
# Headers only, with no Unreal headers in them, so CMake can test them as it tests sim_core.
# Laid out like sim_core: included as <sim/unreal_frames.hpp>, from include/sim/.

add_library(sim_unreal_bridge INTERFACE)
add_library(drone::sim_unreal_bridge ALIAS sim_unreal_bridge)
target_include_directories(sim_unreal_bridge INTERFACE include)
target_link_libraries(sim_unreal_bridge INTERFACE drone::flight_core)
