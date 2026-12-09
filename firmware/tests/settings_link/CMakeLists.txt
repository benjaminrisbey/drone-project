# settings_link_bridge: the firmware's settings link as a small program for the PC, which
# scripts/check-settings-link.sh runs the settings page's own code against. Only that script
# builds it, so the ordinary build and test run stay as they are.

add_executable(settings_link_bridge EXCLUDE_FROM_ALL bridge.cpp)
target_link_libraries(settings_link_bridge PRIVATE drone::fw_core drone::options)
