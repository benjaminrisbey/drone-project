# flight_log_example: a simulated flight logged the firmware's way onto a FAT32 image, for
# scripts/check-flight-log.sh. Only that script builds it.

add_executable(flight_log_example EXCLUDE_FROM_ALL example.cpp)
target_link_libraries(flight_log_example PRIVATE drone::fw_core drone::sim_core drone::options)
