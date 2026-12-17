# protocols: the byte formats on the wires (CRSF from the receiver, MSP to the settings page, DShot
# to the ESC) as plain C++ with no hardware code, so they build for the PC's unit tests and for the
# firmware alike.

add_library(protocols STATIC src/crsf.cpp src/msp.cpp src/usb_serial.cpp)
add_library(drone::protocols ALIAS protocols)

target_include_directories(protocols PUBLIC include)
target_link_libraries(protocols PRIVATE drone::options drone::embedded_rules)
