# protocols_tests: the wire formats' unit tests, each file named after what it tests.

add_executable(
  protocols_tests
  test_crc.cpp
  test_blackbox.cpp
  test_crsf.cpp
  test_dshot.cpp
  test_msp.cpp
  test_ring_buffer_and_bytes.cpp
  test_usb_serial.cpp
)
target_link_libraries(
  protocols_tests PRIVATE drone::protocols drone::options Catch2::Catch2WithMain
)
catch_discover_tests(protocols_tests)
