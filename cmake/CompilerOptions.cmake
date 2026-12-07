# Two interface targets that our own code links against (third-party code does not):
#
#   drone::options         warnings, optional -Werror, optional sanitizers
#   drone::embedded_rules  no exceptions, no RTTI. Link this from every library that
#                          must also run on the microcontroller, so a rule break fails
#                          on the PC build too, not only in the firmware build.

add_library(drone_options INTERFACE)
add_library(drone::options ALIAS drone_options)

if(MSVC)
  target_compile_options(drone_options INTERFACE /W4 /permissive- /utf-8)
  if(DRONE_WARNINGS_AS_ERRORS)
    target_compile_options(drone_options INTERFACE /WX)
  endif()
else()
  target_compile_options(
    drone_options
    INTERFACE -Wall
              -Wextra
              -Wpedantic
              -Wshadow
              -Wconversion
              -Wsign-conversion
              -Wdouble-promotion # float silently becoming double is slow on the MCU
              $<$<COMPILE_LANGUAGE:CXX>:-Wnon-virtual-dtor>
  )
  if(DRONE_WARNINGS_AS_ERRORS)
    target_compile_options(drone_options INTERFACE -Werror)
  endif()
endif()

if(DRONE_SANITIZERS AND NOT MSVC AND NOT CMAKE_CROSSCOMPILING)
  set(_drone_sanitize -fsanitize=address,undefined)
  target_compile_options(
    drone_options INTERFACE ${_drone_sanitize} -fno-omit-frame-pointer
                            -fno-sanitize-recover=undefined
  )
  target_link_options(drone_options INTERFACE ${_drone_sanitize})
endif()

add_library(drone_embedded_rules INTERFACE)
add_library(drone::embedded_rules ALIAS drone_embedded_rules)

if(NOT MSVC)
  target_compile_options(
    drone_embedded_rules INTERFACE "$<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions;-fno-rtti>"
  )
  if(CMAKE_CROSSCOMPILING)
    target_compile_options(
      drone_embedded_rules
      INTERFACE "$<$<COMPILE_LANGUAGE:CXX>:-fno-threadsafe-statics;-fno-use-cxa-atexit>"
    )
  endif()
endif()
