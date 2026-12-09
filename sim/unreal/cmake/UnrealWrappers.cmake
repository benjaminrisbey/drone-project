# Unreal's build of our libraries.
#
# Unreal compiles with its own clang and C++ library on Linux, so it can't link a library our CMake
# built. Its DroneSimCore module (unreal/Source/DroneSimCore) compiles flight_core's and sim_core's
# own .cpp files instead, through one wrapper .cpp per library that #includes them all. This file
# writes those wrappers from the libraries' source lists, so a file added to a library can't be
# left out of Unreal's build:
#
#   cmake --build --preset host-debug --target unreal_wrappers
#
# then commit what changed in unreal/Source/DroneSimCore/Private/Generated. CI runs the same target
# and fails if that changes anything (.github/workflows/ci.yml).
#
# Every build here also compiles the committed wrappers as Unreal does, each library as one
# translation unit, and without exceptions or RTTI (unreal_wrappers_objects, never linked). That
# catches, without Unreal, the ways a library that builds fine here can still break Unreal's build:
# two of its files using the same file-local name (in an anonymous namespace, say), a try or a
# dynamic_cast in sim_core, which CMake builds with both.
#
# Included, this file adds those two targets. Run as a script, it is the generator itself.

set(DRONE_UNREAL_LIBRARIES flight_core sim_core)

if(CMAKE_SCRIPT_MODE_FILE)
  # cmake -DINPUT=<file> -DOUTPUT_DIR=<dir> -P UnrealWrappers.cmake
  # INPUT, written by file(GENERATE) below, sets each library's source directory, sources and
  # compile definitions, as CMake knows them once every CMakeLists.txt has run.
  include("${INPUT}")

  foreach(library IN LISTS DRONE_UNREAL_LIBRARIES)
    set(source_dir "${drone_${library}_source_dir}")
    set(includes "")
    foreach(source IN LISTS drone_${library}_sources)
      cmake_path(ABSOLUTE_PATH source BASE_DIRECTORY "${source_dir}" NORMALIZE)
      cmake_path(GET source EXTENSION LAST_ONLY extension)
      if(extension MATCHES "^\\.(h|hh|hpp|inl)$")
        continue() # a header listed with the sources: its .cpp files include it
      elseif(NOT extension MATCHES "^\\.(cpp|cc|cxx)$")
        message(FATAL_ERROR "${library}: can't put ${source} into Unreal's wrapper")
      endif()
      file(RELATIVE_PATH relative "${OUTPUT_DIR}" "${source}")
      list(APPEND includes "#include \"${relative}\"")
    endforeach()
    # In order, so the wrapper doesn't change when a file moves within the library's list.
    list(SORT includes)
    list(JOIN includes "\n" includes)

    set(definitions "")
    foreach(definition IN LISTS drone_${library}_definitions)
      # NAME=VALUE, or a bare NAME, which the compiler defines as 1.
      if(definition MATCHES "^([^=]+)=(.*)$")
        string(STRIP "#define ${CMAKE_MATCH_1} ${CMAKE_MATCH_2}" line)
      else()
        set(line "#define ${definition} 1")
      endif()
      string(APPEND definitions "${line}\n")
    endforeach()
    if(definitions)
      set(definitions
          "\n// What CMake defines when it compiles each of the library's files.\n${definitions}"
      )
    endif()

    set(text
        "// Written by cmake/UnrealWrappers.cmake from ${library}'s source list: don't edit it.
// After adding a file to ${library} or taking one out, run
//   cmake --build --preset host-debug --target unreal_wrappers
// and commit this file. Unreal compiles it, and so ${library}'s own sources, as one translation
// unit.
// clang-format off
${definitions}
${includes}
"
    )
    set(wrapper "${OUTPUT_DIR}/${library}.cpp")
    set(old "")
    if(EXISTS "${wrapper}")
      file(READ "${wrapper}" old)
    endif()
    # Written only when it changes, so Unreal doesn't rebuild the module for nothing.
    if(NOT old STREQUAL text)
      file(WRITE "${wrapper}" "${text}")
      message(STATUS "Wrote ${wrapper}")
    endif()
  endforeach()
  return()
endif()

set(DRONE_UNREAL_WRAPPER_DIR "${PROJECT_SOURCE_DIR}/unreal/Source/DroneSimCore/Private/Generated")

# The generator's input, filled in at generate time: after every CMakeLists.txt has run, so a
# source added to a library anywhere is in its list. The definitions include those the library
# gets from what it links.
set(_drone_unreal_input "${CMAKE_CURRENT_BINARY_DIR}/unreal_wrappers_input.cmake")
set(_drone_unreal_input_text "")
foreach(library IN LISTS DRONE_UNREAL_LIBRARIES)
  string(
    APPEND
    _drone_unreal_input_text
    "set(drone_${library}_source_dir [==[$<TARGET_PROPERTY:${library},SOURCE_DIR>]==])\n"
    "set(drone_${library}_sources [==[$<TARGET_PROPERTY:${library},SOURCES>]==])\n"
    "set(drone_${library}_definitions [==[$<TARGET_PROPERTY:${library},COMPILE_DEFINITIONS>]==])\n"
  )
endforeach()
file(GENERATE OUTPUT "${_drone_unreal_input}" CONTENT "${_drone_unreal_input_text}")

list(JOIN DRONE_UNREAL_LIBRARIES " and " _drone_unreal_names)
add_custom_target(
  unreal_wrappers
  COMMAND "${CMAKE_COMMAND}" "-DINPUT=${_drone_unreal_input}"
          "-DOUTPUT_DIR=${DRONE_UNREAL_WRAPPER_DIR}" -P "${CMAKE_CURRENT_LIST_FILE}"
  COMMENT "Writing Unreal's wrappers for ${_drone_unreal_names} (unreal/Source/DroneSimCore)"
  VERBATIM
)

# The committed wrappers, compiled the way Unreal compiles them. Only those that exist: a new
# library's appears when unreal_wrappers first writes it.
set(_drone_unreal_wrappers "")
foreach(library IN LISTS DRONE_UNREAL_LIBRARIES)
  if(EXISTS "${DRONE_UNREAL_WRAPPER_DIR}/${library}.cpp")
    list(APPEND _drone_unreal_wrappers "${DRONE_UNREAL_WRAPPER_DIR}/${library}.cpp")
  endif()
endforeach()
if(_drone_unreal_wrappers)
  add_library(unreal_wrappers_objects OBJECT ${_drone_unreal_wrappers})
  # The libraries' include paths, our warnings, and no exceptions or RTTI, as in Unreal's builds of
  # the simulator. The definitions come from the wrappers themselves, as in Unreal.
  target_link_libraries(
    unreal_wrappers_objects PRIVATE ${DRONE_UNREAL_LIBRARIES} drone::options drone::embedded_rules
  )
endif()
