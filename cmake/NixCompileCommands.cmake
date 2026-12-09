# Makes compile_commands.json complete when building inside a Nix shell, so editors work.
#
# Inside `nix develop`, the include paths of Nix-provided libraries (raylib, Catch2) reach
# the compiler through the NIX_CFLAGS_COMPILE environment variable, not the command line.
# CMake therefore treats them as built into the compiler and leaves them out of
# compile_commands.json. clangd started by an editor outside the Nix shell then reports
# "'raylib.h' file not found".
#
# Removing those paths from CMake's "implicit" list makes it write them out as normal
# -isystem flags. The compiler's own directories (standard library, libc) stay implicit.
# The build itself is unchanged: the compiler was already searching these directories.
#
# Include this after project(). It does nothing outside Nix.

if(DEFINED ENV{NIX_CFLAGS_COMPILE} AND NOT CMAKE_CROSSCOMPILING)
  separate_arguments(_nix_cflags NATIVE_COMMAND "$ENV{NIX_CFLAGS_COMPILE}")

  set(_nix_include_dirs "")
  set(_is_include_dir FALSE)
  foreach(_arg IN LISTS _nix_cflags)
    if(_is_include_dir)
      list(APPEND _nix_include_dirs "${_arg}")
      set(_is_include_dir FALSE)
    elseif(_arg STREQUAL "-isystem")
      set(_is_include_dir TRUE)
    endif()
  endforeach()

  if(_nix_include_dirs)
    foreach(_lang C CXX)
      if(CMAKE_${_lang}_IMPLICIT_INCLUDE_DIRECTORIES)
        list(REMOVE_ITEM CMAKE_${_lang}_IMPLICIT_INCLUDE_DIRECTORIES ${_nix_include_dirs})
      endif()
    endforeach()
  endif()

  unset(_nix_cflags)
  unset(_nix_include_dirs)
  unset(_is_include_dir)
endif()
