#!/usr/bin/env bash
# Runs clang-tidy on our own host-side C++ sources. Not tests, not third-party code, and not the
# firmware's hardware code: host clang cannot analyse code built for the Arm toolchain. (The
# firmware's hardware-free libraries, protocols/ and firmware/core/, are checked.) Headers are
# checked through the sources that include them (HeaderFilterRegex in .clang-tidy).
#
# Usage: scripts/run-clang-tidy.sh [build-dir]     (default: build/host-debug)
# The build directory must be configured first:  cmake --preset host-debug
set -euo pipefail

build_dir="${1:-build/host-debug}"
cd "$(dirname "$0")/.."

if [ ! -f "$build_dir/compile_commands.json" ]; then
    echo "error: $build_dir/compile_commands.json not found. Run: cmake --preset host-debug" >&2
    exit 1
fi

# Each part adds its folder here when it moves in. Not sim/unreal/Source: that is Unreal's own
# code, which needs Unreal's headers.
mapfile -t sources < <(git ls-files 'flight_core/*.cpp' 'protocols/*.cpp' 'firmware/core/*.cpp' \
    'sim/core/*.cpp' 'sim/raylib/*.cpp' 'sim/unreal/bridge/*.cpp')
if [ "${#sources[@]}" -eq 0 ]; then
    echo "no sources to check"
    exit 0
fi

clang-tidy -p "$build_dir" --quiet --warnings-as-errors='*' "${sources[@]}"
