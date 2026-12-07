#!/usr/bin/env bash
# Runs clang-tidy on our own host-side C++ sources (not tests, not third-party code, not
# firmware: host clang cannot analyse code built for the Arm toolchain). Headers are checked
# through the sources that include them (HeaderFilterRegex in .clang-tidy).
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

# Each part adds its folder here when it moves in.
mapfile -t sources < <(git ls-files 'flight_core/*.cpp')
if [ "${#sources[@]}" -eq 0 ]; then
    echo "no sources to check"
    exit 0
fi

clang-tidy -p "$build_dir" --quiet --warnings-as-errors='*' "${sources[@]}"
