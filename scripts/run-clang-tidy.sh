#!/usr/bin/env bash
# Runs clang-tidy on our own C++ that builds on the PC, tests included. Not third-party code, and
# not the firmware's hardware code: host clang cannot analyse code built for the Arm toolchain.
# (The firmware's hardware-free libraries, protocols/ and firmware/core/, are checked.) Headers
# are checked through the sources that include them (HeaderFilterRegex in .clang-tidy).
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

# Each part adds its folder here when it moves in. git's `*` matches `/` too, so a folder brings
# everything under it: flight_core/ and protocols/ bring their tests. Not sim/unreal/Source: that
# is Unreal's own code, which needs Unreal's headers.
mapfile -t sources < <(git ls-files 'flight_core/*.cpp' 'protocols/*.cpp' 'firmware/core/*.cpp' \
    'firmware/tests/*.cpp' 'sim/core/*.cpp' 'sim/raylib/*.cpp' 'sim/tests/*.cpp' \
    'sim/unreal/bridge/*.cpp')
if [ "${#sources[@]}" -eq 0 ]; then
    echo "no sources to check"
    exit 0
fi

# One clang-tidy for each source, as many at a time as the machine has processors: one after
# another, the tests' Catch2 headers make this the slowest job in CI. A source's findings are
# printed together when it finishes, and xargs fails if any source did.
#
# -Wno-error: a build folder configured with -DDRONE_WARNINGS_AS_ERRORS=ON would otherwise turn
# clang's own compiler warnings into errors here. Those are the compilers' business (GCC and MSVC
# in CI), and clang doesn't warn about the same things as GCC.
check_one() {
    local output
    if ! output="$(clang-tidy -p "$build_dir" --quiet --warnings-as-errors='*' \
        --extra-arg=-Wno-error "$1" 2>&1)"; then
        printf '%s\n' "$output"
        return 1
    fi
}
export -f check_one
export build_dir

jobs="$(getconf _NPROCESSORS_ONLN 2>/dev/null || echo 2)"
echo "clang-tidy on ${#sources[@]} sources, $jobs at a time"
# shellcheck disable=SC2016 # the "$1" is for the bash that xargs starts, not for this one
printf '%s\0' "${sources[@]}" | xargs -0 -n 1 -P "$jobs" bash -c 'check_one "$1"' _
echo "clang-tidy found nothing."
