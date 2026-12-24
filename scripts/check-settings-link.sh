#!/usr/bin/env bash
# Checks the two ends of the settings link against each other, on the PC. It builds the
# firmware's settings link into a small program (firmware/tests/settings_link/bridge.cpp) and runs
# the settings page's own code against it (configurator/tests/firmware.test.ts), so a change that
# only one side got shows up without a board.
#
# Usage: scripts/check-settings-link.sh [preset]     (default: host-debug)
set -euo pipefail

preset="${1:-host-debug}"
cd "$(dirname "$0")/.."

if [ ! -f "build/$preset/build.ninja" ]; then
    # In CI, with warnings as errors, as everything else there is built (CONTRIBUTING.md): only
    # this script builds the program, so nothing else would hold it to that.
    cmake --preset "$preset" ${CI:+-DDRONE_WARNINGS_AS_ERRORS=ON}
fi
cmake --build --preset "$preset" --target settings_link_bridge

cd configurator
if [ ! -d node_modules ]; then
    npm ci
fi
SETTINGS_LINK_BRIDGE="$PWD/../build/$preset/tests/settings_link_bridge" \
    npx vitest run tests/firmware.test.ts
