#!/usr/bin/env bash
# Runs the board's self-test (docs/firmware/4-the-nucleo.md): presses Enter on its serial port,
# prints the report, and fails if any check failed. The self-test must be on the board already:
#
#   cmake --build --preset firmware-nucleo-debug --target flash-selftest
#
# or use the `selftest` target, which flashes it and then runs this script.
#
# Usage: scripts/run-selftest.sh [port]     (default: $DRONE_SERIAL_PORT, or /dev/ttyACM0)
set -euo pipefail

port="${1:-${DRONE_SERIAL_PORT:-/dev/ttyACM0}}"
if [ ! -c "$port" ]; then
    echo "error: no serial port at $port. Is the board plugged in? Pass its port as an argument." >&2
    exit 2
fi

# 115200 baud, and no translation of what goes through. (macOS spells the option -f.)
stty -F "$port" 115200 raw -echo clocal 2>/dev/null || stty -f "$port" 115200 raw -echo clocal
exec 3<>"$port"

# Throw away what the board printed before now: its "ready" lines.
while IFS= read -r -t 0.5 _ <&3; do :; done || true

printf '\n' >&3

# The longest check prints nothing for about two seconds.
result=""
while IFS= read -r -t 20 line <&3; do
    line="${line%$'\r'}"
    printf '%s\n' "$line"
    if [[ "$line" =~ ^[0-9]+\ passed,\ ([0-9]+)\ failed\.$ ]]; then
        result="${BASH_REMATCH[1]}"
        break
    fi
done || true

if [ -z "$result" ]; then
    echo "error: the self-test didn't finish. Is it the self-test that's on the board?" >&2
    exit 2
fi
[ "$result" -eq 0 ]
