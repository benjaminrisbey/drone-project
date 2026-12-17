#!/usr/bin/env bash
# Sends a program to the Lucid H7 over its USB socket alone (docs/firmware/5-lucid-h7.md), through
# the chip's built-in USB loader: gets the board into the loader, sends the program, reads it back
# to compare, and starts it.
#
#   cmake --build --preset firmware-lucid-release
#   scripts/flash-dfu.sh build/firmware-lucid-release/firmware/drone_firmware.bin
#
# No button is needed if the board is running the flight firmware, which is asked to restart into
# its loader (it refuses while armed), or if it holds the self-test, which ends there. Otherwise:
# hold BOOT while plugging in the USB cable.
#
# Propellers off. The program starts as soon as it is sent.
#
# Usage: scripts/flash-dfu.sh program.bin
#
# Needs dfu-util, and python3 to ask the firmware. Only ever uses the loader's first memory,
# `-a 0`, the flash. The second, `-a 1`, is the chip's option bytes, which this must never write.
set -euo pipefail

# shellcheck source=scripts/lib/dfu.sh
source "$(dirname "$0")/lib/dfu.sh"

if [ $# -ne 1 ] || [ "${1#-}" != "$1" ]; then
    echo "usage: $0 program.bin" >&2
    exit 2
fi
program="$1"
if [ ! -r "$program" ]; then
    echo "error: can't read $program" >&2
    exit 2
fi
if ! command -v dfu-util >/dev/null; then
    echo "error: dfu-util isn't installed" >&2
    exit 2
fi

# A program is the .bin the build makes: its first two words are where its stack starts, in the
# chip's RAM, and where its code does, in the flash. An .elf or a .hex has neither.
word() {
    local value=0 shift_by=0 byte
    for byte in $(od -An -v -tu1 -j"$1" -N4 "$program"); do
        value=$((value + (byte << shift_by)))
        shift_by=$((shift_by + 8))
    done
    printf '%s\n' "$value"
}
size="$(wc -c <"$program")"
stack_top=$(($(word 0) >> 24)) # 0x20 and 0x24 are where the chip has RAM for a stack
entry="$(word 4)"
looks_right=1
[ "$size" -ge 8 ] || looks_right=0
[ "$stack_top" -eq $((0x20)) ] || [ "$stack_top" -eq $((0x24)) ] || looks_right=0
[ $((entry >> 24)) -eq $((flash >> 24)) ] || looks_right=0
[ $((entry & 1)) -eq 1 ] || looks_right=0 # code addresses are odd on this CPU
if [ "$looks_right" -eq 0 ]; then
    echo "error: $program doesn't look like a program for this chip." >&2
    echo "       Give it the .bin the build makes, not the .elf or the .hex." >&2
    exit 2
fi
# And it ends before the settings' sector. The copy of the whole flash made before the first
# flash doesn't: "Keeping a way back" on the wiki's Lucid page says how to put that one back.
if [ "$size" -gt $((settings - flash)) ]; then
    echo "error: $program is $size bytes, which would reach the settings' sector." >&2
    exit 2
fi

work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT

enter_loader || exit 2
before="$(loader_number)"

echo "Sending $(basename "$program") ($size bytes)..."
send_program "$program" "$work" || exit 2

# "Leave": the loader starts the program. The board drops off USB as it does, which dfu-util may
# report as an error, so the test of whether it worked is the loader going.
echo "Starting it..."
dfu-util -d "$loader" -a 0 -s "$flash:leave" >"$work/leave.log" 2>&1 || true
gone=0
for _ in $(seq 1 50); do
    sleep 0.1
    if [ "$(loader_number)" != "$before" ]; then
        gone=1
        break
    fi
done
if [ "$gone" -eq 0 ]; then
    cat "$work/leave.log" >&2
    echo "error: the program is on the board, but the loader didn't start it." >&2
    echo "       Unplug the board and plug it in again, without the button." >&2
    exit 2
fi

# The flight firmware is a serial port within a second. The blink program never is one.
port=""
for _ in $(seq 1 50); do
    port="$(serial_port_path)"
    [ -z "$port" ] || break
    sleep 0.1
done
if [ -n "$port" ]; then
    echo "It is running, and the board is a serial port: $port"
else
    echo "It was started. The board isn't a serial port, as it would be under the flight firmware."
fi
