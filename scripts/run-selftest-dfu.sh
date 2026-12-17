#!/usr/bin/env bash
# Runs the Lucid H7's self-test over its USB socket alone (docs/firmware/5-lucid-h7.md): sends the
# program through the chip's built-in USB loader, starts it, waits for the board to come back to
# the loader by itself, reads the report out of the chip's RAM, prints it, and fails if any check
# failed.
#
#   cmake --build --preset firmware-lucid-debug --target selftest
#
# builds the self-test and runs this script on it.
#
# The board must be in its loader to begin with: hold BOOT while plugging in the USB cable. A
# board that already holds the self-test goes there by itself whenever it is powered.
#
# Usage: scripts/run-selftest-dfu.sh [--try-saving] [drone_selftest.bin]
#        With no file, sends nothing: reads the report of the self-test the board last ran.
#
#        --try-saving  ERASES THE BOARD'S SAVED SETTINGS. Writes a request at the start of the
#                      settings' flash sector, which the self-test answers by saving to the
#                      sector for real: twice, and once more after spoiling some of it on
#                      purpose. It leaves a record of the default settings. With no file, runs
#                      the self-test the board already holds.
#
# Needs dfu-util. Only ever uses the loader's first memory, `-a 0`, the flash. The second, `-a 1`,
# is the chip's option bytes, which this must never write.
set -euo pipefail

readonly loader="0483:df11"      # the STM32's built-in loader, as USB sees it
readonly flash=0x08000000        # where a program starts
readonly settings=0x081E0000     # the settings' sector: SETTINGS in bsp/lucid_h7/stm32h743.ld
readonly report=0x2001F000       # the report's page: .report in the same file
readonly report_size=4096
# kSaveRequest in bsp/lucid_h7/selftest.cpp, byte for byte.
readonly save_request='TRY SAVING: the self-test may erase and write this flash sector.'

try_saving=0
if [ "${1:-}" = "--try-saving" ]; then
    try_saving=1
    shift
fi
program="${1:-}"
if [ -n "$program" ] && [ ! -r "$program" ]; then
    echo "error: can't read $program" >&2
    exit 2
fi
if ! command -v dfu-util >/dev/null; then
    echo "error: dfu-util isn't installed" >&2
    exit 2
fi

work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT

# The number USB gave the loader when it appeared, or nothing if it isn't there. Every time a
# device appears it gets a new one: that is how a board that left and came back is told from one
# that never left.
loader_number() {
    local numbers
    # dfu-util fails if some other device on the computer won't open, which says nothing about
    # this one.
    numbers="$({ dfu-util -l 2>/dev/null || true; } |
        sed -n "s/^Found DFU: \[$loader\].*devnum=\([0-9]*\).*alt=0.*/\1/p")"
    printf '%s\n' "${numbers%%$'\n'*}"
}

before="$(loader_number)"
if [ -z "$before" ]; then
    echo "error: the board isn't in its loader. Unplug it, hold BOOT, and plug it in again." >&2
    exit 2
fi

if [ "$try_saving" -eq 1 ]; then
    # The loader erases the sector to write this, so whatever was saved there is gone from here.
    echo "Asking the self-test to try saving (this erases the settings' sector)..."
    printf '%s' "$save_request" >"$work/request.bin"
    dfu-util -d "$loader" -a 0 -s "$settings" -D "$work/request.bin" >"$work/request.log" 2>&1 || {
        cat "$work/request.log" >&2
        echo "error: writing the request failed" >&2
        exit 2
    }
    dfu-util -d "$loader" -a 0 -s "$settings:$(wc -c <"$work/request.bin")" \
        -U "$work/request-readback.bin" >"$work/request-readback.log" 2>&1 || {
        cat "$work/request-readback.log" >&2
        echo "error: reading the request back failed" >&2
        exit 2
    }
    if ! cmp -s "$work/request.bin" "$work/request-readback.bin"; then
        echo "error: the settings' sector doesn't hold the request that was sent" >&2
        exit 2
    fi
fi

if [ -n "$program" ]; then
    echo "Sending $(basename "$program") ($(wc -c <"$program") bytes)..."
    dfu-util -d "$loader" -a 0 -s "$flash" -D "$program" >"$work/send.log" 2>&1 || {
        cat "$work/send.log" >&2
        echo "error: sending the program failed" >&2
        exit 2
    }

    # Read it back and compare, before running it.
    dfu-util -d "$loader" -a 0 -s "$flash:$(wc -c <"$program")" -U "$work/readback.bin" \
        >"$work/readback.log" 2>&1 || {
        cat "$work/readback.log" >&2
        echo "error: reading the program back failed" >&2
        exit 2
    }
    if ! cmp -s "$program" "$work/readback.bin"; then
        echo "error: what the board holds isn't what was sent" >&2
        exit 2
    fi
fi

if [ -n "$program" ] || [ "$try_saving" -eq 1 ]; then
    # "Leave": the loader starts the program. The board drops off USB as it does, which dfu-util
    # may report as an error, so the test of whether it worked is the board coming back.
    echo "Running it..."
    dfu-util -d "$loader" -a 0 -s "$flash:leave" >"$work/leave.log" 2>&1 || true

    # The saves erase a flash sector three times over, at a second or two each.
    wait_s=15
    if [ "$try_saving" -eq 1 ]; then
        wait_s=60
    fi
    after=""
    for _ in $(seq 1 $((wait_s * 4))); do
        sleep 0.25
        after="$(loader_number)"
        if [ -n "$after" ] && [ "$after" != "$before" ]; then
            break
        fi
        after=""
    done
    if [ -z "$after" ]; then
        echo "error: the board didn't come back to its loader within $wait_s s." >&2
        echo "       Unplug it and plug it in again WITHOUT the button: the self-test runs when" >&2
        echo "       the board is powered. Then read its report with:  $0" >&2
        exit 2
    fi
fi

# The report's page. Not flash, so dfu-util must be told to go ahead (":force").
dfu-util -d "$loader" -a 0 -s "$report:$report_size:force" -U "$work/report.bin" \
    >"$work/report.log" 2>&1 || {
    cat "$work/report.log" >&2
    echo "error: reading the report failed" >&2
    exit 2
}

# The page is a marker ("RPT1"), the text's length as four bytes, low byte first, then the text.
if [ "$(head -c 4 "$work/report.bin" | tr -d '\0')" != "RPT1" ]; then
    echo "error: the board holds no report. Has it lost power since the self-test ran?" >&2
    exit 2
fi
length=0
shift_by=0
for byte in $(od -An -v -tu1 -j4 -N4 "$work/report.bin"); do
    length=$((length + (byte << shift_by)))
    shift_by=$((shift_by + 8))
done
if [ "$length" -gt $((report_size - 8)) ]; then
    echo "error: the report's length, $length, is more than its page holds" >&2
    exit 2
fi

text="$(tail -c +9 "$work/report.bin" | head -c "$length" | tr -d '\0')"
printf '%s\n' "$text"

if [[ "$text" =~ (^|$'\n')[0-9]+\ passed,\ ([0-9]+)\ failed\.($|$'\n') ]]; then
    [ "${BASH_REMATCH[2]}" -eq 0 ]
else
    echo "error: the self-test didn't finish" >&2
    exit 2
fi
