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
# board that already holds the self-test goes there by itself whenever it is powered, and one
# that is running the flight firmware is asked to go there (it refuses while armed). Afterwards
# the board holds the self-test: scripts/flash-dfu.sh puts the firmware back.
#
# Usage: scripts/run-selftest-dfu.sh [--try-saving] [--try-usb] [drone_selftest.bin]
#        With no file and no option, sends nothing: reads the report of the self-test the board
#        last ran. With an option and no file, runs the self-test the board already holds.
#
#        --try-saving  ERASES THE BOARD'S SAVED SETTINGS. Writes a request at the start of the
#                      settings' flash sector, which the self-test answers by saving to the
#                      sector for real: twice, and once more after spoiling some of it on
#                      purpose. It leaves a record of the default settings.
#
#        --try-usb     Sends bytes through the board's USB serial port. The self-test is a
#                      serial port for a few seconds on every run; with this, the script opens
#                      that port when it appears and checks that what it sends comes back
#                      (scripts/bench/usb_echo.py). The computer must let you open the port:
#                      scripts/udev/70-drone-project.rules says how.
#
# Needs dfu-util, and python3 for --try-usb and to ask the firmware. Only ever uses the loader's
# first memory, `-a 0`, the flash. The second, `-a 1`, is the chip's option bytes, which this
# must never write.
set -euo pipefail

# shellcheck source=lint-variants/selftest-with-54/scripts/lib/dfu.sh
source "$(dirname "$0")/lib/dfu.sh"

readonly report=0x2001E000 # the report's page: .report in bsp/lucid_h7/stm32h743.ld
readonly report_size=8192
# kSaveRequest in bsp/lucid_h7/selftest.cpp, byte for byte.
readonly save_request='TRY SAVING: the self-test may erase and write this flash sector.'

try_saving=0
try_usb=0
while [ $# -gt 0 ]; do
    case "$1" in
    --try-saving) try_saving=1 ;;
    --try-usb) try_usb=1 ;;
    -*)
        echo "error: no such option: $1" >&2
        exit 2
        ;;
    *) break ;;
    esac
    shift
done
if [ $# -gt 1 ]; then
    echo "error: one program at most, and options go before it: $2 would have been ignored." >&2
    echo "usage: $0 [--try-saving] [--try-usb] [drone_selftest.bin]" >&2
    exit 2
fi
program="${1:-}"
if [ -n "$program" ]; then
    if [ ! -r "$program" ]; then
        echo "error: can't read $program" >&2
        exit 2
    fi
    check_program "$program" || exit 2
fi
if ! command -v dfu-util >/dev/null; then
    echo "error: dfu-util isn't installed" >&2
    exit 2
fi
if [ "$try_usb" -eq 1 ] && ! command -v python3 >/dev/null; then
    echo "error: --try-usb needs python3" >&2
    exit 2
fi

work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT

take_the_board || exit 2
# With a program to send, a board that is running the firmware is asked for its loader. With
# none, the board's own program is the one to run or to have run, so it must be there already.
if [ -n "$program" ]; then
    enter_loader || exit 2
fi
before="$(loader_number)"
if [ -z "$before" ]; then
    if loader_refused; then
        echo "error: a board is in its loader, but this computer won't let you open it." >&2
        echo "       scripts/udev/70-drone-project.rules says how to allow it." >&2
    elif [ -n "$(serial_port_path)" ]; then
        echo "error: the board is running the firmware, not the self-test. Give this the" >&2
        echo "       self-test to send: drone_selftest.bin, from the build." >&2
    else
        echo "error: the board isn't in its loader. Unplug it, hold BOOT, and plug it in again." >&2
    fi
    exit 2
fi
check_loader || exit 2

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
    send_program "$program" "$work" || exit 2
fi

usb_result=""
if [ -n "$program" ] || [ "$try_saving" -eq 1 ] || [ "$try_usb" -eq 1 ]; then
    # "Leave": the loader starts the program. The board drops off USB as it does, which dfu-util
    # may report as an error, so the test of whether it worked is the board coming back.
    echo "Running it..."
    dfu-util -d "$loader" -a 0 -s "$flash:leave" >"$work/leave.log" 2>&1 || true

    # The checks take about 5 s and the USB check up to 5 more. The saves erase a flash sector
    # three times over, at a second or two each, and the bytes of --try-usb take a few seconds.
    wait_s=20
    if [ "$try_saving" -eq 1 ]; then
        wait_s=$((wait_s + 45))
    fi
    if [ "$try_usb" -eq 1 ]; then
        wait_s=$((wait_s + 30))
    fi
    after=""
    for _ in $(seq 1 $((wait_s * 10))); do
        sleep 0.1
        if [ "$try_usb" -eq 1 ] && [ -z "$usb_result" ]; then
            port="$(serial_port_path)"
            if [ -n "$port" ]; then
                # The board waits two seconds for this, so: now.
                echo "The board is a serial port, $port: sending it bytes..."
                usb_status=0
                python3 "$scripts_dir/bench/usb_echo.py" "$port" >"$work/usb.log" 2>&1 || usb_status=$?
                usb_result="$usb_status"
            fi
        fi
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

# head first, as it stops early: with tail before it, tail would now and then be cut off while still
# writing, and pipefail would end the script without printing the report.
text="$(head -c $((8 + length)) "$work/report.bin" | tail -c +9 | tr -d '\0')"
printf '%s\n' "$text"

# What the computer's side of --try-usb saw, after the board's own account of it above.
usb_ok=1
if [ "$try_usb" -eq 1 ]; then
    if [ -z "$usb_result" ]; then
        echo "USB, from the computer: the board never showed up as a serial port ($serial_port)."
        usb_ok=0
    else
        echo "USB, from the computer: $(cat "$work/usb.log")"
        [ "$usb_result" -eq 0 ] || usb_ok=0
    fi
fi

if [[ "$text" =~ (^|$'\n')[0-9]+\ passed,\ ([0-9]+)\ failed\.($|$'\n') ]]; then
    [ "${BASH_REMATCH[2]}" -eq 0 ] && [ "$usb_ok" -eq 1 ]
else
    echo "error: the self-test didn't finish" >&2
    exit 2
fi
