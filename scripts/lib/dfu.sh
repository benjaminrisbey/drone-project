# shellcheck shell=bash
# What the scripts that reach the Lucid H7 through its USB socket share (flash-dfu.sh and
# run-selftest-dfu.sh): how to find the board, how to get it into its loader, and how to send it a
# program. Sourced by them, not run.
#
# On that socket the board is one of two USB devices at a time:
#   - the chip's built-in loader (DFU), when BOOT was held while plugging in, when a self-test
#     has finished, or when the firmware was asked to restart into it;
#   - a serial port, while the firmware runs (and for a few seconds of each self-test).
#
# Only ever uses the loader's first memory, `-a 0`, the flash. The second, `-a 1`, is the chip's
# option bytes, which nothing here may write.

readonly loader="0483:df11"      # the STM32's built-in loader, as USB sees it
readonly serial_port="1209:0001" # the firmware's serial port: kSettingsPort in bsp/lucid_h7/board.hpp
readonly flash=0x08000000        # where a program starts
# shellcheck disable=SC2034 # used by the two scripts that source this file
readonly settings=0x081E0000     # the settings' sector: SETTINGS in bsp/lucid_h7/stm32h743.ld

scripts_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)" # scripts/
readonly scripts_dir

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

# The firmware's serial port, if the computer has one now: the ttyACM whose USB device has the
# firmware's numbers. Linux only.
serial_port_path() {
    local tty id
    for tty in /sys/class/tty/ttyACM*; do
        [ -e "$tty/device" ] || continue
        id="$(cat "$tty/device/../idVendor" 2>/dev/null || true)"
        id="$id:$(cat "$tty/device/../idProduct" 2>/dev/null || true)"
        if [ "$id" = "$serial_port" ]; then
            printf '/dev/%s\n' "${tty##*/}"
            return
        fi
    done
}

# Gets the board into its loader, if it isn't there already. A board that is running the firmware
# is asked to restart into it: the settings link's LOADER, which the firmware refuses while armed
# (docs/firmware/3-settings-link.md). Fails, having said why, if the board can't be got there.
enter_loader() {
    local port
    if [ -n "$(loader_number)" ]; then
        return 0
    fi
    port="$(serial_port_path)"
    if [ -z "$port" ]; then
        echo "error: the board isn't in its loader, and isn't running the firmware either." >&2
        echo "       Unplug it, hold BOOT, and plug it in again." >&2
        return 1
    fi
    if ! command -v python3 >/dev/null; then
        echo "error: the board is running the firmware, and asking it for its loader needs python3." >&2
        echo "       Or unplug it, hold BOOT, and plug it in again." >&2
        return 1
    fi
    echo "The board is running the firmware ($port): asking it to restart into its loader..."
    if ! python3 "$scripts_dir/bench/settings_link.py" "$port" loader; then
        echo "error: the firmware didn't agree to. Is it armed? Is this the self-test, which is a" >&2
        echo "       serial port for a few seconds of every run? Try again; or unplug the board," >&2
        echo "       hold BOOT, and plug it in again." >&2
        return 1
    fi
    for _ in $(seq 1 100); do
        sleep 0.1
        if [ -n "$(loader_number)" ]; then
            return 0
        fi
    done
    echo "error: the firmware said yes, but the loader didn't appear within 10 s." >&2
    echo "       Unplug the board, hold BOOT, and plug it in again." >&2
    return 1
}

# Sends a program to the loader, then reads it back and compares, before anything runs it.
# `work` is a folder for the files this makes on the way.
send_program() {
    local program="$1" work="$2"
    dfu-util -d "$loader" -a 0 -s "$flash" -D "$program" >"$work/send.log" 2>&1 || {
        cat "$work/send.log" >&2
        echo "error: sending the program failed" >&2
        return 1
    }
    dfu-util -d "$loader" -a 0 -s "$flash:$(wc -c <"$program")" -U "$work/readback.bin" \
        >"$work/readback.log" 2>&1 || {
        cat "$work/readback.log" >&2
        echo "error: reading the program back failed" >&2
        return 1
    }
    if ! cmp -s "$program" "$work/readback.bin"; then
        echo "error: what the board holds isn't what was sent" >&2
        return 1
    fi
}
