# shellcheck shell=bash
# What the scripts that reach the Lucid H7 through its USB socket share (flash-dfu.sh and
# run-selftest-dfu.sh): how to find the board, how to tell it from another device, how to get it
# into its loader, and how to send it a program. Sourced by them, not run.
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
# The flash as this board's chip, an STM32H743, names it to dfu-util: 16 sectors of 128 KiB.
# Every STM32's loader has the same USB numbers, a radio's and another flight controller's too.
# This is what tells most of them from the board: another chip has other sectors.
readonly loader_flash='@Internal Flash +/0x08000000/16\*128Kg'

scripts_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)" # scripts/
readonly scripts_dir
# Where Linux lists its serial ports. The scripts' own tests (scripts/tests/) point this at a
# folder of theirs, so that they can never find a real board and ask it for its loader.
readonly tty_root="${DRONE_TEST_TTY_ROOT:-/sys/class/tty}"

# What dfu-util lists of the STM32 loaders it can see: a line for each memory of each. A device
# dfu-util may not open is not among them: loader_refused says whether there is one.
loaders_listed() {
    # dfu-util fails if some other device on the computer won't open, which says nothing about
    # this one.
    { dfu-util -l 2>/dev/null || true; } | grep "^Found DFU: \[$loader\]" || true
}

# The number USB gave the loader when it appeared, or nothing if it isn't there. Every time a
# device appears it gets a new one: that is how a board that left and came back is told from one
# that never left.
loader_number() {
    local numbers
    numbers="$(loaders_listed | sed -n "s/.*devnum=\([0-9]*\).*alt=0.*/\1/p")"
    printf '%s\n' "${numbers%%$'\n'*}"
}

# True if a loader is plugged in that this user may not open. dfu-util says so, and lists
# nothing for it, which looked the same as no board at all.
loader_refused() {
    { dfu-util -l 2>&1 >/dev/null || true; } | grep -q "Cannot open DFU device $loader"
}

# Checks that the one loader there is this board's, before anything is sent to it. Fails, having
# said why, if more than one STM32 is in its loader, or if the one that is has another chip's
# flash. It can't tell this board from another with the same chip: one board at a time.
check_loader() {
    local flashes name
    # Each device lists its flash once, as alt=0: a line a device. (Not counted by their USB
    # numbers, which two devices on two USB buses can share.)
    flashes="$(loaders_listed | grep 'alt=0,' || true)"
    if [ "$(printf '%s\n' "$flashes" | wc -l)" -gt 1 ]; then
        echo "error: more than one STM32 is in its loader, and they all look alike from here." >&2
        echo "       Unplug every one but the board, so the program can't go to the wrong one." >&2
        echo "       Nothing was sent." >&2
        return 1
    fi
    name="$(printf '%s\n' "$flashes" | sed -n 's/.*alt=0, name="\([^"]*\)".*/\1/p')"
    if ! printf '%s\n' "$name" | grep -qE "^$loader_flash\$"; then
        echo "error: the STM32 in its loader isn't this board's chip. Its flash is listed as" >&2
        echo "         ${name:-nothing at all}" >&2
        echo "       and the Lucid H7's is 16 sectors of 128 KiB (16*128Kg) at 0x08000000." >&2
        echo "       Is something else in its loader, a radio or another flight controller?" >&2
        echo "       Unplug it. Nothing was sent." >&2
        return 1
    fi
}

# The firmware's serial port, if the computer has one now: the ttyACM whose USB device has the
# firmware's numbers. Linux only.
serial_port_path() {
    local tty id
    for tty in "$tty_root"/ttyACM*; do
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
    if loader_refused; then
        echo "error: a board is in its loader, but this computer won't let you open it." >&2
        echo "       scripts/udev/70-drone-project.rules says how to allow it. Then unplug the" >&2
        echo "       board and plug it in again." >&2
        return 1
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

# One script at a time: two that talk to the loader at once would each wreck what the other
# was sending, and more than one session uses this board. Takes a lock that lasts for as long
# as the script runs, or fails, having said who holds it. Without `flock` there is no lock.
take_the_board() {
    local lock="${XDG_RUNTIME_DIR:-/tmp}/drone-project-board.lock"
    command -v flock >/dev/null || return 0
    # Opened for appending, so that failing to get the lock doesn't wipe the holder's name. A
    # file that can't be opened at all is no reason not to flash: then there is no lock either.
    if ! { exec 9>>"$lock"; } 2>/dev/null; then
        echo "note: can't open $lock," >&2
        echo "      so nothing stops another script using the board meanwhile." >&2
        return 0
    fi
    if ! flock --nonblock 9; then
        echo "error: another script is using the board: $(cat "$lock" 2>/dev/null)" >&2
        echo "       Wait for it to finish. Nothing was sent." >&2
        return 1
    fi
    printf '%s, started %s (process %s)\n' "$(basename "$0")" "$(date '+%H:%M:%S')" "$$" >"$lock"
}

# The four bytes at an offset in a file, as the number they are with the low byte first.
word_of() {
    local value=0 shift_by=0 byte
    for byte in $(od -An -v -tu1 -j"$2" -N4 "$1"); do
        value=$((value + (byte << shift_by)))
        shift_by=$((shift_by + 8))
    done
    printf '%s\n' "$value"
}

# Checks that a file is a program for this chip, as the build makes one: a .bin. Its first two
# words are where its stack starts, in the chip's RAM, and where its code does, in the flash. An
# .elf or a .hex has neither. And it must end before the settings' sector. Fails, having said
# why, if it isn't one.
check_program() {
    local program="$1" size stack_top entry
    size="$(wc -c <"$program")"
    # The top byte of where the stack starts: 0x20 and 0x24 are where the chip has RAM for one.
    stack_top=$(($(word_of "$program" 0) >> 24))
    entry="$(word_of "$program" 4)"
    if [ "$size" -lt 8 ] ||
        { [ "$stack_top" -ne $((0x20)) ] && [ "$stack_top" -ne $((0x24)) ]; } ||
        [ $((entry >> 24)) -ne $((flash >> 24)) ] ||
        [ $((entry & 1)) -ne 1 ]; then # code addresses are odd on this CPU
        echo "error: $program doesn't look like a program for this chip." >&2
        echo "       Give it the .bin the build makes, not the .elf or the .hex." >&2
        return 1
    fi
    # The copy of the whole flash made before the first flash doesn't end before the settings:
    # "Keeping a way back" on the wiki's Lucid page says how to put that one back.
    if [ "$size" -gt $((settings - flash)) ]; then
        echo "error: $program is $size bytes, which would reach the settings' sector." >&2
        return 1
    fi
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
