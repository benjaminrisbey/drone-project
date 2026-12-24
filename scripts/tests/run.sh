#!/usr/bin/env bash
# Tests of the scripts that send a program to the board (flash-dfu.sh, run-selftest-dfu.sh and
# what they share, lib/dfu.sh), with no board. `dfu-util` is a pretend one, fake-dfu-util.py
# beside this file, which keeps a pretend flash in a folder and notes down what it was asked.
#
# What they are for: the scripts must send a program to the board and to nothing else. Every
# STM32's loader looks the same to USB, so most of these plug in something else, or hand the
# script something that isn't a program, and check that nothing was written.
#
# Usage: scripts/tests/run.sh
#
# Needs bash, python3 and flock. CI runs it in its lint job. It takes about 15 s: two of the
# cases wait 5 s each for a board that never answers.
set -euo pipefail

here="$(cd "$(dirname "$0")" && pwd)"
scripts="$(dirname "$here")"
root="$(mktemp -d)"
trap 'rm -rf "$root"' EXIT

# The pretend dfu-util goes first on PATH, and nothing is run unless it is the one a script
# would find: these tests must never reach a real board. Nor may the pretend serial port be a
# real one (fake-dfu-util.py says why it can't be).
mkdir "$root/bin"
ln -s "$here/fake-dfu-util.py" "$root/bin/dfu-util"
export PATH="$root/bin:$PATH"
readonly pretend_port=ttyACMpretend
if [ "$(command -v dfu-util)" != "$root/bin/dfu-util" ] || [ -e "/dev/$pretend_port" ]; then
    echo "error: the pretend dfu-util or serial port isn't the one a script would use." >&2
    echo "       Nothing was run." >&2
    exit 2
fi

# The files a script can be handed. A program, as the build makes one, starts with where its
# stack does (0x20008000) and where its code does (0x08005FC5, odd as code addresses are).
filler() { head -c "$1" /dev/zero | tr '\0' 'P'; }
good="$root/drone_firmware.bin"
{
    printf '\x00\x80\x00\x20\xc5\x5f\x00\x08'
    filler 5000
} >"$good"
elf="$root/drone_firmware.elf"
{
    printf '\x7fELF\x01\x01\x01\x00'
    filler 5000
} >"$elf"
hex="$root/drone_firmware.hex"
printf ':020000040800F2\n:20000000008000200D5F0008\n' >"$hex"
even="$root/even-start.bin" # its code would start at an even address, which no program's does
{
    printf '\x00\x80\x00\x20\xc4\x5f\x00\x08'
    filler 5000
} >"$even"
stack_nowhere="$root/stack-nowhere.bin" # its stack would be at 0x30008000: no RAM there
{
    printf '\x00\x80\x00\x30\xc5\x5f\x00\x08'
    filler 5000
} >"$stack_nowhere"
code_in_ram="$root/code-in-ram.bin" # its code would start at 0x20005FC5: not in the flash
{
    printf '\x00\x80\x00\x20\xc5\x5f\x00\x20'
    filler 5000
} >"$code_in_ram"
other_ram="$root/stack-in-the-other-ram.bin" # a program, its stack in the chip's other RAM
{
    printf '\x00\x00\x08\x24\xc5\x5f\x00\x08'
    filler 5000
} >"$other_ram"
empty="$root/empty.bin"
: >"$empty"
whole_flash="$root/whole-flash.bin" # a program's start, but as long as the chip's flash
{
    printf '\x00\x80\x00\x20\xc5\x5f\x00\x08'
    filler $((2 * 1024 * 1024 - 8))
} >"$whole_flash"

cases=0
failed=0
name=""
state=""
status=0
case_failed=0

# Starts a case: a computer with nothing plugged in, all its own.
begin() {
    name="$1"
    cases=$((cases + 1))
    case_failed=0
    state="$root/$cases"
    mkdir -p "$state/dfu" "$state/tty" "$state/run"
    export FAKE_DFU="$state/dfu" FAKE_TTY="$state/tty"
    export DRONE_TEST_TTY_ROOT="$state/tty" XDG_RUNTIME_DIR="$state/run"
    : >"$FAKE_DFU/devices"
    : >"$FAKE_DFU/calls.log"
    : >"$state/out"
    echo gone >"$FAKE_DFU/after-leave"
}

# Plugs in STM32s that are in their loaders: "<USB number> <chip> [<USB place>]" each.
plug_in() { printf '%s\n' "$@" >"$FAKE_DFU/devices"; }

# Makes the board a serial port, as it is while it runs the firmware.
firmware_port() {
    mkdir -p "$FAKE_TTY/$pretend_port/device"
    echo 1209 >"$FAKE_TTY/$pretend_port/idVendor"
    echo 0001 >"$FAKE_TTY/$pretend_port/idProduct"
}

# What the self-test leaves in the chip's RAM: "RPT1", the text's length in four bytes, the text.
report() {
    local length=${#1}
    {
        printf 'RPT1'
        # shellcheck disable=SC2059 # the format is the bytes
        printf "$(printf '\\x%02x\\x%02x\\x00\\x00' $((length & 255)) $((length >> 8)))"
        printf '%s' "$1"
    } >"$FAKE_DFU/report.bin"
}

# Runs one of the scripts, keeping what it said and how it ended.
run() {
    status=0
    "$scripts/$1" "${@:2}" >"$state/out" 2>&1 || status=$?
}

# The same, while another script holds the board.
run_while_held() {
    local lock="$XDG_RUNTIME_DIR/drone-project-board.lock"
    status="$(
        exec 8>>"$lock"
        flock 8
        echo "run-selftest-dfu.sh, started 12:00:00 (process 1)" >"$lock"
        ended=0
        "$scripts/$1" "${@:2}" >"$state/out" 2>&1 || ended=$?
        echo "$ended"
    )"
}

wrong() {
    if [ "$case_failed" -eq 0 ]; then
        case_failed=1
        failed=$((failed + 1))
        echo "FAILED  $name"
        sed 's/^/        | /' "$state/out"
    fi
    echo "        $1"
}
ends_with() { [ "$status" -eq "$1" ] || wrong "it ended with $status, not $1"; }
says() { grep -qF -- "$1" "$state/out" || wrong "it didn't say: $1"; }
# What dfu-util was asked, but for listing: a line a call.
asked() { grep -v -- '^-l$' "$FAKE_DFU/calls.log" || true; }
wrote_nothing() {
    local wrote
    wrote="$(asked | grep -- ' -D ' || true)"
    [ -z "$wrote" ] || wrong "it wrote to the device: $wrote"
}
read_nothing() {
    local read_back
    read_back="$(asked | grep -- ' -U ' || true)"
    [ -z "$read_back" ] || wrong "it read from the device: $read_back"
}
started_nothing() {
    [ -z "$(asked | grep -- ':leave' || true)" ] || wrong "it started the device's program"
}
# Not so much as a look for the board: the script stopped before that.
asked_nothing() {
    [ ! -s "$FAKE_DFU/calls.log" ] || wrong "it ran dfu-util: $(head -n 1 "$FAKE_DFU/calls.log")"
}
# It may have looked for the board, and did nothing to it.
touched_nothing() {
    [ -z "$(asked)" ] || wrong "it asked dfu-util for: $(asked | head -n 1)"
}
# The option bytes are the loader's other memory, `-a 1`, which nothing may ever write.
only_the_flash() {
    [ -z "$(asked | grep -v -- ' -a 0 ' || true)" ] || wrong "it used another memory than the flash's"
}
# The pretend flash holds this file at this offset.
flash_holds() {
    cmp -s "$1" <(tail -c +$((${2:-0} + 1)) "$FAKE_DFU/flash.bin" | head -c "$(wc -c <"$1")") ||
        wrong "the flash doesn't hold $(basename "$1") at ${2:-0}"
}
done_with() { [ "$case_failed" -ne 0 ] || echo "ok      $name"; }

# A board that isn't the board, however it is asked: nothing is written, read or started.
refuses_the_device() {
    ends_with 2
    says "$1"
    says "Nothing was sent."
    wrote_nothing
    read_nothing
    started_nothing
}

echo "flash-dfu.sh"

begin "the board in its loader gets the program, read back, then started"
plug_in "7 h743"
echo firmware >"$FAKE_DFU/after-leave"
run flash-dfu.sh "$good"
ends_with 0
says "Sending drone_firmware.bin (5008 bytes)..."
says "the board is a serial port: /dev/$pretend_port"
flash_holds "$good"
only_the_flash
[ "$(asked | wc -l)" -eq 3 ] || wrong "it asked dfu-util for more than a write, a read and a start"
done_with

begin "a program that is never a serial port is started all the same"
plug_in "7 h743"
run flash-dfu.sh "$good"
ends_with 0
says "It was started. The board isn't a serial port"
done_with

begin "another flight controller's chip in its loader is refused"
plug_in "7 f405"
run flash-dfu.sh "$good"
refuses_the_device "the STM32 in its loader isn't this board's chip"
says "@Internal Flash  /0x08000000/04*016Kg,01*064Kg,07*128Kg"
done_with

begin "a chip of the board's family with another flash is refused"
plug_in "7 h750"
run flash-dfu.sh "$good"
refuses_the_device "the STM32 in its loader isn't this board's chip"
done_with

begin "the board and another STM32 in their loaders together are refused"
plug_in "7 h743" "8 f405"
run flash-dfu.sh "$good"
refuses_the_device "more than one STM32 is in its loader"
done_with

begin "two boards with the same chip are refused: nothing tells them apart"
plug_in "7 h743" "8 h743"
run flash-dfu.sh "$good"
refuses_the_device "more than one STM32 is in its loader"
done_with

begin "two STM32s with the same USB number, on two buses, are still two"
plug_in "7 f405 1-2" "7 h743 3-1"
run flash-dfu.sh "$good"
refuses_the_device "more than one STM32 is in its loader"
done_with

begin "a loader the computer won't open is called that, not a missing board"
plug_in "7 h743"
touch "$FAKE_DFU/refused"
run flash-dfu.sh "$good"
ends_with 2
says "this computer won't let you open it"
says "scripts/udev/70-drone-project.rules"
wrote_nothing
done_with

begin "with nothing plugged in, it says how to get the board into its loader"
run flash-dfu.sh "$good"
ends_with 2
says "the board isn't in its loader, and isn't running the firmware either"
wrote_nothing
done_with

begin "a board running firmware that doesn't answer gets nothing sent"
firmware_port
run flash-dfu.sh "$good"
ends_with 2
says "asking it to restart into its loader"
says "the firmware didn't agree to"
touched_nothing
done_with

begin "a program whose stack is in the chip's other RAM is one too"
plug_in "7 h743"
echo firmware >"$FAKE_DFU/after-leave"
run flash-dfu.sh "$other_ram"
ends_with 0
flash_holds "$other_ram"
done_with

for not_a_program in "$elf" "$hex" "$even" "$stack_nowhere" "$code_in_ram" "$empty"; do
    begin "$(basename "$not_a_program") is refused: it isn't a program for this chip"
    plug_in "7 h743"
    run flash-dfu.sh "$not_a_program"
    ends_with 2
    says "doesn't look like a program for this chip"
    asked_nothing
    done_with
done

begin "a file that would reach the settings' sector is refused"
plug_in "7 h743"
run flash-dfu.sh "$whole_flash"
ends_with 2
says "which would reach the settings' sector"
asked_nothing
done_with

begin "no file, two files or an option: the usage, and nothing else"
plug_in "7 h743"
run flash-dfu.sh
ends_with 2
says "usage:"
run flash-dfu.sh "$good" "$good"
ends_with 2
says "usage:"
run flash-dfu.sh --force
ends_with 2
says "usage:"
asked_nothing
done_with

begin "a write that goes wrong is caught by reading it back, and never started"
plug_in "7 h743"
touch "$FAKE_DFU/spoil-writes"
run flash-dfu.sh "$good"
ends_with 2
says "what the board holds isn't what was sent"
started_nothing
done_with

begin "a loader that doesn't start the program is reported"
plug_in "7 h743"
echo stays >"$FAKE_DFU/after-leave"
run flash-dfu.sh "$good"
ends_with 2
says "the program is on the board, but the loader didn't start it"
done_with

begin "while another script has the board, nothing is sent, and it says who"
plug_in "7 h743"
run_while_held flash-dfu.sh "$good"
ends_with 2
says "another script is using the board: run-selftest-dfu.sh, started 12:00:00 (process 1)"
says "Nothing was sent."
asked_nothing
done_with

begin "the board is free again once a script has finished with it"
plug_in "7 h743"
echo firmware >"$FAKE_DFU/after-leave"
run flash-dfu.sh "$good"
ends_with 0
rm -r "${FAKE_TTY:?}/$pretend_port"
plug_in "9 h743"
run flash-dfu.sh "$good"
ends_with 0
done_with

begin "with nowhere to keep the lock, it says so and flashes"
plug_in "7 h743"
echo firmware >"$FAKE_DFU/after-leave"
export XDG_RUNTIME_DIR="$state/no-such-folder"
run flash-dfu.sh "$good"
ends_with 0
says "nothing stops another script using the board meanwhile"
flash_holds "$good"
done_with

echo "run-selftest-dfu.sh"
readonly passed=$'Lucid H7 self-test\nGyro: ok\n12 passed, 0 failed.\n'
readonly request='TRY SAVING: the self-test may erase and write this flash sector.'
readonly settings_offset=$((0x1E0000))

begin "the self-test is sent, run, and its report read: all passed"
plug_in "7 h743"
echo back >"$FAKE_DFU/after-leave"
report "$passed"
run run-selftest-dfu.sh "$good"
ends_with 0
says "Gyro: ok"
says "12 passed, 0 failed."
flash_holds "$good"
only_the_flash
done_with

begin "a failed check fails the script"
plug_in "7 h743"
echo back >"$FAKE_DFU/after-leave"
report $'Lucid H7 self-test\nGyro: FAILED\n11 passed, 1 failed.\n'
run run-selftest-dfu.sh "$good"
ends_with 1
says "Gyro: FAILED"
done_with

begin "a report with no last line is a self-test that didn't finish"
plug_in "7 h743"
echo back >"$FAKE_DFU/after-leave"
report $'Lucid H7 self-test\nGyro: ok\n'
run run-selftest-dfu.sh "$good"
ends_with 2
says "the self-test didn't finish"
done_with

begin "with no file, only the report of the last run is read"
plug_in "7 h743"
report "$passed"
run run-selftest-dfu.sh
ends_with 0
says "12 passed, 0 failed."
wrote_nothing
started_nothing
[ "$(asked)" = "-d 0483:df11 -a 0 -s 0x2001E000:8192:force -U $(asked | sed 's/.* -U //')" ] ||
    wrong "it asked dfu-util for more than the report: $(asked)"
done_with

begin "--try-saving puts its request in the settings' sector of the board"
plug_in "7 h743"
echo back >"$FAKE_DFU/after-leave"
report "$passed"
run run-selftest-dfu.sh --try-saving "$good"
ends_with 0
printf '%s' "$request" >"$state/request"
flash_holds "$state/request" "$settings_offset"
flash_holds "$good"
only_the_flash
done_with

begin "another chip is refused before the self-test is sent"
plug_in "7 f405"
run run-selftest-dfu.sh "$good"
refuses_the_device "the STM32 in its loader isn't this board's chip"
done_with

begin "--try-saving on another chip is refused before its flash is touched"
plug_in "7 f405"
run run-selftest-dfu.sh --try-saving "$good"
refuses_the_device "the STM32 in its loader isn't this board's chip"
done_with

begin "--try-saving with two STM32s in their loaders is refused"
plug_in "7 h743" "8 f405"
run run-selftest-dfu.sh --try-saving
refuses_the_device "more than one STM32 is in its loader"
done_with

begin "with no file, another chip's memory isn't read as the report"
plug_in "7 f405"
report "$passed"
run run-selftest-dfu.sh
refuses_the_device "the STM32 in its loader isn't this board's chip"
done_with

begin "two files are refused: the second used to be ignored"
plug_in "7 h743"
run run-selftest-dfu.sh "$good" "$good"
ends_with 2
says "one program at most"
asked_nothing
done_with

for not_a_program in "$elf" "$hex" "$even" "$stack_nowhere" "$code_in_ram" "$empty"; do
    begin "$(basename "$not_a_program") is refused as a self-test: it isn't a program for this chip"
    plug_in "7 h743"
    run run-selftest-dfu.sh "$not_a_program"
    ends_with 2
    says "doesn't look like a program for this chip"
    asked_nothing
    done_with
done

begin "a self-test that would reach the settings' sector is refused"
plug_in "7 h743"
run run-selftest-dfu.sh "$whole_flash"
ends_with 2
says "which would reach the settings' sector"
asked_nothing
done_with

begin "with no file, a loader the computer won't open is called that"
plug_in "7 h743"
touch "$FAKE_DFU/refused"
run run-selftest-dfu.sh
ends_with 2
says "this computer won't let you open it"
done_with

begin "with no file, a board running the firmware is told what it needs"
firmware_port
run run-selftest-dfu.sh
ends_with 2
says "the board is running the firmware, not the self-test"
touched_nothing
done_with

begin "while another script has the board, the self-test isn't sent"
plug_in "7 h743"
run_while_held run-selftest-dfu.sh "$good"
ends_with 2
says "another script is using the board"
asked_nothing
done_with

echo
if [ "$failed" -ne 0 ]; then
    echo "$failed of $cases cases FAILED."
    exit 1
fi
echo "All $cases cases passed."
