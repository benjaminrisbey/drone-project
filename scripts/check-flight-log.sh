#!/usr/bin/env bash
# Checks the flight log end to end on the PC, with tools that aren't ours: a simulated flight is
# logged the firmware's way (firmware/tests/flight_log/example.cpp) onto a FAT32 image made by
# mkfs.fat, twice; fsck.fat checks the file system; scripts/fat32_extract.py, a FAT reader of
# its own, copies the logs out; and Betaflight's own decoder, blackbox_decode, must read every
# frame of them, with the disarm and a clean end. The last of them is flown with a card that
# stalls for long enough that frames are left out: the decoder must read on past the gap.
#
# Needs dosfstools (mkfs.fat, fsck.fat), python3, git and a C compiler: blackbox-tools is fetched
# and built into build/blackbox-tools the first time.
#
# Usage: scripts/check-flight-log.sh [preset]     (default: host-debug)
set -euo pipefail

preset="${1:-host-debug}"
cd "$(dirname "$0")/.."
root="$PWD"

# Betaflight's blackbox-tools, at the commit this was checked with.
readonly tools_commit=1ceaf145fdbb279e44936747210e4f94a716730f
tools="$root/build/blackbox-tools"
if [ ! -x "$tools/obj/blackbox_decode" ]; then
    rm -rf "$tools"
    git clone --quiet https://github.com/betaflight/blackbox-tools.git "$tools"
    git -C "$tools" checkout --quiet "$tools_commit"
    make -C "$tools" obj/blackbox_decode >/dev/null
fi

if [ ! -f "build/$preset/build.ninja" ]; then
    # In CI, with warnings as errors, as everything else there is built (CONTRIBUTING.md): only
    # this script builds the program, so nothing else would hold it to that.
    cmake --preset "$preset" ${CI:+-DDRONE_WARNINGS_AS_ERRORS=ON}
fi
cmake --build --preset "$preset" --target flight_log_example
example="$root/build/$preset/tests/flight_log_example"

work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT
truncate -s 1G "$work/card.img" # sparse: little of it is ever written
mkfs.fat -F 32 -s 8 -n LOGTEST "$work/card.img" >/dev/null

"$example" "$work/card.img" 20
"$example" "$work/card.img" 5
# And one flown at 8 steps a millisecond, as our board flies: a frame every eighth step.
"$example" "$work/card.img" 5 8
# And one whose card takes nothing for six seconds of a twelve-second hover: the log's buffer
# holds three and a half of them, so about two and a half seconds of frames are left out.
stalled="$("$example" "$work/card.img" 12 8 6000)"
echo "$stalled"
left_out="$(echo "$stalled" | sed -n 's/.* \([0-9][0-9]*\) frames dropped$/\1/p')"
fsck.fat -n "$work/card.img"
python3 scripts/fat32_extract.py "$work/card.img" "$work/logs"

fail=0
check_log() {
    local log="$1" frames="$2"
    local stats
    stats="$("$tools/obj/blackbox_decode" "$log" 2>&1)"
    echo "$stats" | grep -E "^(Frames|I frames|P frames)"
    # Not "echo | grep -q": grep stops at the first match, which can cut echo off while it's still
    # writing, and pipefail would then turn a match into "not found".
    if ! grep -qE "^Frames +$frames " <<<"$stats"; then
        echo "error: $log: expected $frames frames" >&2
        fail=1
    fi
    if grep -qiE "corrupt|error|failed" <<<"$stats"; then
        echo "error: $log: the decoder found damage" >&2
        fail=1
    fi
    if ! grep -q '"Disarm", .*"reason":4' "${log%.BFL}.01.event" ||
        ! grep -q '"Log clean end"' "${log%.BFL}.01.event"; then
        echo "error: $log: no disarm and clean end" >&2
        fail=1
    fi
}
# Each logs from arming, 1.5 s in, to disarming: the climb's second, its hover, half a second.
check_log "$work/logs/LOG00001.BFL" 21500
check_log "$work/logs/LOG00002.BFL" 6500
check_log "$work/logs/LOG00003.BFL" 6500
# In the third, the decoder must have worked each frame's loop count out as eight on from the
# last, from the header's "P interval:1/8", with a millisecond between them.
if ! awk -F, 'NR > 2 { if ($1 - loop != 8 || $2 - time != 1000) bad++ } NR > 1 { loop = $1; time = $2 }
        END { exit !(NR > 6000 && bad == 0) }' "$work/logs/LOG00003.01.csv"; then
    echo "error: LOG00003: its frames aren't 8 steps and 1000 us apart" >&2
    fail=1
fi
grep -a -m1 "^H looptime:" "$work/logs/LOG00003.BFL"
grep -a -m1 "^H P interval:" "$work/logs/LOG00003.BFL"
# The fourth: the decoder gives up on a log whose loop count jumps 5000 steps (625 of these
# frames) or more unannounced, and reads nothing after. So the gap must be longer than that for
# this to check anything, and every frame that was written, before the gap and after, must be
# read: the 13 500 of the flight, less those left out.
if [ -z "$left_out" ] || [ "$left_out" -lt 1000 ]; then
    echo "error: LOG00004: only ${left_out:-no} frames were left out: the stall checks nothing" >&2
    fail=1
else
    check_log "$work/logs/LOG00004.BFL" "$((13500 - left_out))"
    if ! grep -q '"Logging resume"' "$work/logs/LOG00004.01.event"; then
        echo "error: LOG00004: no logging resumed event" >&2
        fail=1
    fi
    # And on the far side of the gap the frames are still 8 steps and 1000 us apart, with one
    # jump between them, of the frames left out.
    if ! awk -F, -v left="$left_out" 'NR > 2 { if ($1 - loop != 8 || $2 - time != 1000) { bad++; jump = $1 - loop } }
            NR > 1 { loop = $1; time = $2 }
            END { exit !(bad == 1 && jump == (left + 1) * 8) }' "$work/logs/LOG00004.01.csv"; then
        echo "error: LOG00004: its frames aren't 8 steps apart but for one jump of the frames left out" >&2
        fail=1
    fi
fi
exit $fail
