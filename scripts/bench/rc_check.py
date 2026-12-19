#!/usr/bin/env python3
"""Watches the board's live data while you move the radio's sticks and switches: the check that
a real receiver works end to end (docs/firmware/1-building-and-flashing.md).

    rc_check.py PORT SECONDS

While it runs: push every stick to both ends, flip the ARM and mode switches, then switch the
radio off and on again. It stops as soon as it has seen all of that, or when SECONDS are up, and
prints each channel's lowest and highest value and whether the link went down and came back.

Channels 1 to 4 are the sticks (roll, pitch, throttle, yaw), 5 is ARM and 6 the mode switch, as
our radio sends them. It only reads live data, and the firmware won't arm while a tool is
talking, but you will be flipping the ARM switch: propellers off, as for all bench work.
"""

import struct
import sys
import time

import settings_link as link

NAMES = ["roll", "pitch", "throttle", "yaw", "ARM switch", "mode switch"]


def read(fd):
    """One LIVE sample as (time, state, won't-arm reason, flags, channels), or None."""
    try:
        direction, d, _ = link.ask(fd, link.LIVE)
    except SystemExit:
        return None
    if direction != ">":
        return None
    t, state, block, flags = struct.unpack_from("<IBBB", d, 0)
    nch = d[46]  # after the flight log's state and the three counts
    channels = struct.unpack_from(f"<{nch}H", d, 47)
    return t, state, block, flags, channels


def main():
    if len(sys.argv) != 3:
        raise SystemExit(__doc__)
    port, seconds = sys.argv[1], float(sys.argv[2])
    fd = link.open_port(port)
    lo = [None] * 6
    hi = [None] * 6
    seen = [set() for _ in range(6)]
    link_was = None
    went_down = came_back = False
    start = time.monotonic()

    def done():
        sticks = all(lo[i] is not None and lo[i] < 1050 and hi[i] > 1950 for i in range(4))
        switches = all(lo[i] is not None and lo[i] < 1250 and hi[i] > 1750 for i in (4, 5))
        return sticks and switches and went_down and came_back

    while time.monotonic() - start < seconds:
        s = read(fd)
        if s is None:
            time.sleep(0.05)
            continue
        t, state, block, flags, channels = s
        up = bool(flags & 1)
        if link_was is not None and up != link_was:
            print(f"t={t} ms: link {'UP' if up else 'DOWN'}, {link.STATES[state]}, "
                  f"won't arm: {link.BLOCKS[block]}, channels {list(channels[:6])}", flush=True)
            if not up:
                went_down = True
            elif went_down:
                came_back = True
        if link_was is None:
            print(f"t={t} ms: start, link {'UP' if up else 'DOWN'}, "
                  f"won't arm: {link.BLOCKS[block]}", flush=True)
        link_was = up
        if up:
            for i, v in enumerate(channels[:6]):
                lo[i] = v if lo[i] is None else min(lo[i], v)
                hi[i] = v if hi[i] is None else max(hi[i], v)
                if i >= 4:
                    seen[i].add(v)
        if done():
            break
        time.sleep(0.05)

    print(f"\nwatched {time.monotonic() - start:.0f} s")
    for i, name in enumerate(NAMES):
        extra = f", values {sorted(seen[i])}" if i >= 4 else ""
        print(f"  ch{i + 1} {name:12s} lowest {lo[i]}, highest {hi[i]}{extra}")
    print(f"  link went down: {went_down}, came back: {came_back}")
    print("ALL SEEN" if done() else "NOT EVERYTHING SEEN")
    sys.exit(0 if done() else 1)


if __name__ == "__main__":
    main()
