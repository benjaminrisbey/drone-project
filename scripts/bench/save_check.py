#!/usr/bin/env python3
"""Checks, on the board, that a save doesn't stop the firmware's loop
(docs/firmware/index.md, "Saving").

    save_check.py PORT

Sends SAVE, and while its answer is awaited keeps asking for LIVE, and asks once for a change
(SET of setting 0 to the value it has). It passes if:

  - SAVE is answered, with a reply, inside three seconds;
  - every LIVE in between is answered, quickly: the loop went on round;
  - the change in between is refused: nothing may change under a save;
  - no control step was missed, and none took long, from before the save to after it.

It stores the settings the board has in use, as any SAVE does. Like any request on the link, it
stops the quad arming for 2 s, and the save itself holds arming off until it has ended.

Standard library only; uses settings_link.py, beside this file, as a module.
"""

import os
import select
import struct
import sys
import time

import settings_link as link

LIVE_EVERY_S = 0.02
SAVE_MOST_S = 3.0
LIVE_MOST_MS = 20.0
STEP_MOST_US = 500


class Port:
    """The port, with what has been read and not yet taken as a packet kept between calls."""

    def __init__(self, path):
        self.fd = link.open_port(path)
        self.buf = b""

    def send(self, message, data=b""):
        os.write(self.fd, link.encode(message, data))

    def packet(self, timeout):
        """The next packet as (direction, message, data), or None after `timeout` seconds."""
        deadline = time.monotonic() + timeout
        while True:
            start = self.buf.find(b"$X")
            self.buf = self.buf[start:] if start >= 0 else self.buf[-1:]
            if len(self.buf) >= 9 and start >= 0:
                size = struct.unpack_from("<H", self.buf, 6)[0]
                if size > 128:
                    self.buf = self.buf[2:]
                    continue
                if len(self.buf) >= 9 + size:
                    packet, self.buf = self.buf[: 9 + size], self.buf[9 + size :]
                    if link.crc8(packet[3:-1]) == packet[-1]:
                        return chr(packet[2]), struct.unpack_from("<H", packet, 4)[0], packet[8:-1]
                    continue
            left = deadline - time.monotonic()
            if left <= 0 or not select.select([self.fd], [], [], left)[0]:
                return None
            self.buf += os.read(self.fd, 4096)


# Where LIVE keeps its slowest step and its missed steps, two u16: after the time (4 bytes), the
# state, the reason and the flags (3), nine angles and rates (18), four motors (8) and the
# battery (2).
TIMINGS_AT = 4 + 3 + 18 + 8 + 2


def timings(data):
    """LIVE's slowest step, in microseconds, and its missed steps."""
    return struct.unpack_from("<HH", data, TIMINGS_AT)


def main():
    if len(sys.argv) != 2:
        raise SystemExit(__doc__)
    port = Port(sys.argv[1])

    port.send(link.LIVE)
    first = port.packet(0.5)
    if first is None or first[1] != link.LIVE:
        raise SystemExit("no answer to LIVE: is the firmware running?")
    slowest_before, missed_before = timings(first[2])
    port.send(link.SETTING, struct.pack("<H", 0))
    setting = port.packet(0.5)
    if setting is None or setting[0] != ">":
        raise SystemExit("no answer to SETTING 0")
    value = struct.unpack_from("<f", setting[2], 2)[0]

    port.send(link.SAVE)
    started = time.monotonic()
    saved = None  # SAVE's answer: its direction, and when it came
    lives, slowest_live_ms, unanswered = 0, 0.0, 0
    change = None  # the answer to the change asked for meanwhile
    asked_change = False
    while saved is None and time.monotonic() - started < SAVE_MOST_S:
        if not asked_change and time.monotonic() - started > 0.2:
            port.send(link.SET, struct.pack("<Hf", 0, value))
            asked_change = True
            waiting_for = link.SET
        else:
            port.send(link.LIVE)
            waiting_for = link.LIVE
        asked = time.monotonic()
        answered = False
        while not answered:
            packet = port.packet(0.25)
            if packet is None:
                unanswered += 1
                break
            direction, message, _ = packet
            if message == link.SAVE:
                saved = (direction, time.monotonic() - started)
            elif message == waiting_for:
                answered = True
                if message == link.LIVE:
                    lives += 1
                    slowest_live_ms = max(slowest_live_ms, (time.monotonic() - asked) * 1000)
                else:
                    change = direction
        time.sleep(LIVE_EVERY_S)

    port.send(link.LIVE)
    last = port.packet(0.5)
    while last is not None and last[1] != link.LIVE:
        if last[1] == link.SAVE:
            saved = (last[0], time.monotonic() - started)
        last = port.packet(0.5)
    if last is None:
        raise SystemExit("no answer to LIVE after the save")
    slowest_after, missed_after = timings(last[2])

    ok = True

    def line(passed, text):
        nonlocal ok
        ok = ok and passed
        print(f"{'PASS' if passed else 'FAIL'}  {text}")

    if saved is None:
        line(False, f"SAVE wasn't answered in {SAVE_MOST_S:.0f} s")
    else:
        line(saved[0] == ">", f"SAVE answered {'with a reply' if saved[0] == '>' else 'with a refusal'} "
             f"after {saved[1] * 1000:.0f} ms")
    line(lives > 0 and unanswered == 0 and slowest_live_ms <= LIVE_MOST_MS,
         f"{lives} LIVE requests answered meanwhile, the slowest in {slowest_live_ms:.1f} ms; "
         f"{unanswered} unanswered")
    line(change == "!", "a change asked for meanwhile was "
         f"{'refused' if change == '!' else 'not refused' if change else 'never asked'}")
    line(missed_after == missed_before and slowest_after <= STEP_MOST_US,
         f"missed steps {missed_before} before and {missed_after} after; slowest step "
         f"{slowest_before} us before and {slowest_after} us after")
    raise SystemExit(0 if ok else 1)


if __name__ == "__main__":
    main()
