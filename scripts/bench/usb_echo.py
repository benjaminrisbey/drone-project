#!/usr/bin/env python3
"""The computer's half of the self-test's USB check (docs/firmware/5-lucid-h7.md, step 9).

    usb_echo.py PORT

While the Lucid's self-test is a USB serial port it sends back whatever it receives with every
bit turned over. This sends it bytes in bursts of sizes chosen to land on and around USB's
64-byte packets, and checks what comes back. The last burst is sent without reading anything
back until the board stops taking more, so that both directions have had to wait and nothing
may be lost for it.

The port is there for two seconds after the board is found, so this is run by
scripts/run-selftest-dfu.sh --try-usb, at the moment the port appears, rather than by hand.

Exit status: 0 if every byte came back right, 1 if not, 2 if the port couldn't be opened.

Standard library only.
"""

import os
import random
import select
import sys
import termios
import time

# Bytes per burst: around one packet, around two, several, and many.
BURSTS = [1, 2, 63, 64, 65, 127, 128, 129, 500, 1000, 4096]
# More than the board and the computer's driver can hold between them (about 30 000 bytes).
HELD_BACK = 60_000


def open_port(path, patience):
    """Opens the port raw, trying for `patience` seconds: the computer's own rules take a moment
    to give a new port its permissions."""
    deadline = time.monotonic() + patience
    while True:
        try:
            fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
            break
        except (PermissionError, FileNotFoundError):
            if time.monotonic() > deadline:
                raise
            time.sleep(0.05)
    attrs = termios.tcgetattr(fd)
    attrs[0] = 0  # iflag: no translation
    attrs[1] = 0  # oflag
    # 8N1, and HUPCL: drop DTR when the port is closed, which tells the board we're done.
    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL | termios.HUPCL
    attrs[3] = 0  # lflag: raw, no echo
    attrs[4] = attrs[5] = termios.B115200
    attrs[6][termios.VMIN] = 0
    attrs[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    termios.tcflush(fd, termios.TCIOFLUSH)
    return fd


def exchange(fd, data, timeout, hold_back=False):
    """Sends `data` and returns what came back, and whether the sending ever had to wait. With
    `hold_back`, reads nothing until the port stops taking more."""
    got = bytearray()
    sent = 0
    waited = False
    reading = not hold_back
    deadline = time.monotonic() + timeout
    while len(got) < len(data) and time.monotonic() < deadline:
        readable, writable, _ = select.select(
            [fd] if reading else [], [fd] if sent < len(data) else [], [], 0.3)
        if readable:
            got += os.read(fd, 65536)
        if writable:
            try:
                sent += os.write(fd, data[sent:sent + 4096])
            except BlockingIOError:
                pass
        elif sent < len(data):
            waited = True
            reading = True  # the port is full both ways: now let it drain
        if sent == len(data):
            reading = True
    return bytes(got), waited


def main():
    if len(sys.argv) != 2:
        raise SystemExit(__doc__)
    path = sys.argv[1]
    try:
        fd = open_port(path, 1.5)
    except PermissionError:
        print(f"can't open {path}: permission denied. The board's port needs a rule that lets "
              "you open it: see scripts/udev/70-drone-project.rules.")
        sys.exit(2)
    except OSError as error:
        print(f"can't open {path}: {error}")
        sys.exit(2)

    rng = random.Random(20261217)
    total = 0
    started = time.monotonic()
    try:
        for size in BURSTS + [HELD_BACK]:
            hold_back = size == HELD_BACK
            data = rng.randbytes(size)
            want = bytes(b ^ 0xFF for b in data)
            got, waited = exchange(fd, data, 10.0, hold_back)
            if got != want:
                same = next((i for i, (a, b) in enumerate(zip(got, want)) if a != b),
                            min(len(got), len(want)))
                print(f"burst of {size} bytes: {len(got)} came back, right as far as byte {same}"
                      f" (after {total} bytes that were right)")
                sys.exit(1)
            if hold_back and not waited:
                print(f"burst of {size} bytes: the port never made the sender wait, so waiting "
                      "wasn't tried")
                sys.exit(1)
            total += size
    finally:
        os.close(fd)
    took = time.monotonic() - started
    print(f"{len(BURSTS) + 1} bursts, {total} bytes: every one came back with its bits turned "
          f"over, in {took:.2f} s. The last burst, {HELD_BACK} bytes, was sent with nothing read "
          "back until the port would take no more.")


if __name__ == "__main__":
    main()
