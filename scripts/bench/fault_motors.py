#!/usr/bin/env python3
"""Bench checks of the settings link's FAULT and MOTORS messages against the real firmware
(docs/firmware/3-settings-link.md, "Faults" and "The motor test").

    fault_motors.py PORT fault                     FAULT's reply, decoded. Only reads
    fault_motors.py PORT motors --props-off        the motor test: its limit, hold time and stop
    fault_motors.py PORT motors-save --props-off   SAVE in the middle of a motor test ends it

THE MOTOR CHECKS SPIN THE MOTORS, at up to 15 %, if an ESC is connected: propellers off, or
nothing on the motor pins. They won't start without --props-off, which is you saying so, as the
settings page's tick box is. motors-save also writes the settings in memory to flash.

Each check prints PASS or FAIL, and the command fails if any check did.
"""

import struct
import sys
import time

import settings_link as link

FAULT, MOTORS = 0x5002, 0x5020


def fault(fd):
    direction, d, ms = link.ask(fd, FAULT)
    happened = d[0]
    pc, lr, xpsr, cfsr, hfsr, mmfar, bfar = struct.unpack_from("<7I", d, 1)
    print(f"FAULT {direction} {len(d)} bytes  [{ms:.1f} ms]: "
          f"{'a fault' if happened else 'no fault'}; PC 0x{pc:08X} LR 0x{lr:08X} "
          f"xPSR 0x{xpsr:08X} (exception {xpsr & 0x1FF}) CFSR 0x{cfsr:08X} HFSR 0x{hfsr:08X} "
          f"MMFAR 0x{mmfar:08X} BFAR 0x{bfar:08X}")
    return happened, pc, cfsr, hfsr


def motors(fd, tenths, quiet=False):
    """Asks for the four motors at `tenths` (0.1 % each). Returns the direction and what the
    firmware says it used, or None if it refused."""
    direction, d, ms = link.ask(fd, MOTORS, struct.pack("<4H", *tenths))
    kept = list(struct.unpack("<4H", d)) if direction == ">" else None
    if not quiet:
        print(f"MOTORS {direction} asked {[t / 10 for t in tenths]} %, kept "
              f"{[k / 10 for k in kept] if kept else 'refused'}  [{ms:.1f} ms]")
    return direction, kept


def live_motors(fd):
    """What LIVE says the motors are getting, in percent, and why the quad won't arm."""
    direction, d, ms = link.ask(fd, link.LIVE)
    return [m / 10 for m in struct.unpack_from("<4H", d, 25)], d[5]


def check(name, ok):
    print(f"  {'PASS' if ok else 'FAIL'}: {name}")
    return ok


def run_motors(fd):
    results = []
    link.hello(fd)
    print("before:", live_motors(fd))
    direction, kept = motors(fd, [50, 0, 0, 200])
    results.append(check("5 % kept, 20 % held at 15 %", kept == [50, 0, 0, 150]))
    seen, block = live_motors(fd)
    results.append(check(f"LIVE shows what's sent: {seen}", seen == [5.0, 0.0, 0.0, 15.0]))
    print(f"  (won't-arm reason now: {link.BLOCKS[block]})")

    # The page's rhythm: MOTORS every 100 ms for a second; LIVE between, as the page polls it.
    worst = 0.0
    for _ in range(10):
        time.sleep(0.1)
        motors(fd, [50, 0, 0, 200], quiet=True)
        seen, _ = live_motors(fd)
        worst = max(worst, 0 if seen == [5.0, 0.0, 0.0, 15.0] else 1)
    results.append(check("held steady while repeated every 100 ms for 1 s", worst == 0))

    # Stop asking: still held at +300 ms, gone by +600 ms.
    stopped_at = time.monotonic()
    time.sleep(0.3)
    seen_300, _ = live_motors(fd)
    time.sleep(0.3)
    seen_600, _ = live_motors(fd)
    elapsed = time.monotonic() - stopped_at
    results.append(check(f"still held 0.3 s after the last request: {seen_300}",
                         seen_300 == [5.0, 0.0, 0.0, 15.0]))
    results.append(check(f"stopped by itself {elapsed:.2f} s after the last request: {seen_600}",
                         seen_600 == [0.0] * 4))

    # Find the hold time more closely: request once, then poll LIVE every 20 ms.
    motors(fd, [100, 100, 100, 100], quiet=True)
    t0 = time.monotonic()
    while live_motors(fd)[0] != [0.0] * 4:
        time.sleep(0.02)
        if time.monotonic() - t0 > 2:
            break
    held = time.monotonic() - t0
    results.append(check(f"one request held for about {held * 1000:.0f} ms (0.5 s asked)",
                         0.45 < held < 0.6))

    direction, kept = motors(fd, [0, 0, 0, 0])
    results.append(check("all zeros: replied zeros", kept == [0, 0, 0, 0]))

    # Data cut short: refused.
    direction, d, ms = link.ask(fd, MOTORS, struct.pack("<3H", 50, 0, 0))
    results.append(check(f"three values only: refused ({direction})", direction == "!"))
    print(f"{sum(results)} of {len(results)} passed")
    return all(results)


def run_motors_save(fd):
    results = []
    motors(fd, [80, 80, 80, 80])
    seen, _ = live_motors(fd)
    results.append(check(f"spinning before SAVE: {seen}", seen == [8.0] * 4))
    direction, d, ms = link.ask(fd, link.SAVE, timeout=3.0)
    print(f"SAVE {direction}  [{ms:.0f} ms]")
    seen, _ = live_motors(fd)
    results.append(check(f"SAVE ended the test at once: {seen}", seen == [0.0] * 4))
    print(f"{sum(results)} of {len(results)} passed")
    return all(results)


def main():
    args = [a for a in sys.argv[1:] if a != "--props-off"]
    props_off = "--props-off" in sys.argv[1:]
    if len(args) != 2:
        raise SystemExit(__doc__)
    port, command = args
    if command == "fault":
        fault(link.open_port(port))
    elif command in ("motors", "motors-save"):
        if not props_off:
            raise SystemExit("This spins the motors if an ESC is connected. Take the propellers "
                             "off (or leave the motor pins empty), then add --props-off.")
        run = run_motors if command == "motors" else run_motors_save
        sys.exit(0 if run(link.open_port(port)) else 1)
    else:
        raise SystemExit(__doc__)


if __name__ == "__main__":
    main()
