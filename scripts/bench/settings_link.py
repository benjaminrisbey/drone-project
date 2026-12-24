#!/usr/bin/env python3
"""Talks to the firmware's settings link from a terminal, as the settings page does from a
browser (docs/firmware/3-settings-link.md).

    settings_link.py PORT hello             who's there: versions, how many settings, the board
    settings_link.py PORT live              one sample of live data
    settings_link.py PORT startup           why the chip restarted, which parts of the board
                                            didn't start, and what became of the saved settings
    settings_link.py PORT list              every setting: value, limits, default
    settings_link.py PORT get N             setting number N
    settings_link.py PORT set N VALUE       change setting N, in memory
    settings_link.py PORT save              store the settings in flash (save_check.py, beside
                                            this file, checks the loop runs on through it)
    settings_link.py PORT reset             every setting back to its default, in memory
    settings_link.py PORT calibrate         measure the accelerometer's level offsets: the quad
                                            level and still for a second. In memory, until a save
    settings_link.py PORT loader            restart the board into its USB loader, for a new program
    settings_link.py PORT direction N WAY   tell motor N's ESC (1 to 4) which way to turn, and to
                                            keep it: WAY is normal or reversed. Propellers off.
    settings_link.py PORT watch SECONDS     live data every 100 ms: the board's clock and timings
    settings_link.py PORT raw [SECONDS]     print whatever the board sends unasked
    settings_link.py PORT logs              the flight logs on the microSD card
    settings_link.py PORT log N FILE        copy flight log N off the card into FILE, for
                                            Blackbox Explorer (disarmed only)

PORT is the Lucid's own USB socket: on Linux, /dev/ttyACM0, or the next one up if an ST-Link
plugged in first took that one. Like any request on the link, each of these stops the quad arming
for 2 s.

Standard library only: the port is opened with termios, 115 200 baud, raw (the speed means
nothing to the Lucid's USB socket). rc_check.py and fault_motors.py, beside this file, use it as
a module.
"""

import os
import select
import struct
import sys
import termios
import time

HELLO, LIVE, SETTING, SET, SAVE, RESET = 0x5000, 0x5001, 0x5010, 0x5011, 0x5012, 0x5013
STARTUP = 0x5003
DIRECTION = 0x5021
CALIBRATE = 0x5022
LOADER = 0x5030
LOGS, LOG_READ = 0x5040, 0x5041

# LIVE's "state" and "why it won't arm" numbers, and the bits of its flags.
STATES = ["disarmed", "armed", "failsafe"]
BLOCKS = ["nothing", "no radio link", "gyro calibrating", "ARM switch off", "throttle up",
          "ARM switch not turned off first", "a tool is talking", "tilted",
          "sensor fault", "runaway takeoff", "a start-up fault"]
# STARTUP's parts, in the order of its bits, and what became of the saved settings.
PARTS = ["motor outputs", "settings port", "receiver's port", "battery measurement", "IMU's bus",
         "IMU", "IMU's data-ready pin", "clock"]
SAVED_SETTINGS = ["loaded", "nothing saved", "for another settings list", "damaged",
                  "partly loaded"]
RESTARTED_BY = ["unknown", "power on", "reset pin", "the firmware", "watchdog", "brown-out"]
FLAGS = ["link up", "angle mode", "sensor fault", "unsaved", "logging"]
# LIVE's flight log, by its number.
LOG_STATES = ["no card", "getting ready", "ready", "writing", "finishing",
              "card unreadable or full", "card failed", "full"]


def crc8(data, crc=0):
    """CRC-8/DVB-S2, the checksum MSP and CRSF share: polynomial 0xD5, starting at 0."""
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ 0xD5) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def encode(message, data=b""):
    """A request packet: `$X<`, a flag of 0, the message number, the size, the data, the CRC."""
    body = struct.pack("<BHH", 0, message, len(data)) + data
    return b"$X<" + body + bytes([crc8(body)])


def open_port(path):
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY)
    attrs = termios.tcgetattr(fd)
    attrs[0] = 0  # iflag: no translation
    attrs[1] = 0  # oflag
    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL  # cflag: 8N1
    attrs[3] = 0  # lflag: raw
    attrs[4] = attrs[5] = termios.B115200
    attrs[6][termios.VMIN] = 0
    attrs[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    termios.tcflush(fd, termios.TCIOFLUSH)
    return fd


def read_packet(fd, timeout):
    """Returns (direction, message, data) or None on a timeout. Skips junk before '$X'."""
    deadline = time.monotonic() + timeout
    buf = b""
    while time.monotonic() < deadline:
        ready, _, _ = select.select([fd], [], [], max(0.0, deadline - time.monotonic()))
        if not ready:
            continue
        buf += os.read(fd, 4096)
        while True:
            start = buf.find(b"$X")
            if start < 0:
                buf = buf[-1:]
                break
            buf = buf[start:]
            if len(buf) < 9:
                break
            size = struct.unpack_from("<H", buf, 6)[0]
            if size > 128:
                buf = buf[2:]
                continue
            if len(buf) < 9 + size:
                break
            packet, buf = buf[: 9 + size], buf[9 + size :]
            if crc8(packet[3:-1]) != packet[-1]:
                print("  (bad checksum, dropped)")
                continue
            return chr(packet[2]), struct.unpack_from("<H", packet, 4)[0], packet[8:-1]
    return None


def ask(fd, message, data=b"", timeout=0.25):
    """Sends a request and returns (direction, data, milliseconds it took) of the answer."""
    os.write(fd, encode(message, data))
    start = time.monotonic()
    reply = read_packet(fd, timeout)
    took_ms = (time.monotonic() - start) * 1000
    if reply is None:
        raise SystemExit(f"no answer to 0x{message:04X} in {timeout} s")
    direction, got, payload = reply
    if got != message:
        raise SystemExit(f"asked 0x{message:04X}, answered 0x{got:04X}")
    return direction, payload, took_ms


def text(data, pos):
    """The link's text at `pos`: a length byte, then that many characters. Returns it and the
    position after it."""
    length = data[pos]
    return data[pos + 1 : pos + 1 + length].decode("ascii"), pos + 1 + length


def hello(fd):
    direction, d, ms = ask(fd, HELLO)
    version, count = struct.unpack_from("<BH", d, 0)
    firmware, pos = text(d, 3)
    board, pos = text(d, pos)
    print(f"HELLO {direction} list v{version}, {count} settings, firmware {firmware!r}, "
          f"board {board!r}  [{ms:.1f} ms]")
    return count


def startup(fd):
    direction, d, ms = ask(fd, STARTUP)
    if direction != ">":
        print(f"STARTUP {direction} refused: a firmware from before list version 3?")
        return
    bits, saved, cause = struct.unpack_from("<HBB", d, 0)
    failed = [part for bit, part in enumerate(PARTS) if bits & (1 << bit)]
    print(f"STARTUP {direction} restarted by: {RESTARTED_BY[cause]}; didn't start: "
          f"{', '.join(failed) or 'nothing'} (0x{bits:04X}); "
          f"saved settings: {SAVED_SETTINGS[saved]}  [{ms:.1f} ms]")


def live(fd, quiet=False):
    direction, d, ms = ask(fd, LIVE)
    t, state, block, flags = struct.unpack_from("<IBBB", d, 0)
    att = struct.unpack_from("<3h", d, 7)
    gyro = struct.unpack_from("<3h", d, 13)
    target = struct.unpack_from("<3h", d, 19)
    motors = struct.unpack_from("<4H", d, 25)
    battery, slowest, missed = struct.unpack_from("<HHH", d, 33)
    log, dropped, retries, card_starts, skipped, restarts, nch = struct.unpack_from(
        "<BHHHHHB", d, 39)
    channels = struct.unpack_from(f"<{nch}H", d, 51)
    flag_names = [name for bit, name in enumerate(FLAGS) if flags & (1 << bit)]
    if not quiet:
        print(f"LIVE {direction} t={t} ms, {STATES[state]}, won't arm: {BLOCKS[block]}, "
              f"flags: {', '.join(flag_names) or 'none'}  [{ms:.1f} ms]")
        print(f"  attitude {[a / 10 for a in att]} deg, gyro {[g / 10 for g in gyro]} deg/s, "
              f"targets {[x / 10 for x in target]}")
        print(f"  motors {[m / 10 for m in motors]} %, battery {battery} mV, "
              f"slowest step {slowest} us, missed {missed}, channels {list(channels)}")
        print(f"  flight log: {LOG_STATES[log]}, {dropped} frames left out, {retries} writes sent "
              f"again, card restarts {card_starts}; motor frames skipped {skipped}, motor output "
              f"restarts {restarts}")
    return {"t": t, "state": state, "block": block, "flags": flags, "slowest": slowest,
            "missed": missed, "ms": ms, "battery": battery, "log": LOG_STATES[log],
            "dropped": dropped, "retries": retries, "card_starts": card_starts,
            "skipped": skipped, "link": bool(flags & 1), "channels": list(channels),
            "restarts": restarts}


def setting(fd, index):
    """Setting `index` as a dict, or None if the firmware has no such setting."""
    direction, d, ms = ask(fd, SETTING, struct.pack("<H", index))
    if direction != ">":
        return None
    idx, value, lowest, highest, default = struct.unpack_from("<H4f", d, 0)
    name, pos = text(d, 18)
    unit, pos = text(d, pos)
    return {"index": idx, "value": value, "lowest": lowest, "highest": highest,
            "default": default, "name": name, "unit": unit, "ms": ms}


def watch(fd, seconds):
    """LIVE every 100 ms, as the settings page asks: checks the board's clock and the timings."""
    first = live(fd, quiet=True)
    wall0 = time.monotonic()
    worst_ms, n, last_t = 0.0, 0, first["t"]
    s = first
    while time.monotonic() - wall0 < seconds:
        time.sleep(0.1)
        s = live(fd, quiet=True)
        assert s["t"] >= last_t, "time went backwards"
        last_t = s["t"]
        worst_ms = max(worst_ms, s["ms"])
        n += 1
    wall = time.monotonic() - wall0
    board = (last_t - first["t"]) / 1000
    print(f"watched {n} LIVE replies over {wall:.3f} s; board's clock advanced {board:.3f} s "
          f"({(board / wall - 1) * 100:+.3f} %)")
    print(f"slowest reply {worst_ms:.1f} ms; slowest step {s['slowest']} us; "
          f"missed steps {s['missed']}")


def main():
    if len(sys.argv) < 3:
        raise SystemExit(__doc__)
    port, command, *args = sys.argv[1:]
    fd = open_port(port)
    if command == "hello":
        hello(fd)
    elif command == "startup":
        startup(fd)
    elif command == "live":
        live(fd)
    elif command == "list":
        count = hello(fd)
        for i in range(count):
            s = setting(fd, i)
            print(f"  {s['index']:2d} {s['name']:28s} = {s['value']:<12.6g} "
                  f"[{s['lowest']:g} .. {s['highest']:g}] default {s['default']:g} {s['unit']}")
    elif command == "get":
        print(setting(fd, int(args[0])))
    elif command == "set":
        direction, d, ms = ask(fd, SET, struct.pack("<Hf", int(args[0]), float(args[1])))
        if direction == ">":
            idx, kept = struct.unpack("<Hf", d)
            print(f"SET > setting {idx} kept {kept:g}  [{ms:.1f} ms]")
        else:
            print(f"SET ! refused  [{ms:.1f} ms]")
    elif command == "save":
        direction, d, ms = ask(fd, SAVE, timeout=3.0)
        print(f"SAVE {direction}  [{ms:.0f} ms]")
    elif command == "reset":
        direction, d, ms = ask(fd, RESET)
        print(f"RESET {direction}  [{ms:.1f} ms]")
    elif command == "loader":
        direction, d, ms = ask(fd, LOADER)
        if direction != ">":
            raise SystemExit(f"LOADER ! refused: armed, in failsafe, or a board with no loader "
                             f"to restart into  [{ms:.1f} ms]")
        print(f"LOADER > the board is restarting into its loader  [{ms:.1f} ms]")
    elif command == "calibrate":
        direction, d, ms = ask(fd, CALIBRATE, timeout=3.0)
        if direction != ">":
            raise SystemExit("CALIBRATE ! refused: armed, no IMU, the gyro still settling after "
                             "power-up, or a save or a direction change under way")
        endings = ["measured: the offsets are in use and angle mode's trims are 0, unsaved",
                   "the quad moved: nothing was changed",
                   "the quad isn't level: nothing was changed"]
        print(f"CALIBRATE > {endings[d[0]]}  [{ms:.0f} ms]")
    elif command == "direction":
        if len(args) != 2 or args[0] not in ("1", "2", "3", "4") or args[1] not in ("normal",
                                                                                 "reversed"):
            raise SystemExit("direction N WAY: N is 1 to 4, WAY is normal or reversed")
        motor, reversed_way = int(args[0]), args[1] == "reversed"
        direction, d, ms = ask(fd, DIRECTION, struct.pack("<BB", motor - 1, reversed_way))
        if direction != ">":
            raise SystemExit(f"DIRECTION ! refused: armed, in failsafe, outputs that aren't "
                             f"DShot, or a change still being sent  [{ms:.1f} ms]")
        print(f"DIRECTION > motor {d[0] + 1}'s ESC is being told to turn its "
              f"{'reversed' if d[1] else 'normal'} way, and to keep it  [{ms:.1f} ms]")
        print("  It takes two seconds, with every motor stopped. The ESC answers nothing: spin the")
        print("  motor afterwards to see which way it turns.")
    elif command == "raw":
        # Whatever the board sends unasked, for a few seconds (a self-test's report).
        deadline = time.monotonic() + (float(args[0]) if args else 5.0)
        while time.monotonic() < deadline:
            ready, _, _ = select.select([fd], [], [], 0.2)
            if ready:
                sys.stdout.write(os.read(fd, 4096).decode("ascii", "replace"))
                sys.stdout.flush()
    elif command == "watch":
        watch(fd, float(args[0]))
    elif command == "logs":
        first, shown = 0, 0
        while True:
            direction, d, ms = ask(fd, LOGS, struct.pack("<H", first))
            if direction != ">":
                raise SystemExit("LOGS ! refused: no card, armed, or a log still being written")
            total, here = struct.unpack_from("<HB", d, 0)
            for i in range(here):
                number, size = struct.unpack_from("<II", d, 3 + 8 * i)
                print(f"  LOG{number:05d}.BFL  {size:>10,} bytes")
            shown += here
            first += here
            if here == 0 or first >= total:
                break
        print(f"{total} logs")
    elif command == "log":
        number, path = int(args[0]), args[1]
        data = bytearray()
        start = time.monotonic()
        while True:
            direction, d, ms = ask(fd, LOG_READ, struct.pack("<II", number, len(data)))
            if direction != ">":
                raise SystemExit(f"LOG_READ ! refused at byte {len(data)}: no such log, no card, "
                                 f"or armed")
            offset = struct.unpack_from("<I", d, 0)[0]
            if offset != len(data):
                raise SystemExit(f"asked for byte {len(data)}, got byte {offset}")
            if len(d) == 4:
                break
            data += d[4:]
            if len(data) % (120 * 2000) < 120:
                print(f"\r  {len(data):,} bytes", end="", flush=True)
        with open(path, "wb") as f:
            f.write(data)
        took = time.monotonic() - start
        print(f"\rLOG{number:05d}.BFL: {len(data):,} bytes into {path} in {took:.1f} s "
              f"({len(data) / took / 1000:.0f} kB/s)")
    else:
        raise SystemExit(__doc__)


if __name__ == "__main__":
    main()
