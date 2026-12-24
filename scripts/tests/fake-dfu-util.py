#!/usr/bin/env python3
"""A pretend dfu-util, for scripts/tests/run.sh: enough of the real one for the flash scripts to
be run from end to end with no board and no USB.

What it pretends is in the folder $FAKE_DFU:

    devices       a line for each STM32 in its loader: "<USB number> <chip> [<USB place>]", the
                  chip being h743 (the Lucid H7's), f405 or h750. The place, like 3-1, is which
                  socket of which USB bus; left out, each number has a place of its own
    refused       if this file is there, the computer won't let the loaders be opened
    after-leave   what "leave" does to the one loader: "gone" (the program runs and the loader
                  is no more), "firmware" (the same, and the board becomes the firmware's serial
                  port, in the folder $FAKE_TTY), "back" (it comes back under a new number, as
                  the self-test does) or "stays"
    spoil-writes  if this file is there, a byte of whatever -D writes goes wrong on the way
    flash.bin     the flash, from 0x08000000. Written by -D, read by -U
    report.bin    what -U reads from the self-test's report page, 0x2001E000
    calls.log     every call's arguments, a call a line

The h743's lines are the real dfu-util's, as it listed this board. The f405's are how it lists
that chip, another flight controller's. The h750's are written to match: a chip of the board's
own family, with one sector where the board's has sixteen.

The pretend serial port is named so that it can't be a real one: tty_name below.
"""

import os
import sys
from pathlib import Path

FLASH = 0x08000000
FLASH_SIZE = 2 * 1024 * 1024
REPORT = 0x2001E000
# Linux numbers its serial ports, ttyACM0 and up. This one's name ends in a word, so that
# /dev/ttyACMpretend can never be a board: a script that is handed it finds nothing to open.
TTY_NAME = "ttyACMpretend"

LISTED = {
    "h743": (
        "0200",
        [
            (1, "@Option Bytes   /0x5200201C/01*128 e"),
            (0, "@Internal Flash   /0x08000000/16*128Kg"),
        ],
    ),
    "f405": (
        "2200",
        [
            (3, "@Device Feature/0xFFFF0000/01*004 e"),
            (2, "@OTP Memory /0x1FFF7800/01*512 e,01*016 e"),
            (1, "@Option Bytes  /0x1FFFC000/01*016 e"),
            (0, "@Internal Flash  /0x08000000/04*016Kg,01*064Kg,07*128Kg"),
        ],
    ),
    "h750": (
        "0200",
        [
            (1, "@Option Bytes   /0x5200201C/01*128 e"),
            (0, "@Internal Flash   /0x08000000/01*128Kg"),
        ],
    ),
}


def main() -> int:
    state = Path(os.environ["FAKE_DFU"])
    args = sys.argv[1:]
    with open(state / "calls.log", "a") as log:
        log.write(" ".join(args) + "\n")

    devices_file = state / "devices"
    devices = [line.split() for line in devices_file.read_text().splitlines() if line.strip()]
    refused = (state / "refused").exists()

    print("dfu-util 0.11\n")
    if "-l" in args:
        for number, chip, *place in devices:
            if refused:
                print(
                    f"dfu-util: Cannot open DFU device 0483:df11 found on devnum {number} "
                    "(LIBUSB_ERROR_ACCESS)",
                    file=sys.stderr,
                )
                continue
            version, memories = LISTED[chip]
            for alt, name in memories:
                print(
                    f"Found DFU: [0483:df11] ver={version}, devnum={number}, cfg=1, intf=0, "
                    f'path="{place[0] if place else "1-" + number}", alt={alt}, '
                    f'name="{name}", serial="200364500000"'
                )
        return 0

    if refused or not devices:
        print("dfu-util: No DFU capable USB device available", file=sys.stderr)
        return 74
    if len(devices) > 1:
        print(
            "dfu-util: More than one DFU capable USB device found! Try `--list' and specify the "
            "serial number or disconnect all but one device",
            file=sys.stderr,
        )
        return 1

    options = dict(zip(args[::2], args[1::2]))
    spec = options["-s"].split(":")
    address = int(spec[0], 16)
    flash_file = state / "flash.bin"
    if not flash_file.exists():
        flash_file.write_bytes(b"\xff" * FLASH_SIZE)

    if "-D" in options:
        data = bytearray(Path(options["-D"]).read_bytes())
        if (state / "spoil-writes").exists() and data:
            data[len(data) // 2] ^= 0x10
        with open(flash_file, "r+b") as flash:
            flash.seek(address - FLASH)
            flash.write(data)
        print("Download done.\nFile downloaded successfully")
    elif "-U" in options:
        length = int(spec[1])
        if address == REPORT:
            data = (state / "report.bin").read_bytes()
        else:
            data = flash_file.read_bytes()[address - FLASH :]
        Path(options["-U"]).write_bytes(data[:length].ljust(length, b"\x00"))
        print("Upload done.")
    elif spec[-1] == "leave":
        after = (state / "after-leave").read_text().strip()
        number, chip = devices[0][:2]
        if after in ("gone", "firmware"):
            devices_file.write_text("")
            if after == "firmware":
                # As Linux shows a USB serial port: the USB device's numbers one folder up
                # from the port's `device`. The firmware's are 1209:0001.
                port = Path(os.environ["FAKE_TTY"]) / TTY_NAME
                (port / "device").mkdir(parents=True)
                (port / "idVendor").write_text("1209\n")
                (port / "idProduct").write_text("0001\n")
        elif after == "back":
            devices_file.write_text(f"{int(number) + 1} {chip}\n")
        # The real one often reports an error here: the board drops off USB as it leaves.
        print("dfu-util: Error during download get_status", file=sys.stderr)
        return 74
    return 0


sys.exit(main())
