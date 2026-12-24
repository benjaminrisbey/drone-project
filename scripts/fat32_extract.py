#!/usr/bin/env python3
"""Copies the flight logs (LOGnnnnn.BFL) out of a FAT32 image, reading the file system itself:
a reader of its own, so that scripts/check-flight-log.sh doesn't check the firmware's FAT32 code
(firmware/core/src/fat32.cpp) against itself.

    fat32_extract.py IMAGE OUT_DIR

Prints each log's name and size. Standard library only. A volume filling the image, as mkfs.fat
makes one, or the first FAT32 partition of a partition table, as an SD card comes.
"""

import os
import struct
import sys


def main():
    if len(sys.argv) != 3:
        raise SystemExit(__doc__)
    image, out_dir = sys.argv[1], sys.argv[2]
    with open(image, "rb") as f:
        def sector(lba):
            f.seek(lba * 512)
            return f.read(512)

        start = 0
        boot = sector(0)
        if boot[82:90] != b"FAT32   ":
            for i in range(4):
                entry = boot[446 + 16 * i: 462 + 16 * i]
                if entry[4] in (0x0B, 0x0C):
                    start = struct.unpack_from("<I", entry, 8)[0]
                    break
            boot = sector(start)
        bytes_per_sector, spc, reserved, fats = struct.unpack_from("<HBHB", boot, 11)
        fat_size, root = struct.unpack_from("<I4xI", boot, 36)
        assert bytes_per_sector == 512, "512-byte sectors only"
        fat_lba = start + reserved
        data_lba = fat_lba + fats * fat_size

        def next_cluster(c):
            f.seek((fat_lba * 512) + 4 * c)
            return struct.unpack("<I", f.read(4))[0] & 0x0FFFFFFF

        def chain(c):
            # A chain that leads back into itself would be followed for ever, and one that
            # leads out of the volume or into a free cluster isn't a file's: a damaged image
            # fails the check that runs this, and doesn't hang it.
            seen = set()
            while c < 0x0FFFFFF8:
                if c < 2 or c in seen:
                    raise SystemExit(f"error: {image}: a chain of clusters is broken at cluster {c}")
                seen.add(c)
                yield c
                c = next_cluster(c)

        def read_file(first, size):
            data = bytearray()
            for c in chain(first):
                f.seek((data_lba + (c - 2) * spc) * 512)
                data += f.read(spc * 512)
            return bytes(data[:size])

        root_dir = read_file(root, 1 << 30)
        os.makedirs(out_dir, exist_ok=True)
        for i in range(0, len(root_dir), 32):
            e = root_dir[i:i + 32]
            if e[0] == 0:
                break
            if e[0] == 0xE5 or e[11] == 0x0F or e[11] & 0x18:
                continue
            name = e[0:8].decode("ascii", "replace").rstrip() + "." + e[8:11].decode("ascii", "replace").rstrip()
            if not (name.startswith("LOG") and name.endswith(".BFL")):
                continue
            hi, lo, size = struct.unpack_from("<H4xHI", e, 20)
            first = (hi << 16) | lo
            data = read_file(first, size) if size else b""
            assert len(data) == size, f"{name}: the chain holds {len(data)} bytes, not {size}"
            with open(os.path.join(out_dir, name), "wb") as out:
                out.write(data)
            print(f"{name} {size}")


if __name__ == "__main__":
    main()
