#!/usr/bin/env python3
"""Make an SD card image for MMFS, from disc images.

Usage: make_sd_image.py <output.img> <disc.ssd> [<disc.ssd> ...]

The card has a FAT16 partition with a BEEB.MMB on it, in which the disc images are
numbered from 0.  The first four are in drives 0-3 to begin with, and there are blank
ones to make up that many.
"""
import os, struct, sys

DISC = 200 * 1024
BLANK = b"\0" * 262 + b"\3\x20"  # just says there are 800 sectors
START, RESERVED, FATS, ROOT_ENTRIES, CLUSTER = 63, 1, 2, 512, 4  # in 512 byte blocks


def make_mmb(discs):
    """discs is a list of (name, contents)."""
    assert 1 <= len(discs) <= 511
    discs = discs + [("BLANK", BLANK)] * (4 - len(discs))
    header = bytearray(range(4)) + bytes(12)  # low and then high bytes for each drive
    for i in range(511):
        if i < len(discs):
            # 15 is unlocked, and 255 isn't there
            header += discs[i][0][:12].encode("ascii", "replace").ljust(15, b"\0") + b"\x0f"
        else:
            header += b"\0" * 15 + b"\xff"
    for name, data in discs:
        if len(data) > DISC:
            sys.exit("%s: only single sided 80 track discs are supported" % name)
    return bytes(header) + b"".join(data.ljust(DISC, b"\0") for _, data in discs)


def make_card(files):
    """files is a list of (8.3 name, contents).  Each is stored in one piece."""
    need = sum(-(-len(data) // (CLUSTER * 512)) for _, data in files)
    clusters = max(need + 64, 8192)  # at least 4085, or it would be FAT12
    if clusters > 65524:
        sys.exit("too much for a FAT16 card with clusters of this size")
    fat_size = -(-(clusters + 2) * 2 // 512)
    data_start = RESERVED + FATS * fat_size + ROOT_ENTRIES // 16
    total = data_start + clusters * CLUSTER

    boot = bytearray(512)
    boot[0:62] = struct.pack("<3s8sHBHBHHBHHHIIBBBI11s8s", b"\xeb\x3c\x90", b"MSDOS5.0", 512, CLUSTER,
                             RESERVED, FATS, ROOT_ENTRIES, 0, 0xf8, fat_size, 63, 255, START, total,
                             0x80, 0, 0x29, 0x12345678, b"NO NAME    ", b"FAT16   ")
    boot[510:] = b"\x55\xaa"
    mbr = bytearray(512)
    mbr[446:462] = struct.pack("<B3sB3sII", 0, b"\1\1\0", 6, b"\xfe\xff\xff", START, total)
    mbr[510:] = b"\x55\xaa"

    fat, root, data = [0xfff8, 0xffff], b"", b""
    for name, contents in files:
        base, ext = name.split(".")
        first = len(fat)
        n = -(-len(contents) // (CLUSTER * 512))
        fat += list(range(first + 1, first + n)) + [0xffff]
        root += struct.pack("<8s3sB10x4HI", base.encode().ljust(8), ext.encode().ljust(3), 0x20,
                            0, 0x21, first, 0, 0)[:28] + struct.pack("<I", len(contents))
        data += contents.ljust(n * CLUSTER * 512, b"\0")
    fat = struct.pack("<%dH" % len(fat), *fat).ljust(fat_size * 512, b"\0")
    return (bytes(mbr).ljust(START * 512, b"\0") + bytes(boot) + fat * FATS +
            root.ljust(ROOT_ENTRIES * 32, b"\0") + data).ljust((START + total) * 512, b"\0")


if __name__ == "__main__":
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    discs = [(os.path.splitext(os.path.basename(f))[0], open(f, "rb").read()) for f in sys.argv[2:]]
    open(sys.argv[1], "wb").write(make_card([("BEEB.MMB", make_mmb(discs))]))
