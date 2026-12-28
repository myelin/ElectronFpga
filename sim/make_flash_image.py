#!/usr/bin/env python3
"""Make an image of the board's flash.

Usage: make_flash_image.py <output.bin> [<where>=<file> ...]

<where> is one of:
  0, 1, 12-15   a paged ROM (2 and 3 are the Mega Games Cartridge, 4-7 are RAM)
  mgc0-mgc255   a Mega Games Cartridge bank: 0-127 appear as ROM 2, and 128-255 as ROM 3
  0x...         an address
The Mode 7 character set is always included.
"""
import os, re, sys

HERE = os.path.dirname(os.path.abspath(__file__))
SIZE, ROM = 16 << 20, 16 << 10


def main():
    if len(sys.argv) < 2 or sys.argv[1].startswith("-") or "=" in sys.argv[1]:
        sys.exit(__doc__)
    flash = bytearray(b"\xff" * SIZE)
    font = open(os.path.join(HERE, "../src/common/mode7/saa5050_rom_dual_port.vhd")).read()
    font = bytes(int(b, 16) for b in re.findall(r'x"(\w\w)"', font))
    assert len(font) == 4096
    flash[0xffc000:0xffd000] = font
    for arg in sys.argv[2:]:
        where, _, path = arg.partition("=")
        if re.fullmatch(r"0x[0-9a-fA-F]+", where):
            addr, limit = int(where, 16), SIZE
        elif re.fullmatch(r"mgc\d+", where) and int(where[3:]) < 256:
            addr, limit = (4 << 20) + int(where[3:]) * ROM, ROM
        elif where in ("0", "1", "12", "13", "14", "15"):
            addr, limit = int(where) * ROM, ROM
        else:
            sys.exit("don't know where %s is\n%s" % (where, __doc__))
        data = open(path, "rb").read()
        if where[:2] != "0x" and len(data) == ROM // 2:
            data *= 2  # 8KB ROMs appear twice
        if not data or len(data) > limit or addr + len(data) > SIZE:
            sys.exit("%s is empty or too big" % path)
        flash[addr:addr + len(data)] = data
    open(sys.argv[1], "wb").write(flash)


main()
