#!/usr/bin/env python3
"""Convert a ROM in VHDL to binary.

Handles the 16KB case statements in src/common/ROM/Rom*.vhd, and the 4KB table in
saa5050_rom_dual_port.vhd, which is the Mode 7 character set.
"""
import re
import sys

src, dest = sys.argv[1:]
text = open(src).read()
table = re.findall(r'x"(\w\w)"', text)
if len(table) == 4096:
    open(dest, "wb").write(bytes(int(b, 16) for b in table))
    sys.exit()
rom = bytearray(16384)
found = 0
for hi, lo, data in re.findall(
        r'when "(\d\d)" & x"(\w{3})" => data <= x"(\w\w)"', text):
    rom[int(hi, 2) << 12 | int(lo, 16)] = int(data, 16)
    found += 1
if found < 16000:
    sys.exit("%s: only found %d bytes" % (src, found))
open(dest, "wb").write(rom)
