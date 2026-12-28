#!/usr/bin/env python3
"""Convert a src/common/ROM/Rom*.vhd case-statement ROM into a 16KB binary."""
import re
import sys

src, dest = sys.argv[1:]
rom = bytearray(16384)
found = 0
for hi, lo, data in re.findall(
        r'when "(\d\d)" & x"(\w{3})" => data <= x"(\w\w)"', open(src).read()):
    rom[int(hi, 2) << 12 | int(lo, 16)] = int(data, 16)
    found += 1
if found < 16000:
    sys.exit("%s: only found %d bytes" % (src, found))
open(dest, "wb").write(rom)
