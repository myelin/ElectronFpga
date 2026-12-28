"""Write a disc image with a BASIC program on it, HELLO, that prints SD CARD OK."""
import struct, sys

line = b'\xf1"SD CARD OK"'  # F1 is PRINT
program = b"\r\0\x0a" + bytes([len(line) + 4]) + line + b"\r\xff"
files = [(b"HELLO", b"$", 0x1900, 0x8023, program)]

names, info, data, sector = b"TEST\0\0\0\0", b"\0\0\0\0" + bytes([0, len(files) * 8, 800 >> 8, 800 & 255]), b"", 2
for name, directory, load, run, contents in files:
    names += name.ljust(7) + directory
    info += struct.pack("<3HBB", load, run, len(contents), 0, sector)
    data += contents.ljust(-(-len(contents) // 256) * 256, b"\0")
    sector += -(-len(contents) // 256)
open(sys.argv[1], "wb").write((names.ljust(256, b"\0") + info.ljust(256, b"\0") + data).ljust(800 * 256, b"\0"))
