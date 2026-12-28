#!/usr/bin/env python3
"""Write a UEF holding a small tokenised BASIC program, for testing the tape input."""
import struct
import sys

PRINT, MODE, GCOL, FOR, TO, NEXT, DRAW, MOVE = 0xF1, 0xEB, 0xE6, 0xE3, 0xB8, 0xED, 0xDF, 0xEC


def crc(data):
    c = 0
    for b in data:
        c ^= b << 8
        for _ in range(8):
            c = (c << 1 ^ (0x1021 if c & 0x8000 else 0)) & 0xFFFF
    return struct.pack(">H", c)


def chunk(ident, data):
    return struct.pack("<HI", ident, len(data)) + data


lines = [
    (10, bytes([MODE]) + b"1"),
    (20, bytes([FOR]) + b"I%=0" + bytes([TO]) + b"1279 STEP64".replace(b"STEP", b"\x88")),
    (30, bytes([GCOL]) + b"0,I%/64 AND3".replace(b"AND", b"\x80")),
    (40, bytes([MOVE]) + b"640,512:" + bytes([DRAW]) + b"I%,0"),
    (50, bytes([NEXT])),
    (60, bytes([PRINT]) + b'"LOADED FROM TAPE"'),
]
prog = b"".join(b"\r" + struct.pack(">HB", n, len(t) + 4) + t for n, t in lines) + b"\r\xff"
# Pad with ignored data after the end marker, so that it takes several blocks.
prog += bytes(i * 7 & 255 for i in range(600 - len(prog)))

tape = b""
blocks = [prog[i:i + 256] for i in range(0, len(prog), 256)]
for n, data in enumerate(blocks):
    flag = 0x80 if n == len(blocks) - 1 else 0
    head = b"TEST\0" + struct.pack("<IIHHBI", 0x0E00, 0x801F, n, len(data), flag, 0)
    tape += chunk(0x110, struct.pack("<H", 6000 if n == 0 else 2000))
    tape += chunk(0x100, b"*" + head + crc(head) + data + crc(data))
tape += chunk(0x110, struct.pack("<H", 1000)) + chunk(0x112, struct.pack("<H", 1000))
open(sys.argv[1], "wb").write(b"UEF File!\0" + bytes([10, 0]) + tape)
