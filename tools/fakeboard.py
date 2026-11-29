#!/usr/bin/env python3
"""
A pretend MC68VZ328 in bootstrap mode on a pty, for trying the host tool
without a board: bootloader --port=<the pty this prints>.

It answers '.' with '@', echoes every character but the newline, and on
the newline acts on the b-record and sends a newline. Any other character
below 0x30 starts a new b-record, dropping what was there. Data records
go into a flat memory. An execution record at the instruction buffer
runs the tool's memory read snippet (writeuart[] in bootloader.c) and
sends the bytes it would, or follows a jmp there. SDCTRL's IP and MR
command bits clear themselves.

Code it is told to run is recognised, not run: memtest answers as it
would with good memory, flashprog as it would with 8M AMD chips
(tests/memtest_sim.c and tests/flashprog_sim.c run the real things), and
rt's program says 'D' after as long as its loop takes at 16.58 MHz.
clk's program has its parameters printed.
Nothing else is emulated.

--emirq starts with EMIRQ latched in ICEMSR; unmasking MEMIQ in IMR while
it is latched makes the board stop answering. --memfail makes memtest
report a failure, if its address is in the range it was given, and
--memdead makes the board stop answering after memtest.
"""
import argparse
import os
import pty
import select
import time
import tty
import zlib

IBUFF = 0xFFFFFFC0
ICEMSR = 0xFFFFFD0E
IMR = 0xFFFFF304
IPR = 0xFFFFF310
SDCTRL = 0xFFFFFC04

p = argparse.ArgumentParser()
p.add_argument("--emirq", action="store_true", help="EMIRQ latched at reset")
p.add_argument("--stuck", action="append", default=[], metavar="ADDR=BYTE",
               help="that byte always reads as BYTE, whatever is written")
p.add_argument("--memfail", metavar="TEST:ADDR:WROTE:READ",
               help="memtest.S reports this failure")
p.add_argument("--memdead", action="store_true",
               help="the bootloader never comes back after memtest.S")
a = p.parse_args()

master, slave = pty.openpty()
tty.setraw(slave)
print(os.ttyname(slave), flush=True)

mem = {}
latched = 0x1 if a.emirq else 0
stuck = {int(k, 0): int(v, 0) for k, v in (x.split("=") for x in a.stuck)}
dead = False


def read(addr):
    if addr in stuck:
        return stuck[addr]
    if addr == ICEMSR:
        return 0
    if addr == ICEMSR + 1:
        return latched
    if IPR <= addr < IPR + 4:
        pending = 0x00800000 if latched & 0x7 else 0
        return (pending >> (8 * (3 - (addr - IPR)))) & 0xFF
    return mem.get(addr, 0xFF if addr < 0xFFFFF000 else 0)


def record(text):
    global latched, dead
    addr, count = int(text[0:8], 16), int(text[8:10], 16)
    data = bytes.fromhex(text[10:10 + 2 * count])
    if count:
        for i, b in enumerate(data):
            if addr + i == ICEMSR + 1:
                latched &= ~(b & 0x7)
            elif addr + i == SDCTRL:
                mem[addr + i] = b & ~0x0C  # IP and MR clear once done
            else:
                mem[addr + i] = b
        imr = sum(read(IMR + i) << (8 * (3 - i)) for i in range(4))
        if addr <= IMR + 3 and addr + count > IMR and not imr & 0x00800000 \
                and latched & 0x7:
            print("level 7 taken with nothing at its vector: dead", flush=True)
            dead = True
        return b""
    if addr != IBUFF:
        return memtest(addr)
    code = bytes(read(IBUFF + i) for i in range(32))
    if code[0:2] == b"\x4e\xf9":
        return memtest(int.from_bytes(code[2:6], "big"))
    if code[0:2] == b"\x3e\x3c" and code[4:6] == b"\x4d\xf9":
        n = int.from_bytes(code[2:4], "big")
        src = int.from_bytes(code[6:10], "big")
        return bytes(read(src + i) for i in range(n))
    return b""


PROG_ID = 8          # boardprog.h
PROG_PARAMS = 20


def param(load, i):
    a = load + PROG_PARAMS + 4 * i
    return int.from_bytes(bytes(read(a + j) for j in range(4)), "big")


# The flash chips flashprog finds, one at any address: the board's
# Spansion 8M, AMD command set, 128 blocks of 64K
CHIP_SIZE = 8 << 20
FLASH_ID = [0x0001, 0x227e] + [0] * 12 + [0x2213, 0x2201]
FLASH_CFI = [0] * 0x50
FLASH_CFI[0x10:0x1b] = [ord("Q"), ord("R"), ord("Y"), 0x02, 0, 0x40, 0, 0, 0, 0, 0]
FLASH_CFI[0x27:0x2d] = [0x17, 0x02, 0x00, 0x05, 0x00, 0x01]
FLASH_CFI[0x2d:0x31] = [0x7f, 0x00, 0x00, 0x01]
FLASH_CFI[0x40:0x50] = [ord("P"), ord("R"), ord("I"), ord("1"), ord("3"),
                        0x10, 0x02, 0x01, 0x00, 0x08, 0, 0, 0, 0xb5, 0xc5, 0x05]


def flashprog(load):
    op, base, addr, length, src = (param(load, i) for i in (0, 2, 3, 4, 5))
    out = b"S"
    if op in (2, 3) and not (base <= addr and addr + length <= base + CHIP_SIZE):
        # the commands would go to the wrong chip
        return out + b"F\x02" + addr.to_bytes(4, "big") + bytes(8) + b"E"
    if op == 1:
        out += b"I" + b"".join(w.to_bytes(2, "big") for w in FLASH_ID)
        out += b"Q" + b"".join(w.to_bytes(2, "big") for w in FLASH_CFI[0x10:0x50])
    elif op == 2:
        for i in range(length):
            mem[addr + i] = 0xff
    elif op == 3:
        for i in range(length):
            mem[addr + i] = read(addr + i) & read(src + i)
            if (i + 1) % 4096 == 0:
                out += b"."
    elif op == 4:
        crc = zlib.crc32(bytes(read(addr + i) for i in range(length)))
        out += b"C" + crc.to_bytes(4, "big")
    return out + b"KE"


def memtest(load):
    global dead
    head = bytes(read(load + i) for i in range(2))
    if head == b"\x60\x00" and bytes(read(load + PROG_ID + i) for i in range(4)) == b"FLSH":
        return flashprog(load)
    if head == b"\x60\x00" and bytes(read(load + PROG_ID + i) for i in range(4)) == b"CLCK":
        print("clk: PLLFSR %04x PLLCR %04x UBAUD %04x" % tuple(param(load, i) for i in range(3)), flush=True)
        return b"E"
    if head == b"\x2e\x3c":
        # rt's program: 18 cycles a turn at 16.58 MHz, then done
        count = int.from_bytes(bytes(read(load + 2 + i) for i in range(4)), "big")
        time.sleep(count * 18 / 16.58e6)
        return b"D"
    if head != b"\x60\x00":
        return b""
    if a.memdead:
        dead = True
    start, end = param(load, 0), param(load, 1)
    fail = [int(x, 0) for x in a.memfail.split(":")] if a.memfail else None
    if fail and not start <= fail[1] < end:
        fail = None
    chunks = (end - start + 0x3FFFF) // 0x40000
    out = b"S" + (0xFFFCFFF0).to_bytes(4, "big")
    for test in range(1, 6):
        out += b"T" + bytes([test])
        if fail and fail[0] == test:
            out += b"F" + bytes([test]) + b"".join(
                v.to_bytes(4, "big") for v in fail[1:])
            return out + b"E"
        if test >= 4:
            out += b"." * (2 * chunks)
    return out + b"PE"


line = b""
while True:
    select.select([master], [], [])
    try:
        chunk = os.read(master, 4096)
    except OSError:
        break
    if not chunk:
        break
    for ch in chunk:
        if dead:
            continue
        c = bytes([ch])
        if c == b"." and not line:
            os.write(master, b"@")
        elif c == b"\n":
            text = line.replace(b"\0", b"").decode()
            line = b""
            out = record(text) if len(text) >= 10 else b""
            if not dead:
                out += b"\n"
            os.write(master, out)
        elif ch < 0x30:
            line = b""
            os.write(master, c)
        else:
            line += c
            os.write(master, c)
