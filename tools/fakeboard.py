#!/usr/bin/env python3
"""
A pretend MC68VZ328 in bootstrap mode on a pty, for trying the host tool
without a board: bootloader --port=<the pty this prints>.

It answers '.' with '@', echoes every character but the newline, and on
the newline acts on the b-record and sends a newline. Data records go into
a flat memory; an execution record at the instruction buffer runs the
tool's memory read snippet (writeuart[] in bootloader.c) and sends the
bytes it would. SDCTRL's IP and MR command bits clear themselves, as
they do once the SDRAM has done them. Nothing else is emulated.

--emirq starts with EMIRQ latched in ICEMSR. Unmasking MEMIQ in IMR while
it is still latched then takes the level 7 interrupt, which with no RAM
behind the vector table is a dead board: it stops answering. That is a
model of what the hang on a real board might be, not a measurement.
"""
import argparse
import os
import pty
import select
import tty

IBUFF = 0xFFFFFFC0
ICEMSR = 0xFFFFFD0E
IMR = 0xFFFFF304
IPR = 0xFFFFF310
SDCTRL = 0xFFFFFC04

p = argparse.ArgumentParser()
p.add_argument("--emirq", action="store_true", help="EMIRQ latched at reset")
p.add_argument("--stuck", action="append", default=[], metavar="ADDR=BYTE",
               help="that byte always reads as BYTE, whatever is written")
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
        return b""
    code = bytes(read(IBUFF + i) for i in range(32))
    if code[0:2] == b"\x3e\x3c" and code[4:6] == b"\x4d\xf9":
        n = int.from_bytes(code[2:4], "big")
        src = int.from_bytes(code[6:10], "big")
        return bytes(read(src + i) for i in range(n))
    return b""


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
                os.write(master, out + b"\n")
        else:
            line += c
            os.write(master, c)
