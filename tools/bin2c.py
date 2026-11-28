#!/usr/bin/env python3
# Turn a raw binary into a C array named _binary_<name>_start.
import argparse

p = argparse.ArgumentParser()
p.add_argument("input")
p.add_argument("output")
p.add_argument("name")
p.add_argument("--include", action="append", default=[])
p.add_argument("--size", type=int, help="fail unless the binary is this long")
p.add_argument("--size-var", action="store_true",
               help="also define _binary_<name>_size, the length")
a = p.parse_args()

data = open(a.input, "rb").read()
if a.size is not None and len(data) != a.size:
    raise SystemExit(f"{a.input}: {len(data)} bytes, expected {a.size}")

with open(a.output, "w") as f:
    f.write("#include <stdint.h>\n")
    for inc in a.include:
        f.write(f'#include "{inc}"\n')
    f.write(f"uint8_t _binary_{a.name}_start[{len(data)}] = {{\n")
    for i in range(0, len(data), 12):
        f.write(" " + ", ".join(f"0x{b:02x}" for b in data[i:i + 12]))
        f.write(",\n" if i + 12 < len(data) else " };\n")
    if a.size_var:
        f.write(f"const unsigned int _binary_{a.name}_size = {len(data)};\n")
