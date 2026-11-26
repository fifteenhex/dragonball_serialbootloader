# dragonball_serialbootloader

Host side tool that drives the MC68VZ328 (DragonBall VZ) bootstrap mode
over its UART: it brings the board up with b-records (chip-selects, SDRAM,
UART speed), then gives a small monitor for dumping, modifying, uploading
and disassembling memory. Reads and bulk writes are done by loading small
68000 snippets into the bootstrap's 32-byte instruction buffer.

The board's serial port is expected at `/dev/ttyUSB0`. Reset it into
bootstrap mode (EMUBRK low) when told to.

## Building

    meson setup build
    ninja -C build

Musashi (only its disassembler) is pulled in as a meson wrap.

The instruction buffer snippets (`*.S`) are assembled with a m68k cross
toolchain (`-Dm68k_cross_prefix=`, default `m68k-linux-gnu-`). Without one
the checked in `readbytes_prebuilt.c` is used; `-Dblobs=enabled` makes the
toolchain mandatory.

## Headers

`headers/` holds the register definitions. They were lost from the original
import and are reconstructed from the MC68VZ328 User's Manual
(MC68VZ328UM/D Rev. 0); the snippets assemble to the same bytes as the
original build did.
