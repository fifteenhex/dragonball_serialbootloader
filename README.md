# dragonball_serialbootloader

Host side tool that drives the MC68VZ328 (DragonBall VZ) bootstrap mode
over its UART: it brings the board up with b-records (chip-selects, SDRAM,
UART speed), then gives a small monitor for dumping, modifying, uploading
and disassembling memory. Reads and bulk writes are done by loading small
68000 snippets into the bootstrap's 32-byte instruction buffer.

The board's serial port is expected at `/dev/ttyUSB0` (`--port=TTY` for
another). Reset it into bootstrap mode (EMUBRK low) when told to.

## Boards and the init sequence

`--board` picks the init sequence; `--board=list` lists them.

| Board | |
|-------|-|
| `vzads` | stock VZ-ADS: Motorola's init b-records (2M flash at 16M, 8M SDRAM), without the LCD |
| `vzads-dgp` (default) | VZ-ADS with 8M flash at 32M, 1M NVRAM at 48M, 32M SDRAM |

Every step is printed with its register, value, meaning and b-record, and
the register is read back afterwards (`--no-readback` to skip that). A few
steps only read, to show the interrupt state before it is touched.
`--step` stops before each write: Enter sends it, `s` skips it, `c` runs
the rest, `q` quits. If the board stops answering in the middle of a
b-record the tool says so after 5 s, with what was sent and what came back,
rather than waiting forever.

Both sequences clear ICEMSR with a word write. Motorola's records write a
byte at 0xFFFFFD0E, which is the register's reserved high half, so a
latched EMUIRQ/ICE interrupt is still there when IMR unmasks it, and it is
taken as a level 7 interrupt with nothing behind the vector table.

`tools/fakeboard.py` is a pretend board in bootstrap mode on a pty
(`bootloader --port=` what it prints), for trying the tool without one;
`--emirq` starts it with that interrupt latched.

## With a crumpet

`bootloader -c` drives the board through a crumpet instead, `-c BOARD`
(or `--crumpet=BOARD`) picking one by id or name when there are several.
Nobody has to press anything: the crumpet power cycles the board and
holds EMUBRK low as it comes out of reset, then hands over its serial
port. Wiring:

| Board | Crumpet |
|-------|---------|
| UART TX | PA3 (serial port 0 RX) |
| UART RX | PA2 (serial port 0 TX) |
| power enable | PB3 |
| RESET | PA4, open drain |
| EMUBRK | PA5, open drain |
| GND | GND |

RESET and EMUBRK are only ever pulled low or let go, so a reset button or
the board's pull-ups are never fought. The pins can be named on the
crumpet instead (`crumpet.py name set PA4 reset`, likewise `power` and
`emubrk`), or given with `--power=PIN[:LEVEL]`, `--reset=PIN` and
`--emubrk=PIN`; `none` leaves a wire out. With neither power nor reset
wired (both given as `none`) it asks for the reset button as before,
holding EMUBRK low meanwhile. The power is taken to be on at 1; a switch
that turns the board on at 0 is `--power=PB3:0`. The crumpet's UART is
off while the board is, so it cannot feed it through its RX pin, and
EMUBRK is let go only once RESET reads high, however long the board's
own reset circuit holds it. Ctrl-C gives the crumpet's serial port back
before the tool goes.

It needs libcrumpet. It comes from the crumpet repo, a git submodule at
`subprojects/crumpet` whose url is relative (`../crumpet.git`), so it is
the crumpet next to wherever this repo was cloned from; meson checks it
out if it is still empty, or `git submodule update --init` does. An
installed libcrumpet (found with pkg-config) is used first. Without
either the tool builds as before, minus `-c`; `-Dcrumpet=enabled` makes
it mandatory.

Git refuses submodules from a local path by default. When this repo was
cloned from one, check the submodule out once with

    git -c protocol.file.allow=always submodule update --init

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
