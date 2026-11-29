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

## Memory test

`mt` tests the board's SDRAM on the board itself (`mt 0xSTART LEN` for
another range). The memory test (`progs/memtest.c`) is loaded into the
SDRAM and run there, and reports over the UART:

1. data bus: walking ones and zeros
2. byte lanes: byte and word writes and reads in every position of a long
3. address bus: a distinct value at each power of two offset
4. every long holds its own address
5. every long holds its address inverted

so every bit of every cell has held 0 and 1 and every cell has held a
value no other has. It cannot test the memory it runs from, so the top
4K is checked from here through b-records first, the test runs from
there over everything below, then from the bottom over the top 4K. It
stops at the first failure and says which data line, byte lane or
address line it points at. All 32M takes about two minutes at 16.58 MHz,
more with the SDRAM's wait states. `ms` is the older test
driven from here, b-record by b-record; it takes hours.

The bootloader keeps its state in D0-D6, A0 and A1 (the manual lists
only D0-D6 and A0). Code that returns to it with `jmp 0xffffff5a` must
leave those as they were; the programs in `progs/` save and restore
every register.

`rt` runs a program that jumps back to the bootloader and reports
whether the bootloader answers afterwards: `rt ibuff` starts it through
the instruction buffer, `rt ram` with an execution b-record naming it,
`rt a1` through the instruction buffer with A1 changed before the jump.
An address and a number of seconds to spin first may follow.

## Clock

`clk MHZ` sets the VZ's SYSCLK, from 6.5 to 66.32 MHz, and UART 1's
divisor with it, so the line stays at 115200 and everything after runs
at that speed: `mt` tests the SDRAM there. `progs/clock.c` keeps the
prescalers set where they suffice (both up to 16.58 MHz, PRESC1 up to
33.16 MHz) and otherwise changes the PLL as in the manual's Example 4-1:
PLLFSR written on a CLK32 falling edge, the PLL turned off and the core
stopped until timer 1, clocked from CLK32, interrupts. The tool picks,
within 2% of the request, the PLL step that puts the UART nearest 115200;
44.24, 49.74, 53.48 and 58.98 MHz are exact to 0.05%.

The VZ is rated for 33.16 MHz; above that is overclocking, with
prescaler 1 cleared against the manual. The vzads-dgp's SDRAM passes
`mt` at 53.48 MHz and loses row address bits at 58.98. A reset puts the
board back at 16.58 MHz.

## Flash

The flash is the CFI chip at the board's flash base (0x1000000 on
`vzads`, 0x2000000 on `vzads-dgp`), 16 bit, with the AMD or the Intel
command set. The work is done on the board by `progs/flashprog.c`.

| Command | |
|---------|-|
| `fi [0xADDR]` | the chip's IDs, size, command set and blocks; at ADDR instead to look for another chip |
| `fe 0xADDR LEN` | erase the blocks the range touches |
| `fw 0xSRC 0xDST LEN` | from RAM to the flash: erase, program, compare CRCs |
| `fu FILE [0xADDR]` | write a file at the flash base (U-Boot), or at ADDR, through RAM at 0x100000 |

`fu` checks the upload's CRC in RAM against the file's before writing,
and the flash's after. A U-Boot built for the board starts from the
flash after a reset without EMUBRK held low.

## Programs run on the board

`progs/` holds what the tool loads into the SDRAM and runs: the memory
test, the flash operations and the clock change. They are C with a small entry
(`progs/crt0.S`) that saves every register, runs `main()` on a stack of
its own and goes back to the bootloader; the header the host patches is
in `boardprog.h`. They are position independent (`-mpcrel`).

They need a gcc that keeps word and long accesses aligned on the 68000,
as Buildroot's does with its patch (Debian's does not):

    meson setup build -Dm68k_prog_cross_prefix=<sdk>/bin/m68k-buildroot-linux-gnu-

Without that the checked in `memtest_prebuilt.c`,
`flashprog_prebuilt.c` and `clock_prebuilt.c` are used. They cannot use libgcc, which is built
for the 68060 in that SDK, so no 32-bit multiplication or division.

`meson test` runs them on Musashi's 68000: the memory test against a
pretend SDRAM (`tests/memtest_sim.c`) with good memory and each kind of
fault it is meant to find, and the flash operations against pretend AMD
and Intel chips (`tests/flashprog_sim.c`) with and without faults,
checking what they report, what they leave in memory and that the
bootloader gets its registers back.

`tools/fakeboard.py` is a pretend board in bootstrap mode on a pty
(`bootloader --port=` what it prints), for trying the tool without one;
`--emirq` starts it with that interrupt latched, and `--memfail` makes
the memory test report a failure. It answers the flash operations as
8M AMD chips, one at any address, and prints the clock change's
parameters.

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
