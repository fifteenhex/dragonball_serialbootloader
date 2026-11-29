/*
 * Programs the host loads into SDRAM and runs on the board (progs/).
 *
 * Each starts with a header, big endian, that the host patches before
 * loading it: the address A1 is kept at, and the program's parameters.
 * They are position independent and are started through the instruction
 * buffer with memtest_trampoline().
 */
#ifndef BOARDPROG_H
#define BOARDPROG_H

#define PROG_A1STORE	4	/* word: offset of the A1 store's address */
#define PROG_A1LOAD	6	/* word: offset of the A1 load's address */
#define PROG_ID		8	/* 4 characters: which program */
#define PROG_MEMSIZE	12	/* long: bytes needed from the load address, stack included */
#define PROG_A1SAVE	16	/* long: where A1 is kept */
#define PROG_PARAMS	20	/* longs: the program's parameters */
#define PROG_NPARAMS	12
/* the header and the register save area, which change as it runs */
#define PROG_HEADER	(PROG_PARAMS + 4 * PROG_NPARAMS + 15 * 4 + 4)

/* memtest: test [start, end) */
#define MEMTEST_START	0
#define MEMTEST_END	1

/* flashprog */
#define FLASHPROG_OP		0
#define FLASHPROG_CMDSET	1	/* the CFI primary command set */
#define FLASHPROG_BASE		2	/* the flash chip's base address */
#define FLASHPROG_ADDR		3
#define FLASHPROG_LEN		4
#define FLASHPROG_SRC		5

#define FLASHPROG_OP_QUERY	1	/* IDs and the CFI table */
#define FLASHPROG_OP_ERASE	2	/* the block at addr, len long */
#define FLASHPROG_OP_PROGRAM	3	/* len bytes from src to addr, erased */
#define FLASHPROG_OP_CRC	4	/* CRC-32 of [addr, addr + len) */

/* clock: SYSCLK from these */
#define CLOCK_PLLFSR		0
#define CLOCK_PLLCR		1
#define CLOCK_UBAUD		2

#define FLASHPROG_CMDSET_INTEL	0x0001
#define FLASHPROG_CMDSET_AMD	0x0002
#define FLASHPROG_CMDSET_INTEL_EXT 0x0003

#define FLASHPROG_ERR_TIMEOUT	1
#define FLASHPROG_ERR_DEVICE	2	/* AMD DQ5, Intel status error bits */
#define FLASHPROG_ERR_VERIFY	3

#ifndef __ASSEMBLER__
#include <stdint.h>

#ifndef __m68k__
extern uint8_t _binary_memtest_start[];
extern const unsigned int _binary_memtest_size;
extern uint8_t _binary_flashprog_start[];
extern const unsigned int _binary_flashprog_size;
extern uint8_t _binary_clock_start[];
extern const unsigned int _binary_clock_size;

static inline void prog_put32(uint8_t* p, uint32_t v)
{
	p[0] = v >> 24;
	p[1] = v >> 16;
	p[2] = v >> 8;
	p[3] = v;
}

static inline uint32_t prog_get32(const uint8_t* p)
{
	return (uint32_t) p[0] << 24 | p[1] << 16 | p[2] << 8 | p[3];
}

/* prog, a copy of a program, made ready to run at load */
static inline void prog_patch(uint8_t* prog, uint32_t load)
{
	unsigned int store = prog[PROG_A1STORE] << 8 | prog[PROG_A1STORE + 1];
	unsigned int fetch = prog[PROG_A1LOAD] << 8 | prog[PROG_A1LOAD + 1];

	prog_put32(prog + store, load + PROG_A1SAVE);
	prog_put32(prog + fetch, load + PROG_A1SAVE);
}

static inline void prog_param(uint8_t* prog, int i, uint32_t v)
{
	prog_put32(prog + PROG_PARAMS + 4 * i, v);
}

/* What goes in the instruction buffer to run code at addr: jmp addr.l */
static inline int memtest_trampoline(uint8_t buf[6], uint32_t addr)
{
	buf[0] = 0x4e;
	buf[1] = 0xf9;
	prog_put32(buf + 2, addr);
	return 6;
}

/*
 * rt's program: spins count times (the long at RETURNTEST_COUNT) without
 * touching memory, says 'D' on UART1, runs what is in the six bytes at
 * RETURNTEST_SLOT (nops, or returntest_a1 to lose A1) and goes back to
 * the bootloader
 */
#define RETURNTEST_COUNT 2
#define RETURNTEST_SLOT 24
static const uint8_t returntest_prog[] = {
	0x2e, 0x3c, 0x00, 0x00, 0x00, 0x01,	/* move.l #count, %d7 */
	0x53, 0x87,				/* 1: subq.l #1, %d7 */
	0x66, 0xfc,				/* bne.s 1b */
	0x08, 0x38, 0x00, 0x05, 0xf9, 0x06,	/* 2: btst.b #5, UTX1 */
	0x67, 0xf8,				/* beq.s 2b */
	0x11, 0xfc, 0x00, 0x44, 0xf9, 0x07,	/* move.b #'D', UTX1 + 1 */
	0x4e, 0x71, 0x4e, 0x71, 0x4e, 0x71,	/* nop; nop; nop */
	0x4e, 0xf8, 0xff, 0x5a,			/* jmp 0xffffff5a */
};
static const uint8_t returntest_a1[6] = {
	0x22, 0x7c, 0x12, 0x34, 0x56, 0x78,	/* movea.l #0x12345678, %a1 */
};
#endif /* __m68k__ */
#endif /* __ASSEMBLER__ */

#endif
