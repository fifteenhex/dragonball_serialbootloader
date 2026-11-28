#include <stdint.h>

/*
 * memtest.S: a header the host patches before loading it, big endian:
 * the range to test, and where A1 is kept (see the comment in memtest.S)
 */
#define MEMTEST_START	4	/* long: first byte to test */
#define MEMTEST_END	8	/* long: one past the last */
#define MEMTEST_A1STORE	12	/* word: offset of the store's address */
#define MEMTEST_A1LOAD	14	/* word: offset of the load's address */
#define MEMTEST_A1SAVE	16	/* long: where A1 is kept */
/* the header and the register save area, which change as it runs */
#define MEMTEST_HEADER	(20 + 15 * 4)

extern uint8_t _binary_memtest_start[];
extern const unsigned int _binary_memtest_size;

static inline void memtest_put32(uint8_t* p, uint32_t v)
{
	p[0] = v >> 24;
	p[1] = v >> 16;
	p[2] = v >> 8;
	p[3] = v;
}

/* prog, a copy of the test, made ready to run at load over [start, end) */
static inline void memtest_patch(uint8_t* prog, uint32_t load,
		uint32_t start, uint32_t end)
{
	unsigned int store = prog[MEMTEST_A1STORE] << 8 | prog[MEMTEST_A1STORE + 1];
	unsigned int fetch = prog[MEMTEST_A1LOAD] << 8 | prog[MEMTEST_A1LOAD + 1];

	memtest_put32(prog + MEMTEST_START, start);
	memtest_put32(prog + MEMTEST_END, end);
	memtest_put32(prog + store, load + MEMTEST_A1SAVE);
	memtest_put32(prog + fetch, load + MEMTEST_A1SAVE);
}

/* What goes in the instruction buffer to run code at addr: jmp addr.l */
static inline int memtest_trampoline(uint8_t buf[6], uint32_t addr)
{
	buf[0] = 0x4e;
	buf[1] = 0xf9;
	memtest_put32(buf + 2, addr);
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
