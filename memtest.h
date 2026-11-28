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

