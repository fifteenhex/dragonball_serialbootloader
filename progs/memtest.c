/*
 * On-board memory test.
 *
 * Reports on UART1, in binary:
 *
 *   'S' sp              started; sp is the bootloader's stack pointer
 *   'T' n               test n begins
 *   '.'                 another 256K done (tests 4 and 5)
 *   'F' n addr exp got  test n failed: the long at addr (4 bytes each,
 *                       big endian) read got where exp was written
 *   'P'                 every test passed
 *   'E'                 the end, back to the bootloader (crt0.S)
 *
 * and stops at the first failure. The tests:
 *
 *   1 data bus: walking ones and zeros in the first long
 *   2 byte lanes: byte and word writes and reads in the first 1K
 *   3 address bus: a distinct value at every power of two offset, so a
 *     stuck or shorted address line makes two of them the same cell
 *   4 every long holds its own address
 *   5 every long holds its address inverted, so between 4 and 5 every bit
 *     of every cell has held both 0 and 1
 */

#include "prog.h"

#define CHUNK	0x40000	/* bytes per progress dot */

static void test(int n)
{
	putc('T');
	putc(n);
}

static int fail(int n, uint32_t addr, uint32_t wrote, uint32_t got)
{
	putc('F');
	putc(n);
	put32(addr);
	put32(wrote);
	put32(got);
	return 1;
}

#define L(a)	(*(volatile uint32_t *)(a))
#define W(a)	(*(volatile uint16_t *)(a))
#define B(a)	(*(volatile uint8_t *)(a))

/* the long at a should read v */
#define EXPECT(n, a, v) do {						\
		uint32_t got_ = L(a);					\
		if (got_ != (uint32_t)(v))				\
			return fail(n, a, v, got_);			\
	} while (0)

/* the byte at a + o should read v */
#define EXPECTB(n, a, o, v) do {					\
		uint32_t got_ = B((a) + (o));				\
		if (got_ != (uint32_t)(v))				\
			return fail(n, a, v, got_);			\
	} while (0)

static int databus(uint32_t a)
{
	for (uint32_t bit = 1; bit; bit <<= 1) {
		/* something else driven between the write and the read */
		L(a) = bit;
		L(a + 4) = ~bit;
		EXPECT(1, a, bit);
		L(a) = ~bit;
		L(a + 4) = bit;
		EXPECT(1, a, ~bit);
	}
	return 0;
}

static int bytelanes(uint32_t start, uint32_t end)
{
	uint32_t stop = start + 1024 < end ? start + 1024 : end;

	for (uint32_t a = start; a < stop; a += 4) {
		L(a) = 0;
		B(a) = 0xa5;
		EXPECT(2, a, 0xa5000000);
		B(a + 1) = 0x5a;
		EXPECT(2, a, 0xa55a0000);
		B(a + 2) = 0xc3;
		EXPECT(2, a, 0xa55ac300);
		B(a + 3) = 0x3c;
		EXPECT(2, a, 0xa55ac33c);
		EXPECTB(2, a, 0, 0xa5);
		EXPECTB(2, a, 1, 0x5a);
		EXPECTB(2, a, 2, 0xc3);
		EXPECTB(2, a, 3, 0x3c);
		L(a) = 0;
		B(a + 3) = 0xa5;
		EXPECT(2, a, 0x000000a5);
		B(a + 2) = 0x5a;
		EXPECT(2, a, 0x00005aa5);
		B(a + 1) = 0xc3;
		EXPECT(2, a, 0x00c35aa5);
		B(a) = 0x3c;
		EXPECT(2, a, 0x3cc35aa5);
		L(a) = 0;
		W(a + 2) = 0x1234;
		EXPECT(2, a, 0x00001234);
		W(a) = 0x5678;
		EXPECT(2, a, 0x56781234);
	}
	return 0;
}

/* ~offset at offset 0 and at every power of two */
static int addressbus(uint32_t start, uint32_t end)
{
	uint32_t len = end - start, off;

	L(start) = ~0u;
	for (off = 4; off < len; off <<= 1)
		L(start + off) = ~off;
	for (off = 0; off < len; off = off ? off << 1 : 4)
		EXPECT(3, start + off, ~off);
	return 0;
}

/* every long its address, inverted with inv */
static int fill(int n, uint32_t start, uint32_t end, uint32_t inv)
{
	volatile uint32_t *p = (volatile uint32_t *)start;
	volatile uint32_t *e = (volatile uint32_t *)end;

	while (p != e) {
		volatile uint32_t *stop = e - p > CHUNK / 4 ? p + CHUNK / 4 : e;

		for (; p != stop; p++)
			*p = (uint32_t)p ^ inv;
		putc('.');
	}
	for (p = (volatile uint32_t *)start; p != e;) {
		volatile uint32_t *stop = e - p > CHUNK / 4 ? p + CHUNK / 4 : e;

		for (; p != stop; p++) {
			uint32_t want = (uint32_t)p ^ inv, got = *p;

			if (got != want)
				return fail(n, (uint32_t)p, want, got);
		}
		putc('.');
	}
	return 0;
}

int main(const uint32_t *params)
{
	uint32_t start = params[MEMTEST_START], end = params[MEMTEST_END];

	putc('S');
	put32(prog_oldsp);

	test(1);
	if (databus(start))
		return 1;
	test(2);
	if (bytelanes(start, end))
		return 1;
	test(3);
	if (addressbus(start, end))
		return 1;
	test(4);
	if (fill(4, start, end, 0))
		return 1;
	test(5);
	if (fill(5, start, end, ~0u))
		return 1;

	putc('P');
	return 0;
}
