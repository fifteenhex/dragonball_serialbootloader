/*
 * Flash operations on a 16-bit CFI flash, one per run:
 *
 *   query    'I' and words 0-15 in autoselect/read ID mode,
 *            'Q' and words 0x10-0x4f of the CFI table
 *   erase    the block at addr, len bytes long, then checks it reads 0xffff
 *   program  len bytes from src to addr, already erased, then compares
 *   crc      'C' and the CRC-32 (as zlib's) of [addr, addr + len)
 *
 * then 'K', or on failure 'F' code addr expected got (4 bytes each, big
 * endian). '.' goes out every 4K programmed or checked and about once a
 * second while waiting on the chip: the host gives up after 5 s of
 * silence. The chip is left in read mode either way.
 *
 * The AMD (0x0002) and Intel (0x0001, 0x0003) command sets are done,
 * with the commands at word addresses relative to base.
 */

#include "prog.h"

#define W(a)	(*(volatile uint16_t *)(a))

#define CHUNK		4096
#define KEEPALIVE	100000		/* polls between dots, about a second */
#define ERASE_POLLS	(60 * KEEPALIVE)
#define PROGRAM_POLLS	KEEPALIVE

static uint32_t base;

static void amd_cmd(uint16_t cmd)
{
	W(base + 0x555 * 2) = 0xaa;
	W(base + 0x2aa * 2) = 0x55;
	W(base + 0x555 * 2) = cmd;
}

/* read array on either command set */
static void flash_reset(uint32_t a)
{
	W(a) = 0xf0;	/* AMD reset */
	W(a) = 0x50;	/* Intel clear status */
	W(a) = 0xff;	/* Intel read array */
}

static int fail(int code, uint32_t a, uint32_t expected, uint32_t got)
{
	flash_reset(a);
	flash_reset(base);
	putc('F');
	putc(code);
	put32(a);
	put32(expected);
	put32(got);
	return 1;
}

/* a dot about once a second while waiting; no division on the 68000 */
static void keepalive(uint32_t *k)
{
	if (!--*k) {
		putc('.');
		*k = KEEPALIVE;
	}
}

/* AMD data polling: a reads v once the operation is done */
static int amd_wait(uint32_t a, uint16_t v, uint32_t polls)
{
	uint32_t k = KEEPALIVE;

	for (uint32_t i = 0; i < polls; i++) {
		uint16_t got = W(a);

		if (got == v)
			return 0;
		if (got & 0x20) {	/* DQ5: exceeded its time limit */
			got = W(a);
			if (got == v)
				return 0;
			return fail(FLASHPROG_ERR_DEVICE, a, v, got);
		}
		keepalive(&k);
	}
	return fail(FLASHPROG_ERR_TIMEOUT, a, v, W(a));
}

/* Intel status: ready, and none of the error bits */
static int intel_wait(uint32_t a, uint32_t polls)
{
	uint32_t k = KEEPALIVE;

	for (uint32_t i = 0; i < polls; i++) {
		uint16_t sr = W(a);

		if (sr & 0x80) {
			if (sr & 0x3a)
				return fail(FLASHPROG_ERR_DEVICE, a, 0x80, sr);
			return 0;
		}
		keepalive(&k);
	}
	return fail(FLASHPROG_ERR_TIMEOUT, a, 0x80, W(a));
}

static int query(void)
{
	flash_reset(base);
	amd_cmd(0x90);	/* Intel takes 0x90 at any address too */
	putc('I');
	for (int i = 0; i < 16; i++)
		put16(W(base + 2 * i));
	flash_reset(base);

	W(base + 0x55 * 2) = 0x98;
	putc('Q');
	for (int i = 0x10; i < 0x50; i++)
		put16(W(base + 2 * i));
	flash_reset(base);
	return 0;
}

static int erase(int cmdset, uint32_t a, uint32_t len)
{
	flash_reset(a);
	if (cmdset == FLASHPROG_CMDSET_AMD) {
		amd_cmd(0x80);
		W(base + 0x555 * 2) = 0xaa;
		W(base + 0x2aa * 2) = 0x55;
		W(a) = 0x30;
		if (amd_wait(a, 0xffff, ERASE_POLLS))
			return 1;
	} else {
		/* unlock the block, then erase it */
		W(a) = 0x60;
		W(a) = 0xd0;
		if (intel_wait(a, ERASE_POLLS))
			return 1;
		W(a) = 0x50;
		W(a) = 0x20;
		W(a) = 0xd0;
		if (intel_wait(a, ERASE_POLLS))
			return 1;
	}
	flash_reset(a);

	for (uint32_t p = a; p < a + len; p += 2) {
		uint16_t got = W(p);

		if (got != 0xffff)
			return fail(FLASHPROG_ERR_VERIFY, p, 0xffff, got);
		if (!((p + 2 - a) & (CHUNK - 1)))
			putc('.');
	}
	return 0;
}

static int program(int cmdset, uint32_t a, uint32_t src, uint32_t len)
{
	uint32_t p, s;

	for (p = a, s = src; p < a + len; p += 2, s += 2) {
		uint16_t v = W(s);

		if (v != 0xffff) {
			if (cmdset == FLASHPROG_CMDSET_AMD) {
				amd_cmd(0xa0);
				W(p) = v;
				if (amd_wait(p, v, PROGRAM_POLLS))
					return 1;
			} else {
				W(p) = 0x40;
				W(p) = v;
				if (intel_wait(p, PROGRAM_POLLS))
					return 1;
			}
		}
		if (!((p + 2 - a) & (CHUNK - 1)))
			putc('.');
	}
	flash_reset(a);

	for (p = a, s = src; p < a + len; p += 2, s += 2) {
		uint16_t got = W(p);

		if (got != W(s))
			return fail(FLASHPROG_ERR_VERIFY, p, W(s), got);
		if (!((p + 2 - a) & (CHUNK - 1)))
			putc('.');
	}
	return 0;
}

static uint32_t crc_table[256];

/* a byte at a time from a table, with a dot every 4K */
static int crc(uint32_t a, uint32_t len)
{
	uint32_t c = ~0u;

	for (uint32_t i = 0; i < 256; i++) {
		uint32_t t = i;

		for (int b = 0; b < 8; b++)
			t = (t >> 1) ^ (t & 1 ? 0xedb88320 : 0);
		crc_table[i] = t;
	}
	for (uint32_t p = a; p < a + len; p++) {
		c = crc_table[(c ^ *(volatile uint8_t *)p) & 0xff] ^ (c >> 8);
		if (!((p + 1 - a) & (CHUNK - 1)))
			putc('.');
	}
	putc('C');
	put32(~c);
	return 0;
}

int main(const uint32_t *params)
{
	int cmdset = params[FLASHPROG_CMDSET], ret;
	uint32_t addr = params[FLASHPROG_ADDR], len = params[FLASHPROG_LEN];

	base = params[FLASHPROG_BASE];
	putc('S');

	switch (params[FLASHPROG_OP]) {
	case FLASHPROG_OP_QUERY:
		ret = query();
		break;
	case FLASHPROG_OP_ERASE:
		ret = erase(cmdset, addr, len);
		break;
	case FLASHPROG_OP_PROGRAM:
		ret = program(cmdset, addr, params[FLASHPROG_SRC], len);
		break;
	case FLASHPROG_OP_CRC:
		ret = crc(addr, len);
		break;
	default:
		ret = fail(0, 0, 0, params[FLASHPROG_OP]);
		break;
	}
	if (!ret)
		putc('K');
	return ret;
}
