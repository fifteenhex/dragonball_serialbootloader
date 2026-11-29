/*
 * Runs progs/flashprog.c on Musashi's 68000 against a pretend 16-bit CFI
 * flash, AMD and Intel command sets, with and without faults, and checks
 * what it reports and what it leaves in the flash.
 *
 * The 68000 core puts out 24 address bits, so UART1 is at 0xfff906 here
 * and the flash at FLASH; the program depends on neither.
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "m68k.h"
#include "boardprog.h"

#define UTX1		0xfff906
#define BOOTLOADER	0xffff5a	/* bra.s to itself */
#define IBUFF		0xffffc0
#define STACK		0x80000
#define RAMSIZE		0x100000
#define LOAD		0x10000
#define SRC		0x20000
#define FLASH		0x400000
#define FLASHSIZE	0x200000

/* how many reads an operation stays busy for */
#define PROGRAM_BUSY	3
#define ERASE_BUSY	50

enum fault {
	GOOD,
	PROGRAM_FAILS,	/* the chip reports a failed program */
	STUCK_BIT,	/* one bit of one word will not program to 0 */
	NEVER_DONE,	/* a program never finishes */
	STAYS_LOCKED,	/* Intel: a block will not unlock */
};

enum mode { READ, UNLOCK1, UNLOCK2, AUTOSELECT, CFI, PROGRAM, PROGRAM_BUSY_,
	    ERASE_SETUP, ERASE_UNLOCK1, ERASE_UNLOCK2, ERASE_BUSY_,
	    STATUS, INTEL_ERASE, INTEL_LOCK, ID };

static uint8_t *ram;
static uint16_t flash[FLASHSIZE / 2];
static bool locked[FLASHSIZE / 0x20000];
static bool intel;
static enum fault fault;
static uint32_t faultaddr;
static enum mode mode;
static uint32_t busyword;
static int busy;
static uint16_t status;
static uint8_t out[1 << 16];
static size_t outlen;
static int stray;
/* cycles: run so far, at the last byte out, the longest gap between bytes */
static uint64_t cycles, lastout, maxgap;
#define HZ	16580000	/* the board's clock out of reset */

/* AMD: 8 blocks of 8K then 31 of 64K; Intel: 16 of 128K */
static const uint16_t amd_cfi[0x50] = {
	[0x10] = 'Q', 'R', 'Y', 0x02, 0x00, 0x40, 0x00, 0x00, 0x00, 0x00, 0x00,
	[0x1b] = 0x27, 0x36, 0x00, 0x00, 0x04, 0x00, 0x0a, 0x00, 0x05, 0x00, 0x04, 0x00,
	[0x27] = 0x15, 0x01, 0x00, 0x05, 0x00, 0x02,
	[0x2d] = 0x07, 0x00, 0x20, 0x00, 0x1e, 0x00, 0x00, 0x01,
	[0x40] = 'P', 'R', 'I', '1', '3', 0x0c, 0x02, 0x01, 0x01, 0x04, 0x00, 0x00, 0x00,
	[0x4d] = 0xb5, 0xc5, 0x02,
};
static const uint16_t intel_cfi[0x50] = {
	[0x10] = 'Q', 'R', 'Y', 0x01, 0x00, 0x31, 0x00, 0x00, 0x00, 0x00, 0x00,
	[0x27] = 0x15, 0x02, 0x00, 0x05, 0x00, 0x01,
	[0x2d] = 0x0f, 0x00, 0x00, 0x02,
	[0x31] = 'P', 'R', 'I', '1', '1',
};

static uint32_t blocksize(uint32_t off)
{
	if (intel)
		return 0x20000;
	return off < 0x10000 ? 0x2000 : 0x10000;
}

static uint16_t flash_read(uint32_t off)
{
	uint32_t w = off / 2;

	switch (mode) {
	case AUTOSELECT:
	case ID:
		if (w == 0)
			return intel ? 0x89 : 0x01;
		if (w == 1)
			return intel ? 0x0017 : 0x2249;
		return 0;
	case CFI:
		return w < 0x50 ? (intel ? intel_cfi : amd_cfi)[w] : 0;
	case PROGRAM_BUSY_:
	case ERASE_BUSY_:
		if (intel) {
			if (busy > 0 && --busy == 0) {
				mode = STATUS;
				return status;
			}
			return status & ~0x80;
		}
		if (busy > 0 && --busy == 0) {
			mode = READ;
			return flash[w];
		}
		if (fault == PROGRAM_FAILS && mode == PROGRAM_BUSY_)
			return (~busyword & 0x80) | 0x20;
		/* DQ7 is the complement of the bit being written, DQ6 toggles */
		return (~busyword & 0x80) | (busy & 1 ? 0x40 : 0);
	case STATUS:
	case INTEL_ERASE:
	case INTEL_LOCK:
		return status;
	default:
		return flash[w];
	}
}

static void program_word(uint32_t off, uint16_t v)
{
	uint16_t old = flash[off / 2];

	flash[off / 2] &= v;	/* flash only clears bits */
	if (fault == STUCK_BIT && FLASH + off == faultaddr)
		flash[off / 2] |= 0x0100 & old;
	busyword = v;
	busy = fault == NEVER_DONE ? -1 : PROGRAM_BUSY;
	mode = PROGRAM_BUSY_;
	status = 0x80;
	if (fault == PROGRAM_FAILS && intel)
		status = 0x90;
}

static void erase_block(uint32_t off)
{
	uint32_t size = blocksize(off), b = off & ~(size - 1);

	busyword = 0xffff;
	busy = ERASE_BUSY;
	mode = ERASE_BUSY_;
	status = 0x80;
	if (intel && locked[b / 0x20000]) {
		status = 0xa2;	/* erase error, block locked */
		return;
	}
	for (uint32_t i = b; i < b + size; i += 2)
		flash[i / 2] = 0xffff;
}

static void flash_write(uint32_t off, uint16_t v)
{
	uint32_t w = off / 2;

	if (intel) {
		switch (mode) {
		case PROGRAM:
			program_word(off, v);
			return;
		case INTEL_ERASE:
			if (v == 0xd0)
				erase_block(off);
			else
				mode = STATUS;
			return;
		case INTEL_LOCK:
			if (v == 0xd0) {
				if (fault != STAYS_LOCKED)
					locked[off / 0x20000] = false;
				busy = PROGRAM_BUSY;
				mode = PROGRAM_BUSY_;
				status = 0x80;
			} else
				mode = STATUS;
			return;
		default:
			break;
		}
		switch (v & 0xff) {
		case 0xff: mode = READ; break;
		case 0x90: mode = ID; break;
		case 0x98: mode = CFI; break;
		case 0x70: mode = STATUS; break;
		case 0x50: status = 0x80; break;
		case 0x40: case 0x10: mode = PROGRAM; break;
		case 0x20: mode = INTEL_ERASE; break;
		case 0x60: mode = INTEL_LOCK; break;
		default:
			/* a command it does not know: a sequence error */
			status |= 0x30;
			mode = STATUS;
			break;
		}
		return;
	}

	/* AMD */
	if (mode == PROGRAM) {
		program_word(off, v);
		return;
	}
	if ((v & 0xff) == 0xf0) {
		mode = READ;
		return;
	}
	switch (mode) {
	case READ:
	case AUTOSELECT:
	case CFI:
		if (w == 0x555 && (v & 0xff) == 0xaa)
			mode = UNLOCK1;
		else if (w == 0x55 && (v & 0xff) == 0x98)
			mode = CFI;
		else
			mode = READ;
		break;
	case UNLOCK1:
		mode = w == 0x2aa && (v & 0xff) == 0x55 ? UNLOCK2 : READ;
		break;
	case UNLOCK2:
		if (w == 0x555 && (v & 0xff) == 0x90)
			mode = AUTOSELECT;
		else if (w == 0x555 && (v & 0xff) == 0xa0)
			mode = PROGRAM;
		else if (w == 0x555 && (v & 0xff) == 0x80)
			mode = ERASE_SETUP;
		else
			mode = READ;
		break;
	case ERASE_SETUP:
		mode = w == 0x555 && (v & 0xff) == 0xaa ? ERASE_UNLOCK1 : READ;
		break;
	case ERASE_UNLOCK1:
		mode = w == 0x2aa && (v & 0xff) == 0x55 ? ERASE_UNLOCK2 : READ;
		break;
	case ERASE_UNLOCK2:
		if ((v & 0xff) == 0x30)
			erase_block(off);
		else
			mode = READ;
		break;
	default:
		break;	/* busy: ignored */
	}
}

/* the 68000 does no byte accesses to the flash here, only words */
static unsigned int read16(uint32_t a)
{
	a &= 0xffffff;
	if (a >= FLASH && a < FLASH + FLASHSIZE)
		return flash_read(a - FLASH);
	if (a < RAMSIZE)
		return ram[a] << 8 | ram[a + 1];
	if (a == UTX1)
		return 0xa000;
	if (a == BOOTLOADER)
		return 0x60fe;
	stray++;
	return 0;
}

unsigned int m68k_read_memory_8(unsigned int a)
{
	a &= 0xffffff;
	if (a >= IBUFF && a < IBUFF + 32)
		return ram[RAMSIZE - 64 + (a - IBUFF)];
	if (a >= FLASH && a < FLASH + FLASHSIZE)
		return (a & 1) ? flash_read(a - FLASH - 1) & 0xff : flash_read(a - FLASH) >> 8;
	if (a < RAMSIZE)
		return ram[a];
	if (a == UTX1)
		return 0xa0;
	if (a == UTX1 + 1)
		return 0;
	stray++;
	return 0;
}

unsigned int m68k_read_memory_16(unsigned int a)
{
	if ((a & 0xffffff) >= IBUFF)
		return m68k_read_memory_8(a) << 8 | m68k_read_memory_8(a + 1);
	return read16(a);
}

unsigned int m68k_read_memory_32(unsigned int a)
{
	return m68k_read_memory_16(a) << 16 | m68k_read_memory_16(a + 2);
}

void m68k_write_memory_8(unsigned int a, unsigned int v)
{
	a &= 0xffffff;
	if (a < RAMSIZE) {
		ram[a] = v;
		return;
	}
	if (a == UTX1 + 1 && outlen < sizeof(out)) {
		uint64_t now = cycles + m68k_cycles_run();

		if (now - lastout > maxgap)
			maxgap = now - lastout;
		lastout = now;
		out[outlen++] = v;
		return;
	}
	stray++;
}

void m68k_write_memory_16(unsigned int a, unsigned int v)
{
	a &= 0xffffff;
	if (a >= FLASH && a < FLASH + FLASHSIZE) {
		flash_write(a - FLASH, v);
		return;
	}
	m68k_write_memory_8(a, v >> 8);
	m68k_write_memory_8(a + 1, v);
}

void m68k_write_memory_32(unsigned int a, unsigned int v)
{
	m68k_write_memory_16(a, v >> 16);
	m68k_write_memory_16(a + 2, v);
}

struct result {
	bool returned, registers, ended;
	int code;	/* 0 for 'K', else the 'F' code; -1 for neither */
	uint32_t faddr, fwant, fgot, crc;
	uint16_t id[16], cfi[0x40];
	int dots;
	uint64_t maxgap;	/* cycles */
};

static struct result run(uint32_t op, uint32_t addr, uint32_t len, uint32_t src)
{
	static const int regs[] = { M68K_REG_D0, M68K_REG_D1, M68K_REG_D2,
		M68K_REG_D3, M68K_REG_D4, M68K_REG_D5, M68K_REG_D6, M68K_REG_D7,
		M68K_REG_A0, M68K_REG_A1, M68K_REG_A2, M68K_REG_A3, M68K_REG_A4,
		M68K_REG_A5, M68K_REG_A6, M68K_REG_SP };
	struct result r = { .code = -1 };
	uint8_t *ib = ram + RAMSIZE - 64;
	size_t i;

	memcpy(ram + LOAD, _binary_flashprog_start, _binary_flashprog_size);
	prog_patch(ram + LOAD, LOAD);
	prog_param(ram + LOAD, FLASHPROG_OP, op);
	prog_param(ram + LOAD, FLASHPROG_CMDSET,
		   intel ? FLASHPROG_CMDSET_INTEL : FLASHPROG_CMDSET_AMD);
	prog_param(ram + LOAD, FLASHPROG_BASE, FLASH);
	prog_param(ram + LOAD, FLASHPROG_ADDR, addr);
	prog_param(ram + LOAD, FLASHPROG_LEN, len);
	prog_param(ram + LOAD, FLASHPROG_SRC, src);
	for (i = 0; i < 32; i += 2) {
		ib[i] = 0x4e;
		ib[i + 1] = 0x71;
	}
	memtest_trampoline(ib, LOAD);
	outlen = 0;
	stray = 0;
	cycles = lastout = maxgap = 0;

	m68k_pulse_reset();
	m68k_set_reg(M68K_REG_SR, 0x2700);
	for (i = 0; i < sizeof(regs) / sizeof(regs[0]); i++)
		m68k_set_reg(regs[i], regs[i] == M68K_REG_SP ? STACK : 0x5ee00000 + i);
	m68k_set_reg(M68K_REG_PC, IBUFF);
	while (cycles < 2000000000ull) {
		cycles += m68k_execute(100000);
		if ((m68k_get_reg(NULL, M68K_REG_PC) & 0xffffff) == BOOTLOADER) {
			r.returned = true;
			break;
		}
	}
	r.maxgap = maxgap;
	r.registers = true;
	for (i = 0; i < sizeof(regs) / sizeof(regs[0]); i++) {
		uint32_t want = regs[i] == M68K_REG_SP ? STACK : 0x5ee00000 + i;
		if (m68k_get_reg(NULL, regs[i]) != want)
			r.registers = false;
	}

	for (i = 0; i < outlen; i++) {
		switch (out[i]) {
		case 'I':
			for (int j = 0; j < 16; j++)
				r.id[j] = out[i + 1 + 2 * j] << 8 | out[i + 2 + 2 * j];
			i += 32;
			break;
		case 'Q':
			for (int j = 0; j < 0x40; j++)
				r.cfi[j] = out[i + 1 + 2 * j] << 8 | out[i + 2 + 2 * j];
			i += 128;
			break;
		case 'C':
			r.crc = prog_get32(out + i + 1);
			i += 4;
			break;
		case '.':
			r.dots++;
			break;
		case 'K':
			r.code = 0;
			break;
		case 'F':
			r.code = out[i + 1];
			r.faddr = prog_get32(out + i + 2);
			r.fwant = prog_get32(out + i + 6);
			r.fgot = prog_get32(out + i + 10);
			i += 13;
			break;
		case 'E':
			r.ended = i == outlen - 1;
			break;
		}
	}
	return r;
}

static int failures;

static void check(bool ok, const char *what)
{
	if (!ok) {
		printf("  FAIL: %s\n", what);
		failures++;
	}
}

static void common(const struct result *r)
{
	check(r->returned, "returns to the bootloader");
	check(r->registers, "puts every register back");
	check(r->ended, "ends with E");
	check(stray == 0, "touches nothing but RAM, the flash and UART1");
	check(mode == READ, "leaves the flash in read mode");
	/* the host gives up after 5 s without a byte; leave room for wait states */
	check(r->maxgap < HZ, "never a second without sending something");
}

static uint32_t crc32_buf(const uint8_t *p, size_t len)
{
	uint32_t c = ~0u;

	while (len--) {
		c ^= *p++;
		for (int i = 0; i < 8; i++)
			c = (c >> 1) ^ (c & 1 ? 0xedb88320 : 0);
	}
	return ~c;
}

static void chip(bool is_intel)
{
	const char *name = is_intel ? "Intel" : "AMD";
	const uint16_t *cfi = is_intel ? intel_cfi : amd_cfi;
	uint32_t blk = is_intel ? 0x20000 : 0x10000;	/* the second block's offset */
	uint32_t blklen = is_intel ? 0x20000 : 0x2000;
	struct result r;
	bool same;

	intel = is_intel;
	mode = READ;
	memset(flash, 0x5a, sizeof(flash));
	for (size_t i = 0; i < sizeof(locked) / sizeof(locked[0]); i++)
		locked[i] = true;

	r = run(FLASHPROG_OP_QUERY, 0, 0, 0);
	printf("%s query: K %d, IDs 0x%04x 0x%04x, %c%c%c cmdset 0x%04x size 2^%u\n", name,
	       r.code == 0, r.id[0], r.id[1], r.cfi[0], r.cfi[1], r.cfi[2],
	       r.cfi[3] | r.cfi[4] << 8, r.cfi[0x17]);
	common(&r);
	check(r.code == 0, "query: K");
	check(r.id[0] == (intel ? 0x89 : 0x01), "query: the manufacturer");
	check(!memcmp(r.cfi, cfi + 0x10, sizeof(r.cfi)), "query: the whole CFI table");

	/* erase the second block (8K on AMD, 128K on Intel, locked) */
	r = run(FLASHPROG_OP_ERASE, FLASH + blklen, blklen, 0);
	same = true;
	for (uint32_t i = blklen; i < 2 * blklen; i += 2)
		same &= flash[i / 2] == 0xffff;
	printf("%s erase 0x%x: K %d, erased %d, neighbours %04x %04x\n", name, FLASH + blklen,
	       r.code == 0, same, flash[blklen / 2 - 1], flash[blklen]);
	common(&r);
	check(r.code == 0 && same, "erase: the block reads 0xffff");
	check(flash[blklen / 2 - 1] == 0x5a5a && flash[blklen] == 0x5a5a,
	      "erase: the blocks either side are untouched");

	/* program 8K of a pattern into it, with some erased words skipped */
	for (int i = 0; i < 0x2000; i++)
		ram[SRC + i] = (i * 7 + 3) & 0xff;
	ram[SRC + 0x100] = ram[SRC + 0x101] = 0xff;
	r = run(FLASHPROG_OP_PROGRAM, FLASH + blklen, 0x2000, SRC);
	same = true;
	for (int i = 0; i < 0x2000; i += 2)
		same &= flash[(blklen + i) / 2] == (ram[SRC + i] << 8 | ram[SRC + i + 1]);
	printf("%s program 8K: K %d, matches %d, dots %d\n", name, r.code == 0, same, r.dots);
	common(&r);
	check(r.code == 0 && same, "program: the flash holds the data");
	check(r.dots == 4, "program: a dot per 4K programmed and per 4K checked");

	r = run(FLASHPROG_OP_CRC, FLASH + blklen, 0x2000, 0);
	printf("%s crc: 0x%08x, want 0x%08x\n", name, r.crc, crc32_buf(ram + SRC, 0x2000));
	common(&r);
	check(r.code == 0 && r.crc == crc32_buf(ram + SRC, 0x2000), "crc: as zlib's");
	(void)blk;
}

static void faulty(bool is_intel, enum fault f, uint32_t at, int code, const char *what)
{
	struct result r;
	uint32_t base = is_intel ? 0x20000 : 0x2000;

	intel = is_intel;
	mode = READ;
	memset(flash, 0xff, sizeof(flash));
	for (size_t i = 0; i < sizeof(locked) / sizeof(locked[0]); i++)
		locked[i] = true;
	for (int i = 0; i < 0x100; i++)
		ram[SRC + i] = i;
	fault = f;
	faultaddr = FLASH + base + at;
	if (f == STAYS_LOCKED)
		r = run(FLASHPROG_OP_ERASE, FLASH + base, base, 0);
	else
		r = run(FLASHPROG_OP_PROGRAM, FLASH + base, 0x100, SRC);
	fault = GOOD;
	printf("%s %s: F %d at 0x%x, wanted 0x%x read 0x%x\n", is_intel ? "Intel" : "AMD",
	       what, r.code, r.faddr, r.fwant, r.fgot);
	common(&r);
	check(r.code == code, "the right failure");
	if (f == STUCK_BIT)
		check(r.faddr == faultaddr, "the word that is wrong");
}

int main(void)
{
	ram = calloc(1, RAMSIZE);
	if (!ram)
		return 1;
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);

	chip(false);
	chip(true);

	/* a U-Boot sized CRC of RAM, as fu does before writing */
	{
		struct result r;

		for (int i = 0; i < 0x40000; i++)
			ram[SRC + i] = i * 13 + (i >> 8);
		r = run(FLASHPROG_OP_CRC, SRC, 0x40000, 0);
		printf("CRC of 256K of RAM: 0x%08x, want 0x%08x, %d dots, longest silence %.2f s\n",
		       r.crc, crc32_buf(ram + SRC, 0x40000), r.dots, (double)r.maxgap / HZ);
		common(&r);
		check(r.code == 0 && r.crc == crc32_buf(ram + SRC, 0x40000), "256K crc: as zlib's");
		check(r.dots == 64, "256K crc: a dot per 4K");
	}

	faulty(false, PROGRAM_FAILS, 0, FLASHPROG_ERR_DEVICE, "program fails (DQ5)");
	faulty(true, PROGRAM_FAILS, 0, FLASHPROG_ERR_DEVICE, "program fails (status)");
	/* AMD data polling never sees the word, so it times out */
	faulty(false, STUCK_BIT, 0x42, FLASHPROG_ERR_TIMEOUT, "a bit will not program");
	faulty(true, STUCK_BIT, 0x42, FLASHPROG_ERR_VERIFY, "a bit will not program");
	faulty(false, NEVER_DONE, 0, FLASHPROG_ERR_TIMEOUT, "program never finishes");
	faulty(true, STAYS_LOCKED, 0, FLASHPROG_ERR_DEVICE, "block stays locked");

	free(ram);
	printf("%s\n", failures ? "FAILED" : "all good");
	return failures != 0;
}
