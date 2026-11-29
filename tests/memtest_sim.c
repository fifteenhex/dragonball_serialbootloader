/*
 * Runs memtest.S on Musashi's 68000 against a pretend SDRAM and UART1, once
 * with good memory and once per kind of fault, and checks what it reports.
 *
 * The 68000 core puts out 24 address bits, so the registers are at 0xfffxxx
 * here; the VZ decodes 32 and they are at 0xfffffxxx there. Nothing else in
 * the program depends on that.
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "m68k.h"
#include "boardprog.h"

#define UTX1		0xfff906
#define STAGE		0x1000	/* where the program runs from, as the host does it */

/*
 * The bootloader's loop at 0xffffff5a is a bra.s to itself here: getting
 * there with every register as it was is what counts. The stack pointer
 * is inside the range the first run tests, and the stack is spared the
 * faults; nothing should touch it.
 */
#define BOOTLOADER	0xffff5a
#define STACK		0x80000
#define IBUFF		0xffffc0	/* started from there, as the host does */

enum fault {
	GOOD,
	/*
	 * Faults are only in the memory under test: a data or address line
	 * that also broke the program would crash it, on the board too. The
	 * host checks the memory it loads the program into before running it.
	 */
	STUCK_DATA,	/* a data line stuck high */
	ADDRESS,	/* an address line stuck low */
	BYTE_LANE,	/* byte writes to one half of the bus are lost */
	BAD_CELL,	/* one long reads with a bit flipped */
	STUCK_CELL,	/* one bit of one long stuck high */
};

static uint8_t *ram;
static uint32_t ramsize, testend;
static enum fault fault;
static uint32_t faultarg, faultcell;
static uint8_t ibuff[32];
static uint8_t out[1 << 16];
static size_t outlen;
static int stray;

static uint32_t mapaddress(uint32_t a)
{
	if (fault == ADDRESS && a < testend)
		a &= ~(1u << faultarg);
	return a;
}

static unsigned int read8(uint32_t a)
{
	a &= 0xffffff;
	if (a < ramsize) {
		unsigned int v = ram[mapaddress(a)];
		/* a 16-bit bus: data line n is in the odd byte below 8 */
		bool stack = a >= STACK - 64 && a < STACK + 128;

		if (fault == STUCK_DATA && a < testend && !stack &&
		    (a & 1) == (faultarg < 8))
			v |= 1 << (faultarg % 8);
		if (fault == BAD_CELL && a == faultcell + 3)
			v ^= 0x01;
		if (fault == STUCK_CELL && (a & ~3u) == faultcell &&
		    3 - (a & 3) == faultarg / 8)
			v |= 1 << (faultarg % 8);
		return v;
	}
	if (a >= IBUFF && a < IBUFF + sizeof(ibuff))
		return ibuff[a - IBUFF];
	if (a == UTX1)
		return 0xa0; /* FIFO empty, room to send */
	if (a == UTX1 + 1)
		return 0;
	if (a == BOOTLOADER)
		return 0x60; /* bra.s to itself */
	if (a == BOOTLOADER + 1)
		return 0xfe;
	stray++;
	return 0;
}

static void write8(uint32_t a, unsigned int v, int size)
{
	a &= 0xffffff;
	if (a < ramsize) {
		if (fault == BYTE_LANE && size == 1 && (a & 1) == faultarg)
			return;
		ram[mapaddress(a)] = v;
		return;
	}
	if (a == UTX1 + 1 && outlen < sizeof(out)) {
		out[outlen++] = v;
		return;
	}
	stray++;
}

unsigned int m68k_read_memory_8(unsigned int a)
{
	return read8(a);
}

unsigned int m68k_read_memory_16(unsigned int a)
{
	return read8(a) << 8 | read8(a + 1);
}

unsigned int m68k_read_memory_32(unsigned int a)
{
	return m68k_read_memory_16(a) << 16 | m68k_read_memory_16(a + 2);
}

void m68k_write_memory_8(unsigned int a, unsigned int v)
{
	write8(a, v, 1);
}

void m68k_write_memory_16(unsigned int a, unsigned int v)
{
	write8(a, v >> 8, 2);
	write8(a + 1, v, 2);
}

void m68k_write_memory_32(unsigned int a, unsigned int v)
{
	m68k_write_memory_16(a, v >> 16);
	m68k_write_memory_16(a + 2, v);
}

static uint32_t get32(const uint8_t *p)
{
	return (uint32_t) p[0] << 24 | p[1] << 16 | p[2] << 8 | p[3];
}

struct result {
	bool returned, registers, intact, passed, sp;
	int failedtest, dots, tests;
	uint32_t addr, expected, got;
	uint64_t cycles;
};

/* Load the program at load and test [start, end) */
static struct result run(uint32_t load, uint32_t start, uint32_t end)
{
	/* all of them, not only the ones the manual says the bootloader uses */
	static const int regs[] = { M68K_REG_D0, M68K_REG_D1, M68K_REG_D2,
		M68K_REG_D3, M68K_REG_D4, M68K_REG_D5, M68K_REG_D6, M68K_REG_D7,
		M68K_REG_A0, M68K_REG_A1, M68K_REG_A2, M68K_REG_A3, M68K_REG_A4,
		M68K_REG_A5, M68K_REG_A6, M68K_REG_SP };
	struct result r = { 0 };
	size_t i;

	memset(ram, 0, ramsize);
	memcpy(ram + load, _binary_memtest_start, _binary_memtest_size);
	prog_patch(ram + load, load);
	prog_param(ram + load, MEMTEST_START, start);
	prog_param(ram + load, MEMTEST_END, end);
	testend = end;
	outlen = 0;
	stray = 0;

	m68k_pulse_reset();
	m68k_set_reg(M68K_REG_SR, 0x2700);
	/* the bootloader's state, which has to survive */
	for (i = 0; i < sizeof(regs) / sizeof(regs[0]); i++)
		m68k_set_reg(regs[i], regs[i] == M68K_REG_SP ? STACK : 0x5ee00000 + i);
	/* the trampoline, then nops, as loadinstructionbuffer() leaves it */
	for (i = 0; i < sizeof(ibuff); i += 2) {
		ibuff[i] = 0x4e;
		ibuff[i + 1] = 0x71;
	}
	memtest_trampoline(ibuff, load);
	m68k_set_reg(M68K_REG_PC, IBUFF);

	while (r.cycles < 4000000000ull) {
		r.cycles += m68k_execute(100000);
		if ((m68k_get_reg(NULL, M68K_REG_PC) & 0xffffff) == BOOTLOADER) {
			r.returned = true;
			break;
		}
	}

	r.registers = true;
	for (i = 0; i < sizeof(regs) / sizeof(regs[0]); i++) {
		uint32_t want = regs[i] == M68K_REG_SP ? STACK : 0x5ee00000 + i;
		if (m68k_get_reg(NULL, regs[i]) != want) {
			printf("  register %zu is 0x%08x, was 0x%08x\n", i,
			       m68k_get_reg(NULL, regs[i]), want);
			r.registers = false;
		}
	}
	/* everything after the header and save area, as patched */
	{
		static uint8_t ref[4096];

		memcpy(ref, _binary_memtest_start, _binary_memtest_size);
		prog_patch(ref, load);
		r.intact = !memcmp(ram + load + PROG_HEADER,
				   ref + PROG_HEADER,
				   _binary_memtest_size - PROG_HEADER);
	}

	for (i = 0; i < outlen; i++) {
		switch (out[i]) {
		case 'S':
			r.sp = i + 4 < outlen && get32(out + i + 1) == STACK;
			i += 4;
			break;
		case 'T':
			r.tests++;
			i++;
			break;
		case '.':
			r.dots++;
			break;
		case 'P':
			r.passed = true;
			break;
		case 'F':
			if (i + 13 < outlen) {
				r.failedtest = out[i + 1];
				r.addr = get32(out + i + 2);
				r.expected = get32(out + i + 6);
				r.got = get32(out + i + 10);
			}
			i += 13;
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

/* The things every run must do, whatever the memory */
static void common(const struct result *r)
{
	check(r->returned, "returns to the bootloader");
	check(r->registers, "puts every register back");
	check(r->sp, "reports the bootloader's stack pointer");
	check(r->intact, "leaves its own code alone");
	check(stray == 0, "touches nothing but the memory and UART1");
	check(outlen > 0 && out[0] == 'S' && out[outlen - 1] == 'E',
	      "starts with S, ends with E");
}

static void expectpass(const char *name, uint32_t load, uint32_t start,
		       uint32_t end)
{
	struct result r = run(load, start, end);
	int dots = 4 * ((end - start + 0x3ffff) / 0x40000);

	printf("%s: %s, %d tests, %d dots, %llu cycles\n", name,
	       r.passed ? "passed" : "FAILED", r.tests, r.dots,
	       (unsigned long long) r.cycles);
	common(&r);
	check(r.passed && !r.failedtest, "passes");
	check(r.tests == 5, "runs all five tests");
	check(r.dots == dots, "one dot per 256K per pass");
}

static void expectfail(const char *name, enum fault f, uint32_t arg,
		       uint32_t cell, int test, uint32_t addr)
{
	struct result r;

	fault = f;
	faultarg = arg;
	faultcell = cell;
	r = run(ramsize - STAGE, 0, ramsize - STAGE);
	fault = GOOD;

	printf("%s: test %d at 0x%08x, wrote 0x%08x read 0x%08x\n", name,
	       r.failedtest, r.addr, r.expected, r.got);
	common(&r);
	check(!r.passed, "does not pass");
	check(r.failedtest == test, "fails the right test");
	check(r.addr == addr, "names the right address");
	check(r.expected != r.got, "reports what differs");
}

int main(void)
{
	ramsize = 1024 * 1024;
	ram = malloc(16 * 1024 * 1024);
	if (!ram)
		return 1;

	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);

	/* the two runs the host makes */
	expectpass("below the program", ramsize - STAGE, 0, ramsize - STAGE);
	expectpass("above the program", 0, ramsize - STAGE, ramsize);

	expectfail("data line 13 stuck high", STUCK_DATA, 13, 0, 1, 0);
	expectfail("data line 2 stuck high", STUCK_DATA, 2, 0, 1, 0);
	expectfail("lower byte lane lost on byte writes", BYTE_LANE, 1, 0, 2, 0);
	expectfail("upper byte lane lost on byte writes", BYTE_LANE, 0, 0, 2, 0);
	/* offset 0x1000 is offset 0, so 0 reads the value written at 0x1000 */
	expectfail("address line 12 stuck low", ADDRESS, 12, 0, 3, 0);
	/* the long at 4 is the one at 0: the data bus test writes both */
	expectfail("address line 2 stuck low", ADDRESS, 2, 0, 1, 0);
	expectfail("one bad long", BAD_CELL, 0, 0x87654, 4, 0x87654);
	/*
	 * Bit 18 of the address is set here, so only the inverted pass sees
	 * it; not a power of two, which the address bus test would catch
	 */
	expectfail("one bit stuck high", STUCK_CELL, 18, 0x45000, 5, 0x45000);

	/* rt's program, through the instruction buffer: spins, says D, goes back */
	{
		uint32_t load = 0x10000;
		bool back = false;
		size_t i;

		memset(ram, 0, ramsize);
		memcpy(ram + load, returntest_prog, sizeof(returntest_prog));
		prog_put32(ram + load + RETURNTEST_COUNT, 1000);
		outlen = 0;
		stray = 0;
		for (i = 0; i < sizeof(ibuff); i += 2) {
			ibuff[i] = 0x4e;
			ibuff[i + 1] = 0x71;
		}
		memtest_trampoline(ibuff, load);
		m68k_pulse_reset();
		m68k_set_reg(M68K_REG_SR, 0x2700);
		m68k_set_reg(M68K_REG_SP, STACK);
		m68k_set_reg(M68K_REG_PC, IBUFF);
		for (i = 0; i < 100 && !back; i++) {
			m68k_execute(1000);
			back = (m68k_get_reg(NULL, M68K_REG_PC) & 0xffffff) == BOOTLOADER;
		}
		printf("rt's program: %s, said %.*s\n", back ? "came back" : "DID NOT come back",
		       (int) outlen, out);
		check(back, "rt's program goes back to the bootloader");
		check(outlen == 1 && out[0] == 'D', "rt's program says D");
		check(stray == 0, "rt's program touches nothing but UART1");
	}

	/* what the board's 32M costs, from a 4M run */
	ramsize = 4 * 1024 * 1024;
	{
		struct result r = run(ramsize - STAGE, 0, ramsize - STAGE);
		double cycles32 = r.cycles * 8.0;

		printf("4M: %llu cycles; 32M would take about %.0f s at 16.58 MHz, "
		       "%.0f s at 33.16 MHz, without wait states\n",
		       (unsigned long long) r.cycles, cycles32 / 16.58e6,
		       cycles32 / 33.16e6);
		check(r.passed, "4M passes");
	}

	free(ram);
	printf("%s\n", failures ? "FAILED" : "all good");
	return failures != 0;
}
