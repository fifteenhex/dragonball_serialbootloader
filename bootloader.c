/*
 * bootloader.c
 *
 *  Created on: 26 Feb 2014
 *      Author: daniel
 */

#include <fcntl.h>
#include <termios.h>
#include <string.h>
#include <unistd.h>
#include <math.h>
#include <stdio.h>
#include <inttypes.h>
#include <stdbool.h>
#include <stdlib.h>
#include <poll.h>
#include <assert.h>
#include <getopt.h>
#include <time.h>

#include "readbytes.h"
#include "boardprog.h"
#include "bootloader.h"
#include "systemcontrol.h"
#include "gpio.h"
#include "dramcontroller.h"
#include "pll.h"
#include "chipselect.h"
#include "ice.h"
#include "rtc.h"
#include "interruptcontroller.h"

#include "m68k.h"

#ifdef HAVE_LIBCRUMPET
#include "target_crumpet.h"
#endif

static int uartfd;
static bool usecrumpet;

/* Give the serial port (or the crumpet) back and stop */
static void bail(void) {
#ifdef HAVE_LIBCRUMPET
	if (usecrumpet)
		crumpet_target_close();
	else
#endif
		close(uartfd);
	exit(1);
}

#define DATABRECORDLEN(payloadlen) (8 + 2 + (payloadlen * 2) + 1 +1)
#define BRECORDMAXPAYLOAD 0xff
#define BIGGESTBRECORD (DATABRECORDLEN(BRECORDMAXPAYLOAD))

#define FILTERPRINTABLE(c) ((c >= 0x20 && c <= 0x7F) ? c : ' ')

static void printblock(uint32_t offset, uint8_t* buffer, int len,
bool printheaders) {
	int width = 8;

	if (printheaders) {
		printf("        \t");
		for (int i = 0; i < width; i++) {
			printf("0x%02x\t", i);
		}
		printf("\n\n");
	}

	int prepad = offset % width;
	int padleft = prepad;

	for (int r = 0; r < len; r += width) {
		printf("0x%08"PRIx32"\t", offset + r);
		for (int i = 0; i < width; i++) {
			if (padleft > 0) {
				printf("     ");
				padleft--;
			} else {
				int b = (r + i) - prepad;
				if (b == len)
					break;
				printf("0x%02x[%c]\t", buffer[b], FILTERPRINTABLE(buffer[b]));
			}
		}
		printf("\n");
	}
}

/*
 * ********************************************************
 * VZ-ADS Init B-Record
 *
 ********************************************************
 FFFFF0000118  SCR init Disable Double Map
 FFFFFB0B0100  Disable WD
 FFFFF42B0103  enable clko
 FFFFF40B0100  enable chip select
 FFFFFD0D0108  disable hardmap
 FFFFFD0E0107  clear level 7 interrupt
 FFFFF4230100  set PE3 as *DWE

 FFFFF3000140        IVR
 FFFFF30404007FFFFF  IMR

 ***
 CSA
 ***
 FFFFF100020800 Group Base Add 16M
 FFFFF110020199 Chip Sel

 ************
 SDRAM Config
 ************
 FFFFF44301F1 PKSEL
 FFFFF44B0100 PMSEL

 CSD
 FFFFF106020000 Group Base Add
 FFFFF116020281 Chip Sel
 FFFFF10A020040 Chip Sel Control

 DRAM Contorller
 FFFFFC02020000 DRAMC
 FFFFFC0402C03F SDRAM Control
 FFFFFC00024020 DRAMMC
 FFFFFC02028000 DRAMC

 SDRAM Control
 FFFFFC0402C83F issue precharge command
 FFFFFC0402D03F enable refresh
 FFFFFC0402D43F issue mode command

 *********
 Init LCDC
 *********
 FFFFF4130100        Disable Port C
 FFFFFA00040000403E  LSSA=0x403E
 FFFFFA05010A        LVPW
 FFFFFA080200A0      LXMAX
 FFFFFA0A0200EF      LYMAX
 FFFFFA200108        LPICF
 FFFFFA210101        LPOLCF
 FFFFFA230100        LACD
 FFFFFA250102        LPXCD
 FFFFFA290114        LRRA
 FFFFFA2B0118        LOTCR
 FFFFFA2D0100        LPOSR
 FFFFFA270100        Disable LCD
 FFFFFA270182        Enable LCD
 *
 */

typedef enum {
	INIT
} state_t;

#define brecord_stepto38400 "FFFFF9020100"
#define brecord_stepto115200 "FFFFF9030138"

//static uint8_t writeuart[] = { 0x11, 0xF9, 0x00, 0x00, 0x00, 0x00, 0xF9, 0x07,
//		0x4E, 0xF8, 0xFF, 0x5A };

static uint8_t writeuart[] = { 0x3e, 0x3c, 0x00, 0x00, //
		0x4d, 0xf9, 0x00, 0x00, 0x00, 0x00, //
		0x11, 0xde, 0xf9, 0x07, //
		0x08, 0x38, 0x00, 0x02, 0xf9, 0x06, //
		0x66, 0xf8, //
		0x53, 0x47, //
		0x66, 0xf0, //
		0x4e, 0xf8, 0xff, 0x5a //
		};

//static uint8_t instructionbuffertest[] = { 0x49, 0xf8, 0xf4, 0x19 };

//static uint8_t instructionbuffertest[] = { 0x49, 0xf8, 0xf4, 0x19, //
//		0x1e, 0x3c, 0x00, 0x01, //
//		0x18, 0x87 };

//#define PROTOCOLDEBUG

/* How long the board may stay silent while a b-record is being echoed */
#define ECHOTIMEOUT_MS 5000

/* What came back for the last b-record */
static char lastecho[BIGGESTBRECORD + 1];

static void printescaped(const char* buff, int len) {
	for (int i = 0; i < len; i++) {
		unsigned char ch = buff[i];
		if (ch == '\n')
			printf("\\n");
		else if (ch == '\r')
			printf("\\r");
		else if (ch < 0x20 || ch > 0x7e)
			printf("\\x%02x", ch);
		else
			putchar(ch);
	}
	printf("\n");
}

static uint8_t writeandreadbackwithdifference(int uartfd, char* buff, int len,
		int readbackdifference, uint8_t* outputbuff, int inputlen,
		uint8_t* inputbuff) {

	// if we have an input buffer we need to save the last char for later
	int amounttowrite = (inputlen > 0) ? len - 1 : len;
	int wrote = write(uartfd, buff, amounttowrite);
	assert(wrote == amounttowrite);

#ifdef PROTOCOLDEBUG
	printf("wrote: %s\n", buff);
#endif

	char c[BIGGESTBRECORD + 1];

	int totalneeded = len + readbackdifference;

	assert(totalneeded < sizeof(c));

	int totalread = 0;
	int r = 0;

	struct pollfd uartpollfd;
	uartpollfd.fd = uartfd;
	uartpollfd.events = POLLIN;

	while (totalread < totalneeded) {
		int ready = poll(&uartpollfd, 1, ECHOTIMEOUT_MS);
		if (ready == 0) {
			printf("\nno reply from the board for %d ms\n  sent: ",
					ECHOTIMEOUT_MS);
			printescaped(buff, len);
			printf("  got %d of %d bytes back: ", totalread, totalneeded);
			printescaped(c, totalread);
			bail();
		}
		if (ready < 0)
			continue;
		if ((r = read(uartfd, &(c[totalread]), totalneeded - totalread)) > 0) {
			totalread += r;
#ifdef PROTOCOLDEBUG
			c[totalread] = '\0';
			printf("read %d of %d\n", totalread, totalneeded);
			printblock(0x0, c, totalread, false);

#endif

			if ((totalread == (len - 1)) && (inputlen > 0)) {
				sleep(2);
				for (int i = 0; i < inputlen; i++) {
					write(uartfd, inputbuff + i, 1);
					usleep(50000);
				}
				// write the last char of the command
				write(uartfd, &buff[len - 1], 1);
			}
		}
	}

	c[totalread] = '\0';
	memcpy(lastecho, c, totalread + 1);

	if (readbackdifference > 0 && outputbuff != NULL) {
		memcpy(outputbuff, &(c[len - 1]), readbackdifference);
	}
#ifdef PROTOCOLDEBUG
	printf("readback: %s\n", c);
#endif
	return (uint8_t) c[totalread - 2];
}

static uint8_t writeandreadback(int uartfd, char* buff, int len) {
	return writeandreadbackwithdifference(uartfd, buff, len, 0,
	NULL, 0,
	NULL);
}

static int createbrecord(char* buff, uint32_t address, int count, uint8_t* data) {

	assert(count <= BRECORDMAXPAYLOAD);

	int pos = sprintf(buff, "%08X%02X", address, count);
	for (int i = 0; i < count;) {
		if ((count - i) > 4) {
			pos += sprintf(buff + pos, "%02X%02X%02X%02X", data[i], data[i + 1],
					data[i + 2], data[i + 3]);
			i += 4;
		} else {
			pos += sprintf(buff + pos, "%02X", data[i]);
			i++;
		}
	}
	pos += sprintf(buff + pos, "\n");
	return pos;
}

static int createbrecord_execute(char* buff, uint32_t address) {
	return createbrecord(buff, address, 0, NULL);
}

static int createbrecord_byte(char* buff, uint32_t address, uint8_t byte) {
	return createbrecord(buff, address, 1, &byte);
}

static int createbrecord_word(char* buff, uint32_t address, uint16_t word) {
	uint8_t data[2] = { (word >> 8) & 0xff, word & 0xff };
	return createbrecord(buff, address, 2, data);
}

static int createbrecord_double(char* buff, uint32_t address, uint32_t word) {
	uint8_t data[4] = { (word >> 24) & 0xff, (word >> 16) & 0xff, (word >> 8)
			& 0xff, word & 0xff };
	return createbrecord(buff, address, 4, data);
}

#define NOP 0x4E71

static void clearinstructionbuffer(int uartfd) {
	char buff[64];
	for (int i = 0; i < INSTRUCTIONBUFFERSZ; i += 2) {
		int len = createbrecord_word(buff, INSTRUCTIONBUFFER + i,
		NOP);
		writeandreadback(uartfd, buff, len);
	}
}

static void loadinstructionsintomemory(int uartfd, uint32_t loadaddress,
		uint8_t* buffer, int len) {
	char buff[256];
	if (loadaddress == INSTRUCTIONBUFFER) {
		if (len > INSTRUCTIONBUFFERSZ) {
			printf("instruction buffer is too long\n");
			return;
		}
		if (len != INSTRUCTIONBUFFERSZ)
			clearinstructionbuffer(uartfd);
	}
	int buflen = createbrecord(buff, loadaddress, len, buffer);
	writeandreadback(uartfd, buff, buflen);
}

static void loadinstructionbuffer(int uartfd, uint8_t* buffer, int len) {
	loadinstructionsintomemory(uartfd, INSTRUCTIONBUFFER, buffer, len);
}

static void runinstructionsinmemory(int uartfd, uint32_t loadaddress,
		int returnlen, uint8_t* outputbuff, int inputlen, uint8_t* inputbuff) {
	char buff[64];
	int len = createbrecord_execute(buff, loadaddress);
	writeandreadbackwithdifference(uartfd, buff, len, returnlen, outputbuff,
			inputlen, inputbuff);
}

static void runinstructionbuffer(int uartfd, int returnlen, uint8_t* outputbuff,
		int inputlen, uint8_t* inputbuff) {
	runinstructionsinmemory(uartfd, INSTRUCTIONBUFFER, returnlen, outputbuff,
			inputlen, inputbuff);
}

static void readmemoryblock(int uartfd, uint32_t address, int len,
		uint8_t* dest) {
	assert(len <= 0x7fff);
	writeuart[2] = (len >> 8) & 0x7f;
	writeuart[3] = len & 0xff;
	writeuart[6] = (address >> 24) & 0xff;
	writeuart[7] = (address >> 16) & 0xff;
	writeuart[8] = (address >> 8) & 0xff;
	writeuart[9] = address & 0xff;
	loadinstructionbuffer(uartfd, writeuart, sizeof(writeuart));
	runinstructionbuffer(uartfd, len, dest, -1, NULL);
}

/*
 * A block comes back in writeandreadbackwithdifference()'s buffer, which
 * holds a b-record and not much more, so read 256 bytes at a time
 */
#define READBLOCK 256

static uint8_t readmemory(int uartfd, uint32_t address, int len, uint8_t* dest) {
	int remainder = len % READBLOCK;
	len -= remainder;
	for (int i = 0; i < len; i += READBLOCK) {
		readmemoryblock(uartfd, address, READBLOCK, dest);
		address += READBLOCK;
		dest += READBLOCK;
	}
	if (remainder > 0)
		readmemoryblock(uartfd, address, remainder, dest);
	return 0;
}

static void writememoryblock(int uartfd, uint32_t address, int len,
		uint8_t* src) {

	assert(len <= 0x7fff);
	uint32_t end = address + len;

	_binary_instrbuffer_readbytes_start[2] = (address >> 24) & 0xff;
	_binary_instrbuffer_readbytes_start[3] = (address >> 16) & 0xff;
	_binary_instrbuffer_readbytes_start[4] = (address >> 8) & 0xff;
	_binary_instrbuffer_readbytes_start[5] = address & 0xff;

	_binary_instrbuffer_readbytes_start[8] = (end >> 24) & 0xff;
	_binary_instrbuffer_readbytes_start[9] = (end >> 16) & 0xff;
	_binary_instrbuffer_readbytes_start[10] = (end >> 8) & 0xff;
	_binary_instrbuffer_readbytes_start[11] = end & 0xff;

	loadinstructionbuffer(uartfd, _binary_instrbuffer_readbytes_start,
			sizeof(_binary_instrbuffer_readbytes_start));
	runinstructionbuffer(uartfd, 0, NULL, len, src);
}

static uint8_t writememory(int uartfd, uint32_t address, int len, uint8_t* src) {
	int remainder = len % 0x7fff;
	len -= remainder;
	for (int i = 0; i < len; i += 0x7fff) {
		writememoryblock(uartfd, address, 0x7fff, src);
		address += 0x7fff;
		src += 0x7fff;
	}
	if (remainder > 0)
		writememoryblock(uartfd, address, remainder, src);
	return 0;
}

static void uartsetup(int uartfd, tcflag_t baud) {
	struct termios tio;
	memset(&tio, 0, sizeof(tio));
	tio.c_cflag = baud | CS8 | CLOCAL | CREAD;
	tio.c_iflag = IGNPAR;
	tio.c_oflag = 0;
	tio.c_lflag = 0;
	tcflush(uartfd, TCIFLUSH);
	tcsetattr(uartfd, TCSANOW, &tio);
#ifdef HAVE_LIBCRUMPET
	/* the crumpet's UART ignores what the tty asks for, it is told directly */
	if (usecrumpet && !crumpet_target_baud(baud == B115200 ? 115200 :
			baud == B38400 ? 38400 : 19200)) {
		crumpet_target_close();
		exit(1);
	}
#endif
}

static void speedup(int uartfd) {
	write(uartfd, brecord_stepto38400, sizeof(brecord_stepto38400));
	sleep(1);
	uartsetup(uartfd, B38400);
	write(uartfd, "\n", 1);
	char c = 0;
	while (c != '\n')
		read(uartfd, &c, 1);

	write(uartfd, brecord_stepto115200, sizeof(brecord_stepto115200));
	sleep(1);
	uartsetup(uartfd, B115200);
	write(uartfd, "\n", 1);
	c = 0;
	while (c != '\n')
		read(uartfd, &c, 1);
}

/*
 * One init b-record. A step with read set writes nothing and only shows
 * what the register holds at that point.
 */
struct initstep {
	const char* reg;
	uint32_t addr;
	int width;
	uint32_t value;
	bool read;
	const char* what;
};

#define WRITE(r, w, v, what) { #r, r, w, v, false, what }
#define READ(r, w, what) { #r, r, w, 0, true, what }

/*
 * ICEMSR is a word and its latched bits are in the low byte, so the
 * clear is a word write. Motorola's records write the byte at 0xFFFFFD0E,
 * the reserved high half, which clears nothing; and the IMR write unmasks
 * that level 7 interrupt two steps later.
 */

/* The stock VZ-ADS, from Motorola's init b-records (above), less the LCD */
static const struct initstep init_vzads[] = {
	WRITE(SCR, 1, SCR_BETEN | SCR_SO, "bus error timeout, supervisor only, no double map"),
	WRITE(WATCHDOG + 1, 1, 0x00, "watchdog off"),
	WRITE(PFSEL, 1, 0x03, "port F select (CLKO on)"),
	WRITE(PBSEL, 1, 0x00, "port B to its chip-select functions"),
	WRITE(ICEMCR + 1, 1, ICEMCR_HMDIS, "hard map off"),
	READ(ICEMSR, 2, "ICE status: anything latched?"),
	WRITE(ICEMSR, 2, ICEMSR_EMIRQ | ICEMSR_BRKIRQ | ICEMSR_BBIRQ, "clear latched level 7 interrupts"),
	WRITE(PESEL, 1, 0x00, "PE3 as *DWE"),
	WRITE(IVR, 1, 0x40, "interrupt vectors from 0x40"),
	READ(IPR, 4, "interrupts pending before unmasking"),
	WRITE(IMR, 4, 0x007FFFFF, "unmask EMUIRQ/ICE (level 7), mask the rest"),
	/* flash */
	WRITE(CSGBA, 2, CHIPSELECTBASE(0x1000000), "chip-select group A at 16M"),
	WRITE(CSA, 2, CSA_FLASH | CSA_BSW | CS_WS31(1) | CSA_SIZ_2MBYTE | CSA_EN, "flash, 16 bit, 2 wait states, 2M"),
	/* SDRAM */
	WRITE(PKSEL, 1, 0xF1, "port K select, SDRAM pins"),
	WRITE(PMSEL, 1, 0x00, "port M select, SDRAM pins"),
	WRITE(CSGBD, 2, CHIPSELECTBASE(0x0), "chip-select group D at 0"),
	WRITE(CSD, 2, CSD_DRAM | CSD_BSW | CSD_SIZ_32K8MBYTE | CSD_EN, "DRAM, 16 bit, 8M"),
	WRITE(CSCTRL1, 2, CSCTRL1_DSIZ3, "large DRAM sizes"),
	WRITE(DRAMC, 2, 0x0000, "DRAM controller off"),
	WRITE(SDCTRL, 2, SDCTRL_SDEN | SDCTRL_CPM | SDCTRL_BNKADDH_0 | SDCTRL_BNKADDL_0 | SDCTRL_CL | SDCTRL_RACL, "SDRAM: single bank, CAS latency 2"),
	WRITE(DRAMMC, 2, DRAMMC_ROW12_PA21 | DRAMMC_COL8_PA0, "address multiplexing"),
	WRITE(DRAMC, 2, DRAMC_EN, "DRAM controller on"),
	WRITE(SDCTRL, 2, SDCTRL_SDEN | SDCTRL_CPM | SDCTRL_IP | 0x3F, "SDRAM: precharge all banks"),
	WRITE(SDCTRL, 2, SDCTRL_SDEN | SDCTRL_CPM | SDCTRL_RE | 0x3F, "SDRAM: refresh on"),
	WRITE(SDCTRL, 2, SDCTRL_SDEN | SDCTRL_CPM | SDCTRL_RE | SDCTRL_MR | 0x3F, "SDRAM: load mode register"),
};

/* Daniel's ADS: 8M of flash at 32M, 1M of NVRAM after it, 32M of SDRAM */
static const struct initstep init_vzadsdgp[] = {
	WRITE(SCR, 1, 0x00, "no bus error timeout, no double map"),
	WRITE(WATCHDOG + 1, 1, 0x00, "watchdog off"),
	WRITE(PFSEL, 1, 0x03, "port F select (CLKO on)"),
	WRITE(PBSEL, 1, 0x00, "port B to its chip-select functions"),
	WRITE(ICEMCR + 1, 1, ICEMCR_HMDIS, "hard map off"),
	READ(ICEMSR, 2, "ICE status: anything latched?"),
	WRITE(ICEMSR, 2, ICEMSR_EMIRQ | ICEMSR_BRKIRQ | ICEMSR_BBIRQ, "clear latched level 7 interrupts"),
	WRITE(PESEL, 1, 0x00, "PE3 as *DWE"),
	WRITE(IVR, 1, 0x40, "interrupt vectors from 0x40"),
	READ(IPR, 4, "interrupts pending before unmasking"),
	WRITE(IMR, 4, 0x007FFFFF, "unmask EMUIRQ/ICE (level 7), mask the rest"),
	/* flash */
	WRITE(CSGBA, 2, CHIPSELECTBASE(0x2000000), "chip-select group A at 32M"),
	WRITE(CSA, 2, CSA_FLASH | CSA_BSW | CSA_WS31_12 | CSA_SIZ_8MBYTE | CSA_EN, "flash, 16 bit, 12 wait states, 8M"),
	/* NVRAM */
	WRITE(CSGBB, 2, CHIPSELECTBASE(0x2000000 + (0x800000 * 2)), "chip-select group B at 48M"),
	WRITE(CSB, 2, CSB_BSW | CSB_WS31_12 | CSB_SIZ_1MBYTE | CSB_EN, "NVRAM, 16 bit, 12 wait states, 1M"),
	/* SDRAM */
	WRITE(PKSEL, 1, 0xF1, "port K select, SDRAM pins"),
	WRITE(PMSEL, 1, 0x00, "port M select, SDRAM pins"),
	WRITE(CSGBD, 2, CHIPSELECTBASE(0x0), "chip-select group D at 0"),
	WRITE(CSD, 2, CSD_DRAM | CSD_BSW | CSD_SIZ_64K16MBYTE | CSD_EN | CSD_COMB, "DRAM, 16 bit, 2x16M combined"),
	WRITE(CSCTRL1, 2, CSCTRL1_DSIZ3 | CSCTRL1_AWSO, "large DRAM sizes, one more flash wait state"),
	WRITE(DRAMC, 2, 0x0000, "DRAM controller off"),
	WRITE(SDCTRL, 2, SDCTRL_SDEN | SDCTRL_CPM | SDCTRL_BNKADDH_0 | SDCTRL_BNKADDL_0 | SDCTRL_CL | SDCTRL_RACL, "SDRAM: single bank for now, CAS latency 2"),
	WRITE(DRAMMC, 2, DRAMMC_ROW12_PA10 | DRAMMC_ROW0_PA11 | DRAMMC_ROW11_PA22
			| DRAMMC_ROW10_PA21 | DRAMMC_ROW9_PA19 | DRAMMC_ROW8_PA20
			| DRAMMC_COL9_PA0 | DRAMMC_COL10_PA0, "address multiplexing"),
	WRITE(DRAMC, 2, DRAMC_EN, "DRAM controller on"),
	WRITE(SDCTRL, 2, SDCTRL_SDEN | SDCTRL_CPM | SDCTRL_IP | SDCTRL_BNKADDH_PA24 | SDCTRL_BNKADDL_PA23 | SDCTRL_CL | SDCTRL_RACL, "SDRAM: banks on PA24/PA23, precharge all"),
	WRITE(SDCTRL, 2, SDCTRL_SDEN | SDCTRL_CPM | SDCTRL_RE | SDCTRL_BNKADDH_PA24 | SDCTRL_BNKADDL_PA23 | SDCTRL_CL | SDCTRL_RACL, "SDRAM: refresh on"),
	WRITE(SDCTRL, 2, SDCTRL_SDEN | SDCTRL_CPM | SDCTRL_RE | SDCTRL_MR | SDCTRL_BNKADDH_PA24 | SDCTRL_BNKADDL_PA23 | SDCTRL_CL | SDCTRL_RACL, "SDRAM: load mode register"),
	WRITE(PJSEL, 1, 0xCF, "UART2 TX on port J"),
};

struct board {
	const char* name;
	const char* desc;
	const struct initstep* steps;
	int nsteps;
	uint32_t ramsize; /* SDRAM at 0, for mt */
	uint32_t flashbase, flashsize;
};

#define BOARD(n, d, s, r, fb, fs) { n, d, s, sizeof(s) / sizeof(s[0]), r, fb, fs }

static const struct board boards[] = {
	BOARD("vzads", "stock VZ-ADS: 2M flash at 16M, 8M SDRAM", init_vzads, 8 * 1024 * 1024,
			0x1000000, 2 * 1024 * 1024),
	BOARD("vzads-dgp", "VZ-ADS with 16M flash (two chips) at 32M, 1M NVRAM at 48M, 32M SDRAM", init_vzadsdgp, 32 * 1024 * 1024,
			0x2000000, 16 * 1024 * 1024),
};

static const struct board* target = &boards[1];

/*
 * Bits that do not read back as written, and why: commands the hardware
 * clears once done, and latched bits a 1 clears
 */
static const struct {
	uint32_t addr;
	uint32_t mask;
	const char* why;
} selfclearing[] = {
	{ SDCTRL, SDCTRL_IP, "IP clears once the precharge is done" },
	{ SDCTRL, SDCTRL_MR, "MR clears once the mode register is loaded" },
	{ ICEMSR, ICEMSR_EMIRQ | ICEMSR_BRKIRQ | ICEMSR_BBIRQ,
			"latched bits, a 1 clears them" },
};

/* What a readback says about the write: "" when it matches */
static const char* explainreadback(const struct initstep* s, uint32_t v,
		char* buff, size_t len) {
	uint32_t unexplained = v ^ s->value;
	int pos = 0;

	if (!unexplained)
		return "";
	buff[0] = '\0';
	for (int i = 0; i < sizeof(selfclearing) / sizeof(selfclearing[0]); i++) {
		/* written 1, reads 0 */
		uint32_t gone = s->value & ~v & selfclearing[i].mask;
		if (selfclearing[i].addr != s->addr || !gone)
			continue;
		unexplained &= ~gone;
		pos += snprintf(buff + pos, len - pos, "%s%s", pos ? "; " : " (",
				selfclearing[i].why);
	}
	if (unexplained)
		snprintf(buff + pos, len - pos, "%sbits 0x%0*"PRIX32" differ!)",
				pos ? "; " : " (", s->width * 2, unexplained);
	else
		snprintf(buff + pos, len - pos, ")");
	return buff;
}
static bool initstep;
static bool initreadback = true;

static uint8_t readmemory(int uartfd, uint32_t address, int len, uint8_t* dest);

static uint32_t readregister(uint32_t addr, int width) {
	uint8_t b[4];
	uint32_t v = 0;

	readmemory(uartfd, addr, width, b);
	for (int i = 0; i < width; i++)
		v = (v << 8) | b[i];
	return v;
}

/* Between steps with --step: false to skip this one */
static bool askstep(void) {
	char line[16];

	for (;;) {
		printf("        [enter] send, s skip, c run the rest, q quit: ");
		fflush(stdout);
		if (!fgets(line, sizeof(line), stdin))
			bail();
		switch (line[0]) {
		case '\n':
			return true;
		case 's':
			return false;
		case 'c':
			initstep = false;
			return true;
		case 'q':
			bail();
		}
	}
}

static void runinit(int uartfd) {
	const int n = target->nsteps;

	printf("init for %s (%s), %d steps\n", target->name, target->desc, n);

	for (int i = 0; i < n; i++) {
		const struct initstep* s = &target->steps[i];
		int digits = s->width * 2;
		char buff[64];
		int len;

		if (s->read) {
			printf("[%2d/%d] %-12s %08"PRIX32"    reads 0x%0*"PRIX32"  %s\n",
					i + 1, n, s->reg, s->addr, digits,
					readregister(s->addr, s->width), s->what);
			continue;
		}

		printf("[%2d/%d] %-12s %08"PRIX32" <- 0x%0*"PRIX32"  %s\n", i + 1, n,
				s->reg, s->addr, digits, s->value, s->what);
		switch (s->width) {
		case 1:
			len = createbrecord_byte(buff, s->addr, s->value);
			break;
		case 2:
			len = createbrecord_word(buff, s->addr, s->value);
			break;
		default:
			len = createbrecord_double(buff, s->addr, s->value);
			break;
		}
		printf("        b-record %.*s\n", len - 1, buff);
		fflush(stdout);

		if (initstep && !askstep()) {
			printf("        skipped\n");
			continue;
		}

		writeandreadback(uartfd, buff, len);
		if (strncmp(lastecho, buff, len - 1) != 0) {
			printf("        echo differs: ");
			printescaped(lastecho, strlen(lastecho));
		}

		if (initreadback) {
			uint32_t v = readregister(s->addr, s->width);
			char why[160];
			printf("        reads 0x%0*"PRIX32"%s\n", digits, v,
					explainreadback(s, v, why, sizeof(why)));
		}
	}
}

static void ledson(int uartfd) {
	char buff[32];
	int len = createbrecord_byte(buff, PDDATA, 0x03);
	writeandreadback(uartfd, buff, len);
}

static void ledsoff(int uartfd) {
	char buff[32];
	int len = createbrecord_byte(buff, PDDATA, 0);
	writeandreadback(uartfd, buff, len);

}

static void printhelp() {
	printf("md\t- memory dump:\t<start address> <len> [file]\n"
			"mm\t- memory modify:\t<start address> <value> <size> <count>\n"
			"mt\t- memory test, run on the board:\t[<start address> <len>], the SDRAM if not given\n"
			"ms\t- memory test, slow, driven from here, all of the SDRAM\n"
			"ub\t- upload binary:\t<start address> <file>\n"
			"fi\t- flash info: the board's flash chips, or the chip at:\t[<address>]\n"
			"fe\t- flash erase:\t<start address> <len>\n"
			"fu\t- flash upload: write a file at the flash base (U-Boot) or at:\t<file> [<address>]\n"
			"ue\t- upload elf\n"
			"fw\t- flash write, from RAM:\t<src start> <dst start> <len>\n"
			"clk\t- SYSCLK of a VZ in MHz, the line staying at 115200 (above 33.16 is overclocking):\t<MHz>\n"
			"d\t- disassemble:\t<start address> <len>\n"
			"r\t- run, start executing from address, read input:\t <address>\n"
			"rt\t- return test, does the bootloader come back from code it runs:\t[ibuff|ram|a1 [<address> [<seconds>]]]\n"
			"g\t- go, start executing from address and exit:\t<address>\n"
			"e\t- exit\n"
			"?\t- help\n");

}

static void cmd_memorymodify(char* command) {
	uint32_t address;
	uint32_t value;
	uint8_t width;
	uint32_t count = 0;
	char buff[256];
	if (sscanf(command + 2, " 0x%"SCNx32" 0x%"SCNx32" %"SCNu8" %"SCNu32,
			&address, &value, &width, &count) == 4) {
		printf("writing 0x%"PRIx32" %"PRIu32" times starting at 0x%"PRIx32"\n",
				value, count, address);
		if (width == 1 || width == 2 || width == 4) {
			int len;
			for (int i = 0; i < count; i++) {
				switch (width) {
				case 1:
					len = createbrecord_byte(buff, address, value & 0xff);
					break;
				case 2:
					len = createbrecord_word(buff, address, value & 0xffff);
					break;
				case 4:
					len = createbrecord_double(buff, address, value);
					break;
				}
				writeandreadback(uartfd, buff, len);
				address += width;
			}
		} else
			printf("bad width\n");
	}
}

static bool checkblock(uint32_t addr, uint32_t* values, uint32_t* readback,
		int len) {
	if (memcmp(values, readback, len) != 0) {
		printf("memcmp check failed, looking for failure point\n");
		for (int i = 0; i < len / sizeof(values[0]); i++) {
			if (readback[i] != values[i]) {
				printf("failed at %x, wanted %x got %x\n", (addr + i),
						values[i], readback[i]);
				return false;
			}
		}
	}
	return true;
}

static void cmd_memorytest_host(char* command) {

	const uint32_t startaddr = 0x0;
	const uint32_t end = startaddr + target->ramsize;
	printf("\n");
	uint32_t values[BRECORDMAXPAYLOAD / sizeof(uint32_t)];
	uint32_t readback[BRECORDMAXPAYLOAD / sizeof(uint32_t)];
	bool failed = false;
	int value = 0;
	char brecordbuff[DATABRECORDLEN(BRECORDMAXPAYLOAD)];
	for (uint32_t addr = startaddr; addr < end; addr += sizeof(values)) {
		for (int i = 0; i < (sizeof(values) / sizeof(values[0])); i++) {
			values[i] = value;
			value++;
		}
		printf("\33[2K\rwrite %x", addr);
		fflush(stdout);
		int len = createbrecord(brecordbuff, addr, sizeof(values),
				(uint8_t*) values);
		writeandreadback(uartfd, brecordbuff, len);
		readmemory(uartfd, addr, sizeof(readback), (uint8_t*) readback);
		if (!checkblock(addr, values, readback, sizeof(values)))
			break;
	}

//if (!failed) {
	value = startaddr;
	for (uint32_t addr = startaddr; addr < end; addr += sizeof(values)) {
		for (int i = 0; i < (sizeof(values) / sizeof(values[0])); i++) {
			values[i] = value;
			value++;
		}
		printf("\33[2K\rreadback %x", addr);
		fflush(stdout);
		readmemory(uartfd, addr, sizeof(readback), (uint8_t*) readback);
		if (!checkblock(addr, values, readback, sizeof(values)))
			break;
	}
//}
	printf("\n");
}

/*
 * The memory test that runs on the board (memtest.S). It cannot test the
 * memory it runs from, so it runs twice: from the top MEMTEST_STAGE bytes
 * over everything below, then from the bottom over the top. Those top
 * bytes are checked from here first, through the bootloader.
 */
#define MEMTEST_STAGE 0x1000
#define MEMTEST_CHUNK 0x40000

static const char* memtest_names[] = {
	"", "data bus", "byte lanes", "address bus",
	"each long its own address", "each long its address inverted" };

/* The next byte from the board, -1 after ms of silence */
static int readbyte(int ms) {
	struct pollfd pfd = { .fd = uartfd, .events = POLLIN };
	uint8_t b;

	while (poll(&pfd, 1, ms) > 0)
		if (read(uartfd, &b, 1) == 1)
			return b;
	return -1;
}

/*
 * Start the code at addr and swallow the echo of the execution b-record.
 * With viaibuff the instruction buffer jumps there instead of the
 * b-record naming it (see memtest_trampoline())
 */
static void startat(uint32_t addr, bool viaibuff) {
	char rec[64];
	int len;

	if (viaibuff) {
		uint8_t stub[6];
		loadinstructionbuffer(uartfd, stub, memtest_trampoline(stub, addr));
		addr = INSTRUCTIONBUFFER;
	}
	len = createbrecord_execute(rec, addr);
	if (write(uartfd, rec, len) != len) {
		printf("  could not send the execution b-record\n");
		bail();
	}
	/* the b-record comes back without its newline */
	for (int i = 0; i < len - 1; i++) {
		if (readbyte(ECHOTIMEOUT_MS) < 0) {
			printf("  no echo of the execution b-record\n");
			bail();
		}
	}
}

/*
 * Is the bootloader listening? It echoes everything, and a space only
 * starts a new b-record
 */
static bool bootloaderback(void) {
	int c;

	while (readbyte(300) >= 0)
		;
	if (write(uartfd, " ", 1) != 1)
		return false;
	while ((c = readbyte(2000)) >= 0 && c != ' ')
		;
	while (readbyte(300) >= 0)
		;
	return c == ' ';
}

/* Patterns in and out of [addr, addr + len) through b-records, both ways up */
static bool memtest_hostcheck(uint32_t addr, uint32_t len) {
	char rec[DATABRECORDLEN(BRECORDMAXPAYLOAD) + 1];
	uint8_t want[MEMTEST_STAGE], got[MEMTEST_STAGE];

	assert(len <= sizeof(want));
	for (int pass = 0; pass < 2; pass++) {
		for (uint32_t i = 0; i < len; i++)
			want[i] = (i ^ (i >> 8) ^ (pass ? 0xff : 0x00)) & 0xff;
		for (uint32_t off = 0; off < len; off += 252) {
			int n = len - off < 252 ? len - off : 252;
			int rlen = createbrecord(rec, addr + off, n, want + off);
			writeandreadback(uartfd, rec, rlen);
		}
		memset(got, 0, len);
		readmemory(uartfd, addr, len, got);
		for (uint32_t i = 0; i < len; i++) {
			if (got[i] != want[i]) {
				printf("  0x%08"PRIx32" reads 0x%02x where 0x%02x was written\n",
						addr + i, got[i], want[i]);
				return false;
			}
		}
	}
	return true;
}

static void memtest_explain(int test, uint32_t addr, uint32_t wrote,
		uint32_t got, uint32_t start) {
	uint32_t diff = wrote ^ got;

	printf("  FAILED test %d (%s) at 0x%08"PRIx32": wrote 0x%08"PRIx32", read 0x%08"PRIx32"\n",
			test, test >= 1 && test <= 5 ? memtest_names[test] : "?", addr, wrote, got);

	switch (test) {
	case 1: {
		/* a 16-bit bus: a long is two transfers on the same lines */
		uint32_t lines = (diff | (diff >> 16)) & 0xffff;
		printf("  data lines that differ:");
		for (int b = 15; b >= 0; b--)
			if (lines & (1 << b))
				printf(" D%d", b);
		printf("\n");
		break;
	}
	case 2:
		printf("  bytes that differ:");
		for (int i = 0; i < 4; i++)
			if ((diff >> (24 - 8 * i)) & 0xff)
				printf(" +%d (%s byte, D%s)", i, i % 2 ? "lower" : "upper",
						i % 2 ? "7-0" : "15-8");
		printf("\n");
		break;
	case 3: {
		/* each offset holds its own inverse, so what landed here says from where */
		uint32_t from = ~got;
		if (from && !(from & (from - 1)) && from != addr - start) {
			int line = 0;
			while (!(from & (1u << line)))
				line++;
			printf("  the value written at offset 0x%"PRIx32" landed here: address line A%d"
					" (counting from 0x%08"PRIx32") is stuck or shorted\n",
					from, line, start);
		}
		break;
	}
	default:
		printf("  bits that differ: 0x%08"PRIx32"\n", diff);
		break;
	}
}

/* Bytes a program (progs/) needs from its load address, stack included */
static uint32_t prog_memsize(const uint8_t* blob) {
	return prog_get32(blob + PROG_MEMSIZE);
}

/*
 * A program (progs/) patched to run at load with these parameters,
 * loaded there and checked; then run it with startat(load, true)
 */
static bool prog_load(const uint8_t* blob, uint32_t size, uint32_t load,
		const uint32_t* params, int nparams) {
	static uint8_t prog[8192], back[8192];
	char rec[DATABRECORDLEN(BRECORDMAXPAYLOAD) + 1];

	assert(size <= sizeof(prog) && nparams <= PROG_NPARAMS);
	memcpy(prog, blob, size);
	prog_patch(prog, load);
	for (int i = 0; i < nparams; i++)
		prog_param(prog, i, params[i]);

	for (uint32_t off = 0; off < size; off += 252) {
		int n = size - off < 252 ? size - off : 252;
		int len = createbrecord(rec, load + off, n, prog + off);
		writeandreadback(uartfd, rec, len);
	}
	readmemory(uartfd, load, size, back);
	if (memcmp(prog, back, size)) {
		printf("  the program did not load at 0x%08"PRIx32": it reads back differently\n", load);
		return false;
	}
	return true;
}

/* memtest loaded at load over [start, end); true if it passed */
static bool memtest_run(uint32_t load, uint32_t start, uint32_t end) {
	uint32_t size = _binary_memtest_size;
	uint32_t chunks = (end - start + MEMTEST_CHUNK - 1) / MEMTEST_CHUNK;
	uint32_t params[] = { [MEMTEST_START] = start, [MEMTEST_END] = end };
	int c, test = 0, dots = 0;
	bool passed = false, failed = false;

	printf("loading the test (%"PRIu32" bytes) at 0x%08"PRIx32", testing 0x%08"PRIx32"-0x%08"PRIx32"\n",
			size, load, start, end - 1);
	if (!prog_load(_binary_memtest_start, size, load, params, 2))
		return false;

	startat(load, true);

	while (!passed && !failed) {
		c = readbyte(ECHOTIMEOUT_MS);
		switch (c) {
		case -1:
			printf("\n  the test went quiet (in test %d) and did not come back\n", test);
			bail();
			break;
		case 'S': {
			uint32_t sp = 0;
			for (int i = 0; i < 4; i++) {
				int b = readbyte(ECHOTIMEOUT_MS);
				if (b < 0) {
					printf("  the test went quiet as it started\n");
					bail();
				}
				sp = (sp << 8) | b;
			}
			printf("  running; the bootloader's stack pointer is 0x%08"PRIx32"\n", sp);
			break;
		}
		case 'T':
			if (test)
				printf("\33[2K\r  test %d (%s): ok\n", test, memtest_names[test]);
			test = readbyte(ECHOTIMEOUT_MS);
			dots = 0;
			printf("  test %d (%s)", test, test >= 1 && test <= 5 ? memtest_names[test] : "?");
			fflush(stdout);
			break;
		case '.': {
			uint32_t done = ++dots <= chunks ? dots : dots - chunks;
			done = done * MEMTEST_CHUNK > end - start ? end - start : done * MEMTEST_CHUNK;
			printf("\33[2K\r  test %d (%s): %s %.2fM of %.2fM", test, memtest_names[test],
					dots <= chunks ? "writing" : "checking",
					done / 1048576.0, (end - start) / 1048576.0);
			fflush(stdout);
			break;
		}
		case 'P':
			printf("\33[2K\r  test %d (%s): ok\n", test, memtest_names[test]);
			passed = true;
			break;
		case 'F': {
			uint8_t f[13];
			for (int i = 0; i < 13; i++) {
				int b = readbyte(ECHOTIMEOUT_MS);
				if (b < 0) {
					printf("\n  the failure report was cut short\n");
					bail();
				}
				f[i] = b;
			}
			printf("\n");
			memtest_explain(f[0],
					(uint32_t) f[1] << 24 | f[2] << 16 | f[3] << 8 | f[4],
					(uint32_t) f[5] << 24 | f[6] << 16 | f[7] << 8 | f[8],
					(uint32_t) f[9] << 24 | f[10] << 16 | f[11] << 8 | f[12],
					start);
			failed = true;
			break;
		}
		default:
			printf("\n  unexpected 0x%02x from the test\n", c);
			break;
		}
	}

	/* 'E', then whatever the bootloader says on getting control back */
	bool ended = false;
	while (!ended && (c = readbyte(2000)) >= 0)
		if (c == 'E')
			ended = true;
	if (!ended)
		printf("  the test did not send its end marker: it did not finish\n");
	if (!bootloaderback()) {
		printf("  the bootloader did not come back after the test%s\n",
				ended ? ", though the test finished" : "");
		bail();
	}
	return passed;
}

/*
 * Does the bootloader come back from code it ran? A program that spins
 * for a while (none by default) without touching memory, says 'D' and
 * jumps back, run from RAM through the instruction buffer and then
 * directly, as an execution b-record naming it. rt a1 runs it through the
 * instruction buffer with A1 lost on the way back.
 */
static void cmd_returntest(char* command) {
	uint8_t back[sizeof(returntest_prog)];
	char mode[8] = "", rec[64];
	uint32_t addr = 0x100000, seconds = 0;
	int args = sscanf(command + 2, " %7s 0x%"SCNx32" %"SCNu32, mode, &addr, &seconds);
	bool a1 = args >= 1 && !strcmp(mode, "a1");
	bool ibuff = args < 1 || a1 || !strcmp(mode, "ibuff");
	bool ram = args < 1 || !strcmp(mode, "ram");
	uint8_t check[sizeof(back)];

	if (!ibuff && !ram) {
		printf("rt [ibuff|ram|a1 [0xADDR [SECONDS]]]\n");
		return;
	}
	/* 18 cycles a turn, at 16.58 MHz; SDRAM wait states make it slower */
	uint32_t count = seconds ? seconds * (16580000 / 18) : 1;
	memcpy(back, returntest_prog, sizeof(back));
	if (a1)
		memcpy(back + RETURNTEST_SLOT, returntest_a1, sizeof(returntest_a1));
	for (int i = 0; i < 4; i++)
		back[RETURNTEST_COUNT + i] = count >> (24 - 8 * i);
	int len = createbrecord(rec, addr, sizeof(back), (uint8_t*) back);
	writeandreadback(uartfd, rec, len);
	readmemory(uartfd, addr, sizeof(check), check);
	if (memcmp(back, check, sizeof(back))) {
		printf("  the jump back did not load at 0x%08"PRIx32"\n", addr);
		return;
	}
	for (int i = 0; i < 2; i++) {
		bool viaibuff = i == 0;
		if (viaibuff ? !ibuff : !ram)
			continue;
		printf("  0x%08"PRIx32" run %s%s%s: ", addr,
				viaibuff ? "through the instruction buffer" : "directly",
				a1 ? ", losing A1" : "", seconds ? ", spinning first" : "");
		fflush(stdout);
		time_t t0 = time(NULL);
		int c;
		startat(addr, viaibuff);
		/* nothing is sent to the board while it spins */
		long limit = seconds * 10 + 5;
		do {
			c = readbyte(1000);
			if (seconds && c < 0) {
				printf("\r  0x%08"PRIx32" run %s, spinning first: waited %ld s (up to %ld)",
						addr, viaibuff ? "through the instruction buffer" : "directly",
						(long) (time(NULL) - t0), limit);
				fflush(stdout);
			}
		} while (c != 'D' && time(NULL) - t0 < limit);
		if (seconds)
			printf("\n  ");
		if (c != 'D') {
			printf("the program did not finish (%ld s)\n", (long) (time(NULL) - t0));
			bail();
		}
		if (bootloaderback())
			printf("came back after %ld s\n", (long) (time(NULL) - t0));
		else {
			printf("did NOT come back (%ld s)\n", (long) (time(NULL) - t0));
			bail();
		}
	}
}

/*
 * SYSCLK of a VZ, through progs/clock.c: the PLL multiplier, the prescalers
 * and UART 1's divisor, so the line stays at 115200. The prescalers stay
 * set wherever they can (both up to 16.58 MHz, PRESC1 up to 33.16 MHz) and
 * the PLL makes up the rest: 2 * (14 * (P + 1) + Q + 1) * 32.768 kHz with
 * 1 < Q < 14 and a multiplier of at least 794, up to its reset 66.32 MHz.
 * Above 33.16 MHz PRESC1 is cleared, which the manual says must stay set.
 */
#define CLOCK_LOAD	0x10000

static void cmd_clock(char* command) {
	double mhz = 0, err;
	uint32_t n, q, p, div, pll, sys, presc;
	uint16_t pllcr;
	int c;

	if (sscanf(command + 3, " %lf", &mhz) != 1 || mhz < 6.5 || mhz > 66.33) {
		printf("clk MHZ: 6.5 to 66.32 (16.58 and 33.16 at the PLL's reset frequency)\n");
		return;
	}
	if (mhz <= 16.59) {
		div = 4;
		pllcr = PLLCR_SEL | PLLCR_PRESC1 | PLLCR_PRESC2;
	} else if (mhz <= 33.17) {
		div = 2;
		pllcr = PLLCR_SEL | PLLCR_PRESC1;
	} else {
		div = 1;
		pllcr = PLLCR_SEL;
	}
	/*
	 * The multiplier within 2% of the request that puts UART 1 nearest
	 * 115200: its prescaler is an integer, the PLL's steps 65.5 kHz
	 */
	uint32_t want = (uint32_t) (mhz * 1e6 * div / 65536 + 0.5), best = 0;
	double besterr = 100;
	for (n = want - want / 50; n <= want + want / 50; n++) {
		if (n < 397 || n > 1012 || (n - 1) % 14 < 2)	/* Q 0 or 1 */
			continue;
		sys = 2 * n * 32768 / div;
		presc = (sys + 16 * 115200 / 2) / (16 * 115200);
		err = 100.0 * ((double) sys / presc / 16 / 115200 - 1);
		if (presc >= 2 && presc <= 65 && fabs(err) < fabs(besterr) - 0.01) {
			best = n;
			besterr = err;
		}
	}
	if (!best) {
		printf("no PLL setting with a UART prescaler for 115200 near %.2f MHz\n", mhz);
		return;
	}
	n = best;
	err = besterr;
	q = (n - 1) % 14;
	p = (n - 1 - q) / 14 - 1;
	pll = 2 * n * 32768;
	sys = pll / div;
	presc = (sys + 16 * 115200 / 2) / (16 * 115200);

	uint32_t params[] = {
		[CLOCK_PLLFSR] = PLLFSR_QC(q) | PLLFSR_PC(p),
		[CLOCK_PLLCR] = pllcr,
		[CLOCK_UBAUD] = 65 - presc,
	};
	printf("SYSCLK %.4f MHz: PLL %.4f MHz (P 0x%02"PRIx32", Q %"PRIu32"), / %"PRIu32", UART prescaler %"PRIu32" (%+.2f%%)\n",
			sys / 1e6, pll / 1e6, p, q, div, presc, err);
	if (!prog_load(_binary_clock_start, _binary_clock_size, CLOCK_LOAD,
			params, sizeof(params) / sizeof(params[0])))
		return;
	startat(CLOCK_LOAD, true);
	while ((c = readbyte(3000)) >= 0 && c != 'E')
		;
	if (c != 'E' || !bootloaderback()) {
		printf("the bootloader did not come back at %.2f MHz\n", sys / 1e6);
		bail();
	}
	printf("done\n");
}

static void cmd_memorytest(char* command) {
	uint32_t start = 0, len = target->ramsize;
	int args = sscanf(command + 2, " 0x%"SCNx32" %"SCNi32, &start, &len);

	assert(prog_memsize(_binary_memtest_start) <= MEMTEST_STAGE);
	if (args == 1 || (start | len) & 3 || len < 2 * MEMTEST_STAGE) {
		printf("want a long aligned start and length, the length %d at least\n",
				2 * MEMTEST_STAGE);
		return;
	}

	uint32_t end = start + len, top = end - MEMTEST_STAGE;

	printf("testing 0x%08"PRIx32"-0x%08"PRIx32" (%.2fM) on the board\n", start,
			end - 1, len / 1048576.0);
	printf("checking 0x%08"PRIx32"-0x%08"PRIx32" from here to run the test from\n",
			top, end - 1);
	if (!memtest_hostcheck(top, MEMTEST_STAGE)) {
		printf("memory test FAILED: the test cannot run from there\n");
		return;
	}
	if (memtest_run(top, start, top) && memtest_run(start, top, end))
		printf("memory test passed: 0x%08"PRIx32"-0x%08"PRIx32"\n", start, end - 1);
	else
		printf("memory test FAILED\n");
}

/*
 * Flash, through progs/flashprog.c: it is loaded at FLASHPROG_LOAD and
 * run once per operation. fu loads the file at FLASH_BUFFER first.
 */
#define FLASHPROG_LOAD	0x10000
#define FLASH_BUFFER	0x100000

struct flashinfo {
	bool known;
	uint32_t base, size;
	int cmdset;
	uint16_t id[16];
	int nregions;
	struct {
		uint32_t blocks, blocksize;
	} region[8];
};

/* the chips from the board's flash base up, as fi found them */
#define MAXCHIPS 4
static struct flashinfo chip[MAXCHIPS];
static int nchips;

static int uploadfile(uint32_t address, const char* file);

struct flashresult {
	bool ok;
	uint16_t id[16], cfi[0x40];	/* cfi[i] is CFI word 0x10 + i */
	uint32_t crc;
};

static uint32_t crc32_buf(uint32_t crc, const uint8_t* p, size_t len) {
	crc = ~crc;
	while (len--) {
		crc ^= *p++;
		for (int i = 0; i < 8; i++)
			crc = (crc >> 1) ^ (crc & 1 ? 0xedb88320 : 0);
	}
	return ~crc;
}

static uint16_t readword(void) {
	uint16_t v = 0;

	for (int i = 0; i < 2; i++) {
		int b = readbyte(ECHOTIMEOUT_MS);
		if (b < 0) {
			printf("\n  flashprog went quiet\n");
			bail();
		}
		v = (v << 8) | b;
	}
	return v;
}

static const char* flash_errors[] = { "?", "timed out", "reported an error", "verify failed" };

/* One flashprog operation on chip fc (NULL for a CRC); progress prints dots as 4K blocks if set */
static bool flashprog_run(const struct flashinfo* fc, uint32_t op, uint32_t addr,
		uint32_t len, uint32_t src, struct flashresult* r, const char* progress) {
	uint32_t params[] = {
		[FLASHPROG_OP] = op,
		[FLASHPROG_CMDSET] = fc ? fc->cmdset : 0,
		[FLASHPROG_BASE] = fc ? fc->base : 0,
		[FLASHPROG_ADDR] = addr,
		[FLASHPROG_LEN] = len,
		[FLASHPROG_SRC] = src,
	};
	uint32_t dots = 0;
	bool done = false;
	int c;

	memset(r, 0, sizeof(*r));
	if (!prog_load(_binary_flashprog_start, _binary_flashprog_size, FLASHPROG_LOAD,
			params, sizeof(params) / sizeof(params[0])))
		return false;
	startat(FLASHPROG_LOAD, true);

	while (!done) {
		c = readbyte(ECHOTIMEOUT_MS);
		switch (c) {
		case -1:
			printf("\n  flashprog went quiet and did not come back\n");
			bail();
			break;
		case 'S':
			break;
		case 'I':
			for (int i = 0; i < 16; i++)
				r->id[i] = readword();
			break;
		case 'Q':
			for (int i = 0; i < 0x40; i++)
				r->cfi[i] = readword();
			break;
		case 'C':
			r->crc = (uint32_t) readword() << 16;
			r->crc |= readword();
			break;
		case '.':
			dots++;
			if (progress) {
				uint32_t n = dots * 4096 > len ? len : dots * 4096;
				printf("\33[2K\r  %s: %"PRIu32" of %"PRIu32" bytes", progress, n, len);
				fflush(stdout);
			}
			break;
		case 'K':
			r->ok = true;
			done = true;
			break;
		case 'F': {
			int code = readbyte(ECHOTIMEOUT_MS);
			uint32_t at = (uint32_t) readword() << 16;
			at |= readword();
			uint32_t want = (uint32_t) readword() << 16;
			want |= readword();
			uint32_t got = (uint32_t) readword() << 16;
			got |= readword();
			printf("\n  flash %s at 0x%08"PRIx32": wanted 0x%04"PRIx32", read 0x%04"PRIx32"\n",
					code > 0 && code < 4 ? flash_errors[code] : "failed", at, want, got);
			done = true;
			break;
		}
		default:
			printf("\n  unexpected 0x%02x from flashprog\n", c);
			break;
		}
	}
	if (progress)
		printf("\n");
	while ((c = readbyte(2000)) >= 0 && c != 'E')
		;
	if (!bootloaderback()) {
		printf("  the bootloader did not come back after flashprog\n");
		bail();
	}
	return r->ok;
}

static const struct {
	uint16_t id;
	const char* name;
} flash_vendors[] = {
	{ 0x01, "AMD/Spansion" }, { 0x04, "Fujitsu" }, { 0x1f, "Atmel" },
	{ 0x20, "ST/Numonyx" }, { 0x37, "AMIC" }, { 0x89, "Intel" },
	{ 0xb0, "Sharp" }, { 0xbf, "SST" }, { 0xc2, "Macronix" },
	{ 0xda, "Winbond" }, { 0xec, "Samsung" },
};

/* Query the chip at base into c and work out its block map */
static bool chip_detect(struct flashinfo* c, uint32_t base, bool verbose) {
	struct flashresult r;
	uint16_t* q = r.cfi - 0x10;	/* q[n] is CFI word n */

	c->known = false;
	c->base = base;
	c->cmdset = 0;
	if (!flashprog_run(c, FLASHPROG_OP_QUERY, base, 0, 0, &r, NULL))
		return false;
	memcpy(c->id, r.id, sizeof(c->id));

	if ((q[0x10] & 0xff) != 'Q' || (q[0x11] & 0xff) != 'R' || (q[0x12] & 0xff) != 'Y') {
		printf("no CFI flash at 0x%08"PRIx32" (IDs 0x%04x 0x%04x, query 0x%04x 0x%04x 0x%04x)\n",
				c->base, r.id[0], r.id[1], q[0x10], q[0x11], q[0x12]);
		return false;
	}
	c->cmdset = (q[0x13] & 0xff) | (q[0x14] & 0xff) << 8;
	c->size = 1u << (q[0x27] & 0xff);
	c->nregions = q[0x2c] & 0xff;
	if (c->nregions > 8)
		c->nregions = 8;
	for (int i = 0; i < c->nregions; i++) {
		uint16_t* e = q + 0x2d + 4 * i;
		uint32_t units = (e[2] & 0xff) | (e[3] & 0xff) << 8;
		c->region[i].blocks = ((e[0] & 0xff) | (e[1] & 0xff) << 8) + 1;
		c->region[i].blocksize = units ? units * 256 : 128;
	}
	/*
	 * Older AMD top boot parts list their regions from the top; the
	 * primary extended table says which (boot flag 3 = top)
	 */
	uint32_t ext = (q[0x15] & 0xff) | (q[0x16] & 0xff) << 8;
	if (c->cmdset == FLASHPROG_CMDSET_AMD && ext >= 0x10 && ext + 0xf < 0x50 &&
			(q[ext] & 0xff) == 'P' && (q[ext + 0xf] & 0xff) == 3 &&
			((q[ext + 3] & 0xff) < '1' || ((q[ext + 3] & 0xff) == '1' && (q[ext + 4] & 0xff) < '1'))) {
		for (int i = 0; i < c->nregions / 2; i++) {
			typeof(c->region[0]) t = c->region[i];
			c->region[i] = c->region[c->nregions - 1 - i];
			c->region[c->nregions - 1 - i] = t;
		}
	}
	c->known = true;

	if (verbose) {
		const char* vendor = "unknown";
		for (int i = 0; i < sizeof(flash_vendors) / sizeof(flash_vendors[0]); i++)
			if ((r.id[0] & 0xff) == flash_vendors[i].id)
				vendor = flash_vendors[i].name;
		printf("flash at 0x%08"PRIx32": %s (0x%02x), device 0x%04x", c->base,
				vendor, r.id[0] & 0xff, r.id[1]);
		if (c->cmdset == FLASHPROG_CMDSET_AMD && r.id[1] == 0x227e)
			printf(" 0x%04x 0x%04x", r.id[0xe], r.id[0xf]);
		printf("\n  %"PRIu32"K, %s command set (0x%04x), x%s, write buffer %u bytes\n",
				c->size / 1024,
				c->cmdset == FLASHPROG_CMDSET_AMD ? "AMD" :
				c->cmdset == FLASHPROG_CMDSET_INTEL || c->cmdset == FLASHPROG_CMDSET_INTEL_EXT ?
						"Intel" : "unsupported",
				c->cmdset, (q[0x28] & 0xff) == 1 ? "16" : (q[0x28] & 0xff) == 2 ? "8/x16" : "?",
				(q[0x2a] & 0xff) ? 1u << (q[0x2a] & 0xff) : 0);
		uint32_t a = c->base;
		for (int i = 0; i < c->nregions; i++) {
			printf("  0x%08"PRIx32": %"PRIu32" blocks of %"PRIu32"K\n", a,
					c->region[i].blocks, c->region[i].blocksize / 1024);
			a += c->region[i].blocks * c->region[i].blocksize;
		}
	}
	if (c->cmdset != FLASHPROG_CMDSET_AMD && c->cmdset != FLASHPROG_CMDSET_INTEL &&
			c->cmdset != FLASHPROG_CMDSET_INTEL_EXT) {
		printf("command set 0x%04x is not supported\n", c->cmdset);
		c->known = false;
	}
	return c->known;
}

/* Every chip from the board's flash base up to its flash size */
static bool flash_detect(bool verbose) {
	uint32_t base = target->flashbase, end = target->flashbase + target->flashsize;

	nchips = 0;
	while (base < end && nchips < MAXCHIPS && chip_detect(&chip[nchips], base, verbose))
		base += chip[nchips++].size;
	if (verbose && nchips)
		printf("%d chip%s, %"PRIu32"K at 0x%08"PRIx32"%s\n", nchips, nchips > 1 ? "s" : "",
				(base - target->flashbase) / 1024, target->flashbase,
				base < end ? ": less than the board is meant to have" : "");
	return nchips > 0;
}

static uint32_t flash_end(void) {
	return chip[nchips - 1].base + chip[nchips - 1].size;
}

static bool flash_ready(void) {
	return nchips || flash_detect(true);
}

/* Erase every block that [addr, addr + len) touches */
static bool flash_erase(uint32_t addr, uint32_t len) {
	struct flashresult r;
	uint32_t end = addr + len;

	if (addr < chip[0].base || end > flash_end() || !len) {
		printf("0x%08"PRIx32"-0x%08"PRIx32" is not in the flash\n", addr, end - 1);
		return false;
	}
	for (int c = 0; c < nchips; c++) {
		uint32_t a = chip[c].base;

		for (int i = 0; i < chip[c].nregions; i++) {
			for (uint32_t b = 0; b < chip[c].region[i].blocks; b++) {
				uint32_t size = chip[c].region[i].blocksize;
				if (a < end && a + size > addr) {
					printf("\33[2K\r  erasing 0x%08"PRIx32" (%"PRIu32"K)", a, size / 1024);
					fflush(stdout);
					if (!flashprog_run(&chip[c], FLASHPROG_OP_ERASE, a, size, 0, &r, NULL))
						return false;
				}
				a += size;
			}
		}
	}
	printf("\n");
	return true;
}

/* len bytes from src in RAM to dst in flash: erase, program, compare CRCs */
static bool flash_write(uint32_t src, uint32_t dst, uint32_t len) {
	struct flashresult r;
	uint32_t want;

	if ((src | dst | len) & 1) {
		printf("want even addresses and length\n");
		return false;
	}
	if (src < FLASHPROG_LOAD + prog_memsize(_binary_flashprog_start) &&
			src + len > FLASHPROG_LOAD) {
		printf("0x%08"PRIx32"-0x%08"PRIx32" overlaps flashprog at 0x%08x\n",
				src, src + len - 1, FLASHPROG_LOAD);
		return false;
	}
	if (!flashprog_run(NULL, FLASHPROG_OP_CRC, src, len, 0, &r, "checking the source"))
		return false;
	want = r.crc;
	if (!flash_erase(dst, len))
		return false;
	/* each chip on its own: the commands go to addresses relative to its base */
	for (int c = 0; c < nchips; c++) {
		uint32_t from = dst > chip[c].base ? dst : chip[c].base;
		uint32_t to = dst + len < chip[c].base + chip[c].size ? dst + len : chip[c].base + chip[c].size;

		if (from >= to)
			continue;
		if (!flashprog_run(&chip[c], FLASHPROG_OP_PROGRAM, from, to - from, src + (from - dst),
				&r, "programming"))
			return false;
	}
	if (!flashprog_run(NULL, FLASHPROG_OP_CRC, dst, len, 0, &r, "checking the flash"))
		return false;
	if (r.crc != want) {
		printf("  CRC of the flash 0x%08"PRIx32", of the source 0x%08"PRIx32"\n", r.crc, want);
		return false;
	}
	printf("  0x%08"PRIx32"-0x%08"PRIx32" written, CRC 0x%08"PRIx32"\n", dst, dst + len - 1, want);
	return true;
}

/* fi [0xADDR]: the board's flash chips, or a look at the chip at ADDR */
static void cmd_flashinfo(char* command) {
	struct flashinfo look;
	uint32_t base;

	if (sscanf(command + 2, " 0x%"SCNx32, &base) == 1)
		chip_detect(&look, base, true);
	else
		flash_detect(true);
}

static void cmd_flasherase(char* command) {
	uint32_t addr, len;

	if (sscanf(command + 2, " 0x%"SCNx32" %"SCNi32, &addr, &len) != 2) {
		printf("fe 0xADDR LEN\n");
		return;
	}
	if (flash_ready() && flash_erase(addr, len))
		printf("erased\n");
}

static void cmd_flashwrite(char* command) {
	uint32_t src, dst, len;

	if (sscanf(command + 2, " 0x%"SCNx32" 0x%"SCNx32" %"SCNi32, &src, &dst, &len) != 3) {
		printf("fw 0xSRC 0xDST LEN\n");
		return;
	}
	if (flash_ready() && !flash_write(src, dst, len))
		printf("flash write FAILED\n");
}

/* A file into the flash at its base (U-Boot) or at addr, through FLASH_BUFFER */
static void cmd_flashupload(char* command) {
	static uint8_t data[8 * 1024 * 1024];
	struct flashresult r;
	char file[256];
	uint32_t addr = 0;
	FILE* f;
	size_t len;

	int args = sscanf(command + 2, " %255s 0x%"SCNx32, file, &addr);
	if (args < 1) {
		printf("fu FILE [0xADDR]\n");
		return;
	}
	if (!flash_ready())
		return;
	if (args < 2)
		addr = chip[0].base;
	f = fopen(file, "r");
	if (!f) {
		printf("failed to open \"%s\"\n", file);
		return;
	}
	len = fread(data, 1, sizeof(data), f);
	fclose(f);
	if (addr < chip[0].base || addr >= flash_end() || len > flash_end() - addr) {
		printf("%zu bytes at 0x%08"PRIx32" do not fit in the flash (0x%08"PRIx32"-0x%08"PRIx32")\n",
				len, addr, chip[0].base, flash_end() - 1);
		return;
	}
	if (uploadfile(FLASH_BUFFER, file) != (int) len)
		return;
	if (len & 1) {
		/* an erased byte to make it even */
		char rec[64];
		uint8_t ff = 0xff;
		int n = createbrecord(rec, FLASH_BUFFER + len, 1, &ff);
		writeandreadback(uartfd, rec, n);
		data[len++] = 0xff;
	}
	if (!flashprog_run(NULL, FLASHPROG_OP_CRC, FLASH_BUFFER, len, 0, &r, "checking the upload"))
		return;
	if (r.crc != crc32_buf(0, data, len)) {
		printf("  the upload is corrupt: CRC 0x%08"PRIx32" in RAM, 0x%08"PRIx32" in the file\n",
				r.crc, crc32_buf(0, data, len));
		return;
	}
	if (flash_write(FLASH_BUFFER, addr, len))
		printf("%s is in the flash at 0x%08"PRIx32"\n", file, addr);
	else
		printf("flash write FAILED\n");
}

static void cmd_memorydump(char* command) {

	uint32_t address = 0;
	uint32_t len = 0;
	char filepath[256];
	uint8_t memblock[256];

	int args = sscanf(command + 2, " 0x%"SCNx32" %"SCNu32" %255[^\n]s",
			&address, &len, filepath);
	if (args == 2 || args == 3) {

		FILE* file = NULL;

		if (args == 2)
			printf("reading %d bytes starting at 0x%"PRIx32"\n", len, address);
		else {
			printf("reading %d bytes starting at 0x%"PRIx32" into file %s\n",
					len, address, filepath);
			file = fopen(filepath, "w");
			if (file == NULL) {
				printf("failed to open output file\n");
				return;
			}
		}

		int partial = len % sizeof(memblock);
		int loops;
		if (partial != 0)
			loops = (len + sizeof(memblock) - partial) / sizeof(memblock);
		else
			loops = len / sizeof(memblock);
		printf("loops %d\n", loops);
		for (int l = 0; l < loops; l++) {
			uint32_t offset = sizeof(memblock) * l;
			int readlen = sizeof(memblock);
			if (readlen + offset > len)
				readlen = len % sizeof(memblock);

			memset(memblock, 0xff, sizeof(memblock));

			readmemory(uartfd, address + offset, readlen, memblock);
			if (file != NULL)
				fwrite(memblock, 1, readlen, file);
			else
				printblock(address + offset, memblock, readlen, l == 0);
		}
		if (file != NULL)
			fclose(file);
	} else
		printf("bad input\n");
}

//#define USEFASTERUPLOAD

/* file into memory at address through b-records; its length, or -1 */
static int uploadfile(uint32_t address, const char* file) {
	char brecordbuff[DATABRECORDLEN(BRECORDMAXPAYLOAD)];
	uint8_t buff[BRECORDMAXPAYLOAD];
	int written = 0;
	size_t read;
	FILE* f = fopen(file, "r");

	if (f == NULL) {
		printf("failed to open \"%s\"\n", file);
		return -1;
	}
	printf("loading \"%s\" to 0x%"PRIx32"\n", file, address);
	printf("\n");
	while ((read = fread(buff, 1, sizeof(buff), f)) != 0) {
#ifdef USEFASTERUPLOAD
		writememory(uartfd, address + written, read, buff);
#else
		int len = createbrecord(brecordbuff, address + written, read, buff);
		writeandreadback(uartfd, brecordbuff, len);
#endif
		written += read;
		printf("\33[2K\r%d bytes", written);
		fflush(stdout);
	}
	printf("\n");
	fclose(f);
	printf("wrote %d bytes\n", written);
	return written;
}

static void cmd_uploadbinary(char* command) {
	uint32_t address = 0;
	char file[256];

	if (sscanf(command + 2, " 0x%"SCNx32" %255[^\n]s", &address, file) == 2)
		uploadfile(address, file);
}

unsigned int m68k_read_disassembler_8(unsigned int address) {
	uint8_t byte;
	readmemory(uartfd, address, 1, &byte);
	return byte;
}
unsigned int m68k_read_disassembler_16(unsigned int address) {
	uint8_t word[2];
	readmemory(uartfd, address, 2, word);
	return (word[0] << 8) | word[1];
}
unsigned int m68k_read_disassembler_32(unsigned int address) {
	uint8_t lon[4];
	readmemory(uartfd, address, 4, lon);
	return (lon[0] << 24) | (lon[1] << 16) | (lon[2] << 8) | lon[3];
}

static void cmd_disassemble(char* command) {
	uint32_t address = 0;
	uint32_t len = 0;
	if (sscanf(command + 2, " 0x%"SCNx32" %"SCNu32, &address, &len) == 2) {
		printf("disassembling code at 0x%"PRIx32"\n", address);
		uint32_t pc = address;
		char disbuff[256];
		while (pc < address + len) {
			int pcoffset = m68k_disassemble(disbuff, pc, M68K_CPU_TYPE_68000);
			printf("0%"PRIx32": %s\n", pc, disbuff);
			pc += pcoffset;
		}
	}
}

static void cmd_go(char* command, bool readinput) {
	uint32_t address = 0;
	if (sscanf(command + 2, " 0x%"SCNx32, &address) == 1) {
		printf("jumping to code at 0x%"PRIx32"\n", address);
		char brecordbuff[256];
		int len = createbrecord_execute(brecordbuff, address);
		writeandreadbackwithdifference(uartfd, brecordbuff, len, -1,
		NULL, -1,
		NULL);

		if (readinput) {
			printf("Reading input from board\n");
			struct termios tty, otty;
			tcgetattr(0, &otty);
			tty = otty;
			tty.c_lflag = tty.c_lflag & ~(ECHO | ECHOK | ICANON);
			tty.c_cc[VTIME] = 1;
			tcsetattr(0, TCSANOW, &tty);
			char c;
			struct pollfd fds[2];
			fds[0].fd = 0;
			fds[0].events = POLLIN;
			fds[1].fd = uartfd;
			fds[1].events = POLLIN;
			while (true) {
				if (poll(fds, 2, 0)) {
					if ((fds[0].revents & POLLIN)
							&& fread(&c, 1, 1, stdin) == 1)
						write(uartfd, &c, 1);
					if ((fds[1].revents & POLLIN) && read(uartfd, &c, 1) == 1)
						printf("%c", c);
				}
			}
			tcsetattr(0, TCSANOW, &otty);
		}
	}
}

static bool parsecmd(char* command) {
	while (*command == ' ' || *command == '\t')
		command++;
	printf("parsing command %s\n", command);
	bool ret = true;
	switch (command[0]) {
	case 'e':
		return false;
	case 'm':
		switch (command[1]) {
		case 'm':
			cmd_memorymodify(command);
			break;
		case 'd':
			cmd_memorydump(command);
			break;
		case 't':
			cmd_memorytest(command);
			break;
		case 's':
			cmd_memorytest_host(command);
		}
		break;
	case 'u':
		switch (command[1]) {
		case 'b':
			cmd_uploadbinary(command);
			break;
		}
		break;
	case 'f':
		switch (command[1]) {
		case 'i':
			cmd_flashinfo(command);
			break;
		case 'e':
			cmd_flasherase(command);
			break;
		case 'w':
			cmd_flashwrite(command);
			break;
		case 'u':
			cmd_flashupload(command);
			break;
		default:
			printf("bad input\n");
		}
		break;

	case 'c':
		if (!strncmp(command, "clk", 3))
			cmd_clock(command);
		else
			printf("bad input\n");
		break;
	case 'r':
		if (command[1] == 't')
			cmd_returntest(command);
		else
			cmd_go(command, true);
		break;
	case 'g':
		cmd_go(command, false);
		ret = false;
		break;
	case '?':
		printhelp();
		break;
	case 'd':
		cmd_disassemble(command);
		break;
	default:
		printf("bad input\n");
		break;
	}
	return ret;
}

static void usage(const char *prog) {
	printf("usage: %s [-h] [--board=NAME|list] [--step] [--no-readback]\n"
			"          [--port=TTY] [-c [BOARD]|--crumpet[=BOARD]] [--power=PIN[:LEVEL]|none]\n"
			"          [--reset=PIN|none] [--emubrk=PIN|none]\n"
			"\n"
			"--board picks the init sequence (vzads-dgp if not given), --board=list\n"
			"lists them. Each init step is shown with its b-record, and the\n"
			"register is read back after it unless --no-readback. --step stops\n"
			"before each write to send it, skip it, or quit.\n"
			"\n"
			"Without -c the board is on --port (/dev/ttyUSB0) and is reset by hand.\n"
			"-c drives it through a crumpet (BOARD: its id or name, when\n"
			"there are several): its serial port 0 (PA2/PA3) is the UART,\n"
			"and it power cycles the board with EMUBRK low to get into\n"
			"bootstrap mode. PIN is a crumpet pin (PB3) or a name given\n"
			"with crumpet.py name set; the defaults are the pins named\n"
			"power, reset and emubrk, else PB3, PA4 and PA5. RESET and\n"
			"EMUBRK are driven open drain. LEVEL is what turns the power\n"
			"on, 1 if left out.\n"
#ifndef HAVE_LIBCRUMPET
			"\nThis build has no libcrumpet, so no -c.\n"
#endif
			, prog);
}

int main(int argc, char** argv) {

	static const struct option options[] = {
		{ "crumpet", optional_argument, NULL, 'c' },
		{ "power", required_argument, NULL, 'P' },
		{ "reset", required_argument, NULL, 'R' },
		{ "emubrk", required_argument, NULL, 'E' },
		{ "board", required_argument, NULL, 'B' },
		{ "port", required_argument, NULL, 'p' },
		{ "step", no_argument, NULL, 'S' },
		{ "no-readback", no_argument, NULL, 'N' },
		{ "help", no_argument, NULL, 'h' },
		{ NULL, 0, NULL, 0 } };
	const char *board = NULL, *power = NULL, *reset = NULL, *emubrk = NULL;
	const char *port = "/dev/ttyUSB0";
	bool manualreset = true;
	char buff[64];

	int len, opt;

	while ((opt = getopt_long(argc, argv, "c::h", options, NULL)) != -1) {
		switch (opt) {
		case 'c':
			usecrumpet = true;
			board = optarg;
			/* -c BOARD as well as -cBOARD and --crumpet=BOARD */
			if (!board && optind < argc && argv[optind][0] != '-')
				board = argv[optind++];
			break;
		case 'P':
			power = optarg;
			break;
		case 'R':
			reset = optarg;
			break;
		case 'E':
			emubrk = optarg;
			break;
		case 'B': {
			const struct board* found = NULL;
			for (int i = 0; i < sizeof(boards) / sizeof(boards[0]); i++)
				if (!strcmp(optarg, boards[i].name))
					found = &boards[i];
			if (!found) {
				if (strcmp(optarg, "list"))
					printf("no board called %s, there are:\n", optarg);
				for (int i = 0; i < sizeof(boards) / sizeof(boards[0]); i++)
					printf("  %-10s %s\n", boards[i].name, boards[i].desc);
				return strcmp(optarg, "list") ? 1 : 0;
			}
			target = found;
			break;
		}
		case 'p':
			port = optarg;
			break;
		case 'S':
			initstep = true;
			break;
		case 'N':
			initreadback = false;
			break;
		case 'h':
			usage(argv[0]);
			return 0;
		default:
			usage(argv[0]);
			return 1;
		}
	}
	if (optind != argc) {
		usage(argv[0]);
		return 1;
	}
	if (!usecrumpet && (power || reset || emubrk)) {
		printf("--power, --reset and --emubrk go with -c\n");
		return 1;
	}

	if (usecrumpet) {
#ifdef HAVE_LIBCRUMPET
		struct crumpet_target_pins pins = { power, reset, emubrk };

		uartfd = crumpet_target_open(board, &pins);
		if (uartfd < 0)
			return 1;
#else
		(void) board;
		printf("built without libcrumpet, -c is not available\n");
		return 1;
#endif
	} else {
		uartfd = open(port, O_RDWR | O_NOCTTY);
		if (uartfd < 0) {
			printf("failed to open %s\n", port);
			return 1;
		}
	}

	uartsetup(uartfd, B19200);

#ifdef HAVE_LIBCRUMPET
	if (usecrumpet) {
		printf("resetting the board into bootstrap mode\n");
		switch (crumpet_target_bootstrap()) {
		case 0:
			manualreset = false;
			break;
		case 1:
			printf("no power or reset pin on the crumpet, ");
			if (!crumpet_target_emubrk(true)) {
				crumpet_target_close();
				return 1;
			}
			break;
		default:
			crumpet_target_close();
			return 1;
		}
	}
#endif
	if (manualreset) {
		printf("press reset button now!\n");
		sleep(15);
#ifdef HAVE_LIBCRUMPET
		if (usecrumpet && !crumpet_target_emubrk(false)) {
			crumpet_target_close();
			return 1;
		}
#endif
	}
	printf("starting bootloader init\n");

	write(uartfd, ".", 1);
	char buffer[2] = { 0 };
	while (buffer[0] != '@') {
		memset(buffer, '\0', sizeof(buffer));
		read(uartfd, buffer, 1);
		//printf("got %s\n", buffer);
	}

	printf("got @ from bootloader\n");

	printf("increasing baud rate\n");
	speedup(uartfd);

	printf("flashing the leds a bit to confirm...\n");
	len = createbrecord_byte(buff, PDDIR, 0x03);
	writeandreadback(uartfd, buff, len);

	for (int i = 0; i < 4; i++) {
		ledsoff(uartfd);
		sleep(1);
		ledson(uartfd);
		sleep(1);
	}

	printf("running init brecords\n");
	ledsoff(uartfd);
	runinit(uartfd);
	ledson(uartfd);
	printf("init brecords done..\n");

//	printf("testing instruction buffer\n");
//	ledsoff(uartfd);
//	clearinstructionbuffer(uartfd);
//	loadinstructionbuffer(uartfd, instructionbuffertest,
//			sizeof(instructionbuffertest));
//	runinstructionbuffer(uartfd, false);
//	sleep(2);
//	ledson(uartfd);

	ledson(uartfd);
	printf("done\n");

	bool exit = false;
	char cmdbuff[256];
	while (!exit) {
		fputs(">", stdout);
		fgets(cmdbuff, sizeof(cmdbuff), stdin);
		exit = !parsecmd(cmdbuff);
	}

#ifdef HAVE_LIBCRUMPET
	if (usecrumpet)
		crumpet_target_close();
	else
#endif
		close(uartfd);

	return 0;
}

