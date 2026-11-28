/* For the programs the host runs on the board */
#ifndef PROG_H
#define PROG_H

#include <stdint.h>

#include "uart.h"
#include "boardprog.h"

#define REG8(a)		(*(volatile uint8_t *)(a))
#define REG16(a)	(*(volatile uint16_t *)(a))

/* the bootloader's stack pointer, as the program found it */
extern uint32_t prog_oldsp;

int main(const uint32_t *params);

/* a byte out of UART1, once its FIFO has room */
static inline void putc(uint8_t c)
{
	while (!(REG16(UTX1) & UTX_TX_AVAIL))
		;
	REG8(UTX1 + 1) = c;
}

static inline void put16(uint16_t v)
{
	putc(v >> 8);
	putc(v);
}

static inline void put32(uint32_t v)
{
	put16(v >> 16);
	put16(v);
}

#endif
