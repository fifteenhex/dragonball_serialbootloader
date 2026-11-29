/*
 * Change SYSCLK: the PLL's frequency, its prescalers and UART 1's divisor.
 *
 * Parameters (boardprog.h): the PLLFSR value (PC and QC), the PLLCR to end
 * with (the prescalers) and UBAUD1 for 115200 at the new SYSCLK.
 *
 * A new PLL frequency follows the manual's Example 4-1: with the
 * prescalers at their slowest, write PLLFSR on a CLK32 falling edge, turn
 * the PLL off and STOP until timer 1, which runs from CLK32, interrupts;
 * the PLL comes back at the new frequency after WKSEL's 96 CLK32 periods. The handler goes on every
 * interrupt vector (the bootloader leaves IVR at 0x40) and they are all
 * put back. With PLLFSR already right only the prescalers change.
 *
 * Nothing is sent until UBAUD1 matches the new clock, then 'E' (crt0.S).
 */

#include "prog.h"
#include "pll.h"
#include "interruptcontroller.h"

/* 0x18 spurious, 0x19-0x1f autovectors, 0x40-0x47 the controller's */
#define NVEC	(8 + 8)
#define VEC(i)	((volatile uint32_t *)((i) < 8 ? (0x18 + (i)) * 4 : (0x40 + (i) - 8) * 4))

void clock_irq(void);

/* Timer 1 woke the core: quieten it */
__asm__(
	"	.text\n"
	"	.globl	clock_irq\n"
	"clock_irq:\n"
	"	clr.w	0xfffff600\n"		/* TCTL1: off */
	"	tst.w	0xfffff60a\n"		/* TSTAT1: read, then */
	"	clr.w	0xfffff60a\n"		/* clear */
	"	rte\n");

static void relock(uint16_t pllfsr)
{
	uint32_t saved[NVEC], imr = *(volatile uint32_t *)IMR;
	int i;

	for (i = 0; i < NVEC; i++) {
		saved[i] = *VEC(i);
		*VEC(i) = (uint32_t)clock_irq;
	}
	*(volatile uint32_t *)IMR = ~IMR_MTMR1;
	/*
	 * Counting from 0, the compare comes 8 CLK32 periods (244 us) on, well
	 * after the stop: one taken before it would leave nothing to wake
	 * the PLL 30 clocks after DISPLL
	 */
	REG16(TCTL1) = 0;
	REG16(TPRER1) = 0;
	(void)REG16(TSTAT1);
	REG16(TSTAT1) = 0;
	REG16(TCMP1) = 8;
	REG16(TCTL1) = TCTL_FRR | TCTL_IRQEN | TCTL_CLK32 | TCTL_TEN;

	__asm__ volatile(
		"1:	btst	#7, 0xfffff202\n"	/* CLK32 high */
		"	jeq	1b\n"
		"2:	btst	#7, 0xfffff202\n"	/* then low */
		"	jne	2b\n"
		"	move.w	%0, 0xfffff202\n"	/* PLLFSR */
		"	ori.b	#8, 0xfffff201\n"	/* DISPLL */
		"	stop	#0x2000\n"
		"	move.w	#0x2700, %%sr\n"
		: : "d" (pllfsr) : "cc", "memory");

	*(volatile uint32_t *)IMR = imr;
	for (i = 0; i < NVEC; i++)
		*VEC(i) = saved[i];
}

int main(const uint32_t *params)
{
	uint16_t pllfsr = params[CLOCK_PLLFSR];

	/* the bootloader's last echo out of the transmitter first */
	while (!(REG16(UTX1) & UTX_FIFO_EMPTY) || (REG16(UTX1) & UTX_BUSY))
		;

	if ((REG16(PLLFSR) & 0x0fff) != pllfsr) {
		REG16(PLLCR) = PLLCR_SEL | PLLCR_PRESC1 | PLLCR_PRESC2;
		relock(pllfsr);
	}
	REG16(PLLCR) = params[CLOCK_PLLCR];
	REG16(UBAUD1) = params[CLOCK_UBAUD];

	return 0;
}
