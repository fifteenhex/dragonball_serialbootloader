/*
 * MC68VZ328 clock generation module (MC68VZ328 User's Manual, chapter 4)
 * and timer 1 (chapter 12), which wakes the PLL after a frequency change
 */
#ifndef PLL_H
#define PLL_H

#define PLLCR		0xFFFFF200
#define PLLCR_PRESC1	0x0080	/* PLLCLK / 2 */
#define PLLCR_PRESC2	0x0020	/* then / 2 again: DMACLK, SYSCLK */
#define PLLCR_DISPLL	0x0008	/* PLL off: sleep, until an interrupt */
#define PLLCR_CLKEN	0x0010	/* CLKO off */
#define PLLCR_WKSEL96	0x0003	/* after a wake-up, 96 CLK32 periods for the PLL to lock */
/* the reset value but for the prescalers: SYSCLK = LCDCLK = DMACLK, CLKEN, WKSEL 96 */
#define PLLCR_SEL	(0x2400 | PLLCR_CLKEN | PLLCR_WKSEL96)
#define PLLFSR		0xFFFFF202
#define PLLFSR_CLK32	0x8000	/* the CLK32 level */
#define PLLFSR_PROT	0x4000	/* PC and QC locked until reset */
#define PLLFSR_QC(q)	((q) << 8)
#define PLLFSR_PC(p)	(p)
#define PLLFSR_RESET	(PLLFSR_QC(3) | PLLFSR_PC(0x47))	/* 66.32 MHz */

#define TCTL1		0xFFFFF600
#define TCTL_TEN	0x0001
#define TCTL_CLK32	0x0008	/* CLKSOURCE 100 */
#define TCTL_IRQEN	0x0010
#define TCTL_FRR	0x0100
#define TPRER1		0xFFFFF602
#define TCMP1		0xFFFFF604
#define TSTAT1		0xFFFFF60A

#define IMR_MTMR1	0x00000002

#endif
