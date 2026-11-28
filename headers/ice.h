/*
 * MC68VZ328 in-circuit emulation module (MC68VZ328 User's Manual, chapter 16)
 */
#ifndef ICE_H
#define ICE_H

#define ICEMACR		0xFFFFFD00
#define ICEMAMR		0xFFFFFD04
#define ICEMCCR		0xFFFFFD08
#define ICEMCMR		0xFFFFFD0A
#define ICEMCR		0xFFFFFD0C
#define ICEMSR		0xFFFFFD0E

#define ICEMCR_CEN	0x0001
#define ICEMCR_PBEN	0x0002
#define ICEMCR_SB	0x0004
#define ICEMCR_HMDIS	0x0008
#define ICEMCR_BBIEN	0x0010

/* the low three are latched, write 1 to clear (Linux has these backwards) */
#define ICEMSR_EMIRQ	0x0001
#define ICEMSR_BRKIRQ	0x0002
#define ICEMSR_BBIRQ	0x0004
#define ICEMSR_EMUEN	0x0008

#endif
