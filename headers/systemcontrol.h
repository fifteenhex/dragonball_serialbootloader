/*
 * MC68VZ328 system control (MC68VZ328 User's Manual, section 5.2)
 */
#ifndef SYSTEMCONTROL_H
#define SYSTEMCONTROL_H

#define SCR		0xFFFFF000
#define SCR_WDTH8	0x01
#define SCR_DMAP	0x04
#define SCR_SO		0x08
#define SCR_BETEN	0x10
#define SCR_PRV		0x20
#define SCR_WPV		0x40
#define SCR_BETO	0x80

#define MRR		0xFFFFF004

#endif
