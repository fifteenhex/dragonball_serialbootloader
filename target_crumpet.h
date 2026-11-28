// SPDX-License-Identifier: GPL-3.0-or-later

#ifndef TARGET_CRUMPET_H
#define TARGET_CRUMPET_H

#include <stdbool.h>

/*
 * Driving the board through a crumpet instead of a plain USB serial
 * adapter: the crumpet's serial port 0 is the board's UART, and three of
 * its pins can switch the board's power and pull RESET and EMUBRK low, so
 * it is put into bootstrap mode without anyone pressing a button.
 */

/*
 * What --power, --reset and --emubrk said: NULL for the default, "none" for
 * no such wire, else a pin (PB3) or a name crumpet.py gave one. The power
 * pin may end in :0 or :1, the level that turns the board on, 1 if not.
 */
struct crumpet_target_pins {
	const char *power;
	const char *reset;
	const char *emubrk;
};

/*
 * Opens the crumpet (board NULL: the only one) and its serial port; the fd
 * or -1. Ctrl-C and the like then close it first, giving the port back.
 */
int crumpet_target_open(const char *board,
			const struct crumpet_target_pins *pins);
/* Sets the board's UART to baud, 8N1, no flow control; false if it would not */
bool crumpet_target_baud(unsigned int baud);
/* EMUBRK held low or let go, for a reset by hand; true without an EMUBRK pin */
bool crumpet_target_emubrk(bool low);
/*
 * Into bootstrap mode: EMUBRK held low while the board comes out of reset,
 * after a power cycle if there is a power pin. 0 when done, 1 if there is
 * neither a power nor a reset pin to do it with, -1 if the crumpet refused.
 */
int crumpet_target_bootstrap(void);
void crumpet_target_close(void);

#endif
