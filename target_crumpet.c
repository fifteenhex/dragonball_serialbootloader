// SPDX-License-Identifier: GPL-3.0-or-later

#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include <libcrumpet.h>

#include "target_crumpet.h"

/* The crumpet's serial port wired to the board's UART: PA2/PA3 */
#define UART_PORT 0
#define UART_TX 0x02
#define UART_RX 0x03

/* Used when the board has no pin by that name; see crumpet.py name set */
#define DEFAULT_POWER "PB3"
#define DEFAULT_RESET "PA4"
#define DEFAULT_EMUBRK "PA5"

/* Bootstrap entry, ms */
#define POWER_OFF_MS 500 /* long enough for the board's supply to drain */
#define POWER_UP_MS 300 /* supply and crystal settling, RESET held low */
#define RESET_MS 100 /* a reset pulse without a power cycle */
#define RESET_RISE_MS 2000 /* how long a supervisor may hold RESET low after */
#define EMUBRK_HOLD_MS 50 /* EMUBRK still low once RESET has gone high */
#define EMUBRK_BLIND_MS 1000 /* the same, with no RESET wire to watch */

static crumpet *c;
static crumpet_serial *serial;
static int power = -1, power_on = 1, power_mode = CRUMPET_PIN_OUT;
static int reset = -1, emubrk = -1;
static bool emubrk_driven; /* set up as an output by us, so ours to let go */
static volatile sig_atomic_t closing;

/*
 * Signals wait while a crumpet command is under way, so the handler's
 * close never lands in the middle of one, nor of a close already going
 */
static void hold_signals(sigset_t *old)
{
	sigset_t set;

	sigemptyset(&set);
	sigaddset(&set, SIGINT);
	sigaddset(&set, SIGTERM);
	sigaddset(&set, SIGHUP);
	sigaddset(&set, SIGQUIT);
	sigprocmask(SIG_BLOCK, &set, old);
}

static void release_signals(const sigset_t *old)
{
	sigprocmask(SIG_SETMASK, old, NULL);
}

static int fail(const char *what, int err)
{
	fprintf(stderr, "crumpet: %s: %s\n", what, crumpet_last_error());

	return err;
}

static void sleep_ms(int ms)
{
	struct timespec ts = { ms / 1000, (ms % 1000) * 1000000L };

	nanosleep(&ts, NULL);
}

/*
 * One wire's pin: what the option said, else the pin the board calls name,
 * else the default. -1 for no such wire, or an error.
 */
static int resolve(const char *opt, const char *name, const char *def, int *pin)
{
	int p;

	*pin = -1;
	if (opt && !strcmp(opt, "none"))
		return 0;
	if (opt) {
		p = crumpet_pin(c, opt);
		if (p < 0)
			return fail(opt, p);
	} else {
		/* No pin by that name, or no names at all: the default */
		p = crumpet_pin(c, name);
		if (p == CRUMPET_ERR_NOT_FOUND || p == CRUMPET_ERR_ARG)
			p = crumpet_pin_parse(def);
		else if (p < 0)
			return fail(name, p);
	}
	*pin = p;

	return 0;
}

/* The mode the power pin is used in: the one it was saved or set in, else push-pull */
static void power_pin_mode(void)
{
	struct crumpet_pin_state pins[16];
	struct crumpet_config cfg;
	int i, n, mode;

	if (crumpet_get_config(c, &cfg) == 1) {
		for (i = 0; i < cfg.npins; i++) {
			mode = cfg.pin[i].mode & 0x0f;
			if (cfg.pin[i].num == power &&
			    (mode == CRUMPET_PIN_OUT ||
			     mode == CRUMPET_PIN_OUT_OD)) {
				power_mode = mode;
				return;
			}
		}
	}
	n = crumpet_pin_list(c, pins, 16);
	for (i = 0; i < n && i < 16; i++) {
		if (pins[i].pin == power &&
		    (pins[i].mode == CRUMPET_PIN_OUT ||
		     pins[i].mode == CRUMPET_PIN_OUT_OD))
			power_mode = pins[i].mode;
	}
}

/* Two wires on one pin, or one on the UART's */
static int clash(void)
{
	const int wires[] = { power, reset, emubrk };
	const char *what[] = { "power", "reset", "emubrk" };
	char name[8];
	int i, j;

	for (i = 0; i < 3; i++) {
		if (wires[i] < 0)
			continue;
		if (wires[i] == UART_TX || wires[i] == UART_RX) {
			fprintf(stderr,
				"crumpet: %s on %s, which is the UART's\n",
				what[i], crumpet_pin_name(wires[i], name));
			return -1;
		}
		for (j = i + 1; j < 3; j++) {
			if (wires[i] == wires[j]) {
				fprintf(stderr,
					"crumpet: %s and %s are both on %s\n",
					what[i], what[j],
					crumpet_pin_name(wires[i], name));
				return -1;
			}
		}
	}

	return 0;
}

static void on_signal(int sig)
{
	/*
	 * Ctrl-C is the only way out of some loops: give the crumpet's serial
	 * port back (its lock and modem hold) before going. Not strictly
	 * async-signal-safe, but the process is on its way out either way.
	 */
	if (!closing) {
		closing = 1;
		crumpet_target_close();
	}
	signal(sig, SIG_DFL);
	raise(sig);
}

static const char *pin_text(int pin, char buf[8])
{
	return pin < 0 ? "none" : crumpet_pin_name(pin, buf);
}

static int open_target(const char *board,
		       const struct crumpet_target_pins *pins)
{
	char power_pin[32], tty[64] = "?", a[8], b[8], d[8];
	const char *power_opt = pins->power, *colon;
	int err;

	err = crumpet_open(&c, board);
	if (err)
		return fail("open", -1);

	/* --power=PB3:0 for a switch that turns the board on at 0 */
	colon = power_opt ? strchr(power_opt, ':') : NULL;
	if (colon) {
		if (strcmp(colon + 1, "0") && strcmp(colon + 1, "1")) {
			fprintf(stderr,
				"crumpet: power level %s: want 0 or 1\n",
				colon + 1);
			goto fail;
		}
		if ((size_t) (colon - power_opt) >= sizeof(power_pin)) {
			fprintf(stderr, "crumpet: power pin %s: too long\n",
				power_opt);
			goto fail;
		}
		snprintf(power_pin, sizeof(power_pin), "%.*s",
			 (int) (colon - power_opt), power_opt);
		power_opt = power_pin;
		power_on = colon[1] == '1';
	}
	if (resolve(power_opt, "power", DEFAULT_POWER, &power) ||
	    resolve(pins->reset, "reset", DEFAULT_RESET, &reset) ||
	    resolve(pins->emubrk, "emubrk", DEFAULT_EMUBRK, &emubrk) || clash())
		goto fail;
	if (power >= 0)
		power_pin_mode();

	err = crumpet_serial_open(c, UART_PORT, &serial);
	if (err) {
		fail("serial port", err);
		goto fail;
	}
	signal(SIGINT, on_signal);
	signal(SIGTERM, on_signal);
	signal(SIGHUP, on_signal);
	signal(SIGQUIT, on_signal);

	crumpet_tty(c, UART_PORT, tty, sizeof(tty));
	printf("crumpet %s: serial %s, power %s", crumpet_path(c), tty,
	       pin_text(power, a));
	if (power >= 0)
		printf(" (on at %d)", power_on);
	printf(", reset %s, emubrk %s\n", pin_text(reset, b),
	       pin_text(emubrk, d));
	if (emubrk < 0)
		printf("crumpet: EMUBRK is not driven, it has to be strapped low for bootstrap mode\n");

	return crumpet_serial_fd(serial);
fail:
	crumpet_close(c);
	c = NULL;

	return -1;
}

/*
 * The UART on at baud (0: as it is), 8N1, or off; no flow control either
 * way, as nothing on the board answers CTS
 */
static int uart(unsigned int baud, bool on)
{
	struct crumpet_uart u;
	int err;

	err = crumpet_get_uart(c, UART_PORT, &u);
	if (err)
		return err;
	if (baud) {
		u.baud = baud;
		u.stop = 0;
		u.parity = 0;
		u.bits = 8;
	}
	u.flags &= ~CRUMPET_UART_FLOW;
	if (on)
		u.flags |= CRUMPET_UART_ENABLE;
	else
		u.flags &= ~CRUMPET_UART_ENABLE;

	return crumpet_set_uart(c, UART_PORT, &u);
}

static bool set_baud(unsigned int baud)
{
	int err = uart(baud, true);

	if (err) {
		fail("setting the baud rate", err);
		return false;
	}

	return true;
}

static bool set_emubrk(bool low)
{
	int err;

	if (emubrk < 0)
		return true;
	if (low) {
		err = crumpet_pin_mode(c, emubrk, CRUMPET_PIN_OUT_OD, 0);
		emubrk_driven = !err;
	} else
		err = crumpet_pin_set(c, emubrk, 1);
	if (err) {
		fail("EMUBRK", err);
		return false;
	}

	return true;
}

static void step(struct crumpet_step *steps, int *n, int *total, int pin,
		 int level, int ms)
{
	steps[*n] = (struct crumpet_step) { (uint8_t) pin, (uint8_t) level,
					    (uint16_t) ms };
	(*n)++;
	*total += ms;
}

/* Once RESET is let go, wait for it to read high: the board may hold it */
static void wait_reset_high(void)
{
	int ms, level;

	for (ms = 0; ms < RESET_RISE_MS; ms += 10) {
		level = crumpet_pin_get(c, reset);
		if (level == 1)
			return;
		if (level < 0) {
			fail("reading RESET", level);
			return;
		}
		sleep_ms(10);
	}
	fprintf(stderr,
		"crumpet: RESET still low %d ms after letting go of it\n",
		RESET_RISE_MS);
}

/*
 * One sequence on the crumpet, so USB latency cannot stretch or squeeze
 * it: EMUBRK and RESET low, the power off and on again, RESET let go.
 * EMUBRK is let go only once RESET has really gone high, so the chip sees
 * it low coming out of reset however long the board holds RESET itself.
 * The UART is off meanwhile: its TX idles high and would feed the
 * unpowered board through its RX pin.
 */
static int bootstrap(void)
{
	struct crumpet_step steps[CRUMPET_SEQ_MAX_STEPS];
	int n = 0, total = 0, err = 0;
	bool uart_off = false;

	if (power < 0 && reset < 0)
		return 1;

	if (power >= 0) {
		err = uart(0, false);
		if (err) {
			fail("turning the UART off", err);
			return -1;
		}
		uart_off = true;
	}

	/* Outputs first, as a sequence wants them; open drain lets go at 1 */
	if (emubrk >= 0) {
		err = crumpet_pin_mode(c, emubrk, CRUMPET_PIN_OUT_OD, 1);
		emubrk_driven = !err;
	}
	if (!err && reset >= 0)
		err = crumpet_pin_mode(c, reset, CRUMPET_PIN_OUT_OD, 1);
	/* Off at once rather than a moment on: the cycle starts with off anyway */
	if (!err && power >= 0)
		err = crumpet_pin_mode(c, power, power_mode, !power_on);
	if (err) {
		fail("setting up the pins", err);
		goto fail;
	}

	if (emubrk >= 0)
		step(steps, &n, &total, emubrk, 0, 0);
	if (reset >= 0)
		step(steps, &n, &total, reset, 0, power >= 0 ? 0 : RESET_MS);
	if (power >= 0) {
		step(steps, &n, &total, power, !power_on, POWER_OFF_MS);
		step(steps, &n, &total, power, power_on,
		     reset >= 0 ? POWER_UP_MS : EMUBRK_BLIND_MS);
	}
	if (reset >= 0)
		step(steps, &n, &total, reset, 1, 0);

	err = crumpet_seq(c, steps, n);
	if (err) {
		fail("resetting the board", err);
		goto fail;
	}
	sleep_ms(total + 20);
	if (reset >= 0)
		wait_reset_high();
	sleep_ms(EMUBRK_HOLD_MS);
	if (!set_emubrk(false))
		goto fail;
	if (power >= 0 && !set_baud(19200))
		goto fail;

	return 0;
fail:
	/* Not the crumpet's serial port left swallowing everything */
	if (uart_off)
		uart(0, true);
	if (power >= 0)
		fprintf(stderr, "crumpet: the board may be left powered off\n");

	return -1;
}

static void close_target(void)
{
	/* Never left low: the board would come up in bootstrap mode ever after */
	if (c && emubrk_driven)
		crumpet_pin_set(c, emubrk, 1);
	emubrk_driven = false;
	if (serial)
		crumpet_serial_close(serial);
	serial = NULL;
	crumpet_close(c);
	c = NULL;
}

/* The ways in, each with signals held while it talks to the crumpet */

int crumpet_target_open(const char *board,
			const struct crumpet_target_pins *pins)
{
	sigset_t old;
	int fd;

	hold_signals(&old);
	fd = open_target(board, pins);
	release_signals(&old);

	return fd;
}

bool crumpet_target_baud(unsigned int baud)
{
	sigset_t old;
	bool ok;

	hold_signals(&old);
	ok = set_baud(baud);
	release_signals(&old);

	return ok;
}

bool crumpet_target_emubrk(bool low)
{
	sigset_t old;
	bool ok;

	hold_signals(&old);
	ok = set_emubrk(low);
	release_signals(&old);

	return ok;
}

int crumpet_target_bootstrap(void)
{
	sigset_t old;
	int ret;

	hold_signals(&old);
	ret = bootstrap();
	release_signals(&old);

	return ret;
}

void crumpet_target_close(void)
{
	sigset_t old;

	hold_signals(&old);
	close_target();
	release_signals(&old);
}
