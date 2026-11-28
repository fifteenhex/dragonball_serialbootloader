/*
 * On-board memory test, run from SDRAM.
 *
 * The host patches the range into the header, loads this anywhere outside
 * it (it is position independent) and runs it. It reports on UART1, in
 * binary:
 *
 *   'S' sp              started; sp is the bootloader's stack pointer
 *   'T' n               test n begins
 *   '.'                 another 256K done (tests 4 and 5)
 *   'F' n addr exp got  test n failed: the long at addr (4 bytes each,
 *                       big endian) read got where exp was written
 *   'P'                 every test passed
 *   'E'                 the end, back to the bootloader
 *
 * and stops at the first failure. The tests:
 *
 *   1 data bus: walking ones and zeros in the first long
 *   2 byte lanes: byte and word writes and reads in the first 1K
 *   3 address bus: a distinct value at every power of two offset, so a
 *     stuck or shorted address line makes two of them the same cell
 *   4 every long holds its own address
 *   5 every long holds its address inverted, so between 4 and 5 every bit
 *     of every cell has held both 0 and 1
 *
 * Every register is saved first and put back before jumping to the
 * bootloader's loop (see BOOTLOADER_LOOP), and nothing here uses the
 * stack. A1 is stored at an absolute address the host patches into the
 * two instructions that store and load it (their offsets are in the
 * header), so the test stays position independent.
 */

#include "uart.h"
#include "bootloader.h"

#define CHUNK		0x40000		/* bytes per progress dot */

/* d0 out of UART1, once its FIFO has room (UTX bit 13: bit 5 of the high byte) */
.macro putc
.Lputc\@:
	btst.b	#5, UTX1
	jeq	.Lputc\@
	move.b	%d0, UTX1 + 1
.endm

.macro putchar c
	moveq	#\c, %d0
	putc
.endm

/* reg out, most significant byte first; uses d0-d2 */
.macro putlong reg
	move.l	\reg, %d1
	moveq	#3, %d2
.Lputlong\@:
	rol.l	#8, %d1
	move.b	%d1, %d0
	putc
	dbra	%d2, .Lputlong\@
.endm

.macro test n
	moveq	#\n, %d7
	putchar	'T'
	move.b	%d7, %d0
	putc
.endm

/* a2 = a5 + CHUNK, or a6 if that is nearer: where the next dot goes */
.macro chunk
	move.l	%a5, %d0
	add.l	#CHUNK, %d0
	cmp.l	%a6, %d0
	jls	.Lchunk\@
	move.l	%a6, %d0
.Lchunk\@:
	movea.l	%d0, %a2
.endm

/* the long at a5 should read value */
.macro expect value
	move.l	#\value, %d3
	move.l	(%a5), %d4
	cmp.l	%d3, %d4
	jne	fail
.endm

/* the byte at a5 + offset should read value */
.macro expectb offset, value
	move.l	#\value, %d3
	moveq	#0, %d4
	move.b	\offset(%a5), %d4
	cmp.l	%d3, %d4
	jne	fail
.endm

	.text
	.globl	_start
_start:
	bra.w	main
start:	.long	0xaaaaaaaa	/* first byte to test, long aligned */
end:	.long	0xaaaaaaaa	/* one past the last, long aligned, start + 8 at least */
	.word	storea1 + 2 - _start	/* where a1save's address goes */
	.word	loada1 + 2 - _start
a1save:	.long	0
save:	.space	15 * 4

main:
storea1:
	move.l	%a1, 0xaaaaaaaa		/* a1save, patched */
	lea	save(%pc), %a1
	movem.l	%d0-%d7/%a0-%a6, (%a1)
	move.l	start(%pc), %a3
	move.l	end(%pc), %a6
	putchar	'S'
	putlong	%sp

	/* 1: data bus, with something else driven between write and read */
	test	1
	movea.l	%a3, %a5
	moveq	#1, %d5
1:	move.l	%d5, %d3
	move.l	%d3, (%a5)
	not.l	%d3
	move.l	%d3, 4(%a5)
	not.l	%d3
	move.l	(%a5), %d4
	cmp.l	%d3, %d4
	jne	fail
	not.l	%d3
	move.l	%d3, (%a5)
	move.l	%d5, 4(%a5)
	move.l	(%a5), %d4
	cmp.l	%d3, %d4
	jne	fail
	add.l	%d5, %d5
	jne	1b

	/* 2: byte lanes, in both orders, then words */
	test	2
	movea.l	%a3, %a5
	lea	1024(%a3), %a2
	cmpa.l	%a6, %a2
	jls	1f
	movea.l	%a6, %a2
1:	clr.l	(%a5)
	move.b	#0xa5, (%a5)
	expect	0xa5000000
	move.b	#0x5a, 1(%a5)
	expect	0xa55a0000
	move.b	#0xc3, 2(%a5)
	expect	0xa55ac300
	move.b	#0x3c, 3(%a5)
	expect	0xa55ac33c
	expectb	0, 0xa5
	expectb	1, 0x5a
	expectb	2, 0xc3
	expectb	3, 0x3c
	clr.l	(%a5)
	move.b	#0xa5, 3(%a5)
	expect	0x000000a5
	move.b	#0x5a, 2(%a5)
	expect	0x00005aa5
	move.b	#0xc3, 1(%a5)
	expect	0x00c35aa5
	move.b	#0x3c, (%a5)
	expect	0x3cc35aa5
	clr.l	(%a5)
	move.w	#0x1234, 2(%a5)
	expect	0x00001234
	move.w	#0x5678, (%a5)
	expect	0x56781234
	addq.l	#4, %a5
	cmpa.l	%a2, %a5
	jcs	1b

	/* 3: address bus, ~offset at offset 0 and every power of two */
	test	3
	move.l	%a6, %d5
	sub.l	%a3, %d5
	moveq	#-1, %d3
	move.l	%d3, (%a3)
	moveq	#4, %d2
1:	cmp.l	%d5, %d2
	jcc	2f
	move.l	%d2, %d3
	not.l	%d3
	move.l	%d3, (%a3, %d2.l)
	add.l	%d2, %d2
	jra	1b
2:	moveq	#0, %d2
3:	lea	(%a3, %d2.l), %a5
	move.l	%d2, %d3
	not.l	%d3
	move.l	(%a5), %d4
	cmp.l	%d3, %d4
	jne	fail
	tst.l	%d2
	jne	4f
	moveq	#2, %d2
4:	add.l	%d2, %d2
	cmp.l	%d5, %d2
	jcs	3b

	/* 4: every long its own address */
	test	4
	movea.l	%a3, %a5
1:	chunk
2:	move.l	%a5, (%a5)+
	cmpa.l	%a2, %a5
	jne	2b
	putchar	'.'
	cmpa.l	%a6, %a5
	jne	1b
	movea.l	%a3, %a5
1:	chunk
2:	move.l	%a5, %d3
	move.l	(%a5), %d4
	cmp.l	%d3, %d4
	jne	fail
	addq.l	#4, %a5
	cmpa.l	%a2, %a5
	jne	2b
	putchar	'.'
	cmpa.l	%a6, %a5
	jne	1b

	/* 5: every long its address inverted */
	test	5
	movea.l	%a3, %a5
1:	chunk
2:	move.l	%a5, %d3
	not.l	%d3
	move.l	%d3, (%a5)+
	cmpa.l	%a2, %a5
	jne	2b
	putchar	'.'
	cmpa.l	%a6, %a5
	jne	1b
	movea.l	%a3, %a5
1:	chunk
2:	move.l	%a5, %d3
	not.l	%d3
	move.l	(%a5), %d4
	cmp.l	%d3, %d4
	jne	fail
	addq.l	#4, %a5
	cmpa.l	%a2, %a5
	jne	2b
	putchar	'.'
	cmpa.l	%a6, %a5
	jne	1b

	putchar	'P'
	jra	done

	/* d7 the test, a5 where, d3 what was written, d4 what was read */
fail:
	putchar	'F'
	move.b	%d7, %d0
	putc
	putlong	%a5
	putlong	%d3
	putlong	%d4

done:
	putchar	'E'
	/* all of it sent before the bootloader talks again (UTX bit 15) */
1:	btst.b	#7, UTX1
	jeq	1b
	lea	save(%pc), %a1
	movem.l	(%a1), %d0-%d7/%a0-%a6
loada1:
	movea.l	0xaaaaaaaa, %a1		/* a1save, patched */
	jmp	BOOTLOADER_LOOP
