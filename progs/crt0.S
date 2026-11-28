/*
 * Entry and exit for the programs the host runs on the board.
 *
 * The bootloader keeps its state in D0-D6, A0 and A1 (the manual lists
 * only D0-D6 and A0), so every register is saved first and put back
 * before jumping to its loop. A1 is stored at an absolute address the
 * host patches into the store and the load (prog_patch()), as saving it
 * anywhere else first needs a register. The program runs on a stack of
 * its own, above its BSS, and main() gets the parameters. When it
 * returns, 'E' goes out on UART1.
 */

#include "uart.h"
#include "bootloader.h"
#include "boardprog.h"

	.section .text.entry, "ax"
	.globl	_start
_start:
	bra.w	entry
	.word	storea1 + 2 - _start
	.word	loada1 + 2 - _start
	.ascii	PROG_NAME
	.long	_prog_end
a1save:	.long	0
	.globl	prog_params
prog_params:
	.space	4 * PROG_NPARAMS
save:	.space	15 * 4
	.globl	prog_oldsp
prog_oldsp:
	.long	0

entry:
storea1:
	move.l	%a1, 0xaaaaaaaa		/* a1save, patched */
	lea	save(%pc), %a1
	movem.l	%d0-%d7/%a0-%a6, (%a1)
	lea	prog_oldsp(%pc), %a1
	move.l	%sp, (%a1)
	lea	_stack_top(%pc), %sp

	lea	__bss_start(%pc), %a0
	lea	__bss_end(%pc), %a1
1:	cmpa.l	%a1, %a0
	jcc	2f
	clr.b	(%a0)+
	jra	1b
2:
	pea	prog_params(%pc)
	jbsr	main
	addq.l	#4, %sp

	/* 'E', all of it sent before the bootloader talks again (UTX bit 15) */
3:	btst.b	#5, UTX1
	jeq	3b
	move.b	#'E', UTX1 + 1
4:	btst.b	#7, UTX1
	jeq	4b

	move.l	prog_oldsp(%pc), %sp
	lea	save(%pc), %a1
	movem.l	(%a1), %d0-%d7/%a0-%a6
loada1:
	movea.l	0xaaaaaaaa, %a1		/* a1save, patched */
	jmp	BOOTLOADER_LOOP

	.section .note.GNU-stack, "", %progbits
