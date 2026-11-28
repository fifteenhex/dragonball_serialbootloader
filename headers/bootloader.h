/*
 * MC68VZ328 bootstrap mode (MC68VZ328 User's Manual, chapter 17)
 */
#ifndef BOOTLOADER_H
#define BOOTLOADER_H

/* 32-byte instruction buffer, run with an execution b-record */
#define INSTRUCTIONBUFFER	0xFFFFFFC0
#define INSTRUCTIONBUFFERSZ	32

/*
 * Code the bootloader runs goes back to it with jmp BOOTLOADER_LOOP. The
 * bootloader keeps its state in D0-D6, A0 and A1 (the manual lists only
 * D0-D6 and A0), which must be as they were.
 */
#define BOOTLOADER_LOOP		0xFFFFFF5A

#endif
