/* The programs the host runs on the board: linked at 0, position independent */
OUTPUT_ARCH(m68k)
ENTRY(_start)

STACK_SIZE = 1024;

SECTIONS
{
	. = 0;
	.text : {
		KEEP(*(.text.entry))
		*(.text .text.*)
		*(.rodata .rodata.*)
	}
	.data : {
		*(.data .data.*)
	}
	. = ALIGN(4);
	__bss_start = .;
	.bss : {
		*(.bss .bss.*)
		*(COMMON)
	}
	. = ALIGN(4);
	__bss_end = .;
	. += STACK_SIZE;
	_stack_top = .;
	_prog_end = .;

	/DISCARD/ : {
		*(.comment)
		*(.note*)
		*(.eh_frame*)
		*(.got*)
	}
}
