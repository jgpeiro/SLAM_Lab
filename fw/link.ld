/* 56 KB of RAM at 0: code, read-only data, data, bss, stack (the Makefile checks that 1.5 KB are left) */
MEMORY { RAM (rwx) : ORIGIN = 0x00000000, LENGTH = 56K }
SECTIONS {
    .text : { *(.text.start) *(.text*) } > RAM
    .rodata : { *(.rodata*) *(.srodata*) } > RAM
    .data : { __global_pointer$ = . + 0x800; *(.sdata*) *(.data*) } > RAM
    .bss (NOLOAD) : { _bss_start = .; *(.sbss*) *(.bss*) *(COMMON) . = ALIGN(4); _bss_end = .; } > RAM
    _stack_top = ORIGIN(RAM) + LENGTH(RAM);
}
