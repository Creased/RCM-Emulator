ENTRY(_start)
PHDRS {
    code PT_LOAD FLAGS(5);
    state PT_LOAD FLAGS(6);
}
SECTIONS {
    . = 0xA0000000;
    .text : { KEEP(*(.text.start)) *(.text*) } :code
    .rodata : { *(.rodata*) } :code
    . = ALIGN(4096);
    .data : { *(.data*) } :state
    .bss : { *(.bss*) *(COMMON) } :state
    /DISCARD/ : { *(.comment) *(.note*) *(.eh_frame*) }
}
