/* QEMU mps2: code at 0, data and stack in the SRAM at 0x20000000 (the ELF loader fills .data, nothing to copy) */
MEMORY { CODE (rx) : ORIGIN = 0x00000000, LENGTH = 4M   RAM (rwx) : ORIGIN = 0x20000000, LENGTH = 4M }
_stack_top = ORIGIN(RAM) + LENGTH(RAM);
ENTRY(_start)
SECTIONS
{
  .vectors 0 : { KEEP(*(.vectors)) } > CODE
  .text : { *(.text*) KEEP(*(.init)) KEEP(*(.fini)) *(.rodata*) } > CODE
  .ARM.exidx : { __exidx_start = .; *(.ARM.exidx* .ARM.extab*) __exidx_end = .; } > CODE
  .init_array : { PROVIDE_HIDDEN(__preinit_array_start = .); KEEP(*(.preinit_array*)) PROVIDE_HIDDEN(__preinit_array_end = .);
                  PROVIDE_HIDDEN(__init_array_start = .); KEEP(*(SORT(.init_array.*))) KEEP(*(.init_array)) PROVIDE_HIDDEN(__init_array_end = .);
                  PROVIDE_HIDDEN(__fini_array_start = .); KEEP(*(.fini_array*)) PROVIDE_HIDDEN(__fini_array_end = .); } > CODE
  .data : { *(.data*) } > RAM
  .bss (NOLOAD) : { __bss_start__ = .; *(.bss*) *(COMMON) *(.noinit*) __bss_end__ = .; . = ALIGN(8); end = .; __end__ = .; } > RAM
}
