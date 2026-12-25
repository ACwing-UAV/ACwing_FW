/* ACwing FC on the STM32H743VI / ZI (2 MB of flash). See bsp/mem.h for which DMA reaches which memory.
 *
 * FLASH: until there is a bootloader the image starts at 0x08000000. Its length is already the one of an image in the
 * layout with MCUboot (app/flash_map.h, checked by Tests/check_flash_map.py): what links now will fit its slot. */
ENTRY(Reset_Handler)

MEMORY
{
  FLASH   (rx)  : ORIGIN = 0x08000000, LENGTH = 636K
  DTCM    (rw)  : ORIGIN = 0x20000000, LENGTH = 128K
  AXI     (rw)  : ORIGIN = 0x24000000, LENGTH = 480K
  AXI_NC  (rw)  : ORIGIN = 0x24078000, LENGTH = 32K
  D2      (rw)  : ORIGIN = 0x30000000, LENGTH = 288K
  D3      (rw)  : ORIGIN = 0x38000000, LENGTH = 64K
}

_main_stack = 4K;      /* start-up and interrupts; the tasks have their own */

SECTIONS
{
  .isr_vector : { . = ALIGN(1024); KEEP(*(.isr_vector)) . = ALIGN(4); } >FLASH

  .text :
  {
    *(.text .text*) *(.glue_7) *(.glue_7t) *(.eh_frame)
    KEEP(*(.init)) KEEP(*(.fini))
    . = ALIGN(4); _etext = .;
  } >FLASH

  .rodata : { . = ALIGN(4); *(.rodata .rodata*) . = ALIGN(4); } >FLASH
  .ARM.extab : { *(.ARM.extab* .gnu.linkonce.armextab.*) } >FLASH
  .ARM : { __exidx_start = .; *(.ARM.exidx*) __exidx_end = .; } >FLASH
  .init_arrays :
  {
    . = ALIGN(4);
    PROVIDE_HIDDEN(__preinit_array_start = .); KEEP(*(.preinit_array*)) PROVIDE_HIDDEN(__preinit_array_end = .);
    PROVIDE_HIDDEN(__init_array_start = .); KEEP(*(SORT(.init_array.*))) KEEP(*(.init_array*)) PROVIDE_HIDDEN(__init_array_end = .);
    PROVIDE_HIDDEN(__fini_array_start = .); KEEP(*(SORT(.fini_array.*))) KEEP(*(.fini_array*)) PROVIDE_HIDDEN(__fini_array_end = .);
  } >FLASH

  /* the main stack is the first thing in DTCM: an overflow leaves the memory and faults, it does not write variables */
  .main_stack (NOLOAD) : { . = . + _main_stack; . = ALIGN(8); _estack = .; } >DTCM

  _sidata = LOADADDR(.data);
  .data : { . = ALIGN(4); _sdata = .; *(.data .data*) . = ALIGN(4); _edata = .; } >DTCM AT> FLASH
  .bss (NOLOAD) :
  {
    . = ALIGN(4); _sbss = .; __bss_start__ = .;
    *(.bss .bss*) *(COMMON)
    . = ALIGN(4); _ebss = .; __bss_end__ = .;
    PROVIDE(end = .);
  } >DTCM

  /* cleared by mem_init() */
  .dma_d2 (NOLOAD)  : { . = ALIGN(32); _sdma_d2 = .;  *(.dma_d2*)  . = ALIGN(32); _edma_d2 = .; } >D2
  .dma_axi (NOLOAD) : { . = ALIGN(32); _sdma_axi = .; *(.dma_axi*) . = ALIGN(32); _edma_axi = .; } >AXI_NC
  .dma_d3 (NOLOAD)  : { . = ALIGN(32); _sdma_d3 = .;  *(.dma_d3*)  . = ALIGN(32); _edma_d3 = .; } >D3

}
