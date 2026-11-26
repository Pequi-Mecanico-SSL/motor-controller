/* bootloader: first 8 KB of flash; last 16 bytes hold bl_info for the app */
MEMORY
{
  FLASH  (rx)  : ORIGIN = 0x08000000, LENGTH = 8K - 16
  BLINFO (r)   : ORIGIN = 0x08001FF0, LENGTH = 16
  RAM    (rwx) : ORIGIN = 0x20000010, LENGTH = 32K - 16  /* 0x20000000: boot magic */
}
_estack = 0x20008000;

SECTIONS
{
  .isr_vector : { KEEP(*(.isr_vector)) } > FLASH
  .text : { *(.text*) *(.rodata*) . = ALIGN(4); } > FLASH
  .blinfo : { KEEP(*(.blinfo)) } > BLINFO
  _sidata = LOADADDR(.data);
  .data : { _sdata = .; *(.data*) . = ALIGN(4); _edata = .; } > RAM AT > FLASH
  .bss (NOLOAD) : { _sbss = .; *(.bss*) *(COMMON) . = ALIGN(4); _ebss = .; } > RAM
  /DISCARD/ : { *(.ARM.exidx*) *(.comment) }
}
