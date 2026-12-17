ENTRY(process_can)
SECTIONS {
  . = 0x100000;
  .text : { *(.text*) }
  .rodata : { *(.rodata*) }
  . = 0x20000000;
  .data : { *(.data*) *(.itcmram*) *(.safety*) }
  .bss : { *(.bss*) *(COMMON) }
}
