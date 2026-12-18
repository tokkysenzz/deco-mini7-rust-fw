MEMORY
{
  /* Vector table + EBASE exceptions: 0x9D006000..0x9D006FFF (4 KiB) */
  IVT_FLASH (rx)  : ORIGIN = 0x9D006000, LENGTH = 0x00001000
  /* Application Flash: 0x9D007000..0x9D01DFFF (94 KiB).
   * Last 4 KiB page 0x9D01E000..0x9D01EFFF is kept erased (0xFF) for bootloader DFU magic (0x1212). */
  APP_FLASH (rx)  : ORIGIN = 0x9D007000, LENGTH = 0x00017000
  /* 16 KiB SRAM in uncached KSEG1 (physical 0x00000000..0x00003FFF) */
  RAM       (rwx) : ORIGIN = 0xA0000000, LENGTH = 0x00004000
}

_ebase_address = 0x9D006000;
_stack_top = 0xA0003FF8;
