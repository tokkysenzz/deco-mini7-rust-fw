INCLUDE memory.x

ENTRY(_start)

SECTIONS
{
  .vector_table ORIGIN(IVT_FLASH) :
  {
    KEEP(*(.ebase));
    . = 0x9D006100;
    KEEP(*(.vec_cache_err));
    . = 0x9D006180;
    KEEP(*(.vec_general));
    . = 0x9D006200;
    KEEP(*(.ivt));
  } > IVT_FLASH

  .reset ORIGIN(APP_FLASH) :
  {
    KEEP(*(.text.reset));
  } > APP_FLASH

  .text : ALIGN(4)
  {
    *(.text .text.*);
    . = ALIGN(4);
  } > APP_FLASH

  .rodata : ALIGN(4)
  {
    *(.rodata .rodata.*);
    . = ALIGN(4);
  } > APP_FLASH

  .data : ALIGN(4)
  {
    _sdata = .;
    *(.sdata .sdata.* .data .data.*);
    . = ALIGN(4);
    _edata = .;
  } > RAM AT > APP_FLASH

  _sidata = LOADADDR(.data);

  .bss (NOLOAD) : ALIGN(4)
  {
    _sbss = .;
    *(.sbss .sbss.* .bss .bss.* COMMON);
    . = ALIGN(4);
    _ebss = .;
  } > RAM

  /* 512-byte aligned USB Buffer Descriptor Table at non-zero physical RAM 0x00000800 */
  .usb_bdt 0xA0000800 (NOLOAD) : ALIGN(512)
  {
    _susb_bdt = .;
    KEEP(*(.usb_bdt .usb_bdt.*));
    . = ALIGN(4);
    _eusb_bdt = .;
  } > RAM

  /DISCARD/ :
  {
    *(.got .got.*);
    *(.MIPS.abiflags);
    *(.reginfo);
    *(.gnu.attributes);
    *(.comment);
    *(.eh_frame);
    *(.eh_frame_hdr);
  }

  ASSERT((_susb_bdt & 0x1FF) == 0, "USB BDT must be 512-byte aligned")
  ASSERT(_ebss <= _susb_bdt, ".bss overflows into .usb_bdt at 0xA0000800")
  ASSERT(_eusb_bdt <= 0xA0003800, "SRAM usage exceeds safe 14 KiB stack threshold")
  ASSERT(LOADADDR(.data) + SIZEOF(.data) <= 0x9D01E000, "App overflows into DFU magic page 0x9D01E000")
}
