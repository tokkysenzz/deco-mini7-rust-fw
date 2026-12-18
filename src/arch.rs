//! Low-level PIC32MX230F128H (MIPS32r2 M4K) startup, vector table, and CP0 helpers.

use core::arch::global_asm;

global_asm!(
    r#"
    .set noreorder

    /* EBASE = 0x9D006000: TLB refill offset 0x000 */
    .section .ebase, "ax"
    .global _ebase_stub
_ebase_stub:
    mfc0    $k0, $13, 0
    ext     $k0, $k0, 2, 5
    beqz    $k0, 1f
    nop
2:
    b       2b
    nop
1:
    eret
    nop

    /* EBASE + 0x100: Cache Error offset */
    .section .vec_cache_err, "ax"
_vec_cache_err:
    eret
    nop

    /* EBASE + 0x180: General Exception offset (trampoline required by PIC32 / xppen-tools) */
    .section .vec_general, "ax"
_vec_general:
    j       _general_exception_handler
    nop

    /* EBASE + 0x200: 64 Interrupt Vectors, 32-byte spacing (IntCtl.VS = 1 -> 0x20) */
    .section .ivt, "ax"
    .rept 64
    .p2align 5
    eret
    nop
    .space 24
    .endr

    /* Application entry point at 0x9D007000 (jumped to by bootloader) */
    .section .text.reset, "ax"
    .global _start
_start:
    j       _start_init
    nop

_general_exception_handler:
    mfc0    $k0, $13, 0
    ext     $k0, $k0, 2, 5
    beqz    $k0, 1f
    nop
2:
    b       2b
    nop
1:
    eret
    nop

_start_init:
    /* Set stack pointer to top of 16 KiB uncached SRAM */
    la      $sp, _stack_top

    /* Disable global interrupts during startup */
    di      $zero
    ehb

    /* Clear any pending/enabled bootloader IRQs (Timer5, UART1 RX, USB) before changing EBASE */
    lui     $t0, 0xbf88
    sw      $zero, 0x1060($t0)  /* IEC0 = 0 */
    sw      $zero, 0x1070($t0)  /* IEC1 = 0 */
    sw      $zero, 0x1030($t0)  /* IFS0 = 0 */
    sw      $zero, 0x1040($t0)  /* IFS1 = 0 */

    /* Disable bootloader USB SIE, Timer5, and UART1 immediately so no stale state lingers */
    lui     $t1, 0xbf80
    sw      $zero, 0x0e00($t1)  /* T5CON = 0 */
    sw      $zero, 0x6000($t1)  /* U1MODE (UART1) = 0 */
    sw      $zero, 0x5210($t0)  /* U1IE = 0 */
    sw      $zero, 0x5250($t0)  /* U1CON = 0 */

    /* Clear BMXCON.BMXWSDRM (bit 6 = 0x40) for zero-wait-state SRAM matching stock 0x9D00C924 */
    addiu   $t1, $zero, 0x40
    sw      $t1, 0x2004($t0)    /* BMXCONCLR = 0x40 */

    /* Copy .data from Flash LMA (_sidata) to SRAM (_sdata.._edata) */
    la      $t0, _sidata
    la      $t1, _sdata
    la      $t2, _edata
1:
    beq     $t1, $t2, 2f
    nop
    lw      $t3, 0($t0)
    sw      $t3, 0($t1)
    addiu   $t0, $t0, 4
    j       1b
    addiu   $t1, $t1, 4
2:

    /* Zero .bss (_sbss.._ebss) */
    la      $t1, _sbss
    la      $t2, _ebss
3:
    beq     $t1, $t2, 4f
    nop
    sw      $zero, 0($t1)
    j       3b
    addiu   $t1, $t1, 4
4:

    /* Initialize CP0 timer & vectored interrupt base */
    mtc0    $zero, $9, 0        /* Count = 0 */
    addiu   $t0, $zero, -1
    mtc0    $t0, $11, 0         /* Compare = 0xFFFF_FFFF */

    la      $t0, _ebase_address
    mtc0    $t0, $15, 1         /* EBASE = 0x9D006000 */

    addiu   $t0, $zero, 0x20    /* IntCtl.VS = 1 (32-byte vector spacing) */
    mtc0    $t0, $12, 1

    lui     $t0, 0x0080         /* Cause.IV = 1 (use EBASE + 0x200 for interrupts) */
    mtc0    $t0, $13, 0

    mfc0    $t0, $12, 0         /* Status: clear BEV (22), IPL (15:10), ERL (2), EXL (1), IE (0) */
    lui     $t1, 0xffbf
    ori     $t1, $t1, 0x03f8
    and     $t0, $t0, $t1
    mtc0    $t0, $12, 0
    ehb

    /* Enable multi-vector mode in INTCON (MVEC = bit 12 = 0x1000) */
    lui     $t0, 0xbf88
    addiu   $t1, $zero, 0x1000
    sw      $t1, 0x1008($t0)    /* INTCONSET = 0x1000 */

    /* Enter Rust firmware in KSEG0 (0x9Dxxxxxx) even if bootloader jumped via KSEG1 (0xBD007000) */
    la      $t0, rust_main
    jalr    $t0
    nop

5:
    wait
    b       5b
    nop

    .set reorder
    "#
);

/// Disables interrupts globally and returns the previous CP0 Status value.
#[inline(always)]
pub fn disable_interrupts() -> u32 {
    let status: u32;
    unsafe {
        core::arch::asm!(
            ".set push",
            ".set noat",
            "di {status}",
            "ehb",
            ".set pop",
            status = out(reg) status,
            options(nomem, nostack)
        );
    }
    status
}

/// Restores CP0 Status IE/IPL state previously saved by `disable_interrupts`.
#[allow(dead_code)]
#[inline(always)]
pub fn restore_interrupts(status: u32) {
    if (status & 1) != 0 {
        unsafe {
            core::arch::asm!("ei", "ehb", options(nomem, nostack));
        }
    }
}

/// Converts a KSEG0/KSEG1 virtual address in SRAM/Flash to a 29-bit physical address.
#[inline(always)]
pub const fn virt_to_phys(vaddr: usize) -> u32 {
    (vaddr as u32) & 0x1FFF_FFFF
}

/// Jumps directly to the MIPS reset vector `0xBFC0_0000` (Bootloader entry).
///
/// # Safety
/// Must only be called after disabling USB and peripherals.
#[inline(never)]
pub unsafe fn jump_to_bootloader() -> ! {
    let _ = disable_interrupts();
    unsafe {
        core::arch::asm!(
            "lui $t0, 0xbfc0",
            "jr  $t0",
            "nop",
            options(noreturn)
        );
    }
}
