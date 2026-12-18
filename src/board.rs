//! Shared board-level hardware init, Timer4 delays, and DFU NVM reboot helper.

use crate::arch::{disable_interrupts, jump_to_bootloader};
use crate::hw_tables::{X_COILS_DISABLED, Y_COILS_DISABLED};
use crate::regs::{
    NVMADDR, NVMCON, NVMDATA, NVMKEY, OC1, OC3, PORTB, PORTC, PORTD, PORTE, PORTF, PORTG,
    RegBlock, TIMER2, TIMER3, TIMER4, TIMER5, U1CON, U1MODE, U1PWRC, reg_write,
};

const NVM_DFU_PAGE_PHYS: u32 = 0x1D01_E000;
const DFU_MAGIC_WORD: u32 = 0x0000_1212;
const DMACON: RegBlock = RegBlock(0xBF88_3000);

/// Configures GPIO safely matching stock pin directions with coil TX & multiplexers disabled,
/// and starts Timer4 as a free-running 1.000 ms @ 60 MHz PBCLK timebase.
pub fn hw_safe_init() {
    // 1. Keep carrier PWM & helper timers off cleanly
    OC1.con().write(0);
    OC3.con().write(0);
    TIMER2.con().write(0);
    TIMER3.con().write(0);
    TIMER5.con().write(0);

    // 2. Start from stock digital-input baseline (0x9D00C944)
    PORTB.tris().set(0xFFFF);
    PORTC.tris().set(0xFFFF);
    PORTD.tris().set(0xFFFF);
    PORTE.tris().set(0xFFFF);
    PORTF.tris().set(0xFFFF);
    PORTG.tris().set(0xFFFF);

    PORTB.ansel().clr(0xFFFF);
    PORTC.ansel().clr(0xFFFF);
    PORTD.ansel().clr(0xFFFF);
    PORTE.ansel().clr(0xFFFF);
    PORTF.ansel().clr(0xFFFF);
    PORTG.ansel().clr(0xFFFF);

    // 3. Express keys & board pull-ups
    PORTB.cnpu().write(0x0003);
    PORTC.cnpu().write(0x0000);
    PORTD.cnpu().write(0x0700);
    PORTE.cnpu().write(0x003F); // RE0..RE5 keys K3..K8
    PORTF.cnpu().write(0x0003); // RF0..RF1 keys K1..K2
    PORTG.cnpu().write(0x0300);

    // 4. Configure output pins with TX & muxes strictly disabled
    PORTB.lat().clr(0xFFFF); // Also sets RB2 = 0
    PORTB.lat().set(u32::from(X_COILS_DISABLED) << 8);
    PORTB.tris().clr(0xFFC4); // RB15..RB8, RB7, RB6, RB2

    PORTD.lat().clr(0xFFFF);
    PORTD.lat().set(u32::from(Y_COILS_DISABLED) | 0x0800); // RD5:3=111 (mux off), RD8/9=0, RD11=1
    PORTD.tris().clr(0x0B7F); // RD11, RD9, RD8, RD6..RD0

    PORTF.lat().clr(0x0008); // RF3 = 0
    PORTF.tris().clr(0x0008);

    // RE6 = AN23 analog front-end input (stay input/analog)
    PORTE.tris().set(0x0040);
    PORTE.ansel().set(0x0040);

    // 5. Start Timer4 as exact 60_000-tick (1.000000 ms, 0 mod 4) @ 60 MHz PBCLK timebase (PR4 = 59_999)
    TIMER4.con().write(0);
    TIMER4.tmr().write(0);
    TIMER4.pr().write(60_000 - 1);
    TIMER4.con().set(0x8000);
}

/// Blocking microsecond delay using Timer4 (`PR4 = 59_999` -> exact 60_000-tick / 1.000 ms rollover @ 60 MHz).
pub fn delay_us_t4(mut us: u32) {
    while us > 0 {
        let step = us.min(500);
        let cycles = step * 60;
        let start = TIMER4.tmr().read();
        loop {
            let now = TIMER4.tmr().read();
            let diff = if now >= start {
                now - start
            } else {
                now + (60_000 - start)
            };
            if diff >= cycles {
                break;
            }
        }
        us -= step;
    }
}

/// Executes a PIC32MX NVM operation (`0x4004` Page Erase or `0x4001` Word Program) cleanly.
unsafe fn nvm_exec(nvmop: u32) {
    let ie = disable_interrupts();
    let dma_was_on = (DMACON.read() & 0x1000) == 0;
    if dma_was_on {
        DMACON.set(0x1000);
        while (DMACON.read() & 0x0800) != 0 {}
    }

    NVMCON.write(0x4000 | (nvmop & 0x000F));

    // LVD / regulator charge settle delay (~10 us @ 60 MHz)
    delay_us_t4(10);

    unsafe {
        core::arch::asm!(
            ".set push",
            ".set noreorder",
            ".set noat",
            "sw  {k1}, 0({nvmkey})",
            "sw  {k2}, 0({nvmkey})",
            "sw  {wr}, 0({nvmcon_set})",
            ".set pop",
            nvmkey = in(reg) NVMKEY,
            nvmcon_set = in(reg) (NVMCON.0 + 0x08),
            k1 = in(reg) 0xAA99_6655u32,
            k2 = in(reg) 0x5566_99AAu32,
            wr = in(reg) 0x8000u32,
        );
    }

    while (NVMCON.read() & 0x8000) != 0 {}
    NVMCON.clr(0x4000);

    if dma_was_on {
        DMACON.clr(0x1000);
    }
    let _ = ie;
}

/// Writes DFU magic `0x0000_1212` to `0x1D01_E000` and reboots into the bootloader (`0xBFC0_0000`).
pub fn reboot_to_dfu() -> ! {
    let _ = disable_interrupts();
    U1MODE.clr(0x8000); // Disable UART1 matching stock 0x9D007B2C
    U1CON.clr_bits(0x0001); // Detach USB D+ pull-up cleanly (RMW)
    U1PWRC.clr_bits(0x0001); // Clear USBPWR matching stock 0x9D015808 (RMW)

    unsafe {
        reg_write(NVMADDR, NVM_DFU_PAGE_PHYS);
        nvm_exec(0x0004); // Page erase

        reg_write(NVMADDR, NVM_DFU_PAGE_PHYS);
        reg_write(NVMDATA, DFU_MAGIC_WORD);
        nvm_exec(0x0001); // Word program

        jump_to_bootloader();
    }
}
