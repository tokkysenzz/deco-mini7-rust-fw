#![no_std]
#![feature(asm_experimental_arch)]

pub mod arch;
pub mod board;
mod calibration;
mod fine;
pub mod hw_tables;
pub mod motion;
pub mod trace;
pub mod regs;
pub mod scan;
pub mod scan_tables;
pub mod usb;

use core::panic::PanicInfo;

use crate::hw_tables::X_COILS_DISABLED;
use crate::regs::{OC1, PORTB, PORTD, PORTF};

#[panic_handler]
fn panic(_info: &PanicInfo) -> ! {
    OC1.rs().write(0);
    PORTD.lat().set(0x03FF);
    PORTB.lat().set((u32::from(X_COILS_DISABLED) << 8) | 0x0080);
    PORTF.lat().set(0x0008); // RF3 = 1 -> AFE power off
    PORTB.lat().clr(0x0004);
    loop {
        let _ = arch::disable_interrupts();
    }
}
