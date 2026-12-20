//! Minimal Stage-0 silicon proof-of-life firmware (`mini7_rust_m0_alive`):
//! Zero USB code; uses the exact same `link.x` and `arch.rs`, waits 1.5 s via Timer4,
//! then writes `0x1212` to `0x1D01E000` and jumps to `0xBFC00000` to re-enter DFU (`28BD:1227`).

#![no_std]
#![no_main]

use mini7_fw::board::{delay_us_t4, hw_safe_init, reboot_to_dfu};

#[unsafe(no_mangle)]
pub extern "C" fn rust_main() -> ! {
    hw_safe_init();
    delay_us_t4(1_500_000);
    reboot_to_dfu();
}
