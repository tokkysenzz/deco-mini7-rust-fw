//! Direct volatile MMIO register definitions for Microchip PIC32MX230F128H.

#![allow(dead_code)]

use core::ptr::{read_volatile, write_volatile};

#[inline(always)]
pub unsafe fn reg_read(addr: usize) -> u32 {
    unsafe { read_volatile(addr as *const u32) }
}

#[inline(always)]
pub unsafe fn reg_write(addr: usize, val: u32) {
    unsafe { write_volatile(addr as *mut u32, val) }
}

/// PIC32MX atomic register block (`REG`, `REG+4 CLR`, `REG+8 SET`, `REG+12 INV`).
#[derive(Copy, Clone)]
pub struct RegBlock(pub usize);

impl RegBlock {
    #[inline(always)]
    pub fn read(self) -> u32 {
        unsafe { reg_read(self.0) }
    }
    #[inline(always)]
    pub fn write(self, val: u32) {
        unsafe { reg_write(self.0, val) }
    }
    #[inline(always)]
    pub fn clr(self, mask: u32) {
        unsafe { reg_write(self.0 + 0x04, mask) }
    }
    #[inline(always)]
    pub fn set(self, mask: u32) {
        unsafe { reg_write(self.0 + 0x08, mask) }
    }
    #[inline(always)]
    pub fn inv(self, mask: u32) {
        unsafe { reg_write(self.0 + 0x0C, mask) }
    }
}

/// GPIO Port peripheral (`PORTB..PORTG`).
#[derive(Copy, Clone)]
pub struct Port(pub usize);

impl Port {
    #[inline(always)]
    pub const fn ansel(self) -> RegBlock {
        RegBlock(self.0 + 0x00)
    }
    #[inline(always)]
    pub const fn tris(self) -> RegBlock {
        RegBlock(self.0 + 0x10)
    }
    #[inline(always)]
    pub const fn port(self) -> RegBlock {
        RegBlock(self.0 + 0x20)
    }
    #[inline(always)]
    pub const fn lat(self) -> RegBlock {
        RegBlock(self.0 + 0x30)
    }
    #[inline(always)]
    pub const fn odc(self) -> RegBlock {
        RegBlock(self.0 + 0x40)
    }
    #[inline(always)]
    pub const fn cnpu(self) -> RegBlock {
        RegBlock(self.0 + 0x50)
    }
}

pub const PORTB: Port = Port(0xBF88_6100);
pub const PORTC: Port = Port(0xBF88_6200);
pub const PORTD: Port = Port(0xBF88_6300);
pub const PORTE: Port = Port(0xBF88_6400);
pub const PORTF: Port = Port(0xBF88_6500);
pub const PORTG: Port = Port(0xBF88_6600);

/// 16-bit Timer peripheral (`Timer2..Timer5`).
#[derive(Copy, Clone)]
pub struct Timer(pub usize);

impl Timer {
    #[inline(always)]
    pub const fn con(self) -> RegBlock {
        RegBlock(self.0 + 0x00)
    }
    #[inline(always)]
    pub const fn tmr(self) -> RegBlock {
        RegBlock(self.0 + 0x10)
    }
    #[inline(always)]
    pub const fn pr(self) -> RegBlock {
        RegBlock(self.0 + 0x20)
    }
}

pub const TIMER2: Timer = Timer(0xBF80_0800);
pub const TIMER3: Timer = Timer(0xBF80_0A00);
pub const TIMER4: Timer = Timer(0xBF80_0C00);
pub const TIMER5: Timer = Timer(0xBF80_0E00);

/// Output Compare / PWM peripheral (`OC1`, `OC3`).
#[derive(Copy, Clone)]
pub struct OutputCompare(pub usize);

impl OutputCompare {
    #[inline(always)]
    pub const fn con(self) -> RegBlock {
        RegBlock(self.0 + 0x00)
    }
    #[inline(always)]
    pub const fn r(self) -> RegBlock {
        RegBlock(self.0 + 0x10)
    }
    #[inline(always)]
    pub const fn rs(self) -> RegBlock {
        RegBlock(self.0 + 0x20)
    }
}

pub const OC1: OutputCompare = OutputCompare(0xBF80_3000);
pub const OC3: OutputCompare = OutputCompare(0xBF80_3800);

/// UART1 registers (`0xBF80_6000`).
pub const U1MODE: RegBlock = RegBlock(0xBF80_6000);
pub const U1STA: RegBlock = RegBlock(0xBF80_6010);
pub const U1BRG: RegBlock = RegBlock(0xBF80_6040);

/// Interrupt Controller registers (`0xBF88_1000`).
pub const INTCON: RegBlock = RegBlock(0xBF88_1000);
pub const IFS0: RegBlock = RegBlock(0xBF88_1030);
pub const IFS1: RegBlock = RegBlock(0xBF88_1040);
pub const IEC0: RegBlock = RegBlock(0xBF88_1060);
pub const IEC1: RegBlock = RegBlock(0xBF88_1070);
pub const IPC7: RegBlock = RegBlock(0xBF88_1100);

/// PIC32MX USB OTG registers do NOT have +4/+8/+C atomic CLR/SET/INV aliases.
/// All bit updates MUST use Read-Modify-Write on the base register address.
#[derive(Copy, Clone)]
pub struct UsbReg(pub usize);

impl UsbReg {
    #[inline(always)]
    pub fn read(self) -> u32 {
        unsafe { reg_read(self.0) }
    }
    #[inline(always)]
    pub fn write(self, val: u32) {
        unsafe { reg_write(self.0, val) }
    }
    #[inline(always)]
    pub fn set_bits(self, mask: u32) {
        let v = self.read();
        self.write(v | mask);
    }
    #[inline(always)]
    pub fn clr_bits(self, mask: u32) {
        let v = self.read();
        self.write(v & !mask);
    }
}

/// Bus Matrix Control register (`0xBF88_2000`).
pub const BMXCON: RegBlock = RegBlock(0xBF88_2000);

/// USB OTG SIE registers (`0xBF88_5000..0xBF88_53FF`) verified against stock firmware.
pub const U1OTGCON: UsbReg = UsbReg(0xBF88_5070);
pub const U1PWRC: UsbReg = UsbReg(0xBF88_5080);
pub const U1IR: usize = 0xBF88_5200;
pub const U1IE: usize = 0xBF88_5210;
pub const U1EIR: usize = 0xBF88_5220;
pub const U1EIE: usize = 0xBF88_5230;
pub const U1STAT: usize = 0xBF88_5240;
pub const U1CON: UsbReg = UsbReg(0xBF88_5250);
pub const U1ADDR: usize = 0xBF88_5260;
pub const U1BDTP1: usize = 0xBF88_5270;
pub const U1BDTP2: usize = 0xBF88_52C0;
pub const U1BDTP3: usize = 0xBF88_52D0;
pub const U1CNFG1: usize = 0xBF88_52E0;

#[inline(always)]
pub const fn u1ep(ep: usize) -> UsbReg {
    UsbReg(0xBF88_5300 + (ep << 4))
}

/// Non-Volatile Flash Memory Controller (`0xBF80_F400`).
pub const NVMCON: RegBlock = RegBlock(0xBF80_F400);
pub const NVMKEY: usize = 0xBF80_F410;
pub const NVMADDR: usize = 0xBF80_F420;
pub const NVMDATA: usize = 0xBF80_F430;
pub const SYSKEY: usize = 0xBF80_F230;
pub const RSWRST: RegBlock = RegBlock(0xBF80_F610);

/// Analog-to-Digital Converter 1 (`0xBF80_9000..0xBF80_9070`).
pub const AD1CON1: RegBlock = RegBlock(0xBF80_9000);
pub const AD1CON2: RegBlock = RegBlock(0xBF80_9010);
pub const AD1CON3: RegBlock = RegBlock(0xBF80_9020);
pub const AD1CHS: RegBlock = RegBlock(0xBF80_9040);
pub const AD1CSSL: RegBlock = RegBlock(0xBF80_9050);
pub const ADC1BUF0: usize = 0xBF80_9070;

/// Comparator Voltage Reference (`0xBF80_9800`) and Comparator 3 (`0xBF80_A020`).
pub const CVRCON: RegBlock = RegBlock(0xBF80_9800);
pub const CM3CON: RegBlock = RegBlock(0xBF80_A020);

/// Peripheral Pin Select output register for `RPB5` (`0xBF80_FB58`, `0x0C` = `OC1`).
pub const RPB5R: usize = 0xBF80_FB58;
