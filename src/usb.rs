//! PIC32MX230F128H Full-Speed USB OTG SIE driver (`28BD:0928`, 1000 Hz HID + DFU String 0xC8).
//!
//! Note on PIC32MX230F128H hardware Ping-Pong Buffering:
//! The PIC32MX USB OTG module permanently enables full Even/Odd Ping-Pong buffering (`PPBI`)
//! on all endpoints (`U1CNFG1` has no disable bits). Hardware resets all `PPBI` bits to `0`
//! (EVEN) on `U1CON.PPBRST` and flips `PPBI ^= 1` after each completed RX/TX transaction.

use core::cell::UnsafeCell;
use core::ptr::{read_volatile, write_volatile};
use core::sync::atomic::{Ordering, compiler_fence};

use crate::arch::virt_to_phys;
use crate::board::{delay_us_t4, reboot_to_dfu};
use crate::hw_tables::{
    CFG_DESC, DEV_DESC, HID_IF0_MOUSE_KB, HID_IF1_DIGITIZER, HID_IF2_VENDOR,
    lookup_string_descriptor,
};
use crate::regs::{
    TIMER5, U1ADDR, U1BDTP1, U1BDTP2, U1BDTP3, U1CNFG1, U1CON, U1EIE, U1EIR, U1IE, U1IR, U1OTGCON,
    U1PWRC, U1STAT, reg_read, reg_write, u1ep,
};

const BD_UOWN: u32 = 0x80;
const BD_DTS: u32 = 0x40;
const BD_DTSEN: u32 = 0x08;
const BD_BSTALL: u32 = 0x04;

const PID_SETUP: u8 = 0x0D;

const USB_IR_URST: u32 = 0x01;
const USB_IR_UERR: u32 = 0x02;
const USB_IR_SOF: u32 = 0x04;
const USB_IR_TRN: u32 = 0x08;
const USB_IR_IDLE: u32 = 0x10;
const USB_IR_RESUME: u32 = 0x20;
const USB_IR_STALL: u32 = 0x80;

/// PIC32MX USB silicon requires >= 6 PBCLK cycles after clearing `U1IR.TRNIF`
/// before reading `U1IR` or `U1STAT` so the `U1STAT` FIFO advances cleanly.
#[inline(always)]
fn wait_trn_settle() {
    unsafe {
        core::arch::asm!(
            "nop", "nop", "nop", "nop", "nop", "nop", "nop", "nop",
            options(nomem, nostack)
        );
    }
}

struct SyncCell<T>(UnsafeCell<T>);
unsafe impl<T> Sync for SyncCell<T> {}

impl<T> SyncCell<T> {
    const fn new(val: T) -> Self {
        Self(UnsafeCell::new(val))
    }
    #[inline(always)]
    fn get(&self) -> *mut T {
        self.0.get()
    }
}

#[repr(C, align(8))]
#[derive(Copy, Clone)]
struct BdEntry {
    stat_len: u32,
    paddr: u32,
}

#[repr(C, align(512))]
struct BdtTable {
    entries: [BdEntry; 64], // EP0..EP15 x {OUT_EVEN, OUT_ODD, IN_EVEN, IN_ODD} = 512 bytes
}

#[unsafe(link_section = ".usb_bdt")]
static USB_BDT: SyncCell<BdtTable> = SyncCell::new(BdtTable {
    entries: [BdEntry {
        stat_len: 0,
        paddr: 0,
    }; 64],
});

#[repr(C, align(4))]
struct EpBuffers {
    ep0_out: [[u8; 64]; 2],
    ep0_in: [[u8; 64]; 2],
    ep3_out: [[u8; 64]; 2],
    ep3_in: [[u8; 64]; 2],
}
// EP3 uses aligned word copies before handing ownership to the SIE.
const _: () = assert!(core::mem::offset_of!(EpBuffers, ep3_in) % 4 == 0);
const _: () = assert!(core::mem::offset_of!(EpBuffers, ep3_out) % 4 == 0);

static EP_BUFS: SyncCell<EpBuffers> = SyncCell::new(EpBuffers {
    ep0_out: [[0; 64]; 2],
    ep0_in: [[0; 64]; 2],
    ep3_out: [[0; 64]; 2],
    ep3_in: [[0; 64]; 2],
});

#[derive(Copy, Clone)]
struct UsbState {
    configured: u8,
    vendor_mode: u8,
    trace_mode: u8,
    trace_start: u32,
    pending_addr: u8,
    has_pending_addr: bool,
    ep0_out_data_stage: bool,
    ep0_in_ptr: usize,
    ep0_in_total: usize,
    ep0_in_offset: usize,
    ep0_in_dts: bool,
    ep0_in_zlp: bool,
    ep3_in_dts: bool,
    ep3_out_dts: bool,
    out_ppbi: [u8; 4],
    in_ppbi: [u8; 4],
    pending_b1_ack: Option<u8>,
    sof_pending: bool,
    sof_count: u32,
    sof_tmr5: u32,
    small_reply: [u8; 16],
}

static USB_STATE: SyncCell<UsbState> = SyncCell::new(UsbState {
    configured: 0,
    vendor_mode: 0,
    trace_mode: 0,
    trace_start: 0,
    pending_addr: 0,
    has_pending_addr: false,
    ep0_out_data_stage: false,
    ep0_in_ptr: 0,
    ep0_in_total: 0,
    ep0_in_offset: 0,
    ep0_in_dts: false,
    ep0_in_zlp: false,
    ep3_in_dts: false,
    ep3_out_dts: false,
    out_ppbi: [0; 4],
    in_ppbi: [0; 4],
    pending_b1_ack: None,
    sof_pending: false,
    sof_count: 0,
    sof_tmr5: 0,
    small_reply: [0; 16],
});

#[inline(always)]
fn bd_index(ep: usize, dir_in: bool, odd: usize) -> usize {
    // PIC32MX BDT layout: +0 = OUT EVEN, +8 = OUT ODD, +16 = IN EVEN, +24 = IN ODD
    (ep << 2) | (usize::from(dir_in) << 1) | (odd & 1)
}

#[inline(always)]
fn bd_read_stat_idx(idx: usize) -> u32 {
    unsafe {
        let p = &(*USB_BDT.get()).entries[idx].stat_len as *const u32;
        read_volatile(p)
    }
}

#[inline(always)]
fn bd_read_stat(ep: usize, dir_in: bool, odd: usize) -> u32 {
    bd_read_stat_idx(bd_index(ep, dir_in, odd))
}

#[inline(always)]
fn bd_disarm(ep: usize, dir_in: bool, odd: usize) {
    let idx = bd_index(ep, dir_in, odd);
    unsafe {
        let p = &mut (*USB_BDT.get()).entries[idx].stat_len as *mut u32;
        write_volatile(p, 0);
    }
}

#[inline(always)]
fn bd_arm(
    ep: usize,
    dir_in: bool,
    odd: usize,
    buf_vaddr: usize,
    len: usize,
    dts: bool,
    dtsen: bool,
    stall: bool,
) {
    let idx = bd_index(ep, dir_in, odd);
    let mut flags = BD_UOWN;
    if stall {
        flags |= BD_BSTALL;
    }
    if dtsen {
        flags |= BD_DTSEN;
    }
    if dts {
        flags |= BD_DTS;
    }
    let stat_len = (((len as u32) & 0x3FF) << 16) | flags;
    let paddr = virt_to_phys(buf_vaddr);
    unsafe {
        compiler_fence(Ordering::SeqCst);
        let entry = &mut (*USB_BDT.get()).entries[idx];
        write_volatile(&mut entry.paddr, paddr);
        compiler_fence(Ordering::SeqCst);
        write_volatile(&mut entry.stat_len, stat_len);
    }
}

#[inline(always)]
fn arm_ep0_setup() {
    unsafe {
        let odd = (*USB_STATE.get()).out_ppbi[0] as usize;
        let buf_ptr = (*EP_BUFS.get()).ep0_out[odd].as_ptr() as usize;
        bd_arm(0, false, odd, buf_ptr, 64, false, true, false);
    }
}

#[inline(always)]
fn arm_ep0_out_data1() {
    unsafe {
        let odd = (*USB_STATE.get()).out_ppbi[0] as usize;
        let buf_ptr = (*EP_BUFS.get()).ep0_out[odd].as_ptr() as usize;
        bd_arm(0, false, odd, buf_ptr, 64, true, true, false);
    }
}

#[inline(always)]
fn arm_ep3_out(dts: bool) {
    unsafe {
        let odd = (*USB_STATE.get()).out_ppbi[3] as usize;
        let buf_ptr = (*EP_BUFS.get()).ep3_out[odd].as_ptr() as usize;
        bd_arm(3, false, odd, buf_ptr, 12, dts, true, false);
    }
}

/// Initializes the PIC32MX USB OTG peripheral and attaches Full-Speed pull-up.
pub fn init() {
    unsafe {
        let st = &mut *USB_STATE.get();
        st.configured = 0;
        st.vendor_mode = 0;
        st.trace_mode = 0;
        st.trace_start = 0;
        st.has_pending_addr = false;
        st.pending_addr = 0;
        st.ep0_out_data_stage = false;
        st.ep0_in_total = 0;
        st.ep0_in_offset = 0;
        st.ep0_in_zlp = false;
        st.ep3_in_dts = false;
        st.ep3_out_dts = false;
        st.out_ppbi = [0; 4];
        st.in_ppbi = [0; 4];
        st.pending_b1_ack = None;
        st.sof_pending = false;
        st.sof_count = 0;
        st.sof_tmr5 = 0;

        // Disable SIE & detach D+ pull-up for 70 ms so host cleanly sees disconnect after bootloader
        reg_write(U1IE, 0);
        reg_write(U1EIE, 0);
        reg_write(U1IR, 0xFF);
        reg_write(U1EIR, 0xFF);
        for ep in 0..16 {
            u1ep(ep).write(0);
        }
        U1CON.write(0); // USBEN = 0 -> release D+ pull-up
        delay_us_t4(70_000);

        // CRITICAL SILICON ORDER: Ensure USB module is powered (USBPWR = 1, USUSPEND = 0) FIRST
        // before touching OTGCON, BDT, CNFG1, EP0, or CON.
        U1PWRC.write(0x01);
        while (U1PWRC.read() & 0x01) == 0 {}
        delay_us_t4(100);

        // OTG module setup matching stock 0x9D013ECC (device pull-up controlled by U1CON.USBEN)
        let otg = U1OTGCON.read() & 0x0F;
        U1OTGCON.write(otg);
        let otg = U1OTGCON.read() & 0x0F;
        U1OTGCON.write(otg);

        reg_write(U1CNFG1, 0);
        reg_write(U1ADDR, 0);

        // Zero entire 512-byte BDT at physical RAM 0x0000_0800 (U1BDTP1 = 0x08)
        let entries = &mut (*USB_BDT.get()).entries;
        for entry in entries.iter_mut() {
            write_volatile(&mut entry.stat_len, 0);
            write_volatile(&mut entry.paddr, 0);
        }

        let bdt_paddr = virt_to_phys(USB_BDT.get() as usize);
        reg_write(U1BDTP3, (bdt_paddr >> 24) & 0xFF);
        reg_write(U1BDTP2, (bdt_paddr >> 16) & 0xFF);
        reg_write(U1BDTP1, (bdt_paddr >> 8) & 0xFF);

        // Reset hardware Even/Odd PPBI pointers to 0 (EVEN) & clear PKTDIS, then drain TRN FIFO
        U1CON.set_bits(0x02); // PPBRST = 1
        U1CON.clr_bits(0x22); // Clear PKTDIS + PPBRST
        while (reg_read(U1IR) & USB_IR_TRN) != 0 {
            let _ = reg_read(U1STAT);
            reg_write(U1IR, USB_IR_TRN);
            wait_trn_settle();
        }

        // Enable EP0 and arm EP0 OUT EVEN buffer for first SETUP
        u1ep(0).write(0x0D);
        arm_ep0_setup();

        // Enable device-mode USB flags in U1IR matching stock 0x9F (polled via U1IR; IEC1 = 0)
        reg_write(U1EIR, 0xFF);
        reg_write(U1IR, 0xFF);
        reg_write(U1EIE, 0x9F);
        reg_write(U1IE, 0x9F);

        // Attach to USB bus (USBEN = 1) matching stock 0x9D014570..0x9D01459C loop
        while (U1CON.read() & 0x01) == 0 {
            U1CON.set_bits(0x01);
        }
    }
}

fn on_usb_reset() {
    unsafe {
        reg_write(U1IE, 0);
        reg_write(U1EIE, 0);
        for ep in 0..16 {
            u1ep(ep).write(0);
        }
        while (reg_read(U1IR) & USB_IR_TRN) != 0 {
            let _ = reg_read(U1STAT);
            reg_write(U1IR, USB_IR_TRN);
            wait_trn_settle();
        }
        reg_write(U1EIR, 0xFF);
        reg_write(U1IR, 0xFF);
        reg_write(U1ADDR, 0);

        let entries = &mut (*USB_BDT.get()).entries;
        for entry in entries.iter_mut() {
            write_volatile(&mut entry.stat_len, 0);
            write_volatile(&mut entry.paddr, 0);
        }

        let st = &mut *USB_STATE.get();
        st.configured = 0;
        st.vendor_mode = 0;
        st.trace_mode = 0;
        st.trace_start = 0;
        st.has_pending_addr = false;
        st.pending_addr = 0;
        st.ep0_out_data_stage = false;
        st.ep0_in_total = 0;
        st.ep0_in_offset = 0;
        st.ep0_in_zlp = false;
        st.ep3_in_dts = false;
        st.ep3_out_dts = false;
        st.out_ppbi = [0; 4];
        st.in_ppbi = [0; 4];
        st.pending_b1_ack = None;
        st.sof_pending = false;
        st.sof_count = 0;
        st.sof_tmr5 = 0;

        U1CON.set_bits(0x02); // Reset all hardware PPBI flip-flops to 0 (EVEN)
        U1CON.clr_bits(0x22); // Clear PKTDIS + PPBRST
        u1ep(0).write(0x0D);
        arm_ep0_setup();
        reg_write(U1EIE, 0x9F);
        reg_write(U1IE, 0x9F);
    }
}

fn send_ep0_next_chunk() {
    unsafe {
        let st = &mut *USB_STATE.get();
        let odd = st.in_ppbi[0] as usize;
        let rem = st.ep0_in_total.saturating_sub(st.ep0_in_offset);
        if rem > 0 {
            let chunk = rem.min(64);
            let src = st.ep0_in_ptr as *const u8;
            let dst = (*EP_BUFS.get()).ep0_in[odd].as_mut_ptr();
            for i in 0..chunk {
                write_volatile(dst.add(i), read_volatile(src.add(st.ep0_in_offset + i)));
            }
            let dts = st.ep0_in_dts;
            st.ep0_in_dts = !dts;
            st.ep0_in_offset += chunk;
            bd_arm(0, true, odd, dst as usize, chunk, dts, true, false);
        } else if st.ep0_in_zlp {
            st.ep0_in_zlp = false;
            let dts = st.ep0_in_dts;
            st.ep0_in_dts = !dts;
            let dst = (*EP_BUFS.get()).ep0_in[odd].as_ptr() as usize;
            bd_arm(0, true, odd, dst, 0, dts, true, false);
        }
    }
}

fn start_ep0_in(slice: &[u8], w_len: usize) {
    if w_len == 0 {
        stall_ep0();
        return;
    }
    unsafe {
        let st = &mut *USB_STATE.get();
        let total = slice.len().min(w_len);
        st.ep0_in_ptr = slice.as_ptr() as usize;
        st.ep0_in_total = total;
        st.ep0_in_offset = 0;
        st.ep0_in_dts = true; // Data stage after SETUP always starts with DATA1
        st.ep0_in_zlp = total < w_len && (total % 64) == 0;
        st.ep0_out_data_stage = false;

        arm_ep0_out_data1();
        send_ep0_next_chunk();
    }
}

fn start_ep0_status_zlp() {
    unsafe {
        let st = &mut *USB_STATE.get();
        st.ep0_in_total = 0;
        st.ep0_in_offset = 0;
        st.ep0_in_dts = true;
        st.ep0_in_zlp = true;
        st.ep0_out_data_stage = false;

        arm_ep0_setup();
        send_ep0_next_chunk();
    }
}

fn stall_ep0() {
    unsafe {
        let st = &mut *USB_STATE.get();
        st.ep0_in_total = 0;
        st.ep0_in_offset = 0;
        st.ep0_in_zlp = false;
        st.ep0_out_data_stage = false;

        let out_odd = st.out_ppbi[0] as usize;
        let in_odd = st.in_ppbi[0] as usize;
        let out_ptr = (*EP_BUFS.get()).ep0_out[out_odd].as_ptr() as usize;
        let in_ptr = (*EP_BUFS.get()).ep0_in[in_odd].as_ptr() as usize;
        // Keep EP0 OUT ready for next SETUP while stalling unexpected OUT/IN handshakes
        bd_arm(0, false, out_odd, out_ptr, 64, false, true, true);
        bd_arm(0, true, in_odd, in_ptr, 0, true, false, true);
    }
}

fn handle_setup(rx_ppbi: usize) {
    let mut setup = [0u8; 8];
    unsafe {
        let p = (*EP_BUFS.get()).ep0_out[rx_ppbi].as_ptr();
        for (i, slot) in setup.iter_mut().enumerate() {
            *slot = read_volatile(p.add(i));
        }
    }

    // Disarm any stale EP0 IN transfer/stall; uncompleted IN did NOT flip hardware TX PPBI
    bd_disarm(0, true, 0);
    bd_disarm(0, true, 1);
    u1ep(0).clr_bits(0x02); // Clear EPSTALL if set

    let bm_req = setup[0];
    let b_req = setup[1];
    let w_val = u16::from_le_bytes([setup[2], setup[3]]);
    let w_idx = u16::from_le_bytes([setup[4], setup[5]]);
    let w_len = u16::from_le_bytes([setup[6], setup[7]]) as usize;

    let req_type = (bm_req >> 5) & 0x03;
    let recipient = bm_req & 0x1F;
    let is_in = (bm_req & 0x80) != 0;

    unsafe {
        let st = &mut *USB_STATE.get();

        match (req_type, is_in, b_req) {
            // Standard GET_DESCRIPTOR (Device / Configuration / String / HID)
            (0, true, 0x06) => {
                let desc_type = (w_val >> 8) as u8;
                let desc_idx = (w_val & 0xFF) as u8;
                match desc_type {
                    0x01 => start_ep0_in(&DEV_DESC, w_len),
                    0x02 => start_ep0_in(&CFG_DESC, w_len),
                    0x03 => {
                        if desc_idx == 0xC8 {
                            reboot_to_dfu();
                        } else if let Some(str_desc) = lookup_string_descriptor(desc_idx) {
                            start_ep0_in(str_desc, w_len);
                        } else {
                            stall_ep0();
                        }
                    }
                    0x21 if recipient == 1 => match w_idx {
                        0 => start_ep0_in(&CFG_DESC[18..27], w_len),
                        1 => start_ep0_in(&CFG_DESC[43..52], w_len),
                        2 => start_ep0_in(&CFG_DESC[68..77], w_len),
                        _ => stall_ep0(),
                    },
                    0x22 if recipient == 1 => match w_idx {
                        0 => start_ep0_in(&HID_IF0_MOUSE_KB, w_len),
                        1 => start_ep0_in(&HID_IF1_DIGITIZER, w_len),
                        2 => start_ep0_in(&HID_IF2_VENDOR, w_len),
                        _ => stall_ep0(),
                    },
                    _ => stall_ep0(),
                }
            }

            // Standard SET_ADDRESS (apply address AFTER Status IN completes)
            (0, false, 0x05) => {
                st.pending_addr = (w_val & 0x7F) as u8;
                st.has_pending_addr = true;
                start_ep0_status_zlp();
            }

            // Standard SET_CONFIGURATION
            (0, false, 0x09) => {
                let cfg = (w_val & 0xFF) as u8;
                if cfg == 0 {
                    st.configured = 0;
                    st.pending_b1_ack = None;
                    st.trace_mode = 0;
                    u1ep(1).write(0);
                    u1ep(2).write(0);
                    u1ep(3).write(0);
                    bd_disarm(3, false, 0);
                    bd_disarm(3, false, 1);
                    bd_disarm(3, true, 0);
                    bd_disarm(3, true, 1);
                    start_ep0_status_zlp();
                } else if cfg == 1 {
                    st.configured = 1;
                    st.ep3_in_dts = false;
                    st.ep3_out_dts = false;
                    bd_disarm(3, false, 0);
                    bd_disarm(3, false, 1);
                    bd_disarm(3, true, 0);
                    bd_disarm(3, true, 1);
                    u1ep(1).write(0x15); // EP81 IN
                    u1ep(2).write(0x15); // EP82 IN
                    u1ep(3).write(0x1D); // EP83 IN + EP03 OUT
                    arm_ep3_out(false);
                    start_ep0_status_zlp();
                } else {
                    stall_ep0();
                }
            }

            // Standard GET_CONFIGURATION
            (0, true, 0x08) => {
                st.small_reply[0] = st.configured;
                let ptr = st.small_reply.as_ptr();
                let s = core::slice::from_raw_parts(ptr, 1);
                start_ep0_in(s, w_len);
            }

            // Standard GET_STATUS
            (0, true, 0x00) => {
                st.small_reply[0] = 0;
                st.small_reply[1] = 0;
                let ptr = st.small_reply.as_ptr();
                let s = core::slice::from_raw_parts(ptr, 2);
                start_ep0_in(s, w_len);
            }

            // Standard CLEAR_FEATURE / SET_FEATURE / SET_INTERFACE / GET_INTERFACE
            (0, false, 0x01) | (0, false, 0x03) | (0, false, 0x0B) => {
                if b_req == 0x01 && recipient == 2 && w_val == 0 {
                    let ep = (w_idx & 0x0F) as usize;
                    let ep_dir_in = (w_idx & 0x80) != 0;
                    if ep > 0 && ep < 4 {
                        u1ep(ep).clr_bits(0x02);
                        if ep == 3 {
                            if ep_dir_in {
                                st.ep3_in_dts = false;
                            } else {
                                st.ep3_out_dts = false;
                                let odd = st.out_ppbi[3] as usize;
                                if (bd_read_stat(3, false, odd) & BD_UOWN) == 0 {
                                    arm_ep3_out(false);
                                }
                            }
                        }
                    }
                }
                start_ep0_status_zlp();
            }
            (0, true, 0x0A) => {
                st.small_reply[0] = 0;
                let ptr = st.small_reply.as_ptr();
                let s = core::slice::from_raw_parts(ptr, 1);
                start_ep0_in(s, w_len);
            }

            // HID Class Requests (bmRequestType 0x21 / 0xA1)
            (1, true, 0x01) => {
                for b in st.small_reply[..12].iter_mut() {
                    *b = 0;
                }
                if w_idx == 2 {
                    st.small_reply[0] = 0x02;
                }
                let n = w_len.min(12).max(1);
                let ptr = st.small_reply.as_ptr();
                let s = core::slice::from_raw_parts(ptr, n);
                start_ep0_in(s, w_len);
            }
            (1, true, 0x02) => {
                st.small_reply[0] = 0;
                let ptr = st.small_reply.as_ptr();
                let s = core::slice::from_raw_parts(ptr, 1);
                start_ep0_in(s, w_len);
            }
            (1, true, 0x03) => {
                st.small_reply[0] = 1;
                let ptr = st.small_reply.as_ptr();
                let s = core::slice::from_raw_parts(ptr, 1);
                start_ep0_in(s, w_len);
            }
            (1, false, 0x09) => {
                // SET_REPORT
                if w_len > 64 {
                    stall_ep0();
                } else if w_len > 0 {
                    st.ep0_out_data_stage = true;
                    arm_ep0_out_data1();
                } else {
                    start_ep0_status_zlp();
                }
            }
            (1, false, 0x0A) | (1, false, 0x0B) => {
                // SET_IDLE / SET_PROTOCOL
                start_ep0_status_zlp();
            }

            _ => stall_ep0(),
        }
    }

    // Clear PKTDIS ONLY after servicing SETUP and arming next BDTs
    U1CON.clr_bits(0x20);
}

fn handle_ep3_out(rx_ppbi: usize) {
    let stat = bd_read_stat(3, false, rx_ppbi);
    let len = ((stat >> 16) & 0x3FF) as usize;
    let mut pkt = [0u8; 12];
    let copy_len = len.min(12);
    unsafe {
        let p = (*EP_BUFS.get()).ep3_out[rx_ppbi].as_ptr();
        if copy_len == 12 {
            let words = p.cast::<u32>();
            pkt[0..4].copy_from_slice(&read_volatile(words).to_ne_bytes());
            pkt[4..8].copy_from_slice(&read_volatile(words.add(1)).to_ne_bytes());
            pkt[8..12].copy_from_slice(&read_volatile(words.add(2)).to_ne_bytes());
        } else {
            for (i, slot) in pkt.iter_mut().enumerate().take(copy_len) {
                *slot = read_volatile(p.add(i));
            }
        }

        let st = &mut *USB_STATE.get();
        st.ep3_out_dts = !st.ep3_out_dts;
        let next_dts = st.ep3_out_dts;
        arm_ep3_out(next_dts);

        let st = &mut *USB_STATE.get();
        if let Some(mode) = crate::trace::request(&pkt, len) {
            st.trace_mode = mode;
            st.trace_start = st.sof_count;
            return;
        }

        if copy_len >= 3 && pkt[0] == 0x02 {
            match pkt[1] {
                0xB0 => {
                    st.vendor_mode = pkt[2] & 0x7F;
                    st.pending_b1_ack = Some(pkt[2]);
                }
                0xB2 | 0xDF => {
                    st.pending_b1_ack = Some(pkt[1]);
                }
                _ => {}
            }
        }
    }
}

fn handle_trn() {
    let stat = unsafe { reg_read(U1STAT) };
    unsafe { reg_write(U1IR, USB_IR_TRN) };
    wait_trn_settle();

    let bdt_idx = ((stat >> 2) & 0x3F) as usize;
    let ppbi = ((stat >> 2) & 1) as usize;
    let ep = ((stat >> 4) & 0x0F) as usize;
    let dir_in = ((stat >> 3) & 1) != 0;

    unsafe {
        let st = &mut *USB_STATE.get();
        if ep < 4 {
            if dir_in {
                st.in_ppbi[ep] = (ppbi ^ 1) as u8;
            } else {
                st.out_ppbi[ep] = (ppbi ^ 1) as u8;
            }
        }
    }

    if ep == 0 {
        if !dir_in {
            let bstat = bd_read_stat_idx(bdt_idx);
            let pid = ((bstat >> 2) & 0x0F) as u8;
            if pid == PID_SETUP {
                handle_setup(ppbi);
            } else {
                unsafe {
                    let st = &mut *USB_STATE.get();
                    if st.ep0_out_data_stage {
                        st.ep0_out_data_stage = false;
                        start_ep0_status_zlp();
                    } else {
                        arm_ep0_setup();
                    }
                }
            }
        } else {
            unsafe {
                let st = &mut *USB_STATE.get();
                if st.has_pending_addr {
                    st.has_pending_addr = false;
                    reg_write(U1ADDR, u32::from(st.pending_addr));
                }
            }
            send_ep0_next_chunk();
        }
    } else if ep == 3 && !dir_in {
        handle_ep3_out(ppbi);
    }
}

#[inline(always)]
fn drain_trn() {
    while (unsafe { reg_read(U1IR) } & USB_IR_TRN) != 0 {
        handle_trn();
    }
}

/// Polls PIC32MX USB OTG events. Returns `true` if a 1.000 ms USB SOF tick is currently latched.
pub fn poll() -> bool {
    let ir = unsafe { reg_read(U1IR) };
    if ir == 0 && unsafe { (*USB_STATE.get()).pending_b1_ack.is_none() } {
        return sof_pending();
    }
    // Measure the guard from the first observation of SOF, not after
    // servicing a concurrent endpoint transaction or a control request.
    let sof_at = if ir & USB_IR_SOF != 0 { TIMER5.tmr().read() } else { 0 };

    if (ir & USB_IR_URST) != 0 {
        on_usb_reset();
        return false;
    }

    if (ir & USB_IR_UERR) != 0 {
        unsafe {
            reg_write(U1EIR, 0xFF);
            reg_write(U1IR, USB_IR_UERR);
        }
    }

    if (ir & USB_IR_IDLE) != 0 {
        U1PWRC.clr_bits(0x02);
        unsafe { reg_write(U1IR, USB_IR_IDLE) };
    }

    if (ir & USB_IR_RESUME) != 0 {
        U1PWRC.clr_bits(0x02);
        unsafe { reg_write(U1IR, USB_IR_RESUME) };
    }

    // Drain ALL pending U1STAT transactions BEFORE handling STALLIF so an incoming
    // SETUP packet in BDT is never overwritten prior to handle_setup().
    drain_trn();

    if (unsafe { reg_read(U1IR) } & USB_IR_STALL) != 0 {
        u1ep(0).clr_bits(0x02);
        unsafe { reg_write(U1IR, USB_IR_STALL) };
        unsafe {
            let st = &*USB_STATE.get();
            let out_odd = st.out_ppbi[0] as usize;
            if (bd_read_stat(0, false, out_odd) & BD_UOWN) == 0 {
                arm_ep0_setup();
            }
        }
    }

    if (unsafe { reg_read(U1IR) } & USB_IR_SOF) != 0 {
        unsafe {
            reg_write(U1IR, USB_IR_SOF);
            let st = &mut *USB_STATE.get();
            st.sof_tmr5 = if ir & USB_IR_SOF != 0 { sof_at } else { TIMER5.tmr().read() };
            st.sof_pending = true;
            st.sof_count = st.sof_count.wrapping_add(1);
            if st.trace_mode != 0 && st.sof_count.wrapping_sub(st.trace_start) >= crate::trace::TIMEOUT_SOF {
                st.trace_mode = 0;
            }
        }
    }

    // A transfer can complete during the readiness check. Keep an unsent
    // acknowledgement pending and never hold &mut UsbState across drain_trn.
    let ack = unsafe { (*USB_STATE.get()).pending_b1_ack };
    if let Some(val) = ack {
        let pkt = [0x02, 0xB1, val, 0, 0, 0, 0, 0, 0, 0, 0, 0];
        if send_ep3_in(&pkt) {
            unsafe {
                let st = &mut *USB_STATE.get();
                if st.pending_b1_ack == Some(val) {
                    st.pending_b1_ack = None;
                }
            }
        }
    }
    unsafe { (*USB_STATE.get()).sof_pending }
}

#[inline(always)]
pub fn trace_mode() -> u8 {
    unsafe { (*USB_STATE.get()).trace_mode }
}

#[inline(always)]
pub fn sof_pending() -> bool {
    unsafe { (*USB_STATE.get()).sof_pending }
}

/// Returns `true` and consumes the latched 1.000 ms USB SOF tick if one arrived since the last check.
#[inline(always)]
pub fn take_sof_tick() -> bool {
    unsafe {
        let st = &mut *USB_STATE.get();
        let tick = st.sof_pending;
        st.sof_pending = false;
        tick
    }
}

#[inline(always)]
pub fn is_configured() -> bool {
    unsafe { (*USB_STATE.get()).configured != 0 }
}

#[inline(always)]
pub fn vendor_mode() -> u8 {
    unsafe { (*USB_STATE.get()).vendor_mode }
}

#[inline(always)]
pub fn sof_count() -> u32 {
    unsafe { (*USB_STATE.get()).sof_count }
}

/// Returns the Timer5 snapshot captured when the most recent USB SOF edge arrived.
#[inline(always)]
pub fn last_sof_tmr5() -> u32 {
    unsafe { (*USB_STATE.get()).sof_tmr5 }
}

/// Non-blocking 12-byte vendor report send on `EP83 IN`. Returns `false` if EP83 is busy or unconfigured.
pub fn send_ep3_in(report: &[u8; 12]) -> bool {
    drain_trn();
    unsafe {
        if (*USB_STATE.get()).configured == 0 {
            return false;
        }
        // Guarantee BOTH EVEN and ODD EP83 IN BDT slots are idle and no TRN completed mid-check
        // so `in_ppbi[3]` never arms behind an active transfer or swaps ping-pong slots.
        if ((bd_read_stat(3, true, 0) | bd_read_stat(3, true, 1)) & BD_UOWN) != 0 {
            return false;
        }
        if (reg_read(U1IR) & USB_IR_TRN) != 0 {
            drain_trn();
            if ((bd_read_stat(3, true, 0) | bd_read_stat(3, true, 1)) & BD_UOWN) != 0 {
                return false;
            }
        }
        let st = &mut *USB_STATE.get();
        if st.configured == 0 {
            return false;
        }
        let odd = st.in_ppbi[3] as usize;

        // Each buffer has 64-byte stride in an align(4) EpBuffers. The
        // caller's source array is allowed to be only byte-aligned.
        let dst = (*EP_BUFS.get()).ep3_in[odd].as_mut_ptr().cast::<u32>();
        let [a,b,c,d,e,f,g,h,i,j,k,l] = *report;
        write_volatile(dst, u32::from_ne_bytes([a,b,c,d]));
        write_volatile(dst.add(1), u32::from_ne_bytes([e,f,g,h]));
        write_volatile(dst.add(2), u32::from_ne_bytes([i,j,k,l]));

        let dts = st.ep3_in_dts;
        st.ep3_in_dts = !dts;
        bd_arm(3, true, odd, dst as usize, 12, dts, true, false);
        true
    }
}
