//! Open-source #![no_std] Rust firmware for XP-Pen Deco Mini 7 (PIC32MX230F128H).
//! Stage 2: Full USB HID enumeration + live EMR analog pen scanning, pressure, buttons, tilt & keys.

#![no_std]
#![no_main]

use mini7_fw::board::hw_safe_init;
use mini7_fw::regs::{PORTB, TIMER5};
use mini7_fw::scan::{PenFrame, Scanner};
use mini7_fw::usb;

/// Pack a 12-byte vendor pen report for `EP83 IN`.
fn build_pen_report(frame: PenFrame) -> [u8; 12] {
    let tip = u8::from(frame.pressure > 0);
    let status = 0xA0 | ((frame.btn & 0x03) << 1) | tip;
    let [xl, xh] = frame.x.to_le_bytes();
    let [yl, yh] = frame.y.to_le_bytes();
    let [pl, ph] = frame.pressure.to_le_bytes();
    [
        0x02,
        status,
        xl,
        xh,
        yl,
        yh,
        pl,
        ph,
        frame.tilt_x as u8,
        frame.tilt_y as u8,
        0x00,
        0x00,
    ]
}

/// Pack a 12-byte out-of-range proximity-leave report (`0xC0`) for `EP83 IN`.
#[inline]
const fn build_leave_report() -> [u8; 12] {
    [0x02, 0xC0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]
}

/// Pack a 12-byte ExpressKeys report (`0xF0`) for `EP83 IN`.
#[inline]
const fn build_keys_report(mask: u8) -> [u8; 12] {
    [0x02, 0xF0, mask, 0, 0, 0, 0, 0, 0, 0, 0, 0]
}

/// Small FIFO for discrete critical HID reports (`0xF0` ExpressKeys, `0xC0` out-of-range)
/// so high-rate pen motion frames can never overwrite key or proximity state transitions.
struct EventQueue {
    buf: [[u8; 12]; 4],
    head: usize,
    len: usize,
}

impl EventQueue {
    const fn new() -> Self {
        Self {
            buf: [[0; 12]; 4],
            head: 0,
            len: 0,
        }
    }

    #[inline]
    fn is_empty(&self) -> bool {
        self.len == 0
    }

    fn flush(&mut self) {
        while self.len > 0 {
            if usb::send_ep3_in(&self.buf[self.head]) {
                self.head = (self.head + 1) & 3;
                self.len -= 1;
            } else {
                break;
            }
        }
    }

    fn send_or_push(&mut self, pkt: [u8; 12]) {
        self.flush();
        if self.len == 0 && usb::send_ep3_in(&pkt) {
            return;
        }
        let slot = (self.head + self.len) & 3;
        if self.len < 4 {
            self.buf[slot] = pkt;
            self.len += 1;
        } else {
            // Queue full (host stalled): overwrite oldest slot to preserve latest transitions.
            self.buf[self.head] = pkt;
            self.head = (self.head + 1) & 3;
        }
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn rust_main() -> ! {
    hw_safe_init();

    // Free-running 1 ms wrap timer on Timer5 (60 MHz PBCLK -> PR5 = 59999) for status LED cadence.
    TIMER5.con().write(0x0000);
    TIMER5.tmr().write(0);
    TIMER5.pr().write(60_000 - 1);
    TIMER5.con().write(0x8000);

    let mut scanner = Scanner::init();
    usb::init();

    let mut last_tmr5 = TIMER5.tmr().read();
    let mut ms_ticks: u32 = 0;
    let mut event_queue = EventQueue::new();
    let mut pending_pen: Option<[u8; 12]> = None;
    let mut pen_active = false;

    loop {
        usb::poll();

        // Update RB2 LED heartbeat using Timer5 (never touched by settle delays).
        let now_tmr5 = TIMER5.tmr().read();
        if now_tmr5 < last_tmr5 {
            ms_ticks = ms_ticks.wrapping_add(1);
            let period_ms = if !usb::is_configured() {
                500
            } else if pen_active {
                100
            } else {
                250
            };
            if (ms_ticks % period_ms) == 0 {
                PORTB.lat().inv(0x0004);
            }
        }
        last_tmr5 = now_tmr5;

        if !usb::is_configured() {
            event_queue = EventQueue::new();
            pending_pen = None;
            pen_active = false;
            scanner.reset_for_usb_reset();
            continue;
        }

        // Flush critical discrete events first, then any buffered latest pen frame.
        event_queue.flush();
        if event_queue.is_empty() {
            if let Some(pkt) = pending_pen {
                if usb::send_ep3_in(&pkt) {
                    pending_pen = None;
                }
            }
        }

        // Poll hardware ExpressKeys (K1..K8) and queue on state transition.
        if let Some(key_mask) = scanner.poll_express_keys() {
            event_queue.send_or_push(build_keys_report(key_mask));
        }

        // When actively tracking on a real USB host, lock to the 1.000 ms SOF edge and wait past
        // the post-SOF periodic USB EP81..EP83 bus burst (`10/15/20 us` for prime-enabled bins
        // `fi = 14..=19`, `35 us` for non-prime bins `< 14` or `>= 20`).
        if pen_active && usb::sof_count() > 0 {
            let sof_guard_ticks: u32 = scanner.sof_guard_ticks();
            let mut guard_ms = 0u32;
            let mut prev_t5 = TIMER5.tmr().read();
            while !usb::take_sof_tick() {
                usb::poll();
                event_queue.flush();
                if event_queue.is_empty() {
                    if let Some(pkt) = pending_pen {
                        if usb::send_ep3_in(&pkt) {
                            pending_pen = None;
                        }
                    }
                }
                let cur_t5 = TIMER5.tmr().read();
                if cur_t5 < prev_t5 {
                    ms_ticks = ms_ticks.wrapping_add(1);
                    if (ms_ticks % 100) == 0 {
                        PORTB.lat().inv(0x0004);
                    }
                    guard_ms += 1;
                    if guard_ms >= 2 {
                        break;
                    }
                }
                prev_t5 = cur_t5;
            }
            if guard_ms < 2 && sof_guard_ticks > 0 {
                let sof_t5 = usb::last_sof_tmr5();
                loop {
                    usb::poll();
                    event_queue.flush();
                    if event_queue.is_empty() {
                        if let Some(pkt) = pending_pen {
                            if usb::send_ep3_in(&pkt) {
                                pending_pen = None;
                            }
                        }
                    }
                    let cur_t5 = TIMER5.tmr().read();
                    if cur_t5 < prev_t5 {
                        ms_ticks = ms_ticks.wrapping_add(1);
                        if (ms_ticks % 100) == 0 {
                            PORTB.lat().inv(0x0004);
                        }
                    }
                    prev_t5 = cur_t5;
                    let elapsed = if cur_t5 >= sof_t5 {
                        cur_t5 - sof_t5
                    } else {
                        60_000 - sof_t5 + cur_t5
                    };
                    if elapsed >= sof_guard_ticks {
                        break;
                    }
                }
            }
            last_tmr5 = TIMER5.tmr().read();
        } else {
            let _ = usb::take_sof_tick();
        }

        // Execute one coil scan frame (polls `usb::poll()` right after the measured bursts).
        if let Some(frame) = scanner.scan_frame() {
            let _ = scanner.take_out_of_range_event(true);
            pen_active = true;
            let report = build_pen_report(frame);
            event_queue.flush();
            if event_queue.is_empty() && pending_pen.is_none() && usb::send_ep3_in(&report) {
                // Sent immediately.
            } else {
                pending_pen = Some(report);
            }
        } else if scanner.take_out_of_range_event(false) {
            pen_active = false;
            pending_pen = None;
            event_queue.send_or_push(build_leave_report());
        }
    }
}
