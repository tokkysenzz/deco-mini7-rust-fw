//! Volatile diagnostics for the existing 12-byte vendor HID interface.
//! Mode 0 is normal operation. No flash writes, no new report IDs or endpoints.
pub const TIMEOUT_SOF: u32 = 360_000;

pub fn request(p: &[u8; 12], n: usize) -> Option<u8> {
    // Compare the entire fixed header as two words and one halfword. Avoid the
    // freestanding byte-at-a-time memcmp on a late EP3 OUT transaction.
    let [a, b, c, d, e, f, g, h, i, j, mode, end] = *p;
    if n == 12
        && u32::from_le_bytes([a, b, c, d]) == u32::from_le_bytes(*b"\x02\xf9M7")
        && u32::from_le_bytes([e, f, g, h]) == u32::from_le_bytes(*b"TRAC")
        && u16::from_le_bytes([i, j]) == u16::from_le_bytes(*b"E\x24")
        && mode <= 2
        && end == 0
    {
        Some(mode)
    } else {
        None
    }
}

#[inline(always)]
fn residual(raw: u16, out: u16, previous: u16) -> u8 {
    // Predict the half-frame delay of the two-sample mean. The host can
    // reconstruct this term from consecutive outputs, even on a fast flick.
    let delta = (i32::from(out) - i32::from(previous)) / 2;
    (i32::from(raw) - i32::from(out) - delta + 31).clamp(0, 63) as u8
}

pub fn encode(
    mode: u8,
    diag: (u8, u8),
    slot: u8,
    raw: (u16, u16),
    out: (u16, u16),
    previous: (u16, u16),
) -> (i8, i8) {
    match mode {
        1 => (diag.0 as i8, diag.1 as i8),
        2 => {
            // Each axis carries a signed residual plus one bit of the mod-4
            // measurement index. Codes 0 and 63 mean clipped, never exact.
            let dx = residual(raw.0, out.0, previous.0);
            let dy = residual(raw.1, out.1, previous.1);
            (
                (dx | ((slot & 1) << 6)) as i8,
                (dy | ((slot & 2) << 5)) as i8,
            )
        }
        _ => (0, 0),
    }
}
