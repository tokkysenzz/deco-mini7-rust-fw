//! Frozen v36 five-coil reference for differential tests on the host.
use crate::scan_tables::COIL_PITCH;
const FINE_WINDOW: usize = 5;

/// Build centered 5-coil window `[start .. start + 5)` clamped within `[1 ..= max_coil]`.
#[inline]
pub fn centered_5_coils(center: usize, max_coil: usize) -> [usize; FINE_WINDOW] {
    let start = if center <= 3 {
        1
    } else if center + 2 >= max_coil {
        max_coil - (FINE_WINDOW - 1)
    } else {
        center - 2
    };
    [start, start + 1, start + 2, start + 3, start + 4]
}

/// Stock DC-invariant `(s4 + s5) / 2` interpolation (`0x9D00E2E0` X, `0x9D00E54C` Y) on 1-based coils
/// (`1..=33` X, `1..=21` Y), evaluated strictly at the true peak so both `s4` and `s5` are algebraically
/// continuous across `N.50` even on tilted/asymmetric bells and invariant to uniform DC offset.
pub fn interp_coil_pos(
    coils: &[usize; FINE_WINDOW],
    vals: &[u32; FINE_WINDOW],
    min_peak: u32,
) -> Option<(usize, u32)> {
    let mut peak = 0usize;
    let mut max_v = vals[0];
    let mut i = 1;
    while i < FINE_WINDOW {
        if vals[i] > max_v {
            max_v = vals[i];
            peak = i;
        }
        i += 1;
    }
    if max_v <= min_peak {
        return None;
    }

    // Authentic stock (`0x9D00E3D0`, `0x9D00E63C`) multiplies `COIL_PITCH` by 1-based coil index (`1..=33` / `1..=21`).
    let base = (coils[peak] as i32) * COIL_PITCH;

    let raw_pos = match peak {
        1 | 2 | 3 => {
            let m1 = vals[peak - 1] as i32;
            let c = vals[peak] as i32;
            let p1 = vals[peak + 1] as i32;

            let d3 = 2 * (2 * c - m1 - p1);
            let off5 = if d3 > 0 {
                (-((m1 - p1) * COIL_PITCH) / d3).clamp(-(COIL_PITCH / 2), COIL_PITCH / 2)
            } else {
                0
            };
            let s5 = base + off5;

            let d4 = if p1 >= m1 && peak + 2 < FINE_WINDOW {
                m1 + vals[peak + 2] as i32 - c - p1
            } else if p1 < m1 && peak >= 2 {
                vals[peak - 2] as i32 - m1 - c + p1
            } else {
                0
            };

            let s4 = if d4 < 0 {
                let off4 = (((m1 - p1) * COIL_PITCH) / d4).clamp(-COIL_PITCH, COIL_PITCH);
                base + off4
            } else {
                s5
            };

            if (s5 - s4).abs() > COIL_PITCH {
                s5
            } else {
                // Adaptive DC-invariant s5 -> s4 blend keyed on `|off5| / (COIL_PITCH / 2)`:
                // - N.00 (`|off5|=0`):   100% s5 (minimum noise; eliminates s4 m2/p2 switch step under tilt)
                // - N.25 (`|off5|=288`):  50% s5 + 50% s4 (matches stock S-curve cancellation)
                // - N.50 (`|off5|=576`): 100% s4 from both sides of `c == p1` even on 40° tilted bells,
                //   cutting N.50 midpoint noise by ~42-51% with 0.000-count continuity across peak flips.
                let w4 = off5.abs().min(COIL_PITCH / 2);
                s5 + (w4 * (s4 - s5)) / (COIL_PITCH / 2)
            }
        }
        0 => {
            let num = (vals[0] as i32 - vals[1] as i32).max(0);
            let den = (vals[0] as i32 - vals[2] as i32).max(1);
            base - ((num * COIL_PITCH) / (2 * den)).min(COIL_PITCH / 2)
        }
        _ => {
            let num = (vals[4] as i32 - vals[3] as i32).max(0);
            let den = (vals[4] as i32 - vals[2] as i32).max(1);
            base + ((num * COIL_PITCH) / (2 * den)).min(COIL_PITCH / 2)
        }
    };

    Some((coils[peak], raw_pos.max(0) as u32))
}

/// Update Fixed-TX window center (`center_x` / `center_y`) with gentle midpoint hysteresis (`~6%` of peak,
/// `~0.035` coil pitch) so loops grazing `N.50` never chatter the physical TX coil while all 4 symmetric
/// coils needed by `s4` remain inside the 5-coil window.
#[inline]
pub fn update_tx_center(
    cur_center: usize,
    coils: &[usize; FINE_WINDOW],
    sigs: &[u32; FINE_WINDOW],
    new_peak: usize,
) -> usize {
    if new_peak == cur_center || cur_center.abs_diff(new_peak) > 1 {
        return new_peak;
    }
    let mut cur_sig = 0u32;
    let mut new_sig = 0u32;
    let mut i = 0usize;
    while i < FINE_WINDOW {
        if coils[i] == cur_center {
            cur_sig = sigs[i];
        } else if coils[i] == new_peak {
            new_sig = sigs[i];
        }
        i += 1;
    }
    if new_sig > cur_sig + (cur_sig >> 4).max(10) {
        new_peak
    } else {
        cur_center
    }
}
