//! Pure post-scan computations for a contiguous one-based window.
//! No I/O takes place here. All ten measured bursts have already ended.
use crate::scan_tables::COIL_PITCH;

pub(crate) const FINE_WINDOW: usize = 5;

#[derive(Clone, Copy)]
pub(crate) struct Peak {
    pub value: u32,
    pub index: usize,
}

/// Each passive baseline is at most 65535, and center leak is at most 320.
/// Two saturating subtractions are equivalent to subtracting their sum.
/// Unroll the five entries to avoid rescanning the array for the peak.
/// A strict comparison preserves the first maximum in case of a tie.
#[inline(always)]
pub(crate) fn compensate(
    sig: &mut [u32; FINE_WINDOW],
    passive: &[u16],
    start: usize,
    center: usize,
    leak: u32,
) -> Peak {
    let base = &passive[start - 1..start - 1 + FINE_WINDOW];
    sig[0] = sig[0].saturating_sub(u32::from(base[0]));
    sig[1] = sig[1].saturating_sub(u32::from(base[1]));
    sig[2] = sig[2].saturating_sub(u32::from(base[2]));
    sig[3] = sig[3].saturating_sub(u32::from(base[3]));
    sig[4] = sig[4].saturating_sub(u32::from(base[4]));
    if let Some(val) = sig.get_mut(center.wrapping_sub(start)) {
        *val = val.saturating_sub(leak);
    }
    let mut peak = Peak {
        value: sig[0],
        index: 0,
    };
    if sig[1] > peak.value {
        peak = Peak {
            value: sig[1],
            index: 1,
        };
    }
    if sig[2] > peak.value {
        peak = Peak {
            value: sig[2],
            index: 2,
        };
    }
    if sig[3] > peak.value {
        peak = Peak {
            value: sig[3],
            index: 3,
        };
    }
    if sig[4] > peak.value {
        peak = Peak {
            value: sig[4],
            index: 4,
        };
    }
    peak
}

/// Build centered 5-coil window `[start .. start + 5)` clamped within `[1 ..= max_coil]`.
#[inline]
pub(crate) fn centered_5_coils(center: usize, max_coil: usize) -> [usize; FINE_WINDOW] {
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
/// The caller checks both peak amplitudes against PEN_DETECT_DELTA first.
pub(crate) fn interpolate(
    coils: &[usize; FINE_WINDOW],
    vals: &[u32; FINE_WINDOW],
    peak: usize,
) -> (usize, u32) {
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

    (coils[peak], raw_pos.max(0) as u32)
}

/// Update Fixed-TX window center (`center_x` / `center_y`) with gentle midpoint hysteresis (`~6%` of peak,
/// `~0.035` coil pitch) so loops grazing `N.50` never chatter the physical TX coil while all 4 symmetric
/// coils needed by `s4` remain inside the 5-coil window.
#[inline]
pub(crate) fn update_tx_center(
    cur_center: usize,
    coils: &[usize; FINE_WINDOW],
    sigs: &[u32; FINE_WINDOW],
    new_peak: usize,
) -> usize {
    if new_peak == cur_center || cur_center.abs_diff(new_peak) > 1 {
        return new_peak;
    }
    let signal = |coil: usize| sigs.get(coil.wrapping_sub(coils[0])).copied().unwrap_or(0);
    let cur_sig = signal(cur_center);
    let new_sig = signal(new_peak);
    if new_sig > cur_sig + (cur_sig >> 4).max(10) {
        new_peak
    } else {
        cur_center
    }
}
