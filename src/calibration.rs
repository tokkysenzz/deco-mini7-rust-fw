//! Exact stock piecewise-linear calibration. Both irregular edges are
//! tabulated at build time. The middle has unit slope. This removes variable
//! divisions from the corner path without allocating any RAM.

use crate::scan_tables::*;

const fn edges<const N: usize>(
    lut: &[u32],
    min: u32,
    stop: u32,
    step: u32,
    high: usize,
) -> [u16; N] {
    assert!(min == lut[0] && stop == lut[lut.len() - 1] + 1);
    let mut i = 1;
    while i < lut.len() {
        assert!(lut[i] > lut[i - 1]);
        if i > 13 && i <= high {
            assert!(lut[i] - lut[i - 1] == step);
        }
        i += 1;
    }
    let mut values = [0; N];
    let mut j = 0;
    let mut raw = min;
    i = 0;
    while raw < stop {
        if raw == lut[13] {
            raw = lut[high] + 1;
        }
        while j + 2 < lut.len() && lut[j + 1] <= raw {
            j += 1;
        }
        let v = min + j as u32 * step + (raw - lut[j]) * step / (lut[j + 1] - lut[j]);
        assert!(v <= u16::MAX as u32);
        values[i] = v as u16;
        raw += 1;
        i += 1;
    }
    assert!(i == N);
    values
}

const XN: usize = (X_LIN_LUT[13] - XLUT_MIN + XLUT_MAX_CLAMP - X_LIN_LUT[81] - 1) as usize;
const YN: usize = (Y_LIN_LUT[13] - YLUT_MIN + YLUT_MAX_CLAMP - Y_LIN_LUT[48] - 1) as usize;
static X_EDGE: [u16; XN] = edges(&X_LIN_LUT, XLUT_MIN, XLUT_MAX_CLAMP, XLUT_STEP, 81);
static Y_EDGE: [u16; YN] = edges(&Y_LIN_LUT, YLUT_MIN, YLUT_MAX_CLAMP, YLUT_STEP, 48);

#[inline(always)]
fn lookup(
    raw: u32,
    min: u32,
    stop: u32,
    end: u32,
    low: u32,
    high: u32,
    offset: u32,
    edge: &[u16],
) -> u32 {
    if (low..=high).contains(&raw) {
        return raw + offset;
    }
    if raw >= stop {
        return end;
    }
    let x = raw.saturating_sub(min);
    let ix = if raw < low { x } else { x - (high - low + 1) };
    u32::from(edge[ix as usize])
}

#[inline(always)]
pub fn x(raw: u32) -> u32 {
    lookup(
        raw,
        XLUT_MIN,
        XLUT_MAX_CLAMP,
        XLUT_OUT_CLAMP,
        X_LIN_LUT[13],
        X_LIN_LUT[81],
        XLUT_MIN + 13 * XLUT_STEP - X_LIN_LUT[13],
        &X_EDGE,
    )
}

#[inline(always)]
pub fn y(raw: u32) -> u32 {
    lookup(
        raw,
        YLUT_MIN,
        YLUT_MAX_CLAMP,
        YLUT_OUT_CLAMP,
        Y_LIN_LUT[13],
        Y_LIN_LUT[48],
        YLUT_MIN + 13 * YLUT_STEP - Y_LIN_LUT[13],
        &Y_EDGE,
    )
}
