//! Build on a PC with rustc --test --edition=2024 tests/host.rs.
#![allow(dead_code)]
mod geometry;
#[path = "legacy.rs"]
mod legacy;
#[path = "../src/motion.rs"]
mod motion;
mod previous;
#[path = "../src/trace.rs"]
mod trace;
use motion::CoordFilter;

#[test]
fn first_sample_and_reentry_are_exact() {
    let mut f = CoordFilter::new();
    for &(x, y) in &[(0, 22219), (35560, 0), (0, 0), (35560, 22219), (171, 19)] {
        assert!(!f.jump(x, y, 72));
        assert_eq!(f.filter(x, y), (x, y));
        for _ in 0..300 {
            assert_eq!(f.filter(x, y), (x, y));
        }
        f.filter(1221, 1532);
        f.reset();
    }
}

#[test]
fn guard_does_not_consume_a_rejected_sample() {
    let mut f = CoordFilter::new();
    f.filter(10_000, 10_000);
    assert!(!f.jump(9928, 10_072, 72));
    for _ in 0..1000 {
        assert!(f.jump(9927, 10_073, 72));
        assert!(f.jump(10_073, 10_000, 72));
    }
    assert_eq!(f.filter(10_000, 10_000), (10_000, 10_000));
}

#[test]
fn bounded_for_all_u16_inputs_with_overflow_checks() {
    // Includes extremes beyond the calibrated physical range.
    let mut state = 0x5e9823b1u32;
    let mut next = || {
        state ^= state << 13;
        state ^= state >> 17;
        state ^= state << 5;
        state as u16
    };
    let mut f = CoordFilter::new();
    let mut prev = [0, 0];
    let mut out = [0, 0];
    f.filter(0, 0);
    for i in 0..250_000 {
        let v = match i % 67 {
            0 => [0, u16::MAX],
            1 => [u16::MAX, 0],
            2 => [u16::MAX; 2],
            _ => [next(), next()],
        };
        let (x, y) = f.filter(v[0], v[1]);
        for (k, a) in [x, y].into_iter().enumerate() {
            // v37 can move beyond the arithmetic mean, as far as the
            // current or preceding physical sample, never beyond both.
            assert!(a >= out[k].min(prev[k]).min(v[k]) && a <= out[k].max(prev[k]).max(v[k]));
        }
        prev = v;
        out = [x, y];
    }
}

#[test]
fn hard_stops_and_reversals_stay_inside_the_path() {
    for speed in [1, 2, 7, 10, 37, 110, 440, 1080] {
        let mut f = CoordFilter::new();
        let end = 31000 + speed * 24;
        for i in 0u16..24 {
            let (x, y) = f.filter(31000 + i * speed, 31000 - i * speed);
            assert!(x <= 31000 + i * speed && y >= 31000 - i * speed);
        }
        for _ in 0..15 {
            let (x, y) = f.filter(end, 62000 - end);
            assert!(x <= end && y >= 62000 - end);
        }
        for i in (0u16..24).rev() {
            let (x, y) = f.filter(31000 + i * speed, 31000 - i * speed);
            assert!(
                x <= end && x >= 31000 + i * speed && y >= 62000 - end && y <= 31000 - i * speed
            );
        }
        for _ in 0..800 {
            let (x, y) = f.filter(31000, 31000);
            assert!(x >= 31000 && y <= 31000);
        }
        assert_eq!(f.filter(31000, 31000), (31000, 31000));
    }
}

#[test]
fn axis_swap_and_sign_symmetry() {
    let mut a = CoordFilter::new();
    let mut b = CoordFilter::new();
    let mut c = CoordFilter::new();
    for t in 0u32..80_000 {
        let x = (t * 7 % 1200 + 10020) as u16;
        let y = (t * 11 % 1000 + 12050) as u16;
        let (p, q) = a.filter(x, y);
        assert_eq!(b.filter(y, x), (q, p));
        let (u, v) = c.filter(30_000 - x, 30_000 - y);
        assert!((p + u).abs_diff(30_000) <= 1);
        assert!((q + v).abs_diff(30_000) <= 1);
    }
}

#[test]
fn monotone_steps_and_exact_settling() {
    for step in [1, 2, 4, 8, 12, 16, 20, 32, 55, 100, 200, 1000, 10_000] {
        let mut f = CoordFilter::new();
        for _ in 0..250 {
            f.filter(1000, 11000);
        }
        let mut prev = 1000;
        for t in 1..=600 {
            let (x, y) = f.filter(1000 + step, 11000 - step);
            assert!(x >= prev && x <= 1000 + step && y >= 11000 - step);
            if t == 12 && step == 20 {
                assert!(x >= 1018);
            }
            prev = x;
        }
        assert_eq!(
            f.filter(1000 + step, 11000 - step),
            (1000 + step, 11000 - step)
        );
    }
}

#[test]
fn slow_line_delay_is_bounded() {
    for (v, limit) in [(1, 3.0), (2, 2.0), (5, 1.3), (20, 1.0), (80, 1.0)] {
        let mut old = legacy::CoordFilter::new(35560, 22219);
        let mut f = CoordFilter::new();
        let mut errors = [0u32; 2];
        for i in 0u16..400 {
            let x = 1000 + v * i.saturating_sub(160u16);
            let a = old.filter(x, 10000).0;
            let b = f.filter(x, 10000).0;
            if i >= 340 {
                errors[0] += u32::from(x - a);
                errors[1] += u32::from(x - b);
            }
        }
        assert!(errors[1] as f64 / (60. * v as f64) <= limit);
        if v <= 5 {
            assert!(errors[1] * 3 < errors[0]);
        }
    }
}

#[test]
fn alternating_noise_is_cancelled() {
    let mut f = CoordFilter::new();
    f.filter(1000, 1000);
    for t in 0..4000 {
        let x = if t % 2 == 0 { 1022 } else { 978 };
        let (a, b) = f.filter(x, 2000 - x);
        if t >= 400 {
            assert_eq!((a, b), (1000, 1000));
        }
    }
}

#[test]
fn eight_count_correction_with_period_four_interference() {
    // Both axes see a quarter-rate component. Keep the low-speed signal
    // at rest and measure five consecutive points at half of an X step.
    for (a, limit) in [(3i32, 12), (6, 16), (9, 40)] {
        let mut f = CoordFilter::new();
        let mut old = previous::CoordFilter::new();
        let mut held = [0; 2];
        let mut first = [None; 2];
        for i in 0..1024 {
            let x = 10000 + [a, 0, -a, 0][i % 4] + if i >= 560 { 8 } else { 0 };
            let y = 10000 + [0, -a, 0, a][i % 4];
            let p = old.filter(x as u16, y as u16);
            let q = f.filter(x as u16, y as u16);
            if (400..560).contains(&i) {
                assert!(q.0.abs_diff(10000) <= 1 && q.1.abs_diff(10000) <= 1);
            }
            if i >= 560 {
                for (j, out) in [p, q].into_iter().enumerate() {
                    held[j] = if out.0 >= 10004 { held[j] + 1 } else { 0 };
                    if held[j] == 5 && first[j].is_none() {
                        first[j] = Some(i + 1 - 560 - 4);
                    }
                }
            }
        }
        assert!(first[1].unwrap() <= limit);
        assert!(first[1].unwrap() < first[0].unwrap());
    }
}

#[test]
fn flick_stop_with_periodic_noise() {
    // 950 counts in a 34-frame raised cosine, then 24 frames at rest.
    // Compare the residual along the flick for the next 30 measurements.
    for a in [3i32, 5, 7, 9] {
        let mut f = CoordFilter::new();
        let mut old = previous::CoordFilter::new();
        let mut square = [0u32; 2];
        for i in 0usize..408 {
            let phase = i.saturating_sub(320).min(34) as f64 * std::f64::consts::PI / 34.;
            let step = (475. * (1. - phase.cos())).round() as i32;
            let x = (12000 + step + [a, -2, -a, 2][i % 4]) as u16;
            let y = (10000 + [2, a, 0, -a - 2][i % 4]) as u16;
            let pair = [old.filter(x, y), f.filter(x, y)];
            if i >= 378 {
                for (j, (p, _)) in pair.into_iter().enumerate() {
                    square[j] += u32::from(p.abs_diff(12950)).pow(2);
                }
            }
        }
        assert!(square[1] * 4 <= square[0]);
        assert!(square[1] <= 30 * 4);
    }
}

#[test]
fn trace_only_accepts_the_exact_protocol() {
    for mode in 0u8..=2 {
        let mut pkt = *b"\x02\xf9M7TRACE\x24\x00\x00";
        pkt[10] = mode;
        for n in 0..65 {
            assert_eq!(
                trace::request(&pkt, n),
                if n == 12 { Some(mode) } else { None }
            );
        }
        for i in 0..12 {
            for bit in 0..8 {
                let mut bad = pkt;
                bad[i] ^= 1 << bit;
                if i != 10 || bad[10] > 2 {
                    assert!(trace::request(&bad, 12).is_none());
                }
            }
        }
    }
}

#[test]
fn trace_roundtrip_and_reserved_clipping_codes() {
    for slot in 0..12 {
        for d in -50i32..=50 {
            let raw = ((500 + d) as u16, (500 - d) as u16);
            let (a, b) = trace::encode(2, (127, 127), slot, raw, (500, 500), (500, 500));
            assert!(a >= 0 && b >= 0);
            let (a, b) = (a as u8, b as u8);
            assert_eq!(slot % 4, (a >> 6) + 2 * (b >> 6));
            assert_eq!(i32::from(a & 63) - 31, d.clamp(-31, 32));
            assert_eq!(i32::from(b & 63) - 31, (-d).clamp(-31, 32));
            assert_eq!(
                trace::encode(1, (114, 126), slot, raw, (500, 500), (500, 500)),
                (114, 126)
            );
            assert_eq!(
                trace::encode(0, (114, 126), slot, raw, (500, 500), (500, 500)),
                (0, 0)
            );
        }
    }
}

#[test]
fn trace_fast_motion_signed_halfstep() {
    for speed in -151i32..=151 {
        let out = (1000, 1000);
        let prev = ((1000 - speed) as u16, (1000 + speed) as u16);
        let raw = (
            (1000 + speed / 2 - 9) as u16,
            (1000 - speed / 2 + 13) as u16,
        );
        let (x, y) = trace::encode(2, (0, 0), 3, raw, out, prev);
        assert_eq!((x, y), (64 + 31 - 9, 64 + 31 + 13));
    }
}

#[path = "../src/calibration.rs"]
mod calibration;
#[path = "../src/scan_tables.rs"]
mod scan_tables;

/// Apply stock piecewise-linear edge/nonlinearity correction LUT (`0x9D01AEF0` / `0x9D01AFBC`) via binary search.
fn linearize_axis(
    raw: u32,
    lut: &[u32],
    min_val: u32,
    max_clamp: u32,
    out_clamp: u32,
    step: u32,
) -> u32 {
    if raw <= min_val {
        return min_val;
    }
    if raw >= max_clamp || lut.len() < 2 {
        return out_clamp;
    }
    let mut lo = 0usize;
    let mut hi = lut.len() - 1;
    if raw > lut[hi] {
        return out_clamp;
    }
    while lo + 1 < hi {
        let mid = (lo + hi) >> 1;
        if lut[mid] <= raw {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let lo_v = lut[lo];
    let hi_v = lut[lo + 1];
    let span = (hi_v - lo_v).max(1);
    min_val + (lo as u32) * step + ((raw - lo_v) * step) / span
}

#[test]
fn calibration_matches_v34_for_every_u16() {
    use scan_tables::*;
    for t in 0..=u16::MAX as u32 {
        assert_eq!(
            calibration::x(t),
            linearize_axis(
                t,
                &X_LIN_LUT,
                XLUT_MIN,
                XLUT_MAX_CLAMP,
                XLUT_OUT_CLAMP,
                XLUT_STEP
            )
        );
        assert_eq!(
            calibration::y(t),
            linearize_axis(
                t,
                &Y_LIN_LUT,
                YLUT_MIN,
                YLUT_MAX_CLAMP,
                YLUT_OUT_CLAMP,
                YLUT_STEP
            )
        );
    }
}
