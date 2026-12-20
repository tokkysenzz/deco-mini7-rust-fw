//! Differential checks for the five-coil postprocessing on both axes.
#[path = "../src/fine.rs"]
mod fine;
#[path = "fine_v36.rs"]
mod original;

use crate::scan_tables::PEN_DETECT_DELTA;

fn check(center: usize, passive: &[u16], leak: u32, raw: [u32; 5]) {
    let coils = fine::centered_5_coils(center, passive.len());
    assert_eq!(coils, original::centered_5_coils(center, passive.len()));
    let mut old = raw;
    let mut max = 0;
    for (i, &c) in coils.iter().enumerate() {
        let baseline = u32::from(passive[c - 1]) + if c == center { leak } else { 0 };
        old[i] = old[i].saturating_sub(baseline);
        max = max.max(old[i]);
    }
    let mut new = raw;
    let peak = fine::compensate(&mut new, passive, coils[0], center, leak);
    assert_eq!(new, old);
    assert_eq!(peak.value, max);
    assert_eq!(Some(peak.index), old.iter().position(|&x| x == max));
    let actual =
        (peak.value > PEN_DETECT_DELTA).then(|| fine::interpolate(&coils, &new, peak.index));
    let expected = original::interp_coil_pos(&coils, &old, PEN_DETECT_DELTA);
    assert_eq!(actual, expected);
    if let Some((new_peak, _)) = actual {
        assert_eq!(
            fine::update_tx_center(center, &coils, &new, new_peak),
            original::update_tx_center(center, &coils, &old, new_peak)
        );
    }
}

#[test]
fn every_center_and_all_ties_near_detection_threshold() {
    // All 5^5 combinations at every X/Y center, including equal maxima.
    for n in [21, 33] {
        let passive = &[0u16; 33][..n];
        for center in 1..=n {
            for mut k in 0..3125 {
                let v = std::array::from_fn(|_| {
                    let a = [0, 29, 30, 31, 5115][k % 5];
                    k /= 5;
                    a
                });
                check(center, passive, 0, v);
            }
        }
    }
}

#[test]
fn independent_coil_background_and_center_leak_match_v36() {
    let mut state = 0x5ece498du32;
    let mut next = || {
        state ^= state << 13;
        state ^= state >> 17;
        state ^= state << 5;
        state
    };
    for pass in 0..250_000 {
        let n = if pass % 2 == 0 { 21 } else { 33 };
        let center = (next() as usize % n) + 1;
        let mut baseline = [0u16; 33];
        for b in &mut baseline[..n] {
            *b = if pass % 13 == 0 {
                next() as u16
            } else {
                (next() % 1600) as u16
            };
        }
        let leak = next() % 321;
        check(
            center,
            &baseline[..n],
            leak,
            std::array::from_fn(|_| next() % 5116),
        );
    }
}
