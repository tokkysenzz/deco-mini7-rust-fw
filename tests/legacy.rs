// Reference from the pre-v35 Rust firmware. Host comparison only.
/// Fast octant Euclidean norm approximation (`max + 0.398 * min`, <= 3.5% error) without integer square root.
#[inline]
fn fast_hypot(a: u32, b: u32) -> u32 {
    let (hi, lo) = if a >= b { (a, b) } else { (b, a) };
    (hi * 246 + lo * 102) >> 8
}

/// Symmetric signed power-of-two shift toward zero (eliminates negative-direction `>>` stall bias).
#[inline(always)]
fn div_pow2_sym(x: i32, sh: u32) -> i32 {
    if x >= 0 {
        x >> sh
    } else {
        -((-x) >> sh)
    }
}

/// Symmetric signed decay step toward zero with guaranteed 1-LSB convergence to exact target.
#[inline(always)]
fn decay_step_sym(diff: i32, sh: u32) -> i32 {
    if diff == 0 {
        return 0;
    }
    let step = div_pow2_sym(diff, sh);
    if step == 0 {
        diff.signum()
    } else {
        step
    }
}

/// Bit-exact 32-bit `Q12` exponential step without 64-bit software multiply (`__muldi3`).
#[inline]
fn step_q12(state: &mut i32, target: i32, alpha_q12: i32) {
    let diff = target - *state;
    if diff == 0 {
        return;
    }
    let mag = diff.unsigned_abs();
    let alpha = alpha_q12 as u32;
    let hi_p = (mag >> 8) * alpha;
    let lo_p = (mag & 0xFF) * alpha;
    let mut step = (hi_p >> 4) + ((((hi_p & 0xF) << 8) + lo_p) >> 12);
    if step == 0 {
        step = 1;
    }
    if diff > 0 {
        *state += step as i32;
    } else {
        *state -= step as i32;
    }
}

/// Clean 2D speed-coupled 1-pole post-FIR coordinate filter (`fc ~ 7.5 Hz` static -> `~180 Hz` moving,
/// `< 1.0 ms` total moving lag including 0.5 ms 500 Hz Nyquist FIR zero).
///
/// Key properties verified against `v16` regressions:
/// - 500 Hz FIR zero `(r[n] + r[n-1]) / 2` runs *before* velocity and error gating (500 Hz glitches cannot pump `alpha`).
/// - No `serr_q0` lag-feedback loop (zero limit-cycle oscillation on slow `1..5 counts/ms` ramps).
/// - Fixed `VEL_CLAMP_Q8 = 256 << 8` and symmetric round-toward-zero shifts (`+v` and `-v` settle to exact `0`).
pub struct CoordFilter {
    s1x: i32,
    s1y: i32,
    ex_q4: i32,
    ey_q4: i32,
    vx_q8: i32,
    vy_q8: i32,
    prev_rx: i32,
    prev_ry: i32,
    prev_a: i32,
    max_x: u16,
    max_y: u16,
    initialized: bool,
}

impl CoordFilter {
    const A_LO_Q12: i32 = 96; // ~3.7 Hz true-AFK hold (~0.07 px static stability on 44 mm area)
    const A_HI_Q12: i32 = 2800; // ~180 Hz moving (< 1.0 ms total lag — no heavy stock smoothing)
    const SPD_LO_Q8: u32 = 192; // 0.75 counts/ms (opens gently right above static tremor floor)
    const SPD_HI_Q8: u32 = 2240; // 8.75 counts/ms (exact 2048 span -> << 1 Q12 without division)
    const ERR_DEAD_Q0: u32 = 56; // Strictly above max 34-cnt slow-loop lag -> zero tripwire snaps
    const VEL_CLAMP_Q8: i32 = 256 << 8; // 256.0 counts/ms in Q8
    const MAX_A_DROP: i32 = 32;
    const MAX_A_RISE_SLOW: i32 = 128; // Silky-smooth alpha glide on slow/medium loops (zero sharp accel)
    const MAX_A_RISE_FAST: i32 = 960; // Instant breakout on fast osu! flicks (err_q0 > 56)

    pub const fn new(max_x: u16, max_y: u16) -> Self {
        Self {
            s1x: 0,
            s1y: 0,
            ex_q4: 0,
            ey_q4: 0,
            vx_q8: 0,
            vy_q8: 0,
            prev_rx: 0,
            prev_ry: 0,
            prev_a: Self::A_LO_Q12,
            max_x,
            max_y,
            initialized: false,
        }
    }

    fn reset(&mut self) {
        self.ex_q4 = 0;
        self.ey_q4 = 0;
        self.vx_q8 = 0;
        self.vy_q8 = 0;
        self.prev_rx = 0;
        self.prev_ry = 0;
        self.prev_a = Self::A_LO_Q12;
        self.initialized = false;
    }

    pub fn filter(&mut self, rx: u16, ry: u16) -> (u16, u16) {
        let rx_i = i32::from(rx);
        let ry_i = i32::from(ry);
        if !self.initialized {
            self.s1x = rx_i << 12;
            self.s1y = ry_i << 12;
            self.ex_q4 = rx_i << 4;
            self.ey_q4 = ry_i << 4;
            self.vx_q8 = 0;
            self.vy_q8 = 0;
            self.prev_rx = rx_i;
            self.prev_ry = ry_i;
            self.prev_a = Self::A_LO_Q12;
            self.initialized = true;
            return (rx.min(self.max_x), ry.min(self.max_y));
        }

        // Exact half-sample linear-phase 500 Hz Nyquist FIR zero (`Q1`) BEFORE velocity/error gating.
        let fx_q1 = rx_i + self.prev_rx;
        let fy_q1 = ry_i + self.prev_ry;
        self.prev_rx = rx_i;
        self.prev_ry = ry_i;

        // Post-FIR velocity envelope with symmetric round-toward-zero convergence.
        let sdx_q4 = decay_step_sym((fx_q1 << 3) - self.ex_q4, 2);
        let sdy_q4 = decay_step_sym((fy_q1 << 3) - self.ey_q4, 2);
        self.ex_q4 += sdx_q4;
        self.ey_q4 += sdy_q4;

        let dx_c = (sdx_q4 << 4).clamp(-Self::VEL_CLAMP_Q8, Self::VEL_CLAMP_Q8);
        let dy_c = (sdy_q4 << 4).clamp(-Self::VEL_CLAMP_Q8, Self::VEL_CLAMP_Q8);
        self.vx_q8 += decay_step_sym(dx_c - self.vx_q8, 3);
        self.vy_q8 += decay_step_sym(dy_c - self.vy_q8, 3);

        let vx_q6 = self.vx_q8.unsigned_abs() >> 2;
        let vy_q6 = self.vy_q8.unsigned_abs() >> 2;
        let spd_q8 = fast_hypot(vx_q6, vy_q6) << 2;

        // Large-jump escape using post-FIR position (immune to 500 Hz alternating glitches).
        let cur_x = (self.s1x + 2048) >> 12;
        let cur_y = (self.s1y + 2048) >> 12;
        let ex_u = ((fx_q1 >> 1) - cur_x).unsigned_abs();
        let ey_u = ((fy_q1 >> 1) - cur_y).unsigned_abs();
        let err_q0 = fast_hypot(ex_u, ey_u);
        let err_over = err_q0.saturating_sub(Self::ERR_DEAD_Q0);
        let err_spd_q8 = err_over << 5;
        let spd_eff = spd_q8.max(err_spd_q8);

        let a_tgt = if spd_eff <= Self::SPD_LO_Q8 {
            Self::A_LO_Q12
        } else if spd_eff >= Self::SPD_HI_Q8 {
            Self::A_HI_Q12
        } else {
            // Convex 0.25*u + 0.75*u^2 curve over 0.75..8.75 cnt/ms (exact 2048 Q8 span -> << 1 Q12):
            // non-zero initial slope caps slow-loop lag <= 34 cnt (< ERR_DEAD = 56 -> 0 stick-slip whips),
            // while staying low across 1.4..6.0 cnt/ms to preserve v22's ~0.25..0.50 px loop smoothness.
            let u = ((spd_eff - Self::SPD_LO_Q8) << 1) as i32;
            let t = (u >> 2) + ((3 * ((u * u) >> 12)) >> 2);
            Self::A_LO_Q12 + (((Self::A_HI_Q12 - Self::A_LO_Q12) * t) >> 12)
        };
        let max_rise = if err_over > 0 {
            Self::MAX_A_RISE_FAST
        } else {
            Self::MAX_A_RISE_SLOW
        };
        let a_floor = (self.prev_a - Self::MAX_A_DROP).max(Self::A_LO_Q12);
        let a_ceil = (self.prev_a + max_rise).min(Self::A_HI_Q12);
        let a = a_tgt.min(a_ceil).max(a_floor);
        self.prev_a = a;

        step_q12(&mut self.s1x, fx_q1 << 11, a);
        step_q12(&mut self.s1y, fy_q1 << 11, a);

        let ox = ((self.s1x + 2048) >> 12).clamp(0, i32::from(self.max_x)) as u16;
        let oy = ((self.s1y + 2048) >> 12).clamp(0, i32::from(self.max_y)) as u16;
        (ox, oy)
    }
}
