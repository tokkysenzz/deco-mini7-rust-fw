//! 1 kHz tablet-coordinate filter. All values are in counts, not display pixels.
//! One frame is one accepted XY measurement. Held reports never advance state.
//! The two-point mean cancels alternating noise. A quiet output quantizer
//! suppresses sub-pixel changes at rest without freezing the internal state.

#[inline(always)]
fn norm(x: i32, y: i32) -> i32 {
    let (a, b) = (x.abs(), y.abs());
    (a.max(b) * 246 + a.min(b) * 102) >> 8
}

#[inline(always)]
fn decay(delta: i32, shift: u32) -> i32 {
    // Signed division rounds towards zero. Ensure the last LSB also settles.
    let d = delta / (1 << shift);
    if d == 0 { delta.signum() } else { d }
}

#[derive(Clone, Copy)]
struct Axis {
    prev: i32,
    delta: i32,
    mean_q4: i32,
    trend_q4: i32,
    speed_q8: i32,
    slow_q12: i32,
    pos_q12: i32,
    published: i32,
}

impl Axis {
    const fn new(x: i32) -> Self {
        Self {
            prev: x,
            delta: 0,
            mean_q4: x << 4,
            trend_q4: x << 4,
            speed_q8: 0,
            slow_q12: 0,
            pos_q12: x << 12,
            published: x,
        }
    }

    #[inline(always)]
    fn observe(&mut self, x: i32) -> (i32, i32) {
        let mean = (x + self.prev) << 3; // Q4, average of the two newest raw positions
        let delta = x - self.prev;
        let acc = delta - self.delta;
        self.delta = delta;
        self.prev = x;
        let d = decay(mean - self.mean_q4, 2);
        self.mean_q4 += d;
        self.trend_q4 += decay(self.mean_q4 - self.trend_q4, 2);
        let inst = (d << 4).clamp(-(256 << 8), 256 << 8);
        self.speed_q8 += decay(inst - self.speed_q8, 3);
        self.slow_q12 += decay((self.speed_q8 << 4) - self.slow_q12, 4);
        (mean, acc)
    }

    #[inline(always)]
    fn advance(&mut self, mean_q4: i32, gain: i32, follow: i32, mix: i32, band: i32) -> u16 {
        let error = (mean_q4 << 8) - self.pos_q12;
        // Exact unsigned Q12 product using two 32-bit multiplies. With an input
        // bounded by u16::MAX, (abs(error) >> 8) * 2048 fits in u32.
        let mag = error.unsigned_abs();
        let hi = (mag >> 8) * gain as u32;
        let lo = (mag & 255) * gain as u32;
        let step = (hi >> 4) + ((((hi & 15) << 8) + lo) >> 12);
        let feedback = (step as i32).max(1) * error.signum();
        // Blend the two speeds near rest and compensate slow-estimator lag
        // during fast movements. Never extrapolate past the observed pair.
        let diff = self.speed_q8 - self.slow_q12 / 16;
        // (mean - trend) / 3 estimates velocity over a shorter interval.
        // A half-weight term helps a newly accelerating pen catch up.
        let short = (((self.mean_q4 - self.trend_q4) * 8) / 3).clamp(-32768, 32768);
        let speed = self.speed_q8 / 2 + short + (diff * mix) / 1024;
        let advance = feedback + (speed * follow) / 256;
        let before = self.prev - self.delta;
        let lo = self.prev.min(before) << 12;
        let hi = self.prev.max(before) << 12;
        self.pos_q12 = (self.pos_q12 + advance).clamp(lo.min(self.pos_q12), hi.max(self.pos_q12));
        // Follow the nearest edge of a Schmitt band. It shrinks to zero
        // during motion or on clean constant input, even for one-count steps.
        let center = self.pos_q12 + 2048;
        self.published = self
            .published
            .clamp((center - band) >> 12, (center + band) >> 12);
        self.published as u16
    }
}

pub struct CoordFilter {
    x: Axis,
    y: Axis,
    gain: i32,
    noise_q6: i32,
    initialized: bool,
}

impl CoordFilter {
    pub const fn new() -> Self {
        Self {
            x: Axis::new(0),
            y: Axis::new(0),
            gain: 96,
            noise_q6: 16 << 6,
            initialized: false,
        }
    }

    pub fn reset(&mut self) {
        self.initialized = false;
    }

    /// Reject isolated large discontinuities only in the weak fringe.
    pub fn jump(&self, x: u16, y: u16, max_error: i32) -> bool {
        self.initialized
            && ((i32::from(x) - self.x.prev - self.x.speed_q8 / 256).abs() > max_error
                || (i32::from(y) - self.y.prev - self.y.speed_q8 / 256).abs() > max_error)
    }

    #[inline(never)]
    pub fn filter(&mut self, x: u16, y: u16) -> (u16, u16) {
        if !self.initialized {
            self.initialized = true;
            self.x = Axis::new(i32::from(x));
            self.y = Axis::new(i32::from(y));
            self.gain = 96;
            self.noise_q6 = 16 << 6;
            return (x, y);
        }
        let (mx, ax) = self.x.observe(i32::from(x));
        let (my, ay) = self.y.observe(i32::from(y));
        // Second differences vanish on a straight constant-speed ramp. Clipping
        // prevents one large jump from pushing the thresholds up for seconds.
        let acc = norm(ax, ay).min(48);
        self.noise_q6 += decay((acc << 6) - self.noise_q6, 6);
        let noise = ((self.noise_q6 + 32) >> 6).clamp(5, 30);
        let floor = 48 + (15 - noise).max(0) * 8;
        let slow = norm(self.x.slow_q12 / 16, self.y.slow_q12 / 16);
        let fast = norm(self.x.speed_q8, self.y.speed_q8);
        let slow_gain = (((slow - 16 - (5 * noise / 2)) * 3) >> 1).clamp(0, 512);
        let fast_gain = ((fast - 20 * noise) * 7) >> 4;
        let motion = floor + slow_gain.max(fast_gain);

        // A short displacement can end before the slow estimate has risen.
        // Use the smaller of present and persistent error, plus a separate
        // path to escape immediately on large flicks.
        let ex = (self.x.pos_q12 + 128) >> 8;
        let ey = (self.y.pos_q12 + 128) >> 8;
        let now = norm(mx - ex, my - ey);
        let sustained = norm(self.x.trend_q4 - ex, self.y.trend_q4 - ey);
        let small = ((sustained.min(now) - noise * 7) * 12).min(576);
        let flick = (now - noise * 29) * 7;
        // Rising hand speed plus a large residual indicates an accelerating
        // stroke. Either one alone can be caused by a noisy stationary pen.
        let accel = ((fast - 640) * 4).min((now - 9 * noise - ((fast * 7) >> 7)) * 7);
        let target = motion.max(small).max(flick).max(accel).min(2048);
        let gain = target.clamp(self.gain - 160, self.gain + 1024);
        self.gain = gain;
        let signal = (gain - floor).max(0);
        let follow = ((signal * 32).min(4096) * (4096 - gain)) >> 12;
        let turn = norm(
            self.x.speed_q8 - self.x.slow_q12 / 16,
            self.y.speed_q8 - self.y.slow_q12 / 16,
        );
        let mix = (fast.max(turn + turn / 2) - 768).clamp(-512, 512);
        let band = (5120 - 32 * signal).clamp(0, (noise - 5) * 512);
        (
            self.x.advance(mx, gain, follow, mix, band),
            self.y.advance(my, gain, follow, mix, band),
        )
    }
}
