//! 1 kHz tablet-coordinate filter. All values are in counts, not display pixels.
//! One frame is one accepted XY measurement. Held reports never advance state.
//! The two-point mean cancels alternating noise. A fast and a slow velocity
//! estimate permit a quiet idle gain without imposing that gain on slow lines.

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
    fn advance(&mut self, mean_q4: i32, gain: i32, follow: i32) -> u16 {
        let error = (mean_q4 << 8) - self.pos_q12;
        // Exact unsigned Q12 product using two 32-bit multiplies. With an input
        // bounded by u16::MAX, (abs(error) >> 8) * 2560 fits in u32.
        let mag = error.unsigned_abs();
        let hi = (mag >> 8) * gain as u32;
        let lo = (mag & 255) * gain as u32;
        let step = (hi >> 4) + ((((hi & 15) << 8) + lo) >> 12);
        // Use the signed velocity only to close part of the remaining error.
        // Never project past the two-point mean, even at a sudden stop/reversal.
        let extra = (self.speed_q8 * follow) / 256;
        let toward = if error < 0 { -extra } else { extra };
        let moved = (step + toward.max(0) as u32).max(1).min(mag) as i32;
        self.pos_q12 += if error < 0 { -moved } else { moved };
        ((self.pos_q12 + 2048) >> 12) as u16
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
        let floor = 80 + (15 - noise).max(0) * 4;
        let slow = norm(self.x.slow_q12 / 16, self.y.slow_q12 / 16);
        let fast = norm(self.x.speed_q8, self.y.speed_q8);
        let slow_gain = ((slow - 16 - 3 * noise) * 2).clamp(0, 768);
        let fast_gain = ((fast - 19 * noise) * 21) >> 4;
        let motion = floor + slow_gain.max(fast_gain);

        // A short displacement can end before the slow estimate has risen.
        // Use the smaller of present and persistent error, plus a separate
        // path to escape immediately on large flicks.
        let ex = (self.x.pos_q12 + 128) >> 8;
        let ey = (self.y.pos_q12 + 128) >> 8;
        let now = norm(mx - ex, my - ey);
        let sustained = norm(self.x.trend_q4 - ex, self.y.trend_q4 - ey);
        let small = ((sustained.min(now) - ((noise * 102) >> 4)) * 12).min(1840);
        let flick = (now - noise * 29) * 4;
        let target = motion.max(small).max(flick).min(2560);
        let gain = target.clamp(self.gain - 160, self.gain + 1024);
        self.gain = gain;
        let follow = (((gain - floor).max(0) * 9).min(3072) * (4096 - gain)) >> 12;
        (
            self.x.advance(mx, gain, follow),
            self.y.advance(my, gain, follow),
        )
    }
}
