//! Analog EMR pen scanner, AFE/coil driver, coherent multi-burst AFC, ring-down AGC, and ExpressKeys for Deco Mini 7.
//!
//! Architecture matches Deco Mini 7 v01 Rev C (`PIC32MX230F128H`) EMR physics:
//! - Free-running phase-coherent Timer2 carrier (`TMR2` is NEVER reset after boot, matching stock
//!   `0x9D0078F4`/`0x9D007BF0`), eliminating destructive phase braking of the high-Q stylus LC tank.
//! - Fixed dual-axis `TX = (center_x, center_y)` across 10 centered-triplet measured bursts
//!   (`Y[0], Y[4], X[0], X[4], Y[1], Y[2], Y[3], X[1], X[2], X[3]`) preceded by 1 full unmeasured
//!   `tx_sample_fast` prime burst (`fi` in `14..=19`) whose RX/ADC runs inside `Y[0]`'s existing
//!   `gap_target` wait (`0 us` extra frame time), bringing BOTH the stylus LC tank AND AFE clamp/bias
//!   to exact steady state before `Y[0]`, placing `Y[2]`/`X[2]` at the exact `0.00 us` temporal midpoint
//!   of `(Y[1], Y[3])`/`(X[1], X[3])`, and locking frame-start `(TMR4 - TMR2) mod 4` (with exact
//!   `60_000`-tick `PR4 = 59_999`) so `ADC1` `T_AD` (`15 MHz`) and `f_OC1 / 2` / `f_OC1 / 4` carrier
//!   parity stay DC-locked across every burst of every frame.
//! - Direct 7-sample convolved pentagon-triangle SAR ADC integration (`[1, 2, 3, 3, 3, 2, 1] / 3` =
//!   `[1,1,1,1,1] * [1,1,1]`, DC weight = 5.0 via exact fixed-point `* 0x5556 >> 16`) spaced at
//!   `1.20 * T_carrier` (`6/5 * P`, `14.2 us` high-SNR early ring-down span for `fi < 28`; `1.60 * P`
//!   for `fi >= 28`) with a 3-instruction delay-slot `TIMER4` poll loop (`4.5..6` ticks @ 1-WS Flash),
//!   zero-prologue `t_adc0` anchor, and strictly mod-4 burst-to-burst Timer2 period counts (`T_bb % 4 == 0`),
//!   simultaneously crushing `H0.5` (`251.46 Hz`), `H1`, `H1.5` (`245.65 Hz`), `H2`, and `H3` across
//!   `1..3 cyc/insn` and off-resonance stylus drift.
//! - Clean `9 -> 11 us` per-axis ring-down delay AGC + unified TX cycle fallback servoing peak ADC
//!   into linear mid-rail `[340..760]` with uncapped boot self-leak subtraction (`MAX_SELF_LEAK = 320`).
//! - Dual-axis coherent resonance lock (`±2` fine polish) on acquisition + one-shot working-hover
//!   descend polish + event-driven weak/press retrack, keeping active tracking 100% free of periodic `PR2`
//!   perturbations.
//! - 1-based coil indexing (`1..=33` X, `1..=21` Y) aligned to stock `X_LIN_LUT` / `Y_LIN_LUT` and
//!   DC-invariant adaptive `s5 -> s4` interpolation (100% `s5` at `N.00`, 50/50 stock blend at `N.25`,
//!   100% `s4` at `N.50` — eliminating `s5`'s 3x center-noise pole at `N.50` with exact continuity even
//!   under steep pen tilt).

use crate::board::delay_us_t4;
use crate::hw_tables::{
    MAX_X, MAX_Y, PWM_OC1RS_SET0, PWM_PR2_SET0, X_COILS, X_COILS_DISABLED, X_COIL_COUNT,
    Y_COILS, Y_COILS_DISABLED, Y_COIL_COUNT,
};
use crate::regs::{
    reg_read, reg_write, AD1CHS, AD1CON1, AD1CON2, AD1CON3, AD1CSSL, ADC1BUF0, CM3CON, CVRCON,
    IFS0, OC1, PORTB, PORTC, PORTD, PORTE, PORTF, PORTG, RPB5R, TIMER2, TIMER4,
};
use crate::scan_tables::{
    COARSE_FREQ_INDICES, COIL_PITCH, DEFAULT_COARSE_SLOT, DEFAULT_FREQ_IDX, PEN_DETECT_DELTA,
    SETTLE1_BASE_US, SETTLE2_US, XLUT_MAX_CLAMP, XLUT_MIN, XLUT_OUT_CLAMP, XLUT_STEP,
    XY_TX_CYCLES, XY_TX_CYCLES_MIN, X_LIN_LUT, X_ORIGIN_OFFSET, YLUT_MAX_CLAMP, YLUT_MIN,
    YLUT_OUT_CLAMP, YLUT_STEP, Y_LIN_LUT, Y_ORIGIN_OFFSET,
};
use crate::usb;

const T2IF_MASK: u32 = 1 << 9;
const ADC_SAMP_MASK: u32 = 1 << 1;
const ADC_DONE_MASK: u32 = 1 << 0;

/// Number of fine-scan RX slots per axis (`5x5` window centered around last peak coil).
const FINE_WINDOW: usize = 5;

/// Direct manual ADC reads per burst (`7` reads at `1.20 * T_carrier` for `fi < 28`, `1.60 * T_carrier`
/// for `fi >= 28`, weighted `[1, 2, 3, 3, 3, 2, 1] / 3` = `[1,1,1,1,1] * [1,1,1]`, crushing
/// `H0.5, H1, H1.5, H2, H3` simultaneously while keeping exact 5-sample DC scale and high early-tail SNR).
const ADC_SAMPLE_COUNT: u32 = 7;

/// Per-axis ring-down delay AGC parameters targeting linear mid-rail (`[340..760]`).
/// Step `0` runs `(20 cyc, 9 us)` across all working hover even at true `fi = 17` resonance;
/// step `1..=6` steps to `11 us` while reducing shared TX pulses smoothly (`18, 16, 14, 12, 10, 8` cycles).
const AGC_SETTLE_STEPS: u8 = 1;
const AGC_MAX_STEP: u8 = 6;
const AGC_TARGET_LO: u32 = 340;
const AGC_TARGET_HI: u32 = 760;

/// Precomputed frequency-matched 7-sample ADC pitch (ticks @ 60 MHz).
/// With the 3-instruction delay-slot `TIMER4` poll loop (`3 cyc/insn` body floor `~122` ticks),
/// `1.20 * P` (`6/5 * P`, `128..182` ticks) stays above the 3-cyc floor across ALL reachable bins
/// `fi < 28` (`P = 107..152`, `395..561 kHz`), keeping `T_bb = 40` and high early-ring-down SNR
/// while `[1, 2, 3, 3, 3, 2, 1] / 3` suppresses `H0.5..H3` simultaneously across `1..3 cyc/insn`.
/// Extreme unreachable bins `fi >= 28` (`P <= 106`) fall back to `1.60 * P` (`165..170` ticks).
const fn make_adc_pitches() -> [u16; 32] {
    let mut out = [0u16; 32];
    let mut i = 0;
    while i < 32 {
        let period = (PWM_PR2_SET0[i] as u32) + 1;
        let raw = if i < 28 {
            (period * 6 + 2) / 5
        } else {
            (period * 8 + 2) / 5
        };
        out[i] = raw as u16;
        i += 1;
    }
    out
}

static ADC_PITCH_TICKS: [u16; 32] = make_adc_pitches();

/// Precomputed Timer4 tick wait targets per `(settle_step, tx_half_odd, PWM_PR2_SET0[fi])` for exact
/// mod-4 integer-period pacing without runtime division.
/// Forcing `T_bb = tx_cyc + tgt_periods + 2` strictly divisible by `4` guarantees `(T_bb * P) % 4 == 0`
/// for every frequency (including odd `P` such as `fi = 15, P = 119`) and every AGC step (`tx_cyc` in
/// `8..=20` even), aligning both `f_TX / 2` and `f_TX / 4` (`T_AD = 4`-tick beat, e.g. `57.48 Hz` at
/// `fi = 15`) identically across all 10 bursts so `(Y[3] - Y[1])` and `(X[3] - X[1])` cancel them completely.
const fn make_gap_targets() -> [[[u16; 32]; 2]; 2] {
    let pitches = make_adc_pitches();
    let mut out = [[[0u16; 32]; 2]; 2];
    let mut s = 0;
    while s < 2 {
        let settle_ticks = (SETTLE1_BASE_US + (s as u32) * 2 + SETTLE2_US) * 60;
        let mut p = 0;
        while p < 2 {
            // `p == 0` -> tx_cyc % 4 == 0 (20, 16, 12, 8): need tgt_periods % 4 == 2 so T_bb % 4 == 0.
            // `p == 1` -> tx_cyc % 4 == 2 (18, 14, 10):    need tgt_periods % 4 == 0 so T_bb % 4 == 0.
            let want_mod4: u32 = if p == 0 { 2 } else { 0 };
            let mut i = 0;
            while i < 32 {
                let period = (PWM_PR2_SET0[i] as u32) + 1;
                let pitch = pitches[i] as u32;
                // Worst-case 3 cyc/insn RX: settle (720/840t) + 6 ADC intervals (pointer-loop 3-insn floor <= 136t @ 3 cyc/insn) + last ADC + epilogue/prologue/guard (520t).
                let eff_pitch = if pitch > 136 { pitch } else { 136 };
                let min_target = settle_ticks + (ADC_SAMPLE_COUNT - 1) * eff_pitch + 520;
                let mut tgt_periods = (min_target + period - 1) / period;
                let rem = tgt_periods & 3;
                tgt_periods += (want_mod4 + 4 - rem) & 3;
                out[s][p][i] = (tgt_periods * period) as u16;
                i += 1;
            }
            p += 1;
        }
        s += 1;
    }
    out
}

static BURST_GAP_TARGETS: [[[u16; 32]; 2]; 2] = make_gap_targets();

/// Signal threshold (above passive floor, 5-sample sum) below which coherent frequency re-track is armed.
const WEAK_SIGNAL_DELTA: u32 = 55;

/// Minimum coarse acquisition signal (above passive floor) to avoid locking onto outer-fringe noise.
const COARSE_ENTRY_DELTA: u32 = 35;

/// Signal floor below which multi-coil (`> 1` coil/ms) peak jumps are rejected as lift-off wing collapse.
const WEAK_JUMP_GUARD_SIG: u32 = 80;

/// Max unpredicted single-frame raw acceleration (`counts/ms^2`) tolerated on dying fringe (`sig < 72`)
/// right before physical lift-off (`115 cnt/ms^2` ~ `58 g`, preserving fast high-hover flicks while
/// suppressing final-15ms lift-off wing collapse).
const WEAK_STEP_GUARD_SIG: u32 = 72;
const WEAK_STEP_GUARD_ACCEL: i32 = 115;

/// Consecutive weak frames required before running a coherent frequency re-track sweep.
const WEAK_SIGNAL_HITS: u8 = 3;

/// Consecutive low-signal frames required before dropping lock and emitting out-of-range (`0xC0`).
const OOR_DROP_HITS: u8 = 3;

/// Consecutive frames below half-peak after a pressure-driven frequency shift before snapping back to hover resonance.
const HOVER_RECOVER_HITS: u8 = 16;

/// Working-hover signal thresholds for one-shot `±2` resonance re-polish after descending from high entry
/// (`z ~ 14 mm`) into settled PCB-loaded working hover (`z ~ 2..6 mm`).
const HOVER_POLISH_SIG: u32 = 580;
const HOVER_POLISH_HITS: u8 = 12;
const HOVER_REARM_SIG: u32 = 200;
const HOVER_REARM_HITS: u8 = 12;

/// Minimum frames between coherent frequency re-track fallback sweeps.
const RETRACK_COOLDOWN_FRAMES: u8 = 64;

/// Maximum self-coil ring-down leak correction applied to the `RX == TX` center slot at `agc = 0`
/// (uncapped for 5-sample sums at `9 us` settle + `20` TX pulses).
const MAX_SELF_LEAK: u32 = 320;

/// Spaced anchor coils across mux banks used once at boot to measure any residual `d = 0` self-coil ring-down.
const X_LEAK_ANCHORS: [usize; 5] = [5, 11, 17, 23, 29];
const Y_LEAK_ANCHORS: [usize; 5] = [4, 7, 11, 14, 18];
const X_CALIB_ORTHO_TX: usize = 11;
const Y_CALIB_ORTHO_TX: usize = 17;

/// ExpressKeys debounce confirmations before reporting key state change.
const KEY_DEBOUNCE_TICKS: u8 = 3;

/// Multiplexer configuration during the RX phase after TX burst ends.
#[derive(Clone, Copy)]
enum RxMode {
    /// Disable all Y muxes (`LATDSET = 0xFF`) and connect only 1-based X coil `x_coil`.
    XOnly(usize),
    /// Disable all X muxes (`LATBSET = 0xFF00`) and connect only 1-based Y coil `y_coil`.
    YOnly(usize),
}

/// Decoded live stylus measurement frame.
#[derive(Clone, Copy)]
pub struct PenFrame {
    pub x: u16,
    pub y: u16,
    pub pressure: u16,
    pub btn: u8,
    pub tilt_x: i8,
    pub tilt_y: i8,
}

#[inline(always)]
fn afe_tx_idle() {
    OC1.rs().write(0);
    // RD8 = 1, RD9 = 1, RB7 = 1 keep AFE clamp/discharge active while idle or pulsing TX.
    PORTD.lat().set(0x0300);
    PORTB.lat().set(0x0080);
}

#[inline(always)]
fn disable_all_coils() {
    PORTD.lat().set(0x00FF);
    PORTB.lat().set(0xFF00);
}

#[inline(always)]
fn x_coil_byte(x_idx: usize) -> u8 {
    if x_idx >= 1 && x_idx <= X_COIL_COUNT {
        X_COILS[x_idx - 1]
    } else {
        X_COILS_DISABLED
    }
}

#[inline(always)]
fn y_coil_byte(y_idx: usize) -> u8 {
    if y_idx >= 1 && y_idx <= Y_COIL_COUNT {
        Y_COILS[y_idx - 1]
    } else {
        Y_COILS_DISABLED
    }
}

/// Write precomputed X (`LATB[15:8]`) and Y (`LATD[5:0]`) TX mux latches, preserving other port pins.
#[inline(always)]
fn set_coil_mux_bits(tx_xb: u32, tx_yb: u32) {
    let lat_b = PORTB.lat().read() & 0x00FF;
    PORTB.lat().write(lat_b | tx_xb);

    let lat_d = PORTD.lat().read() & !0x003F;
    PORTD.lat().write(lat_d | tx_yb);
}

/// Select single-axis RX mux configuration from precomputed bits (break-before-make per `_r_sampler`).
#[inline(always)]
fn set_rx_mux_bits(rx_is_x: bool, rx_bits: u32) {
    disable_all_coils();
    if rx_is_x {
        let lat_b = PORTB.lat().read() & 0x00FF;
        PORTB.lat().write(lat_b | rx_bits);
    } else {
        let lat_d = PORTD.lat().read() & !0x003F;
        PORTD.lat().write(lat_d | rx_bits);
    }
}

/// Map smooth per-axis AGC index (`0..=6`) to `(tx_cycles, settle1_us, settle_step)`.
/// Step `0` runs `(20 cyc, 9 us)`; steps `1..=6` run `11 us` while stepping TX cleanly down by `2`
/// (`18, 16, 14, 12, 10, 8`) so every AGC step has monotonic gain reduction and stays < 1.000 ms SOF.
#[inline(always)]
fn agc_params(step: u8) -> (u32, u32, u8) {
    if step == 0 {
        (XY_TX_CYCLES, SETTLE1_BASE_US, 0)
    } else {
        let drop = u32::from(step) * 2;
        let tx = XY_TX_CYCLES.saturating_sub(drop).max(XY_TX_CYCLES_MIN);
        let settle = SETTLE1_BASE_US + u32::from(AGC_SETTLE_STEPS) * 2;
        (tx, settle, AGC_SETTLE_STEPS)
    }
}

#[inline(always)]
fn t4_elapsed(start: u32) -> u32 {
    let now = TIMER4.tmr().read();
    if now >= start {
        now - start
    } else {
        now + (60_000 - start)
    }
}

/// Tight 3-instruction delay-slot `TIMER4` wait (`3` ticks @ 1 cyc/insn, `~4.5` ticks @ 1-WS Flash,
/// `6` ticks @ 2 cyc/insn) whenever `start < 58_800` (`1_200`-tick / `20.0 us` wrap headroom for
/// `<= 840`-tick settle below `PR4 = 60_000`, covering 98.0% of bursts), falling back to a single
/// branchless 7-instruction delay-slot wrap-safe wait (`sra 31 + andi 60000`) near `60_000`.
#[inline(always)]
fn t4_wait_fast(start: u32, ticks: u32) {
    let tmr4_addr: u32 = 0xBF80_0C10;
    if start < 58_800 {
        let target_abs = start + ticks;
        unsafe {
            core::arch::asm!(
                ".set push",
                ".set noreorder",
                ".set noat",
                "lw   {cur}, 0({addr})",
                "1:",
                "sltu {cur}, {cur}, {tgt}",
                "bnez {cur}, 1b",
                "lw   {cur}, 0({addr})",
                ".set pop",
                addr = in(reg) tmr4_addr,
                tgt = in(reg) target_abs,
                cur = out(reg) _,
                options(nostack)
            );
        }
    } else {
        unsafe {
            core::arch::asm!(
                ".set push",
                ".set noreorder",
                ".set noat",
                "lw   {cur}, 0({addr})",
                "1:",
                "subu {cur}, {cur}, {start}",
                "sra  {tmp}, {cur}, 31",
                "andi {tmp}, {tmp}, 60000",
                "addu {cur}, {cur}, {tmp}",
                "sltu {cur}, {cur}, {delta}",
                "bnez {cur}, 1b",
                "lw   {cur}, 0({addr})",
                ".set pop",
                addr = in(reg) tmr4_addr,
                start = in(reg) start,
                delta = in(reg) ticks,
                cur = out(reg) _,
                tmp = out(reg) _,
                options(nostack)
            );
        }
    }
}

#[inline(always)]
fn wait_t2_edge() {
    IFS0.clr(T2IF_MASK);
    while (IFS0.read() & T2IF_MASK) == 0 {}
}

/// Precomputed per-frame TX/pacing/ADC register values shared across all 10 bursts of `scan_xy_uniform`.
struct BurstCfg {
    tx_xb: u32,
    tx_yb: u32,
    pr2: u32,
    oc1rs: u32,
    gap_target: u32,
    adc_pitch: u32,
}

/// Fast-path TX burst + single-anchor ring-down settle + 7-sample `[1, 2, 3, 3, 3, 2, 1] / 3`
/// convolved pentagon-triangle SAR ADC integration using precomputed `BurstCfg` and RX mux bits.
fn tx_sample_fast(
    cfg: &BurstCfg,
    rx_is_x: bool,
    rx_bits: u32,
    pulses: u32,
    settle1_ticks: u32,
    paced_wait: bool,
    last_tx_end_t4: &mut u32,
    gap_overruns: &mut u8,
) -> (u32, u32) {
    if !paced_wait {
        afe_tx_idle();
        set_coil_mux_bits(cfg.tx_xb, cfg.tx_yb);
    } else {
        // Prior burst ended with `LATB[15:8] = 0xFF` and `LATD[5:0] = 0x3F` (all coils disabled),
        // so clearing only the 0-bits selects `(tx_xb, tx_yb)` atomically without read-modify-write.
        PORTB.lat().clr(0xFF00 ^ cfg.tx_xb);
        PORTD.lat().clr(0x003F ^ cfg.tx_yb);
    }

    let t_settle0 = if pulses > 0 && cfg.oc1rs > 0 {
        if paced_wait {
            let target = cfg.gap_target;
            let start = *last_tx_end_t4;
            if t4_elapsed(start) >= target {
                *gap_overruns = gap_overruns.saturating_add(1);
            } else {
                while t4_elapsed(start) < target {}
            }
            // Sync to a fresh Timer2 rollover WITHOUT ever resetting TMR2!
            // On paced bursts (`1..10`), `PR2` was already updated on Burst 0 (`!paced_wait`),
            // so `OC1RS` writes immediately right after `T2IF` with maximum rollover margin.
            wait_t2_edge();
        } else {
            // Precompute mod-4 alignment mask and PR2 check BEFORE waiting for the Timer2 edge so
            // only ~24..36 ticks (<< min(P) = 103 even @ 3 cyc/insn) elapse between `wait_t2_edge()`
            // and `OC1.rs().write(cfg.oc1rs)`, preventing any Timer2 period slip on Burst 0.
            // Because `PR4 = 59_999` has exact period `60_000` (`0 mod 4`), `(TMR4 - TMR2) mod 4`
            // tracks the free-running `15 MHz` (`4`-tick) `ADC1` `T_AD` clock forever without drift;
            // locking it here (`0..1` extra period at `fi = 16, P = 118`; `0..3` at `fi = 15, P = 119`)
            // combined with `T_bb % 4 == 0` eliminates the `251.67 Hz` and `57.56 Hz` beat spurs.
            let period = cfg.pr2 + 1;
            let (mask, max_tries): (u32, u32) = match period & 3 {
                0 => (0, 0),
                2 => (2, 1),
                _ => (3, 3),
            };
            let need_pr2 = TIMER2.pr().read() != cfg.pr2;
            wait_t2_edge();
            if need_pr2 {
                TIMER2.pr().write(cfg.pr2);
                wait_t2_edge();
            }
            if mask != 0 {
                let mut tries = 0u32;
                while tries < max_tries {
                    let t4: u32;
                    let t2: u32;
                    unsafe {
                        core::arch::asm!(
                            ".set push",
                            ".set noreorder",
                            ".set noat",
                            "lw {t4}, 0({a4})",
                            "lw {t2}, 0({a2})",
                            ".set pop",
                            a4 = in(reg) 0xBF80_0C10u32,
                            a2 = in(reg) 0xBF80_0810u32,
                            t4 = out(reg) t4,
                            t2 = out(reg) t2,
                            options(nostack)
                        );
                    }
                    if (t4.wrapping_sub(t2) & mask) == 0 {
                        break;
                    }
                    wait_t2_edge();
                    tries += 1;
                }
            }
        }
        OC1.rs().write(cfg.oc1rs);

        let mut n = 0;
        while n < pulses {
            wait_t2_edge();
            n += 1;
        }
        // Double-buffered OC1RS = 0 latches cleanly at the end of the final pulse period.
        OC1.rs().write(0);
        wait_t2_edge();
        IFS0.clr(T2IF_MASK);
        let t_end = TIMER4.tmr().read();
        *last_tx_end_t4 = t_end;
        set_rx_mux_bits(rx_is_x, rx_bits);
        PORTB.lat().clr(0x0080);
        t_end
    } else {
        set_rx_mux_bits(rx_is_x, rx_bits);
        PORTB.lat().clr(0x0080);
        TIMER4.tmr().read()
    };

    // Anchor both RD9=0 and RD8=0 directly to `t_settle0` via the 3-instruction delay-slot wait
    // so X and Y bursts share identical settle phase (`4.5..6` tick resolution vs `16..22` in v26).
    let settle12_ticks = settle1_ticks + SETTLE2_US * 60;
    t4_wait_fast(t_settle0, settle1_ticks);
    PORTD.lat().clr(0x0200);
    t4_wait_fast(t_settle0, settle12_ticks);
    PORTD.lat().clr(0x0100);

    // Direct 7-sample convolved pentagon-triangle `[1, 2, 3, 3, 3, 2, 1] / 3` (`[1,1,1,1,1] * [1,1,1]`)
    // integration from AN23 (RE6). Samples are stored raw into uninitialized `sbuf` (avoiding `memset`)
    // during the timed loop so weighting and peak tracking run AFTER sampling finishes, keeping the
    // inner loop at ~29 instructions (`~93` ticks @ 1.5 cyc/insn, `~108` ticks @ 2 cyc/insn, `~134`
    // ticks @ 3 cyc/insn). Reading `t_adc0` with `pitch + 12` lead balances the `k = 0` prologue vs
    // `k >= 1` loop exit so interval `0->1` matches intervals `1..5` to within ±1 tick on real 1-WS
    // silicon (1.5..2.0 cyc/insn) while quantizing spacing to the 3-instruction delay-slot `TIMER4` poll.
    let mut sbuf = [core::mem::MaybeUninit::<u32>::uninit(); 7];
    let pitch = cfg.adc_pitch;
    // Leave 600 ticks (10.0 us) headroom below `PR4 = 60_000` so the 3-insn fast path can never
    // miss a target across rollover even under multi-hundred-tick stalls or mock timer steps.
    let safe_limit = 59_400 - pitch * 6;
    let t_adc0 = TIMER4.tmr().read();
    if t_adc0 < safe_limit {
        let tmr4_addr: u32 = 0xBF80_0C10;
        let mut target = t_adc0 + pitch + 12;
        let mut ptr = sbuf.as_mut_ptr();
        let end = unsafe { ptr.add(7) };
        loop {
            AD1CON1.set(ADC_SAMP_MASK);
            unsafe {
                // 8 nops + sw: >= 150 ns @ 1 cyc/insn (exceeds PIC32MX230 132 ns min t_SAMP), ~400 ns @ 3 cyc/insn.
                core::arch::asm!(
                    "nop", "nop", "nop", "nop", "nop", "nop", "nop", "nop",
                    options(nomem, nostack)
                );
            }
            AD1CON1.clr(ADC_SAMP_MASK);
            unsafe {
                // > 1 T_AD (66.7 ns @ 60 MHz in 2-WS Flash) before polling DONE.
                core::arch::asm!("nop", "nop", options(nomem, nostack));
            }
            while (AD1CON1.read() & ADC_DONE_MASK) == 0 {}
            unsafe {
                (*ptr).write(reg_read(ADC1BUF0) & 0x03FF);
                ptr = ptr.add(1);
            }
            if ptr == end {
                break;
            }
            unsafe {
                core::arch::asm!(
                    ".set push",
                    ".set noreorder",
                    ".set noat",
                    "lw   {cur}, 0({addr})",
                    "1:",
                    "sltu {cur}, {cur}, {tgt}",
                    "bnez {cur}, 1b",
                    "lw   {cur}, 0({addr})",
                    ".set pop",
                    addr = in(reg) tmr4_addr,
                    tgt = in(reg) target,
                    cur = out(reg) _,
                    options(nostack)
                );
            }
            target += pitch;
        }
    } else {
        // Wrap-boundary path (`t_adc0 >= 59_850 - 6*pitch`, ~1.5% of bursts): single branchless
        // 7-instruction delay-slot wrap-safe `TIMER4` poll (`sra 31 + andi 60000`, 2 scratch regs,
        // zero callee-saved spills) keeping rollover-crossing bursts strictly below `T_bb = 40` @ 3 cyc/insn.
        let tmr4_addr: u32 = 0xBF80_0C10;
        let mut next_t = pitch + 12;
        let mut ptr = sbuf.as_mut_ptr();
        let end = unsafe { ptr.add(7) };
        loop {
            AD1CON1.set(ADC_SAMP_MASK);
            unsafe {
                core::arch::asm!(
                    "nop", "nop", "nop", "nop", "nop", "nop", "nop", "nop",
                    options(nomem, nostack)
                );
            }
            AD1CON1.clr(ADC_SAMP_MASK);
            unsafe {
                core::arch::asm!("nop", "nop", options(nomem, nostack));
            }
            while (AD1CON1.read() & ADC_DONE_MASK) == 0 {}
            unsafe {
                (*ptr).write(reg_read(ADC1BUF0) & 0x03FF);
                ptr = ptr.add(1);
            }
            if ptr == end {
                break;
            }
            unsafe {
                core::arch::asm!(
                    ".set push",
                    ".set noreorder",
                    ".set noat",
                    "lw   {cur}, 0({addr})",
                    "1:",
                    "subu {cur}, {cur}, {start}",
                    "sra  {tmp}, {cur}, 31",
                    "andi {tmp}, {tmp}, 60000",
                    "addu {cur}, {cur}, {tmp}",
                    "sltu {cur}, {cur}, {nt}",
                    "bnez {cur}, 1b",
                    "lw   {cur}, 0({addr})",
                    ".set pop",
                    addr = in(reg) tmr4_addr,
                    start = in(reg) t_adc0,
                    nt = in(reg) next_t,
                    cur = out(reg) _,
                    tmp = out(reg) _,
                    options(nostack)
                );
            }
            next_t += pitch;
        }
    }

    // OC1RS is already 0 from TX stop (or prior idle); re-clamp AFE and disable all coil muxes atomically.
    PORTD.lat().set(0x03FF);
    PORTB.lat().set(0xFF80);
    // Sound: every slot `0..7` was written exactly once in both branches above.
    let s0 = unsafe { sbuf[0].assume_init() };
    let s1 = unsafe { sbuf[1].assume_init() };
    let s2 = unsafe { sbuf[2].assume_init() };
    let s3 = unsafe { sbuf[3].assume_init() };
    let s4 = unsafe { sbuf[4].assume_init() };
    let s5 = unsafe { sbuf[5].assume_init() };
    let s6 = unsafe { sbuf[6].assume_init() };
    // Convolved pentagon-triangle weights `[1, 2, 3, 3, 3, 2, 1]` (sum = 15) normalized to exact 5.0x
    // DC scale via bit-exact `(wsum + 1) / 3 = ((wsum + 1) * 0x5556) >> 16` without division.
    let wsum = s0 + ((s1 + s5) << 1) + (s2 + s3 + s4) * 3 + s6;
    // AN23 is a slow-attack analog integrator ramping UP from ~0 V after RD8=0 (peak lives at s6),
    // while decaying/peaked waveforms peak at s0 or s4; `s0.max(s4).max(s6)` captures all three
    // regimes in 4 instructions (zero extra cycles vs v27 -> 0 overruns across 1..3 cyc/insn).
    let max_s = s0.max(s4).max(s6);
    (((wsum + 1) * 0x5556) >> 16, max_s)
}

/// Convenience wrapper for single-shot unpaced scans (boot calibration, coarse acquire, cold AFC).
fn tx_burst_and_sample(
    tx_x_idx: usize,
    tx_y_idx: usize,
    rx_mode: RxMode,
    freq_idx: usize,
    pulses: u32,
    settle1_us: u32,
    paced_wait: bool,
    last_tx_end_t4: &mut u32,
    gap_overruns: &mut u8,
) -> (u32, u32) {
    let fi = freq_idx.min(PWM_PR2_SET0.len() - 1);
    let tx_half_odd = ((pulses >> 1) & 1) as usize;
    let cfg = BurstCfg {
        tx_xb: u32::from(x_coil_byte(tx_x_idx)) << 8,
        tx_yb: u32::from(y_coil_byte(tx_y_idx)) & 0x003F,
        pr2: u32::from(PWM_PR2_SET0[fi]),
        oc1rs: u32::from(PWM_OC1RS_SET0[fi]),
        gap_target: u32::from(BURST_GAP_TARGETS[0][tx_half_odd][fi]),
        adc_pitch: u32::from(ADC_PITCH_TICKS[fi]),
    };
    let (rx_is_x, rx_bits) = match rx_mode {
        RxMode::XOnly(x_idx) => (true, u32::from(x_coil_byte(x_idx)) << 8),
        RxMode::YOnly(y_idx) => (false, u32::from(y_coil_byte(y_idx)) & 0x003F),
    };
    tx_sample_fast(
        &cfg,
        rx_is_x,
        rx_bits,
        pulses,
        settle1_us * 60,
        paced_wait,
        last_tx_end_t4,
        gap_overruns,
    )
}

/// Measure passive RX noise floor (`TX = off`) per coil so 74HC4051 chip offsets equalize cleanly
/// even if a stylus rests on the tablet during boot.
fn measure_passive_baselines<const N: usize>(is_x: bool) -> [u16; N] {
    let mut out = [0u16; N];
    let mut dummy_t4 = 0u32;
    let mut dummy_ov = 0u8;
    let mut i = 0;
    while i < N {
        let coil = i + 1;
        let rx_mode = if is_x {
            RxMode::XOnly(coil)
        } else {
            RxMode::YOnly(coil)
        };
        let (s0, _) = tx_burst_and_sample(
            0,
            0,
            rx_mode,
            DEFAULT_FREQ_IDX,
            0,
            SETTLE1_BASE_US,
            false,
            &mut dummy_t4,
            &mut dummy_ov,
        );
        let (s1, _) = tx_burst_and_sample(
            0,
            0,
            rx_mode,
            DEFAULT_FREQ_IDX,
            0,
            SETTLE1_BASE_US,
            false,
            &mut dummy_t4,
            &mut dummy_ov,
        );
        let (s2, _) = tx_burst_and_sample(
            0,
            0,
            rx_mode,
            DEFAULT_FREQ_IDX,
            0,
            SETTLE1_BASE_US,
            false,
            &mut dummy_t4,
            &mut dummy_ov,
        );
        let (s3, _) = tx_burst_and_sample(
            0,
            0,
            rx_mode,
            DEFAULT_FREQ_IDX,
            0,
            SETTLE1_BASE_US,
            false,
            &mut dummy_t4,
            &mut dummy_ov,
        );
        out[i] = ((s0 + s1 + s2 + s3 + 2) >> 2) as u16;
        i += 1;
    }
    out
}

/// Measure residual `d = 0` (`RX == TX`) self-coil ring-down above `d = +2` at `agc = 0` using the
/// 2nd-lowest of 5 spaced anchors (immune to a resting pen at boot and single-min bias).
fn measure_self_leak<const N: usize>(is_x: bool, passive: &[u16; N]) -> u16 {
    let anchors = if is_x {
        &X_LEAK_ANCHORS
    } else {
        &Y_LEAK_ANCHORS
    };
    let mut min0 = u32::MAX;
    let mut min1 = u32::MAX;
    let mut dummy_t4 = 0u32;
    let mut dummy_ov = 0u8;
    let mut a = 0usize;
    while a < anchors.len() {
        let tx_c = anchors[a];
        let rx_far = tx_c + 2;
        let (tx_x, tx_y, rx0, rx2) = if is_x {
            (tx_c, X_CALIB_ORTHO_TX, RxMode::XOnly(tx_c), RxMode::XOnly(rx_far))
        } else {
            (Y_CALIB_ORTHO_TX, tx_c, RxMode::YOnly(tx_c), RxMode::YOnly(rx_far))
        };
        let mut d0_sum = 0u32;
        let mut d2_sum = 0u32;
        let mut r = 0;
        while r < 4 {
            let (a0, _) = tx_burst_and_sample(
                tx_x,
                tx_y,
                rx0,
                DEFAULT_FREQ_IDX,
                XY_TX_CYCLES,
                SETTLE1_BASE_US,
                false,
                &mut dummy_t4,
                &mut dummy_ov,
            );
            let (b0, _) = tx_burst_and_sample(
                tx_x,
                tx_y,
                rx2,
                DEFAULT_FREQ_IDX,
                XY_TX_CYCLES,
                SETTLE1_BASE_US,
                false,
                &mut dummy_t4,
                &mut dummy_ov,
            );
            d0_sum += a0;
            d2_sum += b0;
            r += 1;
        }
        let d0 = ((d0_sum + 2) >> 2).saturating_sub(u32::from(passive[tx_c - 1]));
        let d2 = ((d2_sum + 2) >> 2).saturating_sub(u32::from(passive[rx_far - 1]));
        let leak = d0.saturating_sub(d2);
        if leak < min0 {
            min1 = min0;
            min0 = leak;
        } else if leak < min1 {
            min1 = leak;
        }
        a += 1;
    }
    min1.min(MAX_SELF_LEAK) as u16
}

/// Build centered 5-coil window `[start .. start + 5)` clamped within `[1 ..= max_coil]`.
#[inline]
fn centered_5_coils(center: usize, max_coil: usize) -> [usize; FINE_WINDOW] {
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
fn interp_coil_pos(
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
struct CoordFilter {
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

    const fn new(max_x: u16, max_y: u16) -> Self {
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

    fn filter(&mut self, rx: u16, ry: u16) -> (u16, u16) {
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

/// Scale, clamp `[0..=max_out]`, and mirror (stock `flip_x = 1`, `flip_y = 1`).
#[inline]
fn finalize_coord(linearized: u32, offset: i32, max_out: u32) -> u16 {
    let shifted = (linearized as i32 - offset).clamp(0, max_out as i32) as u32;
    (max_out - shifted) as u16
}

/// Read raw active-low ExpressKey bitmask (`bits 0..1` = RF0..1, `bits 2..7` = RE0..5).
#[inline]
fn read_express_keys_raw() -> u8 {
    let f = !PORTF.port().read() & 0x03;
    let e = !PORTE.port().read() & 0x3F;
    (f | (e << 2)) as u8
}

/// Update Fixed-TX window center (`center_x` / `center_y`) with gentle midpoint hysteresis (`~6%` of peak,
/// `~0.035` coil pitch) so loops grazing `N.50` never chatter the physical TX coil while all 4 symmetric
/// coils needed by `s4` remain inside the 5-coil window.
#[inline]
fn update_tx_center(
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

/// Persistent scanner state for coarse acquisition, fixed-TX 5x5 tracking, per-axis ring-down AGC,
/// coherent entry/working-hover/event-driven AFC, and ExpressKeys.
pub struct Scanner {
    locked: bool,
    hover_polished: bool,
    hover_polish_hits: u8,
    hover_fringe_hits: u8,
    agc_x: u8,
    agc_y: u8,
    center_x: usize,
    center_y: usize,
    prev_peak_x: usize,
    prev_peak_y: usize,
    tx_freq_idx: usize,
    lock_fi: usize,
    retrack_peak_y: u32,
    recover_hits: u8,
    last_tx_end_t4: u32,
    #[allow(dead_code)]
    diag_slot: u8,
    #[allow(dead_code)]
    diag_is_y: bool,
    #[allow(dead_code)]
    diag_snap: [u8; 12],
    #[allow(dead_code)]
    diag_overrun_acc: u8,
    coarse_slot: usize,
    weak_hits: u8,
    miss_hits: u8,
    retrack_cooldown: u8,
    passive_x: [u16; X_COIL_COUNT],
    passive_y: [u16; Y_COIL_COUNT],
    self_leak_x: u16,
    self_leak_y: u16,
    last_frame: Option<PenFrame>,
    was_in_range: bool,
    stable_keys: u8,
    raw_keys: u8,
    key_hits: u8,
    smooth_2d: CoordFilter,
}

impl Scanner {
    /// Initialize analog front-end peripherals, GPIOs, ADC1, comparator bias, and TX carrier PWM.
    pub fn init() -> Self {
        // Digital by default everywhere except AN23/RE6 (`0x0040`).
        PORTB.ansel().write(0x0000);
        PORTC.ansel().write(0x0000);
        PORTD.ansel().write(0x0000);
        PORTE.ansel().write(0x0040);
        PORTF.ansel().write(0x0000);
        PORTG.ansel().write(0x0000);

        // Weak pull-ups matching stock `0x9D00C9A8..0x9D00C9E4` (incl. K1..K8 pull-ups).
        PORTB.cnpu().write(0x0003);
        PORTC.cnpu().write(0x0000);
        PORTD.cnpu().write(0x0700);
        PORTE.cnpu().write(0x003F);
        PORTF.cnpu().write(0x0003);
        PORTG.cnpu().write(0x0300);

        // ExpressKeys + AN23/RE6 + RD7/RD10 as inputs; muxes, AFE switches, RB2 LED, OC1/RB5, RD11 as outputs.
        PORTE.tris().set(0x007F);
        PORTF.tris().set(0x0003);
        PORTB.tris().clr(0xFFE4);
        PORTD.tris().clr(0x0B7F);
        PORTF.tris().clr(0x0008);

        PORTB.lat().clr(0x0060); // RB6 = 0, RB5 (OC1) = 0
        PORTD.lat().set(0x0800); // RD11 = 1 per stock 0x9D007B08 & board.rs
        PORTF.lat().set(0x0008); // RF3 = 1 (active-low AFE power OFF while initializing)
        afe_tx_idle();
        disable_all_coils();

        // Comparator voltage reference & CMP3 bias config (`0x9D00CA84..0x9D00CA98`).
        CVRCON.write(0x8020);
        CM3CON.write(0x4051);

        // ADC1 setup: CH0SA = AN23 (0x17), manual SAMP->convert, SAMC=7 / ADCS=1 (66.7 ns T_AD @ 60 MHz).
        AD1CON1.write(0xA000);
        AD1CON2.write(0x0000);
        AD1CON3.write(0x0701);
        AD1CSSL.write(0x0000);
        AD1CHS.write(0x0017_0000);

        // Timer4 free-run matching board::delay_us_t4 (PR4 = 59_999 -> exact 60_000-tick / 1.000 ms, 0 mod 4 @ 60 MHz).
        TIMER4.con().write(0x0000);
        TIMER4.pr().write(60_000 - 1);
        TIMER4.tmr().write(0);
        TIMER4.con().write(0x8000);

        // Timer2 + OC1 PWM on RPB5 (`0x0C`) for ~500 kHz TX carrier burst.
        TIMER2.con().write(0x0000);
        TIMER2.tmr().write(0);
        TIMER2.pr().write(u32::from(PWM_PR2_SET0[DEFAULT_FREQ_IDX]));
        TIMER2.con().write(0x8000);

        OC1.con().write(0x0000);
        OC1.r().write(0);
        OC1.rs().write(0);
        unsafe {
            let rpb5 = reg_read(RPB5R) & !0x0F;
            reg_write(RPB5R, rpb5 | 0x0C);
        }
        OC1.con().write(0x8006);

        // Enable AFE power (active-low RF3 = 0 per stock `0x9D00CABC`) and wait 120 ms for rails/caps to settle.
        PORTF.lat().clr(0x0008);
        let mut settle_ms = 0u32;
        while settle_ms < 120 {
            usb::poll();
            delay_us_t4(1000);
            settle_ms += 1;
        }
        let passive_x = measure_passive_baselines::<X_COIL_COUNT>(true);
        let passive_y = measure_passive_baselines::<Y_COIL_COUNT>(false);
        let self_leak_x = measure_self_leak::<X_COIL_COUNT>(true, &passive_x);
        let self_leak_y = measure_self_leak::<Y_COIL_COUNT>(false, &passive_y);

        Self {
            locked: false,
            hover_polished: false,
            hover_polish_hits: 0,
            hover_fringe_hits: 0,
            agc_x: 0,
            agc_y: 0,
            center_x: 1,
            center_y: 1,
            prev_peak_x: 0,
            prev_peak_y: 0,
            tx_freq_idx: DEFAULT_FREQ_IDX,
            lock_fi: DEFAULT_FREQ_IDX,
            retrack_peak_y: 0,
            recover_hits: 0,
            last_tx_end_t4: 0,
            diag_slot: 0,
            diag_is_y: false,
            diag_snap: [0; 12],
            diag_overrun_acc: 0,
            coarse_slot: DEFAULT_COARSE_SLOT,
            weak_hits: 0,
            miss_hits: 0,
            retrack_cooldown: 0,
            passive_x,
            passive_y,
            self_leak_x,
            self_leak_y,
            last_frame: None,
            was_in_range: false,
            stable_keys: 0,
            raw_keys: 0,
            key_hits: 0,
            smooth_2d: CoordFilter::new(MAX_X, MAX_Y),
        }
    }

    /// Poll and debounce K1..K8 ExpressKeys, returning `Some(new_mask)` on state change.
    pub fn poll_express_keys(&mut self) -> Option<u8> {
        let now = read_express_keys_raw();
        if now != self.raw_keys {
            self.raw_keys = now;
            self.key_hits = 1;
            return None;
        }
        if now != self.stable_keys {
            self.key_hits = self.key_hits.saturating_add(1);
            if self.key_hits >= KEY_DEBOUNCE_TICKS {
                self.stable_keys = now;
                return Some(now);
            }
        }
        None
    }

    /// Post-SOF quiet guard ticks (`@ 60 MHz`) before starting a frame scan:
    /// - `16..=19` (11-burst hover/resonance band with full unmeasured `tx_sample_fast` prime): `1_200` ticks (`20 us`),
    ///   clearing post-SOF USB EP81..EP83 before prime RX starts (`Y[0]` RX/ADC at `~150 us`) with `>= +23 us` 3-cyc margin.
    /// - `15` (11-burst drag band, `504 kHz`): `900` ticks (`15 us`, `>= +19 us` 3-cyc margin).
    /// - `14` (11-burst prime lower edge, `500 kHz`): `600` ticks (`10 us`, `>= +18 us` 3-cyc margin).
    /// - `< 14` or `>= 20` (10-burst scan without prime): `2_100` ticks (`35 us`, `>= +60 us` 3-cyc margin).
    #[inline]
    pub fn sof_guard_ticks(&self) -> u32 {
        match self.tx_freq_idx {
            16..=19 => 1_200,
            15 => 900,
            14 => 600,
            _ => 2_100,
        }
    }

    /// True if transition just moved from in-range to out-of-range (emit one `0xC0` leave report).
    pub fn take_out_of_range_event(&mut self, got_frame: bool) -> bool {
        if got_frame {
            self.was_in_range = true;
            false
        } else if self.was_in_range {
            self.was_in_range = false;
            true
        } else {
            false
        }
    }

    /// Reset transient tracking and key-debounce state on USB bus reset / deconfiguration.
    pub fn reset_for_usb_reset(&mut self) {
        self.reset_tracking();
        self.was_in_range = false;
        self.stable_keys = 0;
        self.raw_keys = 0;
        self.key_hits = 0;
    }

    fn reset_tracking(&mut self) {
        self.locked = false;
        self.hover_polished = false;
        self.hover_polish_hits = 0;
        self.hover_fringe_hits = 0;
        self.agc_x = 0;
        self.agc_y = 0;
        self.prev_peak_x = 0;
        self.prev_peak_y = 0;
        self.retrack_peak_y = 0;
        self.recover_hits = 0;
        self.diag_slot = 0;
        self.diag_overrun_acc = 0;
        self.miss_hits = 0;
        self.last_frame = None;
        self.coarse_slot = DEFAULT_COARSE_SLOT;
        self.smooth_2d.reset();
    }

    /// Hold the last valid frame briefly across 1-2 ms hover threshold dips before dropping to OOR (`0xC0`).
    fn handle_drop(&mut self) -> Option<PenFrame> {
        self.miss_hits = self.miss_hits.saturating_add(1);
        if self.miss_hits < OOR_DROP_HITS {
            if let Some(frame) = self.last_frame {
                return Some(frame);
            }
        }
        self.reset_tracking();
        None
    }

    /// Measure steady-state dual-axis coherent resonance response at `(cx, cy, fi)` after a 60 us quiet
    /// ring-down decay, using 3 paced warm-up bursts + 2 paced measured bursts (`YOnly(cy)` + `XOnly(cx)`),
    /// eliminating inter-bin ring-down bleed and single-axis `N.5` midpoint blind spots.
    fn measure_coherent_freq(&mut self, cx: usize, cy: usize, freq_idx: usize) -> u32 {
        delay_us_t4(60);
        let fi = freq_idx.min(PWM_PR2_SET0.len() - 1);
        let cfg = BurstCfg {
            tx_xb: u32::from(x_coil_byte(cx)) << 8,
            tx_yb: u32::from(y_coil_byte(cy)) & 0x003F,
            pr2: u32::from(PWM_PR2_SET0[fi]),
            oc1rs: u32::from(PWM_OC1RS_SET0[fi]),
            gap_target: u32::from(BURST_GAP_TARGETS[0][0][fi]),
            adc_pitch: u32::from(ADC_PITCH_TICKS[fi]),
        };
        let rx_y = u32::from(y_coil_byte(cy)) & 0x003F;
        let rx_x = u32::from(x_coil_byte(cx)) << 8;
        let settle_ticks = SETTLE1_BASE_US * 60;
        let mut dummy_ov = 0u8;
        let mut b = 0u32;
        while b < 3 {
            let _ = tx_sample_fast(
                &cfg,
                false,
                rx_y,
                XY_TX_CYCLES,
                settle_ticks,
                b != 0,
                &mut self.last_tx_end_t4,
                &mut dummy_ov,
            );
            b += 1;
        }
        let (sy, _) = tx_sample_fast(
            &cfg,
            false,
            rx_y,
            XY_TX_CYCLES,
            settle_ticks,
            true,
            &mut self.last_tx_end_t4,
            &mut dummy_ov,
        );
        let (sx, _) = tx_sample_fast(
            &cfg,
            true,
            rx_x,
            XY_TX_CYCLES,
            settle_ticks,
            true,
            &mut self.last_tx_end_t4,
            &mut dummy_ov,
        );
        usb::poll();
        let base_y = u32::from(self.passive_y[cy - 1]) + u32::from(self.self_leak_y);
        let base_x = u32::from(self.passive_x[cx - 1]) + u32::from(self.self_leak_x);
        (sy.saturating_sub(base_y) + sx.saturating_sub(base_x)) >> 1
    }

    /// One-shot `±2` fine resonance polish around `self.tx_freq_idx` run once after descending from high
    /// entry (`z ~ 14 mm`, unloaded `fi ~ 16`) into working hover (`z ~ 2..6 mm`, PCB-loaded `fi ~ 17`),
    /// locking onto true working resonance while keeping active tracking 100% free of periodic `PR2` writes.
    fn polish_hover_freq(&mut self) -> bool {
        let center_fi = self.tx_freq_idx.min(PWM_PR2_SET0.len() - 1);
        let cur_sig = self.measure_coherent_freq(self.center_x, self.center_y, center_fi);
        let mut best_fi = center_fi;
        let mut best_sig = cur_sig;
        let lo = center_fi.saturating_sub(2);
        let hi = (center_fi + 2).min(PWM_PR2_SET0.len() - 1);
        let mut fi = lo;
        while fi <= hi {
            if fi != center_fi {
                let sig = self.measure_coherent_freq(self.center_x, self.center_y, fi);
                if sig > best_sig {
                    best_sig = sig;
                    best_fi = fi;
                }
            }
            fi += 1;
        }
        self.hover_polished = true;
        self.hover_polish_hits = 0;
        self.hover_fringe_hits = 0;
        let switched = best_fi != center_fi
            && best_sig > PEN_DETECT_DELTA
            && best_sig > cur_sig + (cur_sig >> 5).max(8);
        let target_fi = if switched { best_fi } else { center_fi };
        let target_pr2 = u32::from(PWM_PR2_SET0[target_fi]);
        if TIMER2.pr().read() != target_pr2 {
            wait_t2_edge();
            TIMER2.pr().write(target_pr2);
        }
        usb::poll();
        if switched {
            self.tx_freq_idx = best_fi;
            self.lock_fi = best_fi;
            true
        } else {
            false
        }
    }

    /// Sweep all 8 coarse TX frequencies at `(cx, cy)` using multi-burst coherent probing,
    /// then polish the full `±2` fine neighborhood (`best_fi - 2 ..= best_fi + 2`) across all 32 bins.
    fn find_peak_freq(&mut self, cx: usize, cy: usize) -> (usize, u32) {
        let mut best_fi = self.tx_freq_idx;
        let mut best_sig = 0u32;
        let mut ci = 0;
        while ci < COARSE_FREQ_INDICES.len() {
            let fi = usize::from(COARSE_FREQ_INDICES[ci]);
            let sig = self.measure_coherent_freq(cx, cy, fi);
            if sig > best_sig {
                best_sig = sig;
                best_fi = fi;
            }
            ci += 1;
        }
        // Full ±2 fine polish around coarse winner across 0..=31 PWM table.
        let mut refined_fi = best_fi;
        let mut refined_sig = best_sig;
        let lo = best_fi.saturating_sub(2);
        let hi = (best_fi + 2).min(PWM_PR2_SET0.len() - 1);
        let mut fi = lo;
        while fi <= hi {
            if fi != best_fi {
                let sig = self.measure_coherent_freq(cx, cy, fi);
                if sig > refined_sig {
                    refined_sig = sig;
                    refined_fi = fi;
                }
            }
            fi += 1;
        }
        let target_pr2 = u32::from(PWM_PR2_SET0[refined_fi]);
        if TIMER2.pr().read() != target_pr2 {
            wait_t2_edge();
            TIMER2.pr().write(target_pr2);
        }
        usb::poll();
        (refined_fi, refined_sig)
    }

    /// Scan all `Y` (`YOnly`) then `X` (`TX=(x, best_y)`, `RX=XOnly`) coils using passive baselines,
    /// then refine to the peak resonant TX frequency at `(best_x, best_y)` before locking.
    fn coarse_acquire(&mut self) -> bool {
        let freq_idx = usize::from(COARSE_FREQ_INDICES[self.coarse_slot]);
        let mut dummy_ov = 0u8;

        let mut best_y = 0usize;
        let mut best_y_sig = 0u32;
        let mut min_y_sig = u32::MAX;
        let mut y = 1usize;
        while y <= Y_COIL_COUNT {
            let (sum, _) = tx_burst_and_sample(
                0,
                y,
                RxMode::YOnly(y),
                freq_idx,
                XY_TX_CYCLES,
                SETTLE1_BASE_US,
                false,
                &mut self.last_tx_end_t4,
                &mut dummy_ov,
            );
            usb::poll();
            let sig = sum.saturating_sub(u32::from(self.passive_y[y - 1]));
            if sig > best_y_sig {
                best_y_sig = sig;
                best_y = y;
            }
            if sig < min_y_sig {
                min_y_sig = sig;
            }
            y += 1;
        }

        if best_y == 0
            || best_y_sig <= COARSE_ENTRY_DELTA
            || best_y_sig <= min_y_sig + PEN_DETECT_DELTA
        {
            self.coarse_slot = (self.coarse_slot + 1) % COARSE_FREQ_INDICES.len();
            return false;
        }

        let mut best_x = 0usize;
        let mut best_x_sig = 0u32;
        let mut min_x_sig = u32::MAX;
        let mut x = 1usize;
        while x <= X_COIL_COUNT {
            let (sum, _) = tx_burst_and_sample(
                x,
                best_y,
                RxMode::XOnly(x),
                freq_idx,
                XY_TX_CYCLES,
                SETTLE1_BASE_US,
                false,
                &mut self.last_tx_end_t4,
                &mut dummy_ov,
            );
            usb::poll();
            let sig = sum.saturating_sub(u32::from(self.passive_x[x - 1]));
            if sig > best_x_sig {
                best_x_sig = sig;
                best_x = x;
            }
            if sig < min_x_sig {
                min_x_sig = sig;
            }
            x += 1;
        }

        if best_x == 0
            || best_x_sig <= COARSE_ENTRY_DELTA
            || best_x_sig <= min_x_sig + PEN_DETECT_DELTA
        {
            self.coarse_slot = (self.coarse_slot + 1) % COARSE_FREQ_INDICES.len();
            return false;
        }

        self.agc_x = 0;
        self.agc_y = 0;
        self.tx_freq_idx = freq_idx;
        let (peak_fi, peak_sig) = self.find_peak_freq(best_x, best_y);
        if peak_sig > PEN_DETECT_DELTA {
            self.tx_freq_idx = peak_fi;
        }

        self.center_x = best_x;
        self.center_y = best_y;
        self.prev_peak_x = 0;
        self.prev_peak_y = 0;
        self.lock_fi = self.tx_freq_idx;
        self.hover_polished = best_x_sig >= HOVER_POLISH_SIG && best_y_sig >= HOVER_POLISH_SIG;
        self.hover_polish_hits = 0;
        self.hover_fringe_hits = 0;
        self.retrack_peak_y = 0;
        self.recover_hits = 0;
        self.diag_slot = 0;
        self.diag_is_y = false;
        self.diag_overrun_acc = 0;
        self.coarse_slot = DEFAULT_COARSE_SLOT;
        self.weak_hits = 0;
        self.miss_hits = 0;
        self.retrack_cooldown = 0;
        self.last_frame = None;
        self.smooth_2d.reset();
        self.locked = true;
        // Drop any stale SOF edge accumulated during multi-ms coarse acquisition so frame #1 locks immediately.
        let _ = usb::take_sof_tick();
        true
    }

    /// Stock Fixed-TX (`TX = (center_x, center_y)`) symmetric interleaved 10-burst scan preceded by
    /// 1 full unmeasured `tx_sample_fast` prime burst (`fi` in `14..=19`):
    /// `(prime Y[0]), Y[0], Y[4], X[0], X[4], Y[1], Y[3], X[1], X[3], Y[2], X[2]`, followed by `usb::poll()`.
    ///
    /// The full prime burst brings BOTH the stylus LC tank (`~99.3%`) AND the AFE clamp/unclamp bias
    /// + ADC S&H to exact steady state before `Y[0]` inside `Y[0]`'s existing `gap_target` wait (`0 us`
    /// extra frame time), with zero risk of overcharging `Y[0]`; every mirror pair is measured back-to-back
    /// (`dt = 1` slot) with identical `tx_cyc` and mod-4 integer-period `Timer2` pacing.
    fn scan_xy_uniform(
        &mut self,
        x_coils: &[usize; FINE_WINDOW],
        x_sigs: &mut [u32; FINE_WINDOW],
        y_coils: &[usize; FINE_WINDOW],
        y_sigs: &mut [u32; FINE_WINDOW],
    ) -> (u32, u32, u32, u32, u8) {
        /// Centered-triplet scan schedule: `(is_x, window_slot_idx)`.
        /// Outer wings (`Y0, Y4, X0, X4`) run first right after the unmeasured prime burst; then each
        /// axis measures `(s[1], s[2], s[3])` contiguously so center `s[2]` sits at the exact `0.00 us`
        /// temporal midpoint of `(s[1], s[3])` (cutting 375 Hz..1 kHz nib-drag/Z-chatter gain-slope error
        /// by 32-41% and 100 cnt/ms jump warp by 44%), while `s[1]` and `s[3]` are `Δb = +2` (even) bursts
        /// apart so half-burst alternating EMI cancels completely in `s[3] - s[1]`.
        const SCAN_ORDER: [(bool, usize); 10] = [
            (false, 0), // Y[0] (outer wing -2)
            (false, 4), // Y[4] (outer wing +2)
            (true, 0),  // X[0] (outer wing -2)
            (true, 4),  // X[4] (outer wing +2)
            (false, 1), // Y[1] (inner flank -1)
            (false, 2), // Y[2] (center peak, exact midpoint of Y[1] and Y[3])
            (false, 3), // Y[3] (inner flank +1, Δb = +2 from Y[1])
            (true, 1),  // X[1] (inner flank -1)
            (true, 2),  // X[2] (center peak, exact midpoint of X[1] and X[3])
            (true, 3),  // X[3] (inner flank +1, Δb = +2 from X[1])
        ];

        let tx_cx = self.center_x;
        let tx_cy = self.center_y;
        let fi = self.tx_freq_idx.min(PWM_PR2_SET0.len() - 1);
        let (tx_x_cyc, settle_x, sstep_x) = agc_params(self.agc_x);
        let (tx_y_cyc, settle_y, sstep_y) = agc_params(self.agc_y);
        // Unified TX pulse count across all 10 bursts guarantees identical LC-tank drive across X and Y
        // while `SETTLE1` (`9 / 11 us`) stays independently controlled per axis.
        let tx_cyc = tx_x_cyc.min(tx_y_cyc);
        let settle_x_ticks = settle_x * 60;
        let settle_y_ticks = settle_y * 60;
        let sstep_max = usize::from(sstep_x.max(sstep_y).min(1));
        // PCB self-ring-down decays fast (~1.5 us tau -> ~0.25x for +2 us settle at sstep=1).
        let leak_x = u32::from(self.self_leak_x) >> (sstep_x << 1);
        let leak_y = u32::from(self.self_leak_y) >> (sstep_y << 1);
        let mut gap_overruns = 0u8;

        let tx_half_odd = ((tx_cyc >> 1) & 1) as usize;
        // For `14..=19` (P = 115..120, 500..522 kHz — covering 100% of hover/drag resonance bins at
        // `T_bb = 40`), prepend 1 full unmeasured `tx_sample_fast` prime burst on `Y[0]` (discarding its
        // result). Its RX/ADC runs inside `Y[0]`'s existing `gap_target` wait (`0 us` extra frame time!),
        // bringing BOTH the stylus LC tank AND AFE clamp/bias + ADC S&H to exact steady state before `Y[0]`
        // (zero `-38` ADC cold-AFE dip, zero overcharge snaps). Extreme bins `< 14` / `>= 20` use 10 bursts
        // with full `35 us` SOF guard to keep `>= +60 us` 1.000 ms headroom even at 3 cyc/insn 2-WS Flash.
        let use_prime = fi >= 14 && fi <= 19;

        let cfg = BurstCfg {
            tx_xb: u32::from(x_coil_byte(tx_cx)) << 8,
            tx_yb: u32::from(y_coil_byte(tx_cy)) & 0x003F,
            pr2: u32::from(PWM_PR2_SET0[fi]),
            oc1rs: u32::from(PWM_OC1RS_SET0[fi]),
            gap_target: u32::from(BURST_GAP_TARGETS[sstep_max][tx_half_odd][fi]),
            adc_pitch: u32::from(ADC_PITCH_TICKS[fi]),
        };

        let mut x_max_sig = 0u32;
        let mut x_max_s = 0u32;
        let mut y_max_sig = 0u32;
        let mut y_max_s = 0u32;

        // Unified 10/11-burst loop: when `use_prime` (`14..=19`), `step == 0` runs the full
        // unmeasured `Y[0]` prime burst inside the exact same loop body as measured Bursts 0..9
        // (`step = 1..=10`). Raw ADC sums are stored directly into `x_sigs`/`y_sigs` and baseline/leak
        // subtraction is deferred until after the final burst so every inter-burst gap has minimal
        // overhead (`~85` ticks saved per gap @ 3 cyc/insn -> `ALL_GAPS_IDENTICAL = True` across fi=4..27).
        let first_step = if use_prime { 0usize } else { 1usize };
        let mut step = first_step;
        while step <= SCAN_ORDER.len() {
            let is_prime = step == 0;
            let (is_x, idx) = if is_prime {
                (false, 0)
            } else {
                SCAN_ORDER[step - 1]
            };
            let paced = step != first_step;
            let (rx_bits, settle_ticks) = if is_x {
                (u32::from(x_coil_byte(x_coils[idx])) << 8, settle_x_ticks)
            } else {
                (u32::from(y_coil_byte(y_coils[idx])) & 0x003F, settle_y_ticks)
            };
            let (raw_s, peak_s) = tx_sample_fast(
                &cfg,
                is_x,
                rx_bits,
                tx_cyc,
                settle_ticks,
                paced,
                &mut self.last_tx_end_t4,
                &mut gap_overruns,
            );
            if !is_prime {
                if is_x {
                    x_sigs[idx] = raw_s;
                    if peak_s > x_max_s {
                        x_max_s = peak_s;
                    }
                } else {
                    y_sigs[idx] = raw_s;
                    if peak_s > y_max_s {
                        y_max_s = peak_s;
                    }
                }
            }
            step += 1;
        }

        // Subtract per-coil passive baseline + center self-leak after the 10th burst finishes so
        // inter-burst gaps stay ultra-tight and symmetric.
        let mut idx = 0usize;
        while idx < FINE_WINDOW {
            let xc = x_coils[idx];
            let x_base = u32::from(self.passive_x[xc - 1]) + if xc == tx_cx { leak_x } else { 0 };
            let xs = x_sigs[idx].saturating_sub(x_base);
            x_sigs[idx] = xs;
            if xs > x_max_sig {
                x_max_sig = xs;
            }
            let yc = y_coils[idx];
            let y_base = u32::from(self.passive_y[yc - 1]) + if yc == tx_cy { leak_y } else { 0 };
            let ys = y_sigs[idx].saturating_sub(y_base);
            y_sigs[idx] = ys;
            if ys > y_max_sig {
                y_max_sig = ys;
            }
            idx += 1;
        }

        // Service USB SIE right after the 10th burst (`X[2]`) so all 9 inter-burst gaps have zero USB jitter.
        usb::poll();

        (x_max_sig, y_max_sig, x_max_s, y_max_s, gap_overruns)
    }

    /// Event-driven coherent frequency sweep run only when signal drops off-band (`< WEAK_SIGNAL_DELTA`
    /// or after releasing a pressure-shifted frequency), keeping normal hover/AFK 100% free of `PR2` glitches.
    fn retrack_weak_freq(&mut self, cur_y_sig: u32) -> bool {
        let (best_fi, best_sig) = self.find_peak_freq(self.center_x, self.center_y);
        self.weak_hits = 0;
        self.recover_hits = 0;
        self.retrack_cooldown = RETRACK_COOLDOWN_FRAMES;
        if best_sig > PEN_DETECT_DELTA
            && best_fi != self.tx_freq_idx
            && best_sig * 4 > cur_y_sig * 5
        {
            self.tx_freq_idx = best_fi;
            self.agc_x = 0;
            self.agc_y = 0;
            self.retrack_peak_y = best_sig;
            true
        } else {
            false
        }
    }

    /// Execute one undisturbed phase-coherent Fixed-TX uniform Y/X scan cycle locked inside 1.000 ms USB SOF.
    pub fn scan_frame(&mut self) -> Option<PenFrame> {
        if !self.locked && !self.coarse_acquire() {
            return None;
        }

        let mut frame_start_t4 = TIMER4.tmr().read();
        let mut fi_used = self.tx_freq_idx;
        let mut agc_x_used = self.agc_x;
        let mut agc_y_used = self.agc_y;

        let x_coils = centered_5_coils(self.center_x, X_COIL_COUNT);
        let y_coils = centered_5_coils(self.center_y, Y_COIL_COUNT);
        let mut x_sigs = [0u32; FINE_WINDOW];
        let mut y_sigs = [0u32; FINE_WINDOW];
        let (
            mut x_max_sig,
            mut y_max_sig,
            mut x_max_s,
            mut y_max_s,
            mut gap_overruns,
        ) = self.scan_xy_uniform(&x_coils, &mut x_sigs, &y_coils, &mut y_sigs);

        // Instant AGC drop recovery on rapid lift-off so weak hover never drops prematurely.
        if (self.agc_x > 0 || self.agc_y > 0)
            && (x_max_sig <= WEAK_SIGNAL_DELTA || y_max_sig <= WEAK_SIGNAL_DELTA)
        {
            self.agc_x = 0;
            self.agc_y = 0;
            agc_x_used = 0;
            agc_y_used = 0;
            frame_start_t4 = TIMER4.tmr().read();
            (
                x_max_sig,
                y_max_sig,
                x_max_s,
                y_max_s,
                gap_overruns,
            ) = self.scan_xy_uniform(&x_coils, &mut x_sigs, &y_coils, &mut y_sigs);
        }

        let mut afc_changed = false;
        let mut multi_ms_event = false;

        // One-shot working-hover resonance polish once the pen descends from high entry (`z ~ 14 mm`,
        // `fi ~ 16`) into normal hover (`z ~ 2..6 mm`, `fi ~ 17`).
        if !self.hover_polished {
            if self.agc_x == 0
                && self.agc_y == 0
                && x_max_sig >= HOVER_POLISH_SIG
                && y_max_sig >= HOVER_POLISH_SIG
            {
                self.hover_polish_hits = self.hover_polish_hits.saturating_add(1);
                if self.hover_polish_hits >= HOVER_POLISH_HITS {
                    multi_ms_event = true;
                    if self.polish_hover_freq() {
                        afc_changed = true;
                        fi_used = self.tx_freq_idx;
                        frame_start_t4 = TIMER4.tmr().read();
                        (
                            x_max_sig,
                            y_max_sig,
                            x_max_s,
                            y_max_s,
                            gap_overruns,
                        ) = self.scan_xy_uniform(&x_coils, &mut x_sigs, &y_coils, &mut y_sigs);
                    } else {
                        frame_start_t4 = TIMER4.tmr().read();
                    }
                }
            } else {
                self.hover_polish_hits = 0;
            }
        } else if x_max_sig < HOVER_REARM_SIG || y_max_sig < HOVER_REARM_SIG {
            self.hover_fringe_hits = self.hover_fringe_hits.saturating_add(1);
            if self.hover_fringe_hits >= HOVER_REARM_HITS {
                self.hover_polished = false;
                self.hover_polish_hits = 0;
                self.hover_fringe_hits = 0;
            }
        } else {
            self.hover_fringe_hits = 0;
        }

        let scan_dur_ticks = t4_elapsed(frame_start_t4);

        if self.retrack_cooldown > 0 {
            self.retrack_cooldown -= 1;
        }

        if x_max_sig <= PEN_DETECT_DELTA || y_max_sig <= PEN_DETECT_DELTA {
            if self.miss_hits == 1
                && self.retrack_cooldown == 0
                && self.retrack_weak_freq(y_max_sig)
            {
                self.miss_hits = 0;
                let _ = usb::take_sof_tick();
                if let Some(frame) = self.last_frame {
                    return Some(frame);
                }
            }
            return self.handle_drop();
        } else if x_max_sig < WEAK_SIGNAL_DELTA || y_max_sig < WEAK_SIGNAL_DELTA {
            self.weak_hits = self.weak_hits.saturating_add(1);
            if self.weak_hits >= WEAK_SIGNAL_HITS && self.retrack_cooldown == 0 {
                multi_ms_event = true;
                afc_changed |= self.retrack_weak_freq(y_max_sig);
            }
        } else {
            self.weak_hits = 0;
            // If previously shifted away from hover resonance (e.g., hard press), snap back cleanly
            // once signal drops below half its pressed peak.
            if self.tx_freq_idx != self.lock_fi {
                if y_max_sig > self.retrack_peak_y {
                    self.retrack_peak_y = y_max_sig;
                    self.recover_hits = 0;
                } else if y_max_sig * 2 < self.retrack_peak_y {
                    self.recover_hits = self.recover_hits.saturating_add(1);
                    if self.recover_hits >= HOVER_RECOVER_HITS && self.retrack_cooldown == 0 {
                        multi_ms_event = true;
                        afc_changed |= self.retrack_weak_freq(y_max_sig);
                    }
                } else {
                    self.recover_hits = 0;
                }
            } else {
                self.recover_hits = 0;
            }
        }

        let (Some((new_cx, raw_x)), Some((new_cy, raw_y))) = (
            interp_coil_pos(&x_coils, &x_sigs, PEN_DETECT_DELTA),
            interp_coil_pos(&y_coils, &y_sigs, PEN_DETECT_DELTA),
        ) else {
            return self.handle_drop();
        };

        if (self.prev_peak_x != 0
            && x_max_sig < WEAK_JUMP_GUARD_SIG
            && (new_cx as isize - self.prev_peak_x as isize).abs() > 1)
            || (self.prev_peak_y != 0
                && y_max_sig < WEAK_JUMP_GUARD_SIG
                && (new_cy as isize - self.prev_peak_y as isize).abs() > 1)
        {
            return self.handle_drop();
        }

        // Smooth independent per-axis stock-style AGC targeting mid-rail `[400..620]` (`±1` step/frame).
        if x_max_s > AGC_TARGET_HI {
            self.agc_x = (self.agc_x + 1).min(AGC_MAX_STEP);
        } else if x_max_s < AGC_TARGET_LO && self.agc_x > 0 {
            self.agc_x -= 1;
        }
        if y_max_s > AGC_TARGET_HI {
            self.agc_y = (self.agc_y + 1).min(AGC_MAX_STEP);
        } else if y_max_s < AGC_TARGET_LO && self.agc_y > 0 {
            self.agc_y -= 1;
        }

        let lin_x = linearize_axis(
            raw_x,
            &X_LIN_LUT,
            XLUT_MIN,
            XLUT_MAX_CLAMP,
            XLUT_OUT_CLAMP,
            XLUT_STEP,
        );
        let lin_y = linearize_axis(
            raw_y,
            &Y_LIN_LUT,
            YLUT_MIN,
            YLUT_MAX_CLAMP,
            YLUT_OUT_CLAMP,
            YLUT_STEP,
        );

        let x_raw = finalize_coord(lin_x, X_ORIGIN_OFFSET, u32::from(MAX_X));
        let y_raw = finalize_coord(lin_y, Y_ORIGIN_OFFSET, u32::from(MAX_Y));
        if self.smooth_2d.initialized
            && (x_max_sig < WEAK_STEP_GUARD_SIG || y_max_sig < WEAK_STEP_GUARD_SIG)
        {
            let pred_x = self.smooth_2d.prev_rx + div_pow2_sym(self.smooth_2d.vx_q8, 8);
            let pred_y = self.smooth_2d.prev_ry + div_pow2_sym(self.smooth_2d.vy_q8, 8);
            if (i32::from(x_raw) - pred_x).abs() > WEAK_STEP_GUARD_ACCEL
                || (i32::from(y_raw) - pred_y).abs() > WEAK_STEP_GUARD_ACCEL
            {
                return self.handle_drop();
            }
        }

        // Only clear miss counter and commit TX/peak tracking once the frame passes all guards.
        self.miss_hits = 0;
        self.prev_peak_x = new_cx;
        self.prev_peak_y = new_cy;
        // Track peak center with gentle midpoint hysteresis (`~6%` of peak) so loops grazing `N.50`
        // never chatter the physical TX coil while all 4 coils needed by `s4` stay centered in window.
        self.center_x = update_tx_center(self.center_x, &x_coils, &x_sigs, new_cx);
        self.center_y = update_tx_center(self.center_y, &y_coils, &y_sigs, new_cy);

        let (x, y) = self.smooth_2d.filter(x_raw, y_raw);

        #[cfg(feature = "diag-telemetry")]
        let (tilt_x, tilt_y) = {
            // Cursor-safe 12-slot rolling telemetry packed into `tilt_x`/`tilt_y` (strictly `0..=127`,
            // keeping `bytes[10..11] == 0x00, 0x00`, `pressure = 0`, `status = 0xA0`).
            let slot = self.diag_slot;
            self.diag_overrun_acc = self.diag_overrun_acc.saturating_add(gap_overruns);
            if slot == 0 {
                let sigs = if self.diag_is_y { &y_sigs } else { &x_sigs };
                let peak_x_idx = new_cx.saturating_sub(x_coils[0]).min(7) as u8;
                let peak_y_idx = new_cy.saturating_sub(y_coils[0]).min(7) as u8;
                self.diag_snap[0] = (fi_used as u8) & 0x1F;
                self.diag_snap[1] = agc_x_used.min(9) * 10 + agc_y_used.min(9);
                self.diag_snap[2] = (x_max_s >> 3).min(127) as u8;
                self.diag_snap[3] = (y_max_s >> 3).min(127) as u8;
                self.diag_snap[4] = (peak_x_idx << 3) | peak_y_idx;
                self.diag_snap[5] = (sigs[0] >> 5).min(127) as u8;
                self.diag_snap[6] = (sigs[1] >> 5).min(127) as u8;
                self.diag_snap[7] = (sigs[2] >> 5).min(127) as u8;
                self.diag_snap[8] = (sigs[3] >> 5).min(127) as u8;
                self.diag_snap[9] = (sigs[4] >> 5).min(127) as u8;
                self.diag_snap[10] = (scan_dur_ticks >> 9).min(127) as u8;
                let leak_q = (if self.diag_is_y {
                    self.self_leak_y
                } else {
                    self.self_leak_x
                } >> 2)
                    .min(63) as u8;
                self.diag_snap[11] = (u8::from(self.diag_overrun_acc > 0) << 6) | leak_q;
                self.diag_overrun_acc = 0;
            }
            let tilt_x_u8 = (slot & 0x0F)
                | (u8::from(self.diag_is_y) << 4)
                | (u8::from(afc_changed) << 5)
                | (u8::from(gap_overruns > 0) << 6);
            let tilt_y_u8 = self.diag_snap[usize::from(slot)] & 0x7F;
            if slot >= 11 {
                self.diag_slot = 0;
                self.diag_is_y = !self.diag_is_y;
            } else {
                self.diag_slot = slot + 1;
            }
            (tilt_x_u8 as i8, tilt_y_u8 as i8)
        };
        #[cfg(not(feature = "diag-telemetry"))]
        let (tilt_x, tilt_y) = {
            let _ = (fi_used, agc_x_used, agc_y_used, afc_changed, gap_overruns, scan_dur_ticks);
            (0i8, 0i8)
        };

        let frame = PenFrame {
            x,
            y,
            pressure: 0,
            btn: 0,
            tilt_x,
            tilt_y,
        };
        if multi_ms_event {
            // Re-lock immediately to the next fresh SOF edge after a multi-ms polish/retrack sweep.
            let _ = usb::take_sof_tick();
        }
        self.last_frame = Some(frame);
        Some(frame)
    }
}
