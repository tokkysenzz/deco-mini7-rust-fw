//! Calibration lookup tables and physical threshold constants for Deco Mini 7 EMR scanning.
//! Extracted directly from verified stock `backup_mini7/ic901-code.bin` constants and LUTs.

/// Coarse frequency sweep indices into `hw_tables::PWM_OC1RS_SET0` / `PWM_PR2_SET0` (`0..=31`).
/// Ordered center-outward around nominal ~512.8 kHz hover resonance (`fi = 17`), spacing <= 3 bins
/// so the subsequent `±2` coherent fine polish covers the entire working band with zero gaps.
pub static COARSE_FREQ_INDICES: [u8; 8] = [17, 15, 19, 13, 21, 10, 25, 5];

/// Start scanning coarse frequency bins at index `0` (`PWM[17] = 512.8 kHz`, nominal hover resonance).
pub const DEFAULT_COARSE_SLOT: usize = 0;

/// Default AFC center frequency index (`17` -> `512.8 kHz`, actual hover resonance for boot self-leak calibration).
pub const DEFAULT_FREQ_IDX: usize = 17;

/// Nominal TX carrier physical pulse count (`20` coherent pulses on hover across all 10 measured Y/X slots
/// in zero-prime symmetric interleaved order `Y0, Y4, X0, X4, Y1, Y3, X1, X3, Y2, X2`),
/// and minimum fallback cycles when AGC steps down under close touch/pressure.
pub const XY_TX_CYCLES: u32 = 20;
pub const XY_TX_CYCLES_MIN: u32 = 8;

/// Base ring-down settling delays (us @ 60 MHz PBCLK); `9 us` (~9.8 us actual) preserves strong hover
/// ring-down signal while keeping PCB TX-coil self-ring-down cleanly linear for boot self-leak subtraction,
/// stepping cleanly `9 -> 11 us` at `agc >= 1`.
pub const SETTLE1_BASE_US: u32 = 9;
pub const SETTLE2_US: u32 = 3;

/// Minimum baseline-subtracted 5-sample ADC sum delta to declare pen signal present.
pub const PEN_DETECT_DELTA: u32 = 30;

/// Coil spatial pitch in native tablet units (`0x480` = 1152 per coil).
pub const COIL_PITCH: i32 = 1152;

/// Native X/Y origin offsets subtracted after LUT linearization (`0x0AA8`, `0x0AD3`).
pub const X_ORIGIN_OFFSET: i32 = 2728;
pub const Y_ORIGIN_OFFSET: i32 = 2771;

/// X LUT grid parameters (`0x9D01AEF0` + `0x9D019E58`): 96 buckets of width 400 starting at 1475.
pub const XLUT_MIN: u32 = 1475;
pub const XLUT_MAX_CLAMP: u32 = 37689;
pub const XLUT_OUT_CLAMP: u32 = 40416;
pub const XLUT_STEP: u32 = 400;

/// Y LUT grid parameters (`0x9D01AFBC` + `0x9D019FD8`): 63 buckets of width 400 starting at 1407.
pub const YLUT_MIN: u32 = 1407;
pub const YLUT_MAX_CLAMP: u32 = 23934;
pub const YLUT_OUT_CLAMP: u32 = 26704;
pub const YLUT_STEP: u32 = 400;

/// Linearization table for X (`0x9D019E58`, 96 entries).
pub static X_LIN_LUT: [u32; 96] = [
     1475,  1591,  1720,  1949,  2259,  2641,  2999,  3401,
     3787,  4199,  4585,  4985,  5407,  5811,  6211,  6611,
     7011,  7411,  7811,  8211,  8611,  9011,  9411,  9811,
    10211, 10611, 11011, 11411, 11811, 12211, 12611, 13011,
    13411, 13811, 14211, 14611, 15011, 15411, 15811, 16211,
    16611, 17011, 17411, 17811, 18211, 18611, 19011, 19411,
    19811, 20211, 20611, 21011, 21411, 21811, 22211, 22611,
    23011, 23411, 23811, 24211, 24611, 25011, 25411, 25811,
    26211, 26611, 27011, 27411, 27811, 28211, 28611, 29011,
    29411, 29811, 30211, 30611, 31011, 31411, 31811, 32211,
    32611, 33011, 33399, 33805, 34192, 34596, 34992, 35407,
    35798, 36177, 36565, 36935, 37232, 37466, 37588, 37688,
];

/// Linearization table for Y (`0x9D019FD8`, 63 entries).
pub static Y_LIN_LUT: [u32; 63] = [
     1407,  1493,  1615,  1751,  2013,  2344,  2698,  3069,
     3439,  3819,  4225,  4631,  5032,  5463,  5863,  6263,
     6663,  7063,  7463,  7863,  8263,  8663,  9063,  9463,
     9863, 10263, 10663, 11063, 11463, 11863, 12263, 12663,
    13063, 13463, 13863, 14263, 14663, 15063, 15463, 15863,
    16263, 16663, 17063, 17463, 17863, 18263, 18663, 19063,
    19463, 19888, 20288, 20696, 21098, 21493, 21909, 22273,
    22666, 23019, 23344, 23601, 23741, 23847, 23933,
];
