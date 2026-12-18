# RF, Timing & Signal Engineering Notes (`IC-901` / `PIC32MX230F128H`)

This document captures the empirical hardware findings and DSP architecture developed while replacing the stock XP-Pen Deco Mini 7 v01 Rev C firmware with a locked `1000.0 Hz` bare-metal Rust implementation.

---

## 1. Proving `PBCLK = 60 MHz` Without Opening the Tablet

Although Microchip's datasheet lists `PIC32MX230F128H` at `50 MHz` max, Deco Mini 7 (and other `IC-901` / `UG-901` boards such as G430S) actually runs at **`SYSCLK = PBCLK = 60 MHz`** (e.g. from a USB-friendly `12 MHz` crystal via `PLL /3 × 15 = 60 MHz`, or a pin-compatible 60 MHz die). Three independent silicon proofs confirm `60.0034 MHz` (`60 MHz + 56.6 ppm` crystal offset):

1. **Exact beat-spur lock to `0.5 ppm` on two different carrier periods:**
   - At `fi = 16` (`PR2 = 117`, $P = 118$): $\frac{60\,\text{MHz} \cdot (1 + 56.6\text{ ppm})}{\mathrm{lcm}(4, 118)} = \frac{60{,}003{,}396}{236} = 254{,}251.68\,\text{Hz} \equiv \mathbf{251.68\,\text{Hz}} \pmod{1000\,\text{Hz}}$ (measured: **`251.67 Hz`**). At `50 MHz`, this would appear at `135.6 Hz`.
   - At `fi = 15` (`PR2 = 118`, $P = 119$): $\frac{60{,}003{,}396}{\mathrm{lcm}(4, 119)} = \frac{60{,}003{,}396}{476} = 126{,}057.56\,\text{Hz} \equiv \mathbf{57.56\,\text{Hz}} \pmod{1000\,\text{Hz}}$ (measured: **`57.56 Hz`**). At `50 MHz`, this would appear at `42.0 Hz`.
2. **Real-time `1.000 ms` USB SOF budget:**
   An 11-burst frame consumes `~53,600` PBCLK ticks (`10 × 40 × 119 + ~6,000`). At `60 MHz` this is `893 µs` (fits cleanly inside `1.000 ms` USB SOF at `1000.07 Hz`, `0` drops). At `50 MHz` it would take `1,072 µs` (`> 1 ms`) and halve to `500 Hz`.
3. **Stock firmware constants:**
   Stock delay loops multiply microseconds by `0x3C = 60` ticks/µs, and nominal carrier `PR2 ≈ 118` yields `60 MHz / 118 = 508.5 kHz` (standard `~500 kHz` EMR pen resonance; at `50 MHz` it would be `423 kHz`).

---

## 2. Root Cause & Elimination of `251.67 Hz` and `57.56 Hz` Wobble Spurs

### The Mechanism
- `AD1CON3 = 0x0701` sets `ADCS = 1` $\Rightarrow T_{\text{AD}} = 2(\text{ADCS}+1)\,T_{\text{PBCLK}} = 4\,\text{ticks}$ (`15 MHz`).
- Inside PIC32MX `ADC1`, this `/4` divider is **free-running** — it does not reset when `SAMP` clears to `0`; conversion snaps to the next `mod 4` edge of $T_{\text{AD}}$.
- Simultaneously, `Timer2` (`OC1` TX carrier) is kept **free-running** (never reset after boot, so the high-Q pen LC tank is never phase-braked).
- Whenever $P = \text{PR2} + 1$ is not divisible by `4` (e.g., $P = 118 \equiv 2 \pmod 4$ or $P = 119 \equiv 3 \pmod 4$), the number of `Timer2` rollovers per `1.000 ms` USB SOF frame walks the relative `(OC1 - T_AD) mod 4` phase across frames, injecting a pure narrowband tone that accounted for **52% of all `ddx` variance** (`119×` above noise floor at `251.67 Hz` in `v27`, and `199×` at `57.56 Hz` in `v24`).

### The Two-Part Fix (`v28`)
1. **Zero-drift `mod 4` clock reference (`PR4 = 59_999`):**
   On PIC32MX, Timer4's period is `PR4 + 1`. Setting `PR4 = 60_000` (off-by-one) yields `60,001 ≡ 1 (mod 4)` ticks, drifting `TMR4 & 3` by `+1/ms`. Fixing `PR4 = 60_000 - 1 = 59_999` makes Timer4 wrap at exact `60,000 ≡ 0 (mod 4)` ticks (`1.000000 ms`), turning `(TMR4 - TMR2) mod 4` into a permanent, zero-drift phase detector against `ADC1` $T_{\text{AD}}$.
2. **Burst-0 `mod 4` alignment + `T_bb % 4 == 0` pacing:**
   Before Burst 0 enables `OC1RS`, the mask (`0` for $P \bmod 4 = 0$, `2` for $P \bmod 4 = 2$, `3` for odd $P$) is precomputed before `wait_t2_edge()`. A back-to-back 2-instruction `noreorder` assembly read (`lw t4; lw t2`) checks `(t4 - t2) & mask == 0`, waiting at most `0..1` period (`≤ 1.97 µs`) for `P=118` or `0..3` periods (`≤ 5.95 µs`) for `P=119`. Inside the frame, all inter-burst spacings satisfy `T_bb % 4 == 0` (`40` Timer2 periods), so $(T_{\text{bb}} \cdot P) \equiv 0 \pmod 4$ locks every burst in the frame to the exact same $T_{\text{AD}}$ phase.

**Measured silicon result (`v24` vs `v28` on identical odd carrier `fi = 15`, `W = 16384`):**
- `57.56 Hz` (`h1`): **`199.1×` → `1.8×`** (`>100×` power reduction, noise floor)
- `115.1 Hz` (`h2`): **`20.3×` → `1.6×`**
- `172.7 Hz` (`h3`): **`7.6×` → `1.5×`**
- `251.67 Hz`: **`119.1×` (v27) → `1.8×`**
- Zero tonal peaks `> 3.5×` anywhere from `15 Hz` to `500 Hz` on either axis.

---

## 3. Analog Front-End (`AN23` / `RE6`) & 7-Sample Weighted ADC Integration

Cross-build telemetry (`v23b..v27`) and stock AFE analysis revealed that after `RD8 = 0` releases the front-end clamp/reset, **`AN23` behaves as a rising analog integrator** (`~25–35 ADC/µs` after `~1.5 µs`), rather than an immediately decaying envelope:

- **Peak detection for AGC:** Sampling early reads (`s0.max(s1).max(s2)`) underestimated the true peak by **`3.65×`** (`~88` vs `~320–420`), blinding AGC to close-touch ADC saturation (`1023`). Changing to `s0.max(s4).max(s6)` captures rising (`s6`), decaying (`s0`), and mid-peaked (`s4`) regimes in 4 branchless instructions with zero extra cycles.
- **7-sample convolved pentagon-triangle window (`[1, 2, 3, 3, 3, 2, 1] / 3`):**
  Spaced at `1.20 * P` (`~2.37 µs` pitch, `14.2 µs` span) using a 3-instruction delay-slot `TIMER4` poll loop and exact integer normalization `((wsum + 1) * 0x5556) >> 16`. As the discrete convolution `[1,1,1,1,1] * [1,1,1]`, this window places deep notches simultaneously on `0.5×, 1×, 1.5×, 2×, 3×` carrier ripple, reducing broadband noise across `30..500 Hz` by **`16–32%`** versus 6-sample windows.

---

## 4. Coherent Pumping, Prime Burst & Centered-Triplet `SCAN_ORDER`

- **Dual-axis Fixed TX `(center_x, center_y)`:** Both peak coils right underneath the pen transmit simultaneously while only the RX mux switches, keeping pen coupling constant and outer-wing response linear ($M_{\text{RX}}$) instead of quadratic ($M_{\text{TX}} M_{\text{RX}}$).
- **Full TX+RX Prime Burst:** Because `11` bursts complete in `~895 µs`, the scanner idles `~105 µs` waiting for the next `1.000 ms` USB SOF (versus `~40 µs` between intra-frame bursts). Without a full TX+RX prime burst, Burst 0 (`Y[0]`) showed a systematic `~15` ADC count offset vs `Y[4]`; adding 1 full unmeasured prime burst reduced the offset to `~1` count.
- **Centered-Triplet Schedule `(Y0, Y4, X0, X4, Y1, Y2, Y3, X1, X2, X3)`:**
  When `Y[2]` lagged `(Y[1], Y[3])` by `+3.5` bursts (`+275 µs`), high-frequency nib-drag/Z-chatter produced strong `X_L & Y_L` correlated noise (`r = +0.655`). Reordering into contiguous centered triplets places `s[2]` at the exact `0.00 µs` temporal midpoint of `(s[1], s[3])` with even spacing `Δb = +2` (canceling alternating half-burst EMI in `s[3] - s[1]`), cutting `X_L & Y_L` correlation nearly `3×` (`+0.655 → +0.232`) and high-speed jump warp by `44%`.

---

## 5. Sub-Coil Interpolation (`s5 → s4`) & Lightweight Post-Filter

- **Adaptive `s5 → s4` blend:** Standard 5-coil parabolic/ratio interpolation has a `3×` noise-amplification pole at the coil midpoint (`N.50`), whereas 4-coil `s4` is optimal at `N.50`. Blending `100% s5` at `N.00` smoothly into `100% s4` at `N.50` removes the midpoint pole while staying DC-invariant under steep pen tilt.
- **`CoordFilter`:** A lightweight 2D speed-coupled filter (2-tap `500 Hz` Nyquist FIR zero + 1-pole Q12 IIR) tightens to `~3.7 Hz` only when stationary (`< 0.75 cnt/ms`) and opens up to `alpha = 2800/4096` (`~180 Hz`, `< 1.0 ms` total moving lag) during motion — avoiding the heavy multi-millisecond smoothing lag of stock firmware.
