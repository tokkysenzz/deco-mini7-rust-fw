# deco-mini7-rust-fw

**Open-source `#![no_std]` bare-metal Rust firmware for the XP-Pen Deco Mini 7 (v01 Rev C, Microchip `PIC32MX230F128H` / `IC-901`, MIPS32r2 M4K).**

Built from scratch to replace the proprietary ~266 Hz stock firmware with a **locked 1000.0 Hz**, ultra-low-latency (`< 1 ms` moving lag), sub-pixel-jitter EMR pen scanner and full USB Full-Speed HID stack — fitting in **~29 KB of Flash** and **< 1.1 KB of SRAM** with zero external crates (`core` only), zero floating-point, and full factory DFU bootloader recovery (`0x03C8`).

> [!WARNING]
> **Hardware target: XP-Pen Deco Mini 7 v01 Rev C ONLY** (`VID 28BD:0928`, `PIC32MX230F128H`, app slot `0x9D006000..0x9D01DFFF`).
> Do **not** flash onto Rev B or other XP-Pen/Ugee tablets — coil multiplexer wiring and linearization LUTs differ across boards. This build is currently tuned for low-latency osu! hover/drag tracking (`pressure = 0`, `status = 0xA0`, ExpressKeys K1–K8 enabled). No proprietary XP-Pen firmware binaries are included in this repository.

---

## Highlights & Measured Silicon Results

All benchmarks below were measured on real **Deco Mini 7 v01 Rev C** hardware over USB Full-Speed (raw WebHID and OpenTabletDriver logs with zero driver-side filters), evaluated on a competitive **`44 × 24.75 mm → 1920 × 1080`** osu! area (`1 px = 4.58 tablet counts = 0.0229 mm`):

| Firmware Iteration (Carrier) | Active Rate | `std(ddx, ddy)` All Frames | Position Jitter `>40 Hz` RMS (`cnt` / `px`) | Spectral Tonal Spurs (`15..500 Hz`, `W=16384`) |
|---|---|---|---|---|
| `v24` (`fi=15`, `P=119`) | `1000.0 Hz` | `(3.61, 4.60)` | `(4.58, 5.87)` / `(1.00, 1.28) px` | `57.50 Hz (199×)`, `115.0 Hz (20×)`, `172.5 Hz (7.6×)` |
| `v25` (`fi=16`, `P=118`) | `1000.1 Hz` | `(5.09, 4.16)` | `(3.73, 6.20)` / `(0.81, 1.35) px` | `251.5 Hz (34×)` |
| `v26` (`fi=16`, `P=118`) | `1000.1 Hz` | `(3.63, 4.53)` | `(3.08, 3.90)` / `(0.67, 0.85) px` | `251.5 Hz (11×)` |
| `v27` (`fi=16`, `P=118`) | `1000.1 Hz` | `(5.23, 4.02)` | `(3.74, 3.53)` / `(0.82, 0.77) px` | `251.7 Hz (119× / 36×)` |
| **`v28` (`fi=15`, `P=119`)** | **`1000.07 Hz`** | **`(1.73, 2.73)`** | **`(1.78, 2.99)` / `(0.39, 0.65) px`** | **None (`> 3.5×`) across entire `15..500 Hz` band** |

- **Real-world 6-minute osu! session (`359,468` PEN packets):** `1000.07 Hz` (`dt p50 = 1.000 ms`, `p95 = 1.025 ms`), **0 overruns**, **0 mid-play glitches**, **99.997%** unique fresh sensor measurements, best static hold **`0.0031 mm` avg** (`1 count` p-p = `0.22 px`).
- **Raw WebHID (`tablets.tokken.pl/inputtest`, no OTD filters):** `1000 Hz`, **`0 (0%)` drops**, `0.027 mm` hand-held avg.
- **Footprint:** `.text ≈ 23 KB`, `.rodata ≈ 2.2 KB`, **`.data = 0 B`**, `.bss ≈ 0.6 KB`, `.usb_bdt = 512 B` @ `0xA0000800`, **0 soft-float / 64-bit helpers**, **0 register spills** in the hot `tx_sample_fast` leaf function.

---

## Key Engineering Discoveries

Full mathematical derivations and oscilloscope/log evidence live in [docs/RF_AND_SIGNAL_ENGINEERING.md](docs/RF_AND_SIGNAL_ENGINEERING.md) and [docs/HARDWARE_SPEC.md](docs/HARDWARE_SPEC.md):

1. **Eliminating `251.67 Hz` (`119×`) & `57.56 Hz` (`199×`) Beat Spurs (`>100×` Power Drop):**
   `AD1CON3 = 0x0701` runs a free-running 4-tick (`15 MHz`) `T_AD` divider inside `ADC1`, while the continuous `Timer2` TX carrier has period $P = \text{PR2} + 1$ (`118` or `119` ticks @ `60 MHz` PBCLK). When $P \not\equiv 0 \pmod 4$, the phase between `OC1` TX edges and `T_AD` aliases across `1 kHz` USB SOF frames at $f_{\text{PBCLK}} / \mathrm{lcm}(4, P) \bmod 1000\,\text{Hz}$ (matching real hardware to **0.5 ppm** across two carriers, which also independently proves `PBCLK = 60.003 MHz` despite the 50 MHz datasheet rating). Setting exact `PR4 = 59_999` (`60,000 ≡ 0 mod 4`), aligning `(TMR4 - TMR2) mod 4` via a 2-instruction `noreorder` burst-0 read, and enforcing `T_bb % 4 == 0` intra-frame pacing collapses every spur to the noise floor.
2. **Coherent Phase-Locked 11-Burst `1.000 ms` Frame Pipeline:**
   Never resetting `TMR2` keeps the high-Q stylus LC tank coherently pumped at just `20` TX cycles (`~40 µs`). Prepending 1 full unmeasured TX+RX prime burst eliminates post-SOF idle transient bias (`Y[0] - Y[4]` offset drops from `~15` ADC counts to `~1`).
3. **Centered-Triplet `SCAN_ORDER` (`Y0, Y4, X0, X4, Y1, Y2, Y3, X1, X2, X3`):**
   Places center peaks `Y[2]` and `X[2]` at the exact `0.00 µs` midpoint of `(s[1], s[3])` with even `Δb = +2` spacing, cutting high-frequency drag/chatter asymmetry (`32–41%`) and `100 cnt/ms` jump warp (`44%`).
4. **7-Sample Convolved ADC Window (`[1, 2, 3, 3, 3, 2, 1] / 3` @ `1.20 * P`) & Rising AFE Integrator:**
   Proved that `AN23` (`RE6`) ramps linearly upward after `RD8 = 0` (`~25–35 ADC/µs`). Sampling 7 points spaced at `1.20 * P` (`14.2 µs` span) suppresses `0.5×, 1×, 1.5×, 2×, 3×` carrier ripple simultaneously, while `s0.max(s4).max(s6)` accurately tracks the rising peak for ring-down AGC.
5. **DC-Invariant Adaptive `s5 → s4` Sub-Coil Interpolation:**
   Blends 5-coil `s5` at coil centers (`N.00`) smoothly into 4-coil `s4` at midpoints (`N.50`), eliminating `s5`'s `3×` center-noise pole while preserving exact continuity across steep stylus tilt.

---

## Frame Architecture (`1.000 ms` USB SOF Budget)

```mermaid
flowchart LR
    SOF["USB 1.000 ms SOF\n+ 10..20 us guard"] --> ALIGN["Burst 0: mod-4 lock\n(TMR4 - TMR2) & mask == 0"]
    ALIGN --> PRIME["Prime Burst\n(full TX+RX warm-up)"]
    PRIME --> WINGS["Outer Wings\nY0, Y4, X0, X4\n(T_bb = 40*P)"]
    WINGS --> TRIPLETS["Centered Triplets\nY1, Y2, Y3 | X1, X2, X3\n(s[2] at 0.00 us midpoint)"]
    TRIPLETS --> MATH["s5->s4 Interp + LUT\n+ Light CoordFilter\n(<1 ms moving lag)"]
    MATH --> USB["EP83 IN 12-byte HID\n(~895 us total, ~105 us spare)"]
```

---

## Repository Layout

```text
.
├── Cargo.toml                         # #![no_std] MIPS32 package + `diag-telemetry` feature
├── .cargo/config.toml                 # mipsel-unknown-none, build-std=core, rust-lld
├── rust-toolchain.toml                # nightly + rust-src + llvm-tools
├── memory.x / link.x                  # Bootloader-safe Flash map (0x9D006000..0x9D01DFFF) + 512B USB BDT
├── src/
│   ├── main.rs                        # 1.000 ms SOF loop, 12-byte HID report builder, event queue, LED
│   ├── scan.rs                        # Coherent EMR engine, mod-4 lock, 7x ADC, AFC/AGC, s5->s4, CoordFilter
│   ├── usb.rs                         # Bare-metal PIC32MX USB OTG SIE, descriptors, EP0/EP3, DFU 0x03C8
│   ├── board.rs                       # GPIO/AFE/Timer4 init, delay_us_t4, NVM DFU magic page writer
│   ├── arch.rs                        # MIPS32r2 M4K reset entry (0x9D007000), IVT (EBASE=0x9D006000), BMXCON
│   ├── regs.rs                        # Volatile PIC32MX230F128H MMIO register definitions
│   ├── hw_tables.rs                   # Verified 33x21 74HC4051 coil mux tables & 32-bin PWM carrier tables
│   └── scan_tables.rs                 # Timing constants and piecewise-linear X/Y linearization LUTs
├── tools/
│   ├── build_image.py                 # ELF -> 102,400 B .bin + verified Intel .hex + static safety checks
│   ├── verify_emu.py                  # Pure-Python MIPS32 + USB OTG + EMR physics 5-stage emulator suite
│   └── pen_forensics.py               # High-res FFT (W=16384), HP>40Hz jitter & telemetry CSV log analyzer
└── docs/
    ├── HARDWARE_SPEC.md               # Complete PIC32MX230F128H pinout, mux map, USB & DFU specification
    ├── RF_AND_SIGNAL_ENGINEERING.md   # Deep dive: 60 MHz proofs, T_AD mod-4 spurs, AFE physics, scan order
    └── VERIFICATION.md                # Emulation, timing stress testing, and independent audit summary
```

---

## Building & Verifying

### Prerequisites
- Rust `nightly` toolchain with `rust-src` and `llvm-tools` (selected automatically via [rust-toolchain.toml](rust-toolchain.toml))
- Python `3.10+` (`numpy` only needed for `tools/pen_forensics.py`; `build_image.py` and `verify_emu.py` use stdlib only, with optional `capstone` for `$gp`/PIC disassembly checks)

### 1. Compile Firmware
```bash
# Public release build (clean tilt_x = 0, tilt_y = 0)
cargo build --release

# Diagnostic build (packs 12-slot rolling RF/ADC/AFC/AGC telemetry into tilt_x/tilt_y 0..=127)
cargo build --release --features diag-telemetry
```

### 2. Generate Flash Images & Run Static Checks
```bash
python tools/build_image.py
# Outputs verified dist/mini7_rust_fw.bin (102,400 B) and dist/mini7_rust_fw.hex
```

### 3. Run the 5-Stage MIPS32 + USB + EMR Hardware Emulator
```bash
python tools/verify_emu.py
```
Verifies boot/AFE/ADC safety (`AD1CON3=0x0701`, `PR4=59999`, `OC1RS==0` during ADC), USB enumeration & silent idle, hover lock / motion / heavy detune re-track / corner LUTs, ExpressKey `0xF0` + OOR `0xC0`, and **DFU bootloader reboot (`0x03C8 → 0x1D01E000 = 0x1212 → 0xBFC00000`)**.

### 4. Analyze Real Hardware CSV Logs
```bash
python tools/pen_forensics.py path/to/pen_log.csv --area-mm 44 --width-px 1920 --diag
```

---

## Safety & Bootloader Recovery

The factory XP-Pen bootloader resides at `0x9D000000..0x9D005FFF` and is never overwritten. Application images occupy `0x9D006000..0x9D01DFFF`, leaving the 4 KiB DFU flag page `0x9D01E000..0x9D01EFFF` erased (`0xFF`). Whenever a host requests USB string descriptor `0x03C8` (as `xppen-tools` does for updates), `usb.rs` cleanly shuts down TX/USB, writes `0x00001212` to physical `0x1D01E000`, and jumps to `0xBFC00000` to enter factory DFU recovery mode.

## License

Dual-licensed under [MIT](LICENSE-MIT) or [Apache-2.0](LICENSE-APACHE), at your option.
