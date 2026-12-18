# Verification & Zero-Brick Workflow

Developing bare-metal firmware for a consumer USB tablet without an attached JTAG/ICSP debugger carries brick risk if USB enumeration or the DFU `0x03C8` reboot path ever breaks. Every release of `mini7-fw` passes four independent verification layers before touching silicon.

---

## 1. Static Image & Linker Invariant Checks (`tools/build_image.py`)
- Entry point strictly `0x9D007000`.
- All Flash segments strictly inside `0x9D006000..0x9D01DFFF`; DFU magic page `0x9D01E000..0x9D01EFFF` verified 100% erased (`0xFF`).
- Zero `.got` / PIC relocation stubs; optional Capstone scan confirms zero `$gp` or `jalr $t9` instructions in `.reset`/`.text`.
- `.usb_bdt` placed at `0xA0000800` (512-byte aligned, `512 B`).
- `.data == 0 B`, zero 64-bit or soft-float helper symbols.
- Bit-exact round-trip verification of the emitted Intel `.hex` against the `102,400 B` `.bin`.

## 2. End-to-End MIPS32 + USB + EMR Emulation (`tools/verify_emu.py`)
A self-contained pure-Python MIPS32r2 M4K CPU + PIC32MX230F128H MMIO + Gaussian/Lorentzian EMR physics simulator verifies 5 stages on every build:
1. **Boot & Safety Invariants:** Confirms `AD1CON1 = 0xA000`, `AD1CON3 = 0x0701`, `AD1CHS = AN23`, `PR4 = 59_999`, `CVRCON = 0x8020`, `CM3CON = 0x4051`, `RPB5R = 0x0C`, `OC1CON = 0x8006`, `RF3 = 0`, `RD11 = 1`, `RD7` input, `OC1RS == 0` during idle and during every ADC conversion, and TX burst count `≤ 50` cycles.
2. **USB Full-Speed Enumeration & Silent Idle:** Exercises `GET_DESCRIPTOR`, `SET_ADDRESS`, `SET_CONFIGURATION` (including PIC32MX silicon errata: `≥ 6` instructions after clearing `TRNIF` before reading `U1STAT`/`U1IR`, and no atomic `+4/+8/+C` writes to USB SFRs), confirming zero phantom pen packets while out of range.
3. **EMR Tracking & Retrack:** Verifies 1-based coil lock, coordinate tracking under frequency shifts (simulated pressure), heavy detune recovery (`fi = 4.5`), and corner LUT boundaries.
4. **ExpressKeys & Leave Events:** Verifies hardware key report `0xF0` (`K3`) and clean out-of-range leave `0xC0`.
5. **DFU Recovery Path:** Sends USB string request `0x03C8` and asserts that `OC1RS == 0`, NVM unlock keys `0xAA996655 / 0x556699AA` erase and program `0x00001212` at physical `0x1D01E000`, and execution jumps cleanly to `0xBFC00000`.

## 3. Cycle-Level Timing & Phase-Lock Sweeps
During `v28` development, dedicated cycle-accurate harnesses validated the release ELF across `1.0`, `1.5` (real 1-WS Flash speed, calibrated via `s10` duration telemetry), `2.0`, and `3.0` (worst-case 2-WS Flash) cycles/instruction:
- **`mod 4` phase lock (`fi = 14..18` × `1/2/3 cyc/insn`, `+56.6 ppm` crystal drift, arbitrary boot offset):** `15/15 PASS`, `unique_mod4 == 1` across every burst of every frame, `intra_Tbb == [40]`, `0` drops, `0` overruns.
- **Frequency/AGC stress matrix (`fi = 4..27`, `agc = 0..5` @ `3.0 cyc/insn`):** `18/18 PASS`, `0` drops, `0` overruns, `ALL_9_GAPS_IDENTICAL = True`.
- **Multi-speed timing sweep (`1.0 / 1.5 / 2.0 / 3.0 cyc/insn` × `11` operating points):** `44/44 PASS`, `0` drops, `0` overruns (`fi = 16` @ `1.5 cyc/insn` finishes at `~925 µs`).

## 4. Independent Audit Fixes Incorporated
Following an independent static & binary review of `v28`, three targeted hardening fixes were merged without altering any RF/analog timing:
- **`src/scan.rs` (`WEAK_STEP_GUARD` miss-counter order):** Moved `self.miss_hits = 0` and TX-center updates to *after* the late weak-step rejection check, preventing repeated weak-fringe rejections from cycling `miss_hits` `0 → 1` during slow lift-off.
- **`src/usb.rs` (Stacked Borrows soundness):** Strictly scoped the mutable `USB_STATE` borrow before invoking `send_ep3_in()` for pending `0xB1` vendor ACKs, eliminating overlapping `&mut` references.
- **`src/main.rs` (USB bus reset cleanup):** Added `scanner.reset_for_usb_reset()` on USB deconfiguration so stale cached frames or key-debounce state cannot persist across reconnects.
