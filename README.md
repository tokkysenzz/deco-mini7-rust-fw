# XP-Pen Deco mini7 Rust firmware — v37 (experimental)

Bare-metal Rust firmware for the **XP-Pen Deco Mini 7 v01 Rev C**. This branch is the v37 development snapshot, not a replacement for the stable branch. Do not use it on other revisions. No flashing is required to build or test this checkout.

## What changed

- Adaptive fixed-point XY smoothing after coordinate calculation, with delay compensation, speed and noise estimates, and hysteresis for stationary input. USB still reports integer coordinates; this does not add sub-count USB precision.
- Revised scan timing, coil reconstruction and calibration, plus paired diagnostic reporting for comparing input and filtered output.
- Host-side regression tests and an offline MIPS model for the filter, scan timing and USB event ordering.

One guided session on a tablet reporting v37 logged 85,334 pen reports, about 1,000 reports/s during active input. This is a host-side report rate for that session. It does not prove that every report contains a fresh sensor scan, or that end-to-end latency is below 1 ms. The offline checks do not replace testing on physical hardware.

## Build and test without a tablet

With the Rust nightly toolchain and the components in `rust-toolchain.toml`:

```powershell
cargo +nightly build --frozen --release --bins
rustc +stable --test --edition=2024 -C overflow-checks=yes tests/host.rs -o target/mini7-host-tests.exe
.\target\mini7-host-tests.exe
```

With Python 3.11 and the dependencies in `tools/requirements.txt`, run the offline model against the just-built ELF:

```powershell
python -B tools/check_model.py
python -B tools/edge_model.py
python -B tests/timing_check.py
python -B tests/mips_filter.py
```

Live capture is optional and expects a separately available Windows `pen_logger.py` in the directory supplied via `--root`. The packaging helper `tools/build.py` additionally requires local reference files and a vendor utility; these are not distributed. The `mini7-m0-alive` build is a diagnostic program, not the normal firmware.

The previous README, measurements and release instructions are available on [main](https://github.com/tokkysenzz/deco-mini7-rust-fw/tree/main). Older tools and notes retained in this tree are historical references; don't use their addresses, build flags or binaries as v37 release instructions.

Licensed under MIT or Apache-2.0. No stock firmware, flashable build outputs or personal capture files are included.
