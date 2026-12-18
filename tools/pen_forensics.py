#!/usr/bin/env python3
"""High-resolution spectral & trajectory forensics tool for 1000 Hz pen tablet CSV logs.

Expected CSV columns: t_us, dt_us, kind, status_hex, x, y, tilt_x, tilt_y (extra columns ignored).
Computes:
  - Active report rate, dt percentiles (p50/p95/max), and USB/logger stall detection
  - High-resolution Welch PSD (W=16384, 0.061 Hz resolution) to catch hidden beat spurs (e.g. 57.56 Hz / 251.67 Hz)
  - Acceleration noise std(ddx, ddy) across ALL / STATIC / SLOW / MED / FAST buckets
  - High-pass (>40 Hz) position jitter RMS in tablet counts, mm (200 counts/mm), and screen pixels
  - 2x2 sub-coil flank asymmetry (X_R/X_L x Y_R/Y_L)
  - Best static hold (200 ms / 500 ms) in counts and mm
  - Optional `diag-telemetry` decoding (carrier freq_idx, AGC, peak ADC, frame duration, overruns, phase repeats)
"""

import argparse
import csv
from collections import Counter
from pathlib import Path

import numpy as np


def load_csv(path: Path):
    t, dt, x, y, tx, ty, kinds = [], [], [], [], [], [], []
    with path.open("r", newline="") as f:
        r = csv.reader(f)
        hdr = next(r)
        it = hdr.index("t_us")
        idt = hdr.index("dt_us")
        ik = hdr.index("kind")
        ix = hdr.index("x")
        iy = hdr.index("y")
        itx = hdr.index("tilt_x")
        ity = hdr.index("tilt_y")
        for row in r:
            if not row:
                continue
            kinds.append(row[ik])
            if row[ik] != "PEN":
                continue
            t.append(float(row[it]) * 1e-6)
            dt.append(float(row[idt]) * 1e-3)
            x.append(int(row[ix]))
            y.append(int(row[iy]))
            tx.append(int(row[itx]))
            ty.append(int(row[ity]))
    return (
        Counter(kinds),
        np.array(t, dtype=np.float64),
        np.array(dt, dtype=np.float64),
        np.array(x, dtype=np.int32),
        np.array(y, dtype=np.int32),
        np.array(tx, dtype=np.int32),
        np.array(ty, dtype=np.int32),
    )


def analyze(path: Path, area_mm: float, width_px: int, lpmm: float, diag: bool) -> None:
    kinds, t, _, x, y, tx, ty = load_csv(path)
    n = len(t)
    dt = np.diff(t) * 1000.0
    dx, dy = np.diff(x), np.diff(y)
    step = np.hypot(dx, dy)
    ddx, ddy = np.diff(dx), np.diff(dy)
    dd_mag = np.hypot(ddx, ddy)
    cnt_per_px = (area_mm * lpmm) / width_px

    print(f"=== {path.name} ({n} PEN / {sum(kinds.values())} total, dur={t[-1] - t[0]:.1f} s) ===")
    clean_dt = dt[dt < 5.0]
    print(
        f"  Rate={1000.0 / clean_dt.mean():.2f} Hz | dt p50={np.median(dt):.3f} ms "
        f"p95={np.percentile(dt, 95):.3f} ms max={dt.max():.3f} ms | kinds={dict(kinds)}"
    )

    if diag:
        slot = tx & 0x0F
        is_y = (tx & 0x10) != 0
        ov_live = (tx & 0x40) != 0
        fi_vals = ty[slot == 0]
        agc_vals = ty[slot == 1]
        xm_vals = ty[slot == 2] * 8
        ym_vals = ty[slot == 3] * 8
        dur_vals = ty[slot == 10]
        ov_latch = (ty[slot == 11] >> 6) & 1
        phase = slot + 12 * is_y.astype(np.int32)
        repeats = int(np.sum((phase[1:] == phase[:-1]) & (x[1:] == x[:-1]) & (y[1:] == y[:-1]) & (ty[1:] == ty[:-1])))
        print(
            f"  [diag] fi={dict(Counter(fi_vals.tolist()).most_common(4))} "
            f"agc={dict(Counter([(v // 10, v % 10) for v in agc_vals.tolist()]).most_common(4))} "
            f"dur={dict(Counter(dur_vals.tolist()).most_common(4))}"
        )
        print(
            f"  [diag] xm p50/max={np.median(xm_vals):.0f}/{xm_vals.max():.0f} "
            f"ym p50/max={np.median(ym_vals):.0f}/{ym_vals.max():.0f} | "
            f"live_ov={int(ov_live.sum())} ov_latch={int(ov_latch.sum())} "
            f"phase_repeats={repeats} ({100.0 * repeats / n:.4f}%)"
        )

    good = (dt[:-1] > 0.8) & (dt[:-1] < 1.2) & (dt[1:] > 0.8) & (dt[1:] < 1.2)
    buckets = [
        ("ALL_1ms", good),
        ("STATIC(|d|<=1)", good & (np.abs(dx[:-1]) <= 1) & (np.abs(dy[:-1]) <= 1) & (np.abs(dx[1:]) <= 1) & (np.abs(dy[1:]) <= 1)),
        ("SLOW(2..12)", good & (step[:-1] >= 2) & (step[:-1] < 12) & (step[1:] >= 2) & (step[1:] < 12)),
        ("MED(12..35)", good & (step[:-1] >= 12) & (step[:-1] < 35) & (step[1:] >= 12) & (step[1:] < 35)),
        ("FAST(>=35)", good & (step[:-1] >= 35) & (step[1:] >= 35)),
    ]
    for lbl, m in buckets:
        cnt = int(m.sum())
        if cnt < 50:
            continue
        sx, sy = ddx[m].astype(np.float64), ddy[m].astype(np.float64)
        p99, p999, mx = np.percentile(dd_mag[m], [99, 99.9, 100])
        print(
            f"  {lbl:14s} (n={cnt:6d}): std(ddx,ddy)=({sx.std():.3f}, {sy.std():.3f}) cnt "
            f"| p99={p99:.1f} p999={p999:.1f} max={mx:.1f}"
        )

    # High-pass (>40 Hz) position jitter RMS
    N_hp = 4096
    fr_hp = np.fft.rfftfreq(N_hp, d=0.001)
    px_hp, py_hp = [], []
    for s0 in range(0, len(x) - N_hp, N_hp):
        if np.all((dt[s0 : s0 + N_hp - 1] > 0.8) & (dt[s0 : s0 + N_hp - 1] < 1.2)):
            fx = np.fft.rfft(x[s0 : s0 + N_hp] - np.linspace(x[s0], x[s0 + N_hp - 1], N_hp))
            fy = np.fft.rfft(y[s0 : s0 + N_hp] - np.linspace(y[s0], y[s0 + N_hp - 1], N_hp))
            fx[fr_hp < 40] = 0
            fy[fr_hp < 40] = 0
            px_hp.append(np.std(np.fft.irfft(fx)))
            py_hp.append(np.std(np.fft.irfft(fy)))
    if px_hp:
        rx, ry = float(np.mean(px_hp)), float(np.mean(py_hp))
        print(
            f"  Position HP>40Hz RMS: ({rx:.2f}, {ry:.2f}) cnt = "
            f"({rx / lpmm:.4f}, {ry / lpmm:.4f}) mm = "
            f"({rx / cnt_per_px:.2f}, {ry / cnt_per_px:.2f}) px @ {area_mm}mm/{width_px}px"
        )

    # Best static holds (200 ms and 500 ms)
    for dur_ms in (200, 500):
        best = None
        for i in range(0, n - dur_ms, 50):
            if np.max(dt[i : i + dur_ms - 1]) > 1.3:
                continue
            xs, ys = x[i : i + dur_ms], y[i : i + dur_ms]
            r_mm = np.hypot(xs - xs.mean(), ys - ys.mean()) / lpmm
            avg_mm = float(r_mm.mean())
            if best is None or avg_mm < best[0]:
                best = (avg_mm, float(r_mm.max()), int(xs.max() - xs.min()), int(ys.max() - ys.min()), t[i])
        if best:
            print(f"  Best {dur_ms:3d}ms static hold @ t={best[4]:.2f}s: avg={best[0]:.4f} mm max={best[1]:.4f} mm | pp=({best[2]},{best[3]}) cnt")

    # High-res Welch PSD (W=16384, 0.061 Hz resolution)
    W = 16384
    win = np.hanning(W)
    wp = float(np.sum(win**2))
    freqs = np.fft.rfftfreq(W, d=0.001)
    px_acc = np.zeros(len(freqs))
    py_acc = np.zeros(len(freqs))
    nw = 0
    for s0 in range(0, len(ddx) - W, W // 2):
        if np.all(good[s0 : s0 + W]):
            fx = np.fft.rfft((ddx[s0 : s0 + W] - ddx[s0 : s0 + W].mean()) * win)
            fy = np.fft.rfft((ddy[s0 : s0 + W] - ddy[s0 : s0 + W].mean()) * win)
            px = (np.abs(fx) ** 2) / (W * wp)
            py = (np.abs(fy) ** 2) / (W * wp)
            px[1:-1] *= 2.0
            py[1:-1] *= 2.0
            px_acc += px
            py_acc += py
            nw += 1
    if nw > 0:
        px_acc /= nw
        py_acc /= nw
        for arr, ax in ((px_acc, "ddx"), (py_acc, "ddy")):
            sp = []
            for k in range(250, len(arr) - 30):
                med = float(np.median(np.concatenate([arr[k - 80 : k - 5], arr[k + 6 : k + 81]])))
                ratio = arr[k] / (med + 1e-12)
                if ratio > 4.0:
                    sp.append((ratio, float(freqs[k])))
            sp.sort(reverse=True)
            kept = []
            for r_val, f_val in sp:
                if all(abs(f_val - kf) > 1.0 for _, kf in kept):
                    kept.append((r_val, f_val))
                if len(kept) >= 6:
                    break
            s_out = ", ".join(f"{f:.2f}Hz({r:.1f}x)" for r, f in kept) if kept else "NONE (>4.0x)"
            print(f"  PSD {ax} tonal spurs (15..500 Hz, W=16384, nw={nw}): {s_out}")


def main() -> None:
    ap = argparse.ArgumentParser(description="Spectral & trajectory forensics for 1000 Hz tablet CSV logs.")
    ap.add_argument("csv_path", type=Path, help="Input pen CSV log")
    ap.add_argument("--area-mm", type=float, default=44.0, help="Active tablet width in mm (default: 44.0)")
    ap.add_argument("--width-px", type=int, default=1920, help="Screen width in pixels (default: 1920)")
    ap.add_argument("--lpmm", type=float, default=200.0, help="Tablet resolution in lines/mm (default: 200.0 = 5080 LPI)")
    ap.add_argument("--diag", action="store_true", help="Decode diag-telemetry packed into tilt_x/tilt_y")
    args = ap.parse_args()
    analyze(args.csv_path, args.area_mm, args.width_px, args.lpmm, args.diag)


if __name__ == "__main__":
    main()
