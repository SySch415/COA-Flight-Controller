#!/usr/bin/env python3
"""Static gyro/accel characterization from a stream.py recording (M1 criterion 7).

    python3 tools/stream.py --seconds 65 --record static.bin   # board still
    python3 tools/static_char.py static.bin
"""

import argparse
import statistics
import sys

from stream import DecodeError, decode

GYRO_DPS_PER_LSB = 0.070  # FS ±2000 dps
ACCEL_MG_PER_LSB = 0.488  # FS ±16 g
CAL_S = 10.0  # pad calibration window
WINDOW_S = 5.0  # ≈ one burn
LIMIT_DPS = 0.05  # requirement M-2
SPIKE_LSB = 500  # single-sample jump from both neighbours; far above static noise


def load(path: str):
    """Returns (samples, decode errors). First and last frame may be partial."""
    with open(path, "rb") as f:
        frames = f.read().split(b"\x00")[1:-1]
    samples, errors = [], 0
    for frame in frames:
        try:
            kind, value = decode(frame)
        except DecodeError:
            errors += 1
            continue
        if kind == "sample":
            samples.append(value)
    return samples, errors


def residuals(t: list, x: list) -> list:
    """Mean of each WINDOW_S window after CAL_S, minus the mean of the first CAL_S."""
    cal = statistics.fmean(v for v, ti in zip(x, t) if ti < CAL_S)
    out = []
    start = CAL_S
    while start + WINDOW_S <= t[-1]:
        w = [v for v, ti in zip(x, t) if start <= ti < start + WINDOW_S]
        out.append(statistics.fmean(w) - cal)
        start += WINDOW_S
    return out


def spikes(x: list) -> int:
    """Single samples that differ from both neighbours by more than SPIKE_LSB."""
    return sum(
        abs(x[i] - x[i - 1]) > SPIKE_LSB and abs(x[i] - x[i + 1]) > SPIKE_LSB
        for i in range(1, len(x) - 1)
    )


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("file", help="raw recording from stream.py --record")
    args = ap.parse_args()

    samples, errors = load(args.file)
    if len(samples) < 2:
        sys.exit("no samples")
    t0 = samples[0]["t_us"]
    t = [((s["t_us"] - t0) & 0xFFFFFFFF) / 1e6 for s in samples]
    if t[-1] < CAL_S + WINDOW_S:
        sys.exit(f"recording is {t[-1]:.1f} s, need ≥ {CAL_S + WINDOW_S:.0f} s")
    seq_gaps = sum(((b["seq"] - a["seq"]) & 0xFFFFFFFF) != 1 for a, b in zip(samples, samples[1:]))
    temps = [s["temp"] / 256 + 25 for s in samples]

    print(
        f"{t[-1]:.1f} s, {len(samples)} samples, {seq_gaps} seq gaps, {errors} decode errors, "
        f"temp {min(temps):.2f}..{max(temps):.2f} C"
    )
    n_spikes = sum(
        spikes([s[field][i] for s in samples]) for field in ("gyro", "accel") for i in range(3)
    )
    print(f"spikes (> {SPIKE_LSB} LSB, one sample): {n_spikes}")
    ok = n_spikes == 0

    print(f"\ngyro  {'mean dps':>9} {'std dps':>8} {'max |residual| dps':>19}")
    for i, axis in enumerate("xyz"):
        g = [s["gyro"][i] * GYRO_DPS_PER_LSB for s in samples]
        worst = max(abs(r) for r in residuals(t, g))
        axis_ok = worst < LIMIT_DPS
        ok &= axis_ok
        print(
            f"{axis:<5} {statistics.fmean(g):9.3f} {statistics.stdev(g):8.3f} {worst:19.4f}"
            f"  {'PASS' if axis_ok else 'FAIL'}"
        )
    print(f"\naccel {'mean mg':>9} {'std mg':>8}")
    for i, axis in enumerate("xyz"):
        a = [s["accel"][i] * ACCEL_MG_PER_LSB for s in samples]
        print(f"{axis:<5} {statistics.fmean(a):9.1f} {statistics.stdev(a):8.2f}")
    print(
        f"\nM-2 (residual < {LIMIT_DPS} dps, {CAL_S:.0f} s cal, {WINDOW_S:.0f} s windows): "
        f"{'PASS' if ok else 'FAIL'}"
    )
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
