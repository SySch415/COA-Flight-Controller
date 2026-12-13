#!/usr/bin/env python3
"""Plot raw gyro/accel and a sample Δt histogram from a stream.py recording

python3 tools/plot.py rec.bin              # window
python3 tools/plot.py rec.bin --out m1.png # file
"""

import argparse
import sys

from static_char import ACCEL_MG_PER_LSB, GYRO_DPS_PER_LSB, load


def times(samples: list) -> tuple[list, list]:
    """Time since first sample (s) and Δt between samples (µs). t_us is u32 and wraps."""
    t0 = samples[0]["t_us"]
    t = [((s["t_us"] - t0) & 0xFFFFFFFF) / 1e6 for s in samples]
    dt = [(b["t_us"] - a["t_us"]) & 0xFFFFFFFF for a, b in zip(samples, samples[1:])]
    return t, dt


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("file", help="raw recording from stream.py --record")
    ap.add_argument("--out", help="save to this image file instead of opening a window")
    args = ap.parse_args()

    samples, _ = load(args.file)
    if len(samples) < 2:
        sys.exit("no samples")
    t, dt = times(samples)

    import matplotlib.pyplot as plt

    fig, (ax_g, ax_a, ax_dt) = plt.subplots(3, 1, figsize=(12, 9))
    fig.suptitle(f"{args.file}: {len(samples)} samples, {t[-1]:.1f} s")

    for i, axis in enumerate("xyz"):
        ax_g.plot(
            t, [s["gyro"][i] * GYRO_DPS_PER_LSB for s in samples], lw=0.5, label=axis
        )
        ax_a.plot(
            t, [s["accel"][i] * ACCEL_MG_PER_LSB for s in samples], lw=0.5, label=axis
        )
    ax_g.set(xlabel="t (s)", ylabel="gyro (dps)")
    ax_a.set(xlabel="t (s)", ylabel="accel (mg)")

    ax_dt.hist(dt, bins=100, log=True)
    ax_dt.set(xlabel="Δt between samples (µs)", ylabel="count")

    for ax in (ax_g, ax_a, ax_dt):
        ax.grid(alpha=0.3)
    ax_g.legend(loc="upper right")
    ax_a.legend(loc="upper right")
    fig.tight_layout()

    if args.out:
        fig.savefig(args.out, dpi=150)
    else:
        plt.show()


if __name__ == "__main__":
    main()
