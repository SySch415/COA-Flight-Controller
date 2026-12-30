#!/usr/bin/env python3
"""Plot one session from coa-dump CSVs: gyro, accel, baro altitude, sample Δt.

python3 tools/plot_log.py csv_dir                  # session 1, window
python3 tools/plot_log.py csv_dir -s 2 --out s2.png
"""

import argparse
import csv
import math
import os
import sys

from static_char import ACCEL_MG_PER_LSB, GYRO_DPS_PER_LSB

R_AIR = 287.05  # J/(kg·K)
G0 = 9.80665  # m/s²
PA_PER_LSB = 1 / 64
DEGC_PER_LSB = 1 / 256  # log stores BMP581 temp >> 8


def read_cols(path: str) -> dict:
    """CSV → {column: [int, ...]}. Non-integer columns (event names, hex) stay str."""
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    cols = {}
    for key in rows[0].keys() if rows else []:
        vals = [r[key] for r in rows]
        try:
            cols[key] = [int(v) for v in vals]
        except ValueError:
            cols[key] = vals
    return cols


def rel_alt(p_pa: list, t_c: list) -> list:
    """Height above the first sample (m), hypsometric, per-sample temperature."""
    p0 = p_pa[0]
    return [R_AIR * (t + 273.15) / G0 * math.log(p0 / p) for p, t in zip(p_pa, t_c)]


def deltas(t: list) -> list:
    return [b - a for a, b in zip(t, t[1:])]


def t_zero(csv_dir: str, s: int, imu_t: list) -> int:
    """START event t_us, else the first IMU record."""
    path = os.path.join(csv_dir, f"s{s}_events.csv")
    if os.path.exists(path):
        ev = read_cols(path)
        for name, t in zip(ev.get("name", []), ev.get("t_us", [])):
            if name == "START":
                return t
    return imu_t[0]


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("dir", help="CSV directory from coa-dump -o")
    ap.add_argument("-s", "--session", type=int, default=1)
    ap.add_argument("--out", help="save to this image file instead of opening a window")
    args = ap.parse_args()

    s = args.session
    imu = read_cols(os.path.join(args.dir, f"s{s}_imu.csv"))
    baro = read_cols(os.path.join(args.dir, f"s{s}_baro.csv"))
    if len(imu.get("t_us", [])) < 2 or len(baro.get("t_us", [])) < 2:
        sys.exit(f"s{s}: not enough IMU or baro records")

    t0 = t_zero(args.dir, s, imu["t_us"])
    ti = [(t - t0) / 1e6 for t in imu["t_us"]]
    tb = [(t - t0) / 1e6 for t in baro["t_us"]]
    p = [v * PA_PER_LSB for v in baro["pressure_raw"]]
    tc = [v * DEGC_PER_LSB for v in baro["temp_raw"]]
    h = rel_alt(p, tc)

    import matplotlib.pyplot as plt

    fig, axs = plt.subplot_mosaic(
        [["g", "g"], ["a", "a"], ["b", "b"], ["di", "db"]], figsize=(12, 12)
    )
    ax_g, ax_a, ax_b, ax_di, ax_db = (axs[k] for k in ("g", "a", "b", "di", "db"))
    fig.suptitle(
        f"{os.path.basename(os.path.normpath(args.dir))} s{s}: "
        f"{len(ti)} IMU, {len(tb)} baro, {ti[-1]:.1f} s"
    )

    for axis in "xyz":
        gyro = [v * GYRO_DPS_PER_LSB for v in imu[f"g{axis}"]]
        accel = [v * ACCEL_MG_PER_LSB / 1000 for v in imu[f"a{axis}"]]
        ax_g.plot(ti, gyro, lw=0.5, label=axis, rasterized=True)
        ax_a.plot(ti, accel, lw=0.5, label=axis, rasterized=True)
    ax_g.set(xlabel="t since START (s)", ylabel="gyro (dps)")
    ax_a.set(xlabel="t since START (s)", ylabel="accel (g)")

    ax_b.plot(tb, h, lw=0.7, color="tab:blue", rasterized=True)
    ax_b.set(xlabel="t since START (s)", ylabel="height above first sample (m)")
    ax_p = ax_b.twinx()
    lo, hi = ax_b.get_ylim()
    # Same curve on a Pa scale: map the height limits back through the first sample.
    m_per_pa = R_AIR * (tc[0] + 273.15) / (G0 * p[0])
    ax_p.set_ylim(p[0] - lo / m_per_pa, p[0] - hi / m_per_pa)
    ax_p.set_ylabel("pressure (Pa)")

    dti, dtb = deltas(imu["t_us"]), deltas(baro["t_us"])
    for ax, dt, name, color in (
        (ax_di, dti, "IMU", "tab:blue"),
        (ax_db, dtb, "baro", "tab:orange"),
    ):
        ax.hist(dt, bins=range(min(dt), max(dt) + 2), log=True, color=color, align="left")
        ax.set(
            xlabel=f"{name} Δt (µs)", ylabel="count", title=f"{name} Δt {min(dt)}..{max(dt)} µs"
        )

    for ax in (ax_g, ax_a, ax_b, ax_di, ax_db):
        ax.grid(alpha=0.3)
    ax_g.legend(loc="upper right")
    ax_a.legend(loc="upper right")
    fig.tight_layout()

    if args.out:
        fig.savefig(args.out, dpi=120)
    else:
        plt.show()


if __name__ == "__main__":
    main()
