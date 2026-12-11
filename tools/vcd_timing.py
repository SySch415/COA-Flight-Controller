#!/usr/bin/env python3
"""IMU timing from a logic-analyzer VCD export (PulseView: File > Export > VCD).

Covers M1 criteria 1 (rate), 3 (jitter) and 4 (latency) from one capture.

    python3 tools/vcd_timing.py capture.vcd                       # per-channel summary
    python3 tools/vcd_timing.py capture.vcd --int1 D0 --start D1  # + IMU timing
    python3 tools/vcd_timing.py capture.vcd --int1 D0 --start D1 --marker D6

--int1:   IMU INT1 (data ready).
--start:  PF13, high during each read.
--marker: optional pin marking a suspect section (e.g. logging); outliers report overlap.

Standard library only.
"""

import argparse
from collections import defaultdict

UNIT_PS = {"fs": 1e-3, "ps": 1.0, "ns": 1e3, "us": 1e6, "ms": 1e9, "s": 1e12}


def parse_vcd(path):
    """Return ({name: [(t_us, level), ...]}, capture_end_us)."""
    ids, edges = {}, defaultdict(list)
    scale_ps, t_us = None, 0.0
    with open(path) as f:
        for line in f:
            tok = line.split()
            if not tok:
                continue
            if tok[0] == "$timescale":
                # "$timescale 100 ps $end" or "$timescale 100ps $end"
                spec = "".join(tok[1:-1])
                num = spec.rstrip("fpnums")
                scale_ps = float(num) * UNIT_PS[spec[len(num):]]
            elif tok[0] == "$var":
                ids[tok[3]] = tok[4]
            elif tok[0].startswith("#"):
                t_us = int(tok[0][1:]) * scale_ps / 1e6
                for change in tok[1:]:
                    edges[ids[change[1:]]].append((t_us, int(change[0])))
    return edges, t_us


def pulses(edge_list):
    """[(rise_us, high_us)] for every complete high pulse."""
    out, rise = [], None
    for t, level in edge_list:
        if level == 1:
            rise = t
        elif rise is not None:
            out.append((rise, t - rise))
            rise = None
    return out


def span(values):
    return f"{min(values):.2f}..{max(values):.2f}"


def summary(edges):
    for name in sorted(edges):
        ps = pulses(edges[name])
        if len(ps) < 2:
            print(f"  {name}: {len(edges[name])} edges")
            continue
        periods = [b[0] - a[0] for a, b in zip(ps, ps[1:])]
        print(
            f"  {name}: {len(ps)} pulses, period {span(periods)} us, "
            f"high {span([w for _, w in ps])} us"
        )


def imu_timing(edges, int1_name, start_name, marker_name, max_latency, max_read):
    int1 = [r for r, _ in pulses(edges[int1_name])]
    reads = pulses(edges[start_name])
    marks = pulses(edges[marker_name]) if marker_name else []

    def overlap(t0, t1):
        if not marker_name:
            return ""
        hit = any(r < t1 and r + w > t0 for r, w in marks)
        return f"  marker overlap: {'yes' if hit else 'no'}"

    # Criterion 1: rate from the IMU's own edges.
    int1_per = [b - a for a, b in zip(int1, int1[1:])]
    mean = (int1[-1] - int1[0]) / (len(int1) - 1)
    print(f"\nINT1: {len(int1)} edges, period {span(int1_per)} us, mean {mean:.3f} us "
          f"({1e6 / mean:.3f} Hz)")

    # Criterion 4 (wake part): INT1 rise -> next read start.
    latency, total, j = [], [], 0
    for r in int1:
        while j < len(reads) and reads[j][0] < r:
            j += 1
        if j < len(reads) and reads[j][0] - r < mean / 2:
            latency.append((r, reads[j][0] - r))
            total.append(reads[j][0] + reads[j][1] - r)  # INT1 -> read end
    missed = len(int1) - len(latency)
    print(f"wake latency: {span([l for _, l in latency])} us over {len(latency)} edges, "
          f"{missed} INT1 edges without a read")

    widths = [w for _, w in reads]
    print(f"read time: {span(widths)} us")
    print(f"INT1 -> read end: max {max(total):.2f} us")

    # Criterion 3: read-start period jitter.
    per = [b[0] - a[0] for a, b in zip(reads, reads[1:])]
    print(f"read-start period: {span(per)} us, jitter {max(per) - min(per):.2f} us p-p")

    if marker_name:
        print(f"marker {marker_name}: {len(marks)} pulses, high {span([w for _, w in marks])} us")

    print(f"\noutliers (latency > {max_latency} us, read > {max_read} us):")
    found = False
    for r, l in latency:
        if l > max_latency:
            found = True
            print(f"  t={r / 1e6:10.6f} s  wake latency {l:7.2f} us{overlap(r - mean / 2, r + l)}")
    for r, w in reads:
        if w > max_read:
            found = True
            print(f"  t={r / 1e6:10.6f} s  read {w:7.2f} us{overlap(r, r + w)}")
    if not found:
        print("  none")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("vcd")
    ap.add_argument("--int1", help="INT1 channel name, e.g. D0")
    ap.add_argument("--start", help="read-start channel name (PF13), e.g. D1")
    ap.add_argument("--marker", help="optional marker channel name, e.g. D6")
    ap.add_argument("--max-latency", type=float, default=5.0, help="outlier threshold, us")
    ap.add_argument("--max-read", type=float, default=90.0, help="outlier threshold, us")
    args = ap.parse_args()

    edges, end_us = parse_vcd(args.vcd)
    print(f"capture: {end_us / 1e6:.3f} s, channels {', '.join(sorted(edges))}")
    summary(edges)
    if args.int1 and args.start:
        imu_timing(edges, args.int1, args.start, args.marker, args.max_latency, args.max_read)


if __name__ == "__main__":
    main()
