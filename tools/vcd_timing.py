#!/usr/bin/env python3
"""IMU timing from a logic-analyzer VCD export (PulseView: File > Export > VCD).

Covers M1 criteria 1 (rate), 3 (jitter) and 4 (latency) from one capture.

    python3 tools/vcd_timing.py capture.vcd                       # per-channel summary
    python3 tools/vcd_timing.py capture.vcd --int1 D0 --start D1  # + IMU timing
    python3 tools/vcd_timing.py capture.vcd --int1 D0 --start D1 --marker D6
    python3 tools/vcd_timing.py capture.vcd --int1 D0 --start D1 --offset D4 --offset-edge both

--int1:   IMU INT1 (data ready).
--start:  PF13, high during each read.
--marker: optional pin marking a suspect section (e.g. logging); outliers report overlap.
--offset: optional event pin (baro INT, timer-load alarm); slow wakes are binned by time
          since its last edge. --offset-edge both for pins that toggle.

Standard library only.
"""

import argparse
import bisect
from collections import Counter, defaultdict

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


def event_times(edge_list, both):
    """Rising edges, or every edge if `both`."""
    return [t for t, level in edge_list if both or level == 1]


def nearest(times, t):
    """(t - last event at or before t, next event after t - t); None if there is none."""
    i = bisect.bisect_right(times, t)
    prev = t - times[i - 1] if i else None
    nxt = times[i] - t if i < len(times) else None
    return prev, nxt


def bins(values, width):
    """{bin start: count} for the non-empty bins."""
    return dict(sorted(Counter(int(v // width) * width for v in values).items()))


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
    return latency


def offset_report(latency, times, name, max_latency, width, capture_us):
    """Slow wakes by time since the last `name` event, against all wakes in the same bin."""
    slow = [(r, l) for r, l in latency if l > max_latency]
    print(f"\nslow wakes (> {max_latency} us): {len(slow)} in {capture_us / 1e6:.1f} s "
          f"({len(slow) / (capture_us / 60e6):.1f}/min)")
    print(f"offset {name}: {len(times)} events")
    for r, l in slow:
        prev, nxt = nearest(times, r)
        p = f"-{prev:.2f}" if prev is not None else "none"
        n = f"+{nxt:.2f}" if nxt is not None else "none"
        print(f"  t={r / 1e6:10.6f} s  wake {l:5.2f} us  {name} last {p} us, next {n} us")

    def since(rs):
        return [p for p in (nearest(times, r)[0] for r in rs) if p is not None]

    all_bins = bins(since(r for r, _ in latency), width)
    slow_bins = bins(since(r for r, _ in slow), width)
    print(f"since last {name} event, {width:g} us bins (slow / all wakes):")
    for b, n in slow_bins.items():
        print(f"  {b:8.0f}..{b + width:<8.0f} {n:4d} / {all_bins.get(b, 0)}")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("vcd")
    ap.add_argument("--int1", help="INT1 channel name, e.g. D0")
    ap.add_argument("--start", help="read-start channel name (PF13), e.g. D1")
    ap.add_argument("--marker", help="optional marker channel name, e.g. D6")
    ap.add_argument("--offset", help="optional event channel name, e.g. D2")
    ap.add_argument("--offset-edge", choices=["rise", "both"], default="rise",
                    help="offset events: rising edges, or both for toggling pins")
    ap.add_argument("--bin", type=float, default=10.0, help="offset bin width, us")
    ap.add_argument("--max-latency", type=float, default=5.0, help="outlier threshold, us")
    ap.add_argument("--max-read", type=float, default=90.0, help="outlier threshold, us")
    args = ap.parse_args()

    edges, end_us = parse_vcd(args.vcd)
    print(f"capture: {end_us / 1e6:.3f} s, channels {', '.join(sorted(edges))}")
    summary(edges)
    if args.int1 and args.start:
        latency = imu_timing(edges, args.int1, args.start, args.marker,
                             args.max_latency, args.max_read)
        if args.offset:
            times = event_times(edges[args.offset], args.offset_edge == "both")
            offset_report(latency, times, args.offset, args.max_latency, args.bin, end_us)


if __name__ == "__main__":
    main()
