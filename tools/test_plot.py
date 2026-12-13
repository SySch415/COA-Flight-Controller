"""Tests for tools/plot.py. Run from the repo root: python3 -m pytest tools"""

from plot import times


def test_times_handles_u32_wrap():
    samples = [{"t_us": 0xFFFFFFFF - 999}, {"t_us": 0xFFFFFFFF - 1}, {"t_us": 1056}]
    t, dt = times(samples)
    assert dt == [998, 1058]
    assert t == [0.0, 0.000998, 0.002056]
