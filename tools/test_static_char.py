"""Tests for tools/static_char.py. Run from the repo root: python3 -m pytest tools"""

import pytest

from static_char import residuals, spikes


def test_constant_signal_has_zero_residual():
    t = [i / 1000 for i in range(30_001)]
    assert residuals(t, [0.14] * len(t)) == pytest.approx([0.0] * 4)


def test_step_after_calibration_shows_up():
    t = [i / 1000 for i in range(30_001)]
    x = [0.0 if ti < 20.0 else 0.1 for ti in t]
    assert residuals(t, x) == pytest.approx([0.0, 0.0, 0.1, 0.1])


def test_spike_counts_single_samples_only():
    assert spikes([2036, 2035, 3816, 2035, 2036]) == 1
    assert spikes([0, 0, 1000, 1000, 1000]) == 0  # step, not a spike
