"""Tests for tools/vcd_timing.py. Run from the repo root: python3 -m pytest tools"""

from vcd_timing import bins, event_times, nearest

EDGES = [(10.0, 1), (12.0, 0), (30.0, 1), (35.0, 0)]


def test_event_times_rising_only():
    assert event_times(EDGES, both=False) == [10.0, 30.0]


def test_event_times_both_edges():
    assert event_times(EDGES, both=True) == [10.0, 12.0, 30.0, 35.0]


def test_nearest_between_events():
    assert nearest([10.0, 30.0], 14.0) == (4.0, 16.0)


def test_nearest_on_an_event_counts_as_last():
    assert nearest([10.0, 30.0], 10.0) == (0.0, 20.0)


def test_nearest_outside_the_events():
    assert nearest([10.0, 30.0], 5.0) == (None, 5.0)
    assert nearest([10.0, 30.0], 40.0) == (10.0, None)


def test_bins_skip_empty_and_sort():
    assert bins([25.0, 3.0, 7.5, 21.0], 10.0) == {0: 2, 20: 2}
