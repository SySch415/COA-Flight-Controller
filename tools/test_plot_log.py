"""Tests for tools/plot_log.py. Run from the repo root: python3 -m pytest tools"""

import pytest

from plot_log import deltas, read_cols, rel_alt, t_zero


def write(path, text):
    path.write_text(text)
    return str(path)


def test_read_cols_ints_and_strings(tmp_path):
    p = write(tmp_path / "e.csv", "seq,t_us,code,name,arg\n5,100,1,START,0x0E000000\n")
    cols = read_cols(p)
    assert cols["seq"] == [5]
    assert cols["t_us"] == [100]
    assert cols["name"] == ["START"]
    assert cols["arg"] == ["0x0E000000"]


def test_read_cols_header_only(tmp_path):
    assert read_cols(write(tmp_path / "x.csv", "seq,t_us\n")) == {}


def test_rel_alt_100_pa_at_15c():
    # hypsometric: 287.05 * 288.15 / 9.80665 * ln(101325 / 101225) ≈ 8.33 m
    h = rel_alt([101325, 101225], [15.0, 15.0])
    assert h[0] == 0
    assert h[1] == pytest.approx(8.33, abs=0.01)


def test_rel_alt_lower_pressure_is_higher():
    h = rel_alt([97000, 96990, 97010], [22.0] * 3)
    assert h[1] > 0 > h[2]


def test_deltas_across_u32_boundary():
    # coa-dump writes t_us unwrapped to u64
    t = [2**32 - 1000, 2**32 + 58, 2**32 + 1116]
    assert deltas(t) == [1058, 1058]


def test_t_zero_uses_start_event(tmp_path):
    write(
        tmp_path / "s1_events.csv",
        "seq,t_us,code,name,arg\n9,5000,1,START,0x0\n20,9000,2,STOP,0x0\n",
    )
    assert t_zero(str(tmp_path), 1, [6058, 7116]) == 5000


def test_t_zero_falls_back_to_first_imu(tmp_path):
    assert t_zero(str(tmp_path), 1, [6058, 7116]) == 6058
