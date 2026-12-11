"""Tests for tools/stream.py. Run from the repo root: python3 -m pytest tools"""

import pytest

from stream import Checker, DecodeError, cobs_decode, crc16, decode_sample

# Frames captured from the firmware (od dump, delimiter stripped).
FRAME_A = bytes.fromhex(
    "04 01 f8 85 01 08 ca a2 29 02 2d fe 02 06 fc ff fa ff 13 07 d5 ff f0 07 73 60"
)
# seq 0x8600 has a zero low byte: exercises short COBS blocks.
FRAME_B = bytes.fromhex(
    "02 01 02 86 01 08 d9 c3 29 02 32 fe 02 06 fc ff fa ff 13 07 d5 ff ee 07 40 33"
)


def test_crc_check_value():
    assert crc16(b"123456789") == 0x29B1  # same vector as the Rust test


def test_cobs_known_vectors():
    assert cobs_decode(bytes([0x01, 0x01])) == bytes([0x00])
    assert cobs_decode(bytes([0x03, 0x11, 0x22, 0x02, 0x33])) == bytes([0x11, 0x22, 0x00, 0x33])


def test_decode_hardware_frame():
    s = decode_sample(FRAME_A)
    assert s["seq"] == 0x85F8
    assert s["t_us"] == 0x0229A2CA
    assert s["temp"] == -467  # 23.2 C
    assert s["gyro"] == (2, -4, -6)
    assert s["accel"] == (19, -43, 2032)


def test_decode_frame_with_zero_seq_byte():
    assert decode_sample(FRAME_B)["seq"] == 0x8600


def test_corrupted_frame_fails_crc():
    bad = bytearray(FRAME_A)
    bad[10] ^= 0x01
    with pytest.raises(DecodeError, match="crc"):
        decode_sample(bytes(bad))


def sample(seq, t_us):
    return {"seq": seq, "t_us": t_us, "temp": 0, "gyro": (0, 0, 0), "accel": (0, 0, 0)}


def feed(checker, seqs_and_times):
    for seq, t in seqs_and_times:
        checker.add(sample(seq, t))


def test_checker_clean_stream():
    c = Checker()
    feed(c, [(i, i * 1058) for i in range(100)])
    assert (c.seq_gaps, c.t_gaps) == (0, 0)


def test_checker_missed_edge_is_t_gap_only():
    # A missed INT1 edge: seq continues, time jumps 2 periods.
    c = Checker()
    feed(c, [(i, i * 1058) for i in range(50)])
    feed(c, [(50, 51 * 1058)])
    assert (c.seq_gaps, c.t_gaps) == (0, 1)


def test_checker_failed_read_is_seq_gap():
    # A failed read: seq skips, time also jumps.
    c = Checker()
    feed(c, [(i, i * 1058) for i in range(50)])
    feed(c, [(51, 51 * 1058)])
    assert (c.seq_gaps, c.seq_missing, c.t_gaps) == (1, 1, 1)


def test_checker_unwraps_t_us():
    c = Checker()
    start = (1 << 32) - 5 * 1058
    feed(c, [(i, (start + i * 1058) & 0xFFFFFFFF) for i in range(30)])
    assert (c.t_gaps, c.dt_min, c.dt_max) == (0, 1058, 1058)
