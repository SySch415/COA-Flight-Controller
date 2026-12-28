"""Tests for tools/stream.py. Run from the repo root: python3 -m pytest tools"""

import pytest

from stream import (
    REPLY_TIMEOUT,
    Checker,
    DecodeError,
    Sender,
    cmd_event,
    cobs_decode,
    cobs_encode,
    crc16,
    decode,
    decode_sample,
    encode_command,
    log_summary,
)

# Frames captured from the firmware (od dump, delimiter stripped).
FRAME_A = bytes.fromhex(
    "04 01 f8 85 01 08 ca a2 29 02 2d fe 02 06 fc ff fa ff 13 07 d5 ff f0 07 73 60"
)
# seq 0x8600 has a zero low byte: exercises short COBS blocks.
FRAME_B = bytes.fromhex(
    "02 01 02 86 01 08 d9 c3 29 02 32 fe 02 06 fc ff fa ff 13 07 d5 ff ee 07 40 33"
)


# From common::packet::encode_status, delimiter stripped.
STATUS_FRAME = bytes.fromhex(
    "08 02 ca 9e 29 02 f8 85 01 03 ff 05 01 01 01 01 01 02 03 01 01 01 01 01 01"
    " 01 01 01 01 02 53 01 01 03 23 04 01 02 01 01 01 02 0c 01 01 02 02 01 01 01"
    " 01 01 01 02 03 01 01 02 01 01 01 06 f4 05 45 23 01 06 07 11 02 53 0b"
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


def test_decode_rust_status_frame():
    kind, st = decode(STATUS_FRAME)
    assert kind == "status"
    assert st == {
        "t_us": 36_282_058,
        "int1_edges": 34_296,
        "int1_timeouts": 1535,
        "read_errors": 0,
        "gaps": 3,
        "drops": 0,
        "tx_errors": 0,
        "read_us_max": 83,
        "dt_us_max": 1059,
        "log_imu_drops": 1,
        "log_imu_hwm": 12,
        "log_imu_gaps": 2,
        "log_baro_drops": 0,
        "log_baro_hwm": 3,
        "log_baro_gaps": 1,
        "freq_fine": -12,
        "log_state": 5,
        "log_page": 0x0001_2345,
        "cmd_count": 7,
        "last_cmd": 0x11,
        "last_result": 2,
    }


def test_status_is_not_a_sample():
    with pytest.raises(DecodeError):
        decode_sample(STATUS_FRAME)


def test_checker_fw_faults_are_deltas():
    c = Checker()
    _, st = decode(STATUS_FRAME)
    c.add_status(st)
    c.add_status({**st, "gaps": st["gaps"] + 2})
    assert c.fw_faults()["gaps"] == 2
    assert c.fw_faults()["int1_timeouts"] == 0


def test_checker_log_counters_are_faults():
    c = Checker()
    _, st = decode(STATUS_FRAME)
    c.add_status(st)
    c.add_status({**st, "log_imu_drops": st["log_imu_drops"] + 1})
    assert c.fw_faults()["log_imu_drops"] == 1
    assert c.fw_faults()["log_baro_gaps"] == 0


def test_checker_hwm_keeps_run_max():
    # Firmware resets hwm each period: a quiet period must not hide an earlier peak.
    c = Checker()
    _, st = decode(STATUS_FRAME)
    c.add_status({**st, "log_imu_hwm": 50})
    c.add_status({**st, "log_imu_hwm": 3})
    assert c.hwm_max["log_imu_hwm"] == 50
    assert "log_imu_hwm 3 (run 50/64)" in c.fw_summary()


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


def test_checker_reports_gap_event():
    c = Checker()
    feed(c, [(i, i * 1058) for i in range(50)])
    events = c.add(sample(50, 51 * 1058))
    assert len(events) == 1 and events[0].startswith("T GAP seq 50")
    assert "dt 2116 us" in events[0]


def test_checker_reports_early_sample():
    c = Checker()
    feed(c, [(i, i * 1058) for i in range(50)])
    events = c.add(sample(50, 49 * 1058 + 968))
    assert events == [f"EARLY seq 50 t_us {49 * 1058 + 968} (+{(49 * 1058 + 968) / 1e6:.3f} s): dt 968 us"]


def test_checker_unwraps_t_us():
    c = Checker()
    start = (1 << 32) - 5 * 1058
    feed(c, [(i, (start + i * 1058) & 0xFFFFFFFF) for i in range(30)])
    assert (c.t_gaps, c.dt_min, c.dt_max) == (0, 1058, 1058)


def test_log_summary_names_state_and_result():
    _, st = decode(STATUS_FRAME)
    assert log_summary(st) == "log: logging, page 74565, cmd #7 start -> ok"


def test_log_summary_before_any_command():
    _, st = decode(STATUS_FRAME)
    st = {**st, "log_state": 1, "log_page": 0, "cmd_count": 0, "last_cmd": 0, "last_result": 0}
    assert log_summary(st) == "log: needs erase, page 0"


def test_log_summary_unknown_codes_print_hex():
    _, st = decode(STATUS_FRAME)
    st = {**st, "log_state": 9, "last_cmd": 0x7F, "last_result": 8}
    assert log_summary(st) == "log: 0x09, page 74565, cmd #7 0x7f -> 0x08"


def test_encode_command_matches_rust_frames():
    # common::packet command_known_frames, plus the leading resync 0x00.
    assert encode_command("erase") == bytes.fromhex("00 04 10 c1 f3 00")
    assert encode_command("start") == bytes.fromhex("00 04 11 e0 e3 00")


def test_cobs_encode_roundtrip():
    for data in [b"", b"\x00", b"\x11\x22\x00\x33", b"\x00\x00", bytes(range(1, 200))]:
        assert cobs_decode(cobs_encode(data)) == data
        assert 0 not in cobs_encode(data)


def test_cmd_event_only_on_change():
    _, st = decode(STATUS_FRAME)
    assert cmd_event(None, st) is None
    assert cmd_event(st, st) is None
    pending = {**st, "last_cmd": 0x10, "last_result": 1, "log_state": 4}
    done = {**pending, "last_result": 2, "log_state": 2}
    assert cmd_event(pending, done) == "CMD #7 erase -> ok (log ready)"


def test_sender_sends_once_and_sees_reply():
    sent = []
    _, st = decode(STATUS_FRAME)
    s = Sender("start", sent.append)
    assert s.on_status(st, 0.0) == "SENT start"
    assert s.on_status(st, 1.0) is None
    assert sent == [encode_command("start")]
    assert not s.replied
    s.on_status({**st, "cmd_count": st["cmd_count"] + 1}, 2.0)
    assert s.replied
    assert s.check_timeout(10.0) is None


def test_sender_reports_lost_command_once():
    _, st = decode(STATUS_FRAME)
    s = Sender("erase", lambda b: None)
    s.on_status(st, 0.0)
    assert s.check_timeout(REPLY_TIMEOUT - 0.1) is None
    assert s.check_timeout(REPLY_TIMEOUT + 0.1).startswith("NO REPLY to erase")
    assert s.check_timeout(REPLY_TIMEOUT + 5) is None
