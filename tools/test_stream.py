"""Tests for tools/stream.py. Run from the repo root: python3 -m pytest tools"""

import pytest

from stream import (
    CMD_CODES,
    PAGE_LEN,
    REPLY_TIMEOUT,
    STATUS,
    STATUS_FIELDS,
    TYPE_DUMP_END,
    TYPE_PAGE,
    TYPE_STATUS,
    Checker,
    DecodeError,
    Dump,
    Sender,
    cmd_event,
    cobs_decode,
    cobs_encode,
    crc16,
    decode,
    decode_sample,
    encode_command,
    log_summary,
    ranges,
    run,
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
    assert encode_command("stop") == bytes.fromhex("00 04 12 83 d3 00")
    assert encode_command("dump") == bytes.fromhex("00 04 13 a2 c3 00")


def test_cobs_encode_roundtrip():
    long_runs = [b"\x01" * 253, b"\x01" * 254, b"\x01" * 255, b"\x01" * 600, b"\xff" * 300 + b"\x00"]
    for data in [b"", b"\x00", b"\x11\x22\x00\x33", b"\x00\x00", bytes(range(1, 200)), *long_runs]:
        enc = cobs_encode(data)
        assert 0 not in enc
        assert cobs_decode(enc) == data


def test_cobs_encode_matches_rust_block_split():
    # Rust cobs_encode closes a block after 254 data bytes and starts a new code byte.
    assert cobs_encode(b"\x01" * 254) == b"\xff" + b"\x01" * 254 + b"\x01"


def frame(type_and_body: bytes) -> bytes:
    """Frame with a valid CRC, delimiter included."""
    payload = type_and_body + crc16(type_and_body).to_bytes(2, "little")
    return cobs_encode(payload) + b"\x00"


def page_frame(page: int, data: bytes) -> bytes:
    return frame(bytes([TYPE_PAGE]) + page.to_bytes(4, "little") + data)


def end_frame(pages: int) -> bytes:
    return frame(bytes([TYPE_DUMP_END]) + pages.to_bytes(4, "little"))


def test_decode_page_and_end():
    data = bytes(range(256))
    assert decode(page_frame(7, data)[:-1]) == ("page", {"page": 7, "data": data})
    assert decode(end_frame(6265)[:-1]) == ("dump_end", {"pages": 6265})


def test_erased_page_frame_is_longest():
    # common::packet PAGE_FRAME_LEN = 266, delimiter included.
    assert len(page_frame(0x01010101, b"\xff" * PAGE_LEN)) == 266


def test_page_wrong_length_is_rejected():
    with pytest.raises(DecodeError):
        decode(frame(bytes([TYPE_PAGE, 1, 2, 3]))[:-1])


def test_ranges():
    assert ranges([1, 2, 3, 7, 9, 10]) == "1-3, 7, 9-10"
    assert ranges([]) == ""


def test_dump_image_in_page_order():
    d = Dump()
    for p in (2, 0, 1, 1):
        d.add_page(p, bytes([p]) * PAGE_LEN, 0.0)
    d.finish(3, 0.0)
    assert d.missing() == []
    assert d.dupes == 1
    assert d.image() == b"\x00" * PAGE_LEN + b"\x01" * PAGE_LEN + b"\x02" * PAGE_LEN


def test_dump_reports_missing_pages():
    d = Dump()
    for p in (0, 3):
        d.add_page(p, b"\xff" * PAGE_LEN, 0.0)
    d.finish(5, 0.0)
    assert d.missing() == [1, 2, 4]


def dump_run(chunks):
    """Runs `run` over byte chunks with a dump sender; returns (dump, checker, sent)."""
    sent = []
    it = iter(chunks + [b""])
    checker, dump = Checker(), Dump()
    run(lambda: next(it), checker, None, None, 0, Sender("dump", sent.append), dump)
    return dump, checker, sent


def test_run_collects_dump_until_end():
    _, st = decode(STATUS_FRAME)
    status = STATUS_FRAME + b"\x00"
    replied = status_with(st, cmd_count=st["cmd_count"] + 1)
    pages = b"".join(page_frame(p, bytes([p]) * PAGE_LEN) for p in range(3))
    final = status_with(st, cmd_count=st["cmd_count"] + 1, last_cmd=CMD_CODES["dump"], last_result=2)
    after = page_frame(99, b"\x00" * PAGE_LEN)  # past the final status: never read
    dump, checker, sent = dump_run(
        [b"\x01\x00", status, replied, pages, end_frame(3) + final + after]
    )
    assert sent == [encode_command("dump")]
    assert dump.end == 3 and dump.missing() == [] and 99 not in dump.pages
    assert dump.final["last_result"] == 2
    assert checker.status_last == dump.final
    assert checker.errors == {}


def test_dump_done_waits_for_final_status():
    d = Dump()
    d.finish(3, 10.0)
    assert not d.done(10.5)
    assert d.done(10.0 + 2.0)  # no status: give up after FINAL_WAIT


def test_run_stops_on_rejected_dump():
    _, st = decode(STATUS_FRAME)
    rejected = status_with(
        st, cmd_count=st["cmd_count"] + 1, last_cmd=CMD_CODES["dump"], last_result=3
    )
    dump, _, _ = dump_run([b"\x01\x00", STATUS_FRAME + b"\x00", rejected])
    assert dump.failed.startswith("dump rejected")
    assert dump.end is None


def status_with(st: dict, **changes) -> bytes:
    """Status frame with some fields changed, delimiter included."""
    v = {**st, **changes}
    return frame(STATUS.pack(TYPE_STATUS, *(v[k] for k in STATUS_FIELDS), 0)[:-2])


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
