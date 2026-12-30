#!/usr/bin/env python3
"""Read the firmware sample stream (USART3 -> ST-LINK VCP) and check it.

    python3 tools/stream.py                          # live from /dev/ttyACM0, Ctrl-C to stop
    python3 tools/stream.py --seconds 600            # 10-min run (M1 criterion 2)
    python3 tools/stream.py --record run.bin         # also save raw bytes
    python3 tools/stream.py --file run.bin           # replay a recording
    python3 tools/stream.py --send erase             # send a command, then keep streaming
    python3 tools/stream.py --dump log.bin           # dump the NOR log to a page image

Wire format: see common/src/packet.rs. Frame = COBS(payload) + 0x00,
payload = type u8 + body + CRC-16/CCITT-FALSE (LE). Standard library only.
"""

import argparse
import os
import select
import struct
import sys
import termios
import time
import tty

TYPE_SAMPLE = 0x01
TYPE_STATUS = 0x02
TYPE_PAGE = 0x03
TYPE_DUMP_END = 0x04
PAGE_LEN = 256
# type, page, data, crc
PAGE = struct.Struct(f"<BI{PAGE_LEN}sH")
# type, pages sent, crc
DUMP_END = struct.Struct("<BIH")
# type, seq, t_us (low 32 bits), temp, gyro xyz, accel xyz, crc
SAMPLE = struct.Struct("<BIIh3h3hH")
# type, 15 × u32, freq_fine i8, log_state u8, log_page u32, cmd_count, last_cmd, last_result u8, crc
STATUS = struct.Struct("<B15IbBIBBBH")
STATUS_FIELDS = (
    "t_us",
    "int1_edges",
    "int1_timeouts",
    "read_errors",
    "gaps",
    "drops",
    "tx_errors",
    "read_us_max",
    "dt_us_max",
    "log_imu_drops",
    "log_imu_hwm",
    "log_imu_gaps",
    "log_baro_drops",
    "log_baro_hwm",
    "log_baro_gaps",
    "freq_fine",
    "log_state",
    "log_page",
    "cmd_count",
    "last_cmd",
    "last_result",
)
# common/src/packet.rs LOG_STATE_*, CMD_*, RESULT_*.
LOG_STATES = ("unavailable", "needs erase", "ready", "full", "erasing", "logging", "dumping")
COMMANDS = {0x10: "erase", 0x11: "start", 0x12: "stop", 0x13: "dump"}
CMD_CODES = {v: k for k, v in COMMANDS.items()}
REPLY_TIMEOUT = 3.0  # s without a cmd_count change after sending = lost
RESULTS = ("none", "pending", "ok", "rejected", "error")
RESULT_REJECTED = 3
RESULT_ERROR = 4
DUMP_STALL = 3.0  # s without a page frame = dump stopped
FINAL_WAIT = 1.5  # s after the end frame to wait for the status showing the result
# Any increase during a run fails it.
FAULT_COUNTERS = (
    "int1_timeouts",
    "read_errors",
    "gaps",
    "drops",
    "tx_errors",
    "log_imu_drops",
    "log_imu_gaps",
    "log_baro_drops",
    "log_baro_gaps",
)
# Per status period in the frame; tracked as a run max here.
HWM_FIELDS = ("log_imu_hwm", "log_baro_hwm")
# Queue depths, firmware/src/logger.rs.
LOG_DEPTH = {"log_imu_hwm": 64, "log_baro_hwm": 8}
GAP_FACTOR = 1.5  # dt above this many periods = missed sample(s)
EARLY_FACTOR = 0.95


class DecodeError(Exception):
    pass


def crc16(data: bytes) -> int:
    """CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF. Check value b"123456789" -> 0x29B1."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else (crc << 1)
            crc &= 0xFFFF
    return crc


def cobs_encode(data: bytes) -> bytes:
    """Encode one payload, no delimiter. Same output as the Rust encoder."""
    out = bytearray([0])
    code_idx, code = 0, 1
    for b in data:
        if b == 0:
            out[code_idx] = code
            code_idx, code = len(out), 1
            out.append(0)
        else:
            out.append(b)
            code += 1
            if code == 0xFF:  # 254 data bytes: block full, no implied zero
                out[code_idx] = code
                code_idx, code = len(out), 1
                out.append(0)
    out[code_idx] = code
    return bytes(out)


def encode_command(name: str) -> bytes:
    """Leading 0x00 ends any partial frame on the device; trailing 0x00 ends this one."""
    payload = bytes([CMD_CODES[name]])
    payload += crc16(payload).to_bytes(2, "little")
    return b"\x00" + cobs_encode(payload) + b"\x00"


def cobs_decode(data: bytes) -> bytes:
    """Decode one COBS block sequence (delimiter removed)."""
    out = bytearray()
    i = 0
    while i < len(data):
        code = data[i]
        if code == 0:
            raise DecodeError("cobs: zero code byte")
        i += 1
        n = code - 1
        if i + n > len(data):
            raise DecodeError("cobs: block runs past end")
        out += data[i : i + n]
        i += n
        if code != 0xFF and i < len(data):
            out.append(0)
    return bytes(out)


def decode(frame: bytes) -> tuple:
    """Frame without delimiter -> ("sample" | "status" | "page" | "dump_end", dict)."""
    payload = cobs_decode(frame)
    if len(payload) < 3:
        raise DecodeError(f"length {len(payload)}")
    if crc16(payload[:-2]) != int.from_bytes(payload[-2:], "little"):
        raise DecodeError("crc")
    typ = payload[0]
    if typ == TYPE_SAMPLE:
        if len(payload) != SAMPLE.size:
            raise DecodeError(f"length {len(payload)}")
        _, seq, t_us, temp, gx, gy, gz, ax, ay, az, _ = SAMPLE.unpack(payload)
        return "sample", {
            "seq": seq,
            "t_us": t_us,
            "temp": temp,
            "gyro": (gx, gy, gz),
            "accel": (ax, ay, az),
        }
    if typ == TYPE_STATUS:
        if len(payload) != STATUS.size:
            raise DecodeError(f"length {len(payload)}")
        values = STATUS.unpack(payload)[1:-1]
        return "status", dict(zip(STATUS_FIELDS, values))
    if typ == TYPE_PAGE:
        if len(payload) != PAGE.size:
            raise DecodeError(f"length {len(payload)}")
        _, page, data, _ = PAGE.unpack(payload)
        return "page", {"page": page, "data": data}
    if typ == TYPE_DUMP_END:
        if len(payload) != DUMP_END.size:
            raise DecodeError(f"length {len(payload)}")
        _, pages, _ = DUMP_END.unpack(payload)
        return "dump_end", {"pages": pages}
    raise DecodeError(f"type 0x{typ:02x}")


def decode_sample(frame: bytes) -> dict:
    kind, value = decode(frame)
    if kind != "sample":
        raise DecodeError(f"type {kind}")
    return value


def odr_hz(freq_fine: int) -> float:
    """Same as common::odr_hz."""
    return 960.0 * (1.0 + 0.0013 * freq_fine)


def name(table, code: int) -> str:
    """Unknown codes print as hex instead of failing."""
    try:
        return table[code]
    except (IndexError, KeyError):
        return f"0x{code:02x}"


def log_summary(st) -> str:
    if st is None:
        return "log: no status yet"
    line = f"log: {name(LOG_STATES, st['log_state'])}, page {st['log_page']}"
    if st["last_cmd"]:
        line += (
            f", cmd #{st['cmd_count']} {name(COMMANDS, st['last_cmd'])}"
            f" -> {name(RESULTS, st['last_result'])}"
        )
    return line


def cmd_event(prev, st):
    """Line for a new command or result between two status frames, else None."""
    keys = ("cmd_count", "last_cmd", "last_result")
    if prev is None or all(prev[k] == st[k] for k in keys):
        return None
    return (
        f"CMD #{st['cmd_count']} {name(COMMANDS, st['last_cmd'])}"
        f" -> {name(RESULTS, st['last_result'])} (log {name(LOG_STATES, st['log_state'])})"
    )


class Sender:
    """Sends one command on the first status frame, so the reply is the next cmd_count change."""

    def __init__(self, cmd: str, write):
        self.cmd = cmd
        self.write = write
        self.sent_at = None
        self.baseline = None
        self.replied = False
        self.timed_out = False

    def on_status(self, st: dict, now: float):
        if self.sent_at is None:
            self.baseline = st["cmd_count"]
            self.write(encode_command(self.cmd))
            self.sent_at = now
            return f"SENT {self.cmd}"
        if st["cmd_count"] != self.baseline:
            self.replied = True
        return None

    def check_timeout(self, now: float):
        if self.sent_at is None or self.replied or self.timed_out:
            return None
        if now - self.sent_at > REPLY_TIMEOUT:
            self.timed_out = True
            return f"NO REPLY to {self.cmd} after {REPLY_TIMEOUT:.0f} s (frame lost before the logger)"
        return None


def ranges(nums: list) -> str:
    """[1, 2, 3, 7] -> "1-3, 7"."""
    out = []
    for n in nums:
        if out and out[-1][1] == n - 1:
            out[-1][1] = n
        else:
            out.append([n, n])
    return ", ".join(f"{a}-{b}" if a != b else f"{a}" for a, b in out)


class Dump:
    """Collects page frames until the dump end frame."""

    def __init__(self):
        self.pages = {}
        self.dupes = 0
        self.end = None  # pages sent, from the end frame
        self.end_at = None
        self.final = None  # first status after the end frame
        self.failed = None
        self.first_at = None
        self.last_at = None

    def add_page(self, page: int, data: bytes, now: float):
        if page in self.pages:
            self.dupes += 1
        self.pages[page] = data
        self.first_at = self.first_at or now
        self.last_at = now

    def finish(self, pages: int, now: float):
        self.end = pages
        self.end_at = now

    def on_status(self, st: dict, sender: Sender):
        if self.end is not None:
            self.final = st
            return
        if (
            sender.replied
            and st["last_cmd"] == CMD_CODES["dump"]
            and st["last_result"] in (RESULT_REJECTED, RESULT_ERROR)
        ):
            self.failed = f"dump {name(RESULTS, st['last_result'])} (log {name(LOG_STATES, st['log_state'])})"

    def check(self, now: float, sender: Sender):
        if sender.timed_out:
            self.failed = "no reply"
        elif self.last_at is not None and self.end is None and now - self.last_at > DUMP_STALL:
            self.failed = f"no page for {DUMP_STALL:.0f} s"

    def done(self, now: float) -> bool:
        if self.failed is not None:
            return True
        return self.end is not None and (
            self.final is not None or now - self.end_at > FINAL_WAIT
        )

    def missing(self) -> list:
        if self.end is None:
            return []
        return [p for p in range(self.end) if p not in self.pages]

    def image(self) -> bytes:
        return b"".join(self.pages[p] for p in range(self.end))

    def progress(self, now: float) -> str:
        span = (self.last_at or now) - (self.first_at or now)
        rate = (len(self.pages) - 1) / span if span else 0.0
        return f"dump: {len(self.pages)} pages, {rate:.0f} pages/s"


class Checker:
    """Running checks over decoded samples: rate, seq gaps, timestamp gaps."""

    def __init__(self):
        self.n = 0
        self.errors = {}
        self.seq_gaps = 0  # events
        self.seq_missing = 0  # samples
        self.t_gaps = 0
        self.dt_min = None
        self.dt_max = None
        self.t_first = None
        self.prev = None
        self.t_wrap = 0  # added to the 32-bit t_us after each wrap
        self.periods = []  # first dts, to estimate the period
        self.last = None  # last decoded sample, for the live line
        self.status_first = None
        self.status_last = None
        self.hwm_max = dict.fromkeys(HWM_FIELDS, 0)

    def add_status(self, st: dict):
        if self.status_first is None:
            self.status_first = st
        self.status_last = st
        for k in HWM_FIELDS:
            self.hwm_max[k] = max(self.hwm_max[k], st[k])

    def fw_faults(self) -> dict:
        if self.status_first is None:
            return {}
        return {k: self.status_last[k] - self.status_first[k] for k in FAULT_COUNTERS}

    def fw_summary(self) -> str:
        st = self.status_last
        if st is None:
            return "fw: no status yet"
        faults = ", ".join(f"{k} +{v}" for k, v in self.fw_faults().items())
        hwm = ", ".join(
            f"{k} {st[k]} (run {self.hwm_max[k]}/{LOG_DEPTH[k]})" for k in HWM_FIELDS
        )
        return (
            f"fw: {faults}, max read {st['read_us_max']} us, max dt {st['dt_us_max']} us, "
            f"{hwm}, "
            f"expected ODR {odr_hz(st['freq_fine']):.3f} Hz (FREQ_FINE {st['freq_fine']})"
        )

    def error(self, kind: str):
        self.errors[kind] = self.errors.get(kind, 0) + 1

    def period(self):
        if len(self.periods) < 20:
            return None
        s = sorted(self.periods)
        return s[len(s) // 2]  # median of the first dts

    def add(self, s: dict) -> list:
        """Returns event lines for gaps and early samples."""
        events = []
        if self.prev is not None and s["t_us"] < self.prev["t_raw"]:
            self.t_wrap += 1 << 32
        t = s["t_us"] + self.t_wrap
        if self.prev is None:
            self.t_first = t
        else:
            at = f"seq {s['seq']} t_us {s['t_us']} (+{(t - self.t_first) / 1e6:.3f} s)"
            dseq = (s["seq"] - self.prev["seq"]) & 0xFFFFFFFF
            if dseq != 1:
                self.seq_gaps += 1
                self.seq_missing += (dseq - 1) & 0xFFFFFFFF
                events.append(f"SEQ GAP {at}: prev seq {self.prev['seq']}")
            dt = t - self.prev["t"]
            if len(self.periods) < 200:
                self.periods.append(dt)
            self.dt_min = dt if self.dt_min is None else min(self.dt_min, dt)
            self.dt_max = dt if self.dt_max is None else max(self.dt_max, dt)
            p = self.period()
            if p is not None and dt > GAP_FACTOR * p:
                self.t_gaps += 1
                events.append(f"T GAP {at}: dt {dt} us ({dt / p:.1f} periods)")
            elif p is not None and dt < EARLY_FACTOR * p:
                events.append(f"EARLY {at}: dt {dt} us")
        self.prev = {"seq": s["seq"], "t": t, "t_raw": s["t_us"]}
        self.last = s
        self.n += 1
        return events

    def summary(self) -> str:
        if self.n < 2:
            return f"{self.n} samples"
        span = self.prev["t"] - self.t_first
        rate = (self.n - 1) / span * 1e6 if span else 0.0
        errs = ", ".join(f"{k} {v}" for k, v in sorted(self.errors.items())) or "none"
        return (
            f"{self.n} samples, {rate:.3f} Hz, dt {self.dt_min}..{self.dt_max} us, "
            f"seq gaps {self.seq_gaps} ({self.seq_missing} missing), "
            f"t gaps {self.t_gaps}, decode errors: {errs}"
        )


def open_tty(path: str, baud: int) -> int:
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY)
    tty.setraw(fd)
    attrs = termios.tcgetattr(fd)
    speed = getattr(termios, f"B{baud}")
    attrs[4] = attrs[5] = speed  # ispeed, ospeed
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    termios.tcflush(fd, termios.TCIFLUSH)  # drop stale bytes
    return fd


def run(read, checker: Checker, seconds, record, warmup, sender=None, dump=None):
    """Read until EOF or `seconds`. Frames in the first `warmup` s are discarded:
    the ST-LINK bridge can deliver stale buffered bytes right after the port opens."""
    buf = bytearray()
    prev_status = None
    synced = False  # the first frame is usually cut off: we joined mid-stream
    start = last_print = time.monotonic()
    win_n, win_t = 0, None  # sample count and t_us at the last print, for the live rate
    while True:
        chunk = read()  # None: timeout, no data yet; b"": end of file
        if chunk == b"":
            break
        now = time.monotonic()
        warming = now - start < warmup
        if chunk:
            if record and not warming:
                record.write(chunk)
            buf += chunk
        while not (dump and dump.done(now)) and (end := buf.find(0)) >= 0:
            frame, buf = bytes(buf[:end]), buf[end + 1 :]
            if not synced or warming:
                synced = True
                continue
            try:
                kind, value = decode(frame)
            except DecodeError as e:
                checker.error(str(e).split(":")[0].split()[0])
                continue
            if kind == "sample":
                if dump and dump.pages:
                    continue  # firmware pauses samples during a dump
                for ev in checker.add(value):
                    print(ev, flush=True)
            elif kind == "page":
                if dump:
                    dump.add_page(value["page"], value["data"], now)
            elif kind == "dump_end":
                if dump:
                    dump.finish(value["pages"], now)
            else:
                checker.add_status(value)
                lines = [cmd_event(prev_status, value)]
                prev_status = value
                if sender:
                    lines.append(sender.on_status(value, now))
                if dump:
                    dump.on_status(value, sender)
                for line in filter(None, lines):
                    print(line, flush=True)
        if sender and (line := sender.check_timeout(now)):
            print(line, flush=True)
        if dump:
            dump.check(now, sender)
            if dump.done(now):
                break
        if dump and dump.pages:
            if now - last_print >= 1.0:
                last_print = now
                print(f"{dump.progress(now)} | {log_summary(checker.status_last)}", flush=True)
        elif now - last_print >= 1.0 and checker.prev is not None:
            last_print = now
            t = checker.prev["t"]
            live = ""
            if win_t is not None and t > win_t:
                live = f"live {(checker.n - win_n) / (t - win_t) * 1e6:.1f} Hz | "
            win_n, win_t = checker.n, t
            s = checker.last
            print(
                f"{live}{checker.summary()} | last seq {s['seq']} "
                f"temp {s['temp'] / 256 + 25:.2f} C gyro {s['gyro']} accel {s['accel']}",
                flush=True,
            )
            print(f"    {checker.fw_summary()}", flush=True)
            print(f"    {log_summary(checker.status_last)}", flush=True)
        if seconds and now - start >= seconds + warmup:
            break


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--seconds", type=float, help="stop after this long (after warm-up)")
    ap.add_argument("--warmup", type=float, default=1.0, help="discard the first N s (stale data)")
    ap.add_argument("--file", help="replay a raw recording instead of the port")
    ap.add_argument("--record", help="save raw bytes to this file")
    ap.add_argument(
        "--send",
        choices=[c for c in CMD_CODES if c != "dump"],
        help="send one command after warm-up",
    )
    ap.add_argument("--yes", action="store_true", help="skip the erase confirmation")
    ap.add_argument("--dump", metavar="FILE", help="dump the NOR log to a page image")
    args = ap.parse_args()
    if (args.send or args.dump) and args.file:
        ap.error("--send/--dump need the port, not --file")
    if args.send and args.dump:
        ap.error("--dump sends its own command")
    if args.send == "erase" and not args.yes:
        if input("Erase the whole log? [y/N] ").strip().lower() != "y":
            sys.exit("not sent")

    checker = Checker()
    sender = None
    dump = Dump() if args.dump else None
    record = open(args.record, "wb") if args.record else None
    try:
        if args.file:
            with open(args.file, "rb") as f:
                run(lambda: f.read(4096), checker, None, record, warmup=0)
        else:
            fd = open_tty(args.port, args.baud)

            def read_port():
                # 0.5 s timeout so a silent board can't hang the script.
                ready, _, _ = select.select([fd], [], [], 0.5)
                return os.read(fd, 4096) if ready else None

            if args.send or args.dump:
                sender = Sender(args.send or "dump", lambda b: os.write(fd, b))
            try:
                run(read_port, checker, args.seconds, record, args.warmup, sender, dump)
            finally:
                os.close(fd)
    except KeyboardInterrupt:
        pass
    finally:
        if record:
            record.close()
    print("final: " + checker.summary())
    print("       " + checker.fw_summary())
    print("       " + log_summary(checker.status_last))
    dump_bad = dump is not None and not write_dump(dump, args.dump)
    host_bad = checker.seq_gaps or checker.t_gaps or checker.errors
    fw_bad = any(checker.fw_faults().values())
    cmd_bad = sender is not None and not sender.replied
    sys.exit(1 if (host_bad or fw_bad or cmd_bad or dump_bad) else 0)


def write_dump(dump: Dump, path: str) -> bool:
    """Writes the image only if every page 0..end arrived."""
    if dump.end is None:
        print(f"dump: incomplete ({dump.failed or 'stopped'}), {len(dump.pages)} pages, not written")
        return False
    missing = dump.missing()
    if missing:
        print(f"dump: {len(missing)} of {dump.end} pages missing ({ranges(missing)}), not written")
        return False
    with open(path, "wb") as f:
        f.write(dump.image())
    print(f"dump: {dump.end} pages -> {path} ({dump.end * PAGE_LEN / 1024:.0f} KiB), {dump.dupes} dupes")
    return True


if __name__ == "__main__":
    main()
