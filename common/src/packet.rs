//! Wire format for the sample stream (USART3 now, flash log later).
//!
//! Frame = COBS(payload) + 0x00. COBS removes every 0x00 from the payload,
//! so 0x00 only ever marks a frame end and a receiver can resync on it.
//!
//! Payload = type (u8) + body + CRC-16/CCITT-FALSE (LE) over type + body.
//! All multi-byte fields are little-endian.

use crate::{ImuSample, log::PAGE_LEN};

pub const TYPE_SAMPLE: u8 = 0x01;
pub const TYPE_STATUS: u8 = 0x02;
pub const TYPE_PAGE: u8 = 0x03;
pub const TYPE_DUMP_END: u8 = 0x04;
pub const CMD_ERASE: u8 = 0x10;
pub const CMD_START: u8 = 0x11;
pub const CMD_STOP: u8 = 0x12;
pub const CMD_DUMP: u8 = 0x13;

/// Sample body: seq u32, t_us u32, temp i16, gyro 3×i16, accel 3×i16.
const SAMPLE_BODY_LEN: usize = 22;
/// Status body: 15 × u32, freq_fine i8, log_state u8, log_page u32, cmd_count, last_cmd, last_result u8.
const STATUS_BODY_LEN: usize = 15 * 4 + 1 + 1 + 4 + 3;
/// Page body: page u32, raw NOR page.
const PAGE_BODY_LEN: usize = 4 + PAGE_LEN;
/// Dump end body: pages sent u32.
const DUMP_END_BODY_LEN: usize = 4;

pub const CMD_FRAME_LEN: usize = frame_len(0);

/// type + body + CRC.
const fn payload_len(body: usize) -> usize {
    1 + body + 2
}
/// COBS adds 1 byte per 254 input bytes (min 1), plus the 0x00 delimiter.
const fn frame_len(body: usize) -> usize {
    let p = payload_len(body);
    p + p / 254 + 1 + 1
}

pub const SAMPLE_FRAME_LEN: usize = frame_len(SAMPLE_BODY_LEN);
pub const STATUS_FRAME_LEN: usize = frame_len(STATUS_BODY_LEN);
/// Upper bound: zeros in the page shorten the frame.
pub const PAGE_FRAME_LEN: usize = frame_len(PAGE_BODY_LEN);
pub const DUMP_END_FRAME_LEN: usize = frame_len(DUMP_END_BODY_LEN);
const MAX_PAYLOAD_LEN: usize = payload_len(PAGE_BODY_LEN);

pub const LOG_STATE_UNAVAILABLE: u8 = 0;
pub const LOG_STATE_NEEDS_ERASE: u8 = 1;
pub const LOG_STATE_READY: u8 = 2;
pub const LOG_STATE_FULL: u8 = 3;
pub const LOG_STATE_ERASING: u8 = 4;
pub const LOG_STATE_LOGGING: u8 = 5;
pub const LOG_STATE_DUMPING: u8 = 6;

pub const RESULT_NONE: u8 = 0;
pub const RESULT_PENDING: u8 = 1;
pub const RESULT_OK: u8 = 2;
pub const RESULT_REJECTED: u8 = 3;
pub const RESULT_ERROR: u8 = 4;

/// Sent at 1 Hz. Counters are cumulative since boot; maxima are per status period.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Status {
    /// µs, low 32 bits.
    pub t_us: u32,
    pub int1_edges: u32,
    pub int1_timeouts: u32,
    pub read_errors: u32,
    pub gaps: u32,
    pub drops: u32,
    pub tx_errors: u32,
    /// µs
    pub read_us_max: u32,
    /// µs
    pub dt_us_max: u32,
    /// Logger queues: channel full.
    pub log_imu_drops: u32,
    /// Most queued at once.
    pub log_imu_hwm: u32,
    /// Missing seq at the drain.
    pub log_imu_gaps: u32,
    pub log_baro_drops: u32,
    pub log_baro_hwm: u32,
    pub log_baro_gaps: u32,
    /// INTERNAL_FREQ_FINE (0x4F).
    pub freq_fine: i8,
    pub log_state: u8,
    pub log_page: u32,
    pub cmd_count: u8,
    pub last_cmd: u8,
    pub last_result: u8,
}

#[derive(Debug, PartialEq, Eq)]
pub enum Packet {
    Sample(ImuSample),
    Status(Status),
    Page {
        page: u32,
        data: [u8; PAGE_LEN],
    },
    /// Pages 0..pages were sent.
    DumpEnd {
        pages: u32,
    },
}

#[derive(Debug, PartialEq, Eq)]
pub enum DecodeError {
    /// Bad COBS structure (zero code byte, run past the end).
    Cobs,
    /// Payload length wrong for its type.
    Length,
    /// CRC mismatch: corrupted frame.
    Crc,
    /// Unknown type byte.
    UnknownType(u8),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Command {
    Erase,
    Start,
    Stop,
    Dump,
}

/// CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection, no final XOR.
pub fn crc16(data: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;
    for &byte in data {
        crc ^= (byte as u16) << 8;
        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 {
                (crc << 1) ^ 0x1021
            } else {
                crc << 1
            };
        }
    }
    crc
}

/// COBS-encode `input` into `out`. Returns bytes written (no delimiter).
/// `out` must hold input.len() + input.len() / 254 + 1 bytes.
fn cobs_encode(input: &[u8], out: &mut [u8]) -> usize {
    // Each block starts with a code byte: distance to the next zero (or block end).
    let mut code_idx = 0; // where the current block's code byte goes
    let mut code: u8 = 1;
    let mut o = 1;
    for &b in input {
        if b == 0 {
            out[code_idx] = code;
            code_idx = o;
            o += 1;
            code = 1;
        } else {
            out[o] = b;
            o += 1;
            code += 1;
            // Max block: 254 data bytes, code 0xFF, no implied zero.
            if code == 0xFF {
                out[code_idx] = code;
                code_idx = o;
                o += 1;
                code = 1;
            }
        }
    }
    out[code_idx] = code;
    o
}

/// COBS-decode `input` (delimiter already removed) into `out`. Returns bytes written.
fn cobs_decode(input: &[u8], out: &mut [u8]) -> Result<usize, DecodeError> {
    let mut i = 0;
    let mut o = 0;
    while i < input.len() {
        let code = input[i];
        if code == 0 {
            return Err(DecodeError::Cobs);
        }
        i += 1;
        let n = code as usize - 1;
        if i + n > input.len() || o + n > out.len() {
            return Err(DecodeError::Cobs);
        }
        out[o..o + n].copy_from_slice(&input[i..i + n]);
        i += n;
        o += n;
        // A block shorter than 254 ends in an implied zero, except at the very end.
        if code != 0xFF && i < input.len() {
            if o >= out.len() {
                return Err(DecodeError::Cobs);
            }
            out[o] = 0;
            o += 1;
        }
    }
    Ok(o)
}

/// Little-endian payload writer.
struct Writer<'a> {
    buf: &'a mut [u8],
    pos: usize,
}

impl Writer<'_> {
    fn bytes(&mut self, b: &[u8]) {
        self.buf[self.pos..self.pos + b.len()].copy_from_slice(b);
        self.pos += b.len();
    }
    fn u8(&mut self, v: u8) {
        self.bytes(&[v]);
    }
    fn i8(&mut self, v: i8) {
        self.bytes(&v.to_le_bytes());
    }
    fn i16(&mut self, v: i16) {
        self.bytes(&v.to_le_bytes());
    }
    fn u32(&mut self, v: u32) {
        self.bytes(&v.to_le_bytes());
    }
}

/// Little-endian payload reader.
struct Reader<'a> {
    buf: &'a [u8],
    pos: usize,
}

impl Reader<'_> {
    /// Caller checks the length first.
    fn take<const N: usize>(&mut self) -> [u8; N] {
        let mut a = [0u8; N];
        a.copy_from_slice(&self.buf[self.pos..self.pos + N]);
        self.pos += N;
        a
    }
    fn u8(&mut self) -> u8 {
        u8::from_le_bytes(self.take())
    }
    fn i8(&mut self) -> i8 {
        i8::from_le_bytes(self.take())
    }
    fn i16(&mut self) -> i16 {
        i16::from_le_bytes(self.take())
    }
    fn u32(&mut self) -> u32 {
        u32::from_le_bytes(self.take())
    }
}

/// CRC, COBS, delimiter. Returns frame length.
fn finish(payload: &mut [u8], out: &mut [u8]) -> usize {
    let n = payload.len();
    let crc = crc16(&payload[..n - 2]);
    payload[n - 2..].copy_from_slice(&crc.to_le_bytes());
    let len = cobs_encode(payload, out);
    out[len] = 0x00;
    len + 1
}

/// Encode one sample as a complete frame, delimiter included. Returns frame length.
pub fn encode_sample(s: &ImuSample, out: &mut [u8; SAMPLE_FRAME_LEN]) -> usize {
    let mut p = [0u8; payload_len(SAMPLE_BODY_LEN)];
    let mut w = Writer {
        buf: &mut p,
        pos: 0,
    };
    w.u8(TYPE_SAMPLE);
    w.u32(s.seq);
    w.u32(s.t_us as u32); // low 32 bits: wraps every 71.6 min, host unwraps
    w.i16(s.temp);
    for v in s.gyro {
        w.i16(v);
    }
    for v in s.accel {
        w.i16(v);
    }
    finish(&mut p, out)
}

/// Returns frame length, delimiter included.
pub fn encode_status(s: &Status, out: &mut [u8; STATUS_FRAME_LEN]) -> usize {
    let mut p = [0u8; payload_len(STATUS_BODY_LEN)];
    let mut w = Writer {
        buf: &mut p,
        pos: 0,
    };
    w.u8(TYPE_STATUS);
    w.u32(s.t_us);
    w.u32(s.int1_edges);
    w.u32(s.int1_timeouts);
    w.u32(s.read_errors);
    w.u32(s.gaps);
    w.u32(s.drops);
    w.u32(s.tx_errors);
    w.u32(s.read_us_max);
    w.u32(s.dt_us_max);
    w.u32(s.log_imu_drops);
    w.u32(s.log_imu_hwm);
    w.u32(s.log_imu_gaps);
    w.u32(s.log_baro_drops);
    w.u32(s.log_baro_hwm);
    w.u32(s.log_baro_gaps);
    w.i8(s.freq_fine);
    w.u8(s.log_state);
    w.u32(s.log_page);
    w.u8(s.cmd_count);
    w.u8(s.last_cmd);
    w.u8(s.last_result);
    finish(&mut p, out)
}

/// Returns frame length, delimiter included; varies with the zeros in `data`.
pub fn encode_page(page: u32, data: &[u8; PAGE_LEN], out: &mut [u8; PAGE_FRAME_LEN]) -> usize {
    let mut p = [0u8; payload_len(PAGE_BODY_LEN)];
    let mut w = Writer {
        buf: &mut p,
        pos: 0,
    };
    w.u8(TYPE_PAGE);
    w.u32(page);
    w.bytes(data);
    finish(&mut p, out)
}

/// Returns frame length, delimiter included.
pub fn encode_dump_end(pages: u32, out: &mut [u8; DUMP_END_FRAME_LEN]) -> usize {
    let mut p = [0u8; payload_len(DUMP_END_BODY_LEN)];
    let mut w = Writer {
        buf: &mut p,
        pos: 0,
    };
    w.u8(TYPE_DUMP_END);
    w.u32(pages);
    finish(&mut p, out)
}

/// `frame` excludes the delimiter. Sample `t_us` is the low 32 bits only.
pub fn decode(frame: &[u8]) -> Result<Packet, DecodeError> {
    let mut p = [0u8; MAX_PAYLOAD_LEN];
    let n = cobs_decode(frame, &mut p)?;
    if n < 3 {
        return Err(DecodeError::Length); // no room for type + CRC
    }
    let crc = u16::from_le_bytes([p[n - 2], p[n - 1]]);
    if crc16(&p[..n - 2]) != crc {
        return Err(DecodeError::Crc);
    }

    let mut r = Reader {
        buf: &p[1..n - 2],
        pos: 0,
    };
    match p[0] {
        TYPE_SAMPLE if n == payload_len(SAMPLE_BODY_LEN) => {
            let seq = r.u32();
            let t_us = r.u32() as u64;
            let temp = r.i16();
            let gyro = [r.i16(), r.i16(), r.i16()];
            let accel = [r.i16(), r.i16(), r.i16()];
            Ok(Packet::Sample(ImuSample {
                seq,
                t_us,
                temp,
                gyro,
                accel,
            }))
        }
        TYPE_STATUS if n == payload_len(STATUS_BODY_LEN) => Ok(Packet::Status(Status {
            t_us: r.u32(),
            int1_edges: r.u32(),
            int1_timeouts: r.u32(),
            read_errors: r.u32(),
            gaps: r.u32(),
            drops: r.u32(),
            tx_errors: r.u32(),
            read_us_max: r.u32(),
            dt_us_max: r.u32(),
            log_imu_drops: r.u32(),
            log_imu_hwm: r.u32(),
            log_imu_gaps: r.u32(),
            log_baro_drops: r.u32(),
            log_baro_hwm: r.u32(),
            log_baro_gaps: r.u32(),
            freq_fine: r.i8(),
            log_state: r.u8(),
            log_page: r.u32(),
            cmd_count: r.u8(),
            last_cmd: r.u8(),
            last_result: r.u8(),
        })),
        TYPE_PAGE if n == payload_len(PAGE_BODY_LEN) => Ok(Packet::Page {
            page: r.u32(),
            data: r.take(),
        }),
        TYPE_DUMP_END if n == payload_len(DUMP_END_BODY_LEN) => {
            Ok(Packet::DumpEnd { pages: r.u32() })
        }
        TYPE_SAMPLE | TYPE_STATUS | TYPE_PAGE | TYPE_DUMP_END => Err(DecodeError::Length),
        t => Err(DecodeError::UnknownType(t)),
    }
}

/// Host → device. Returns frame length, delimiter included.
pub fn encode_command(c: Command, out: &mut [u8; CMD_FRAME_LEN]) -> usize {
    let mut p = [0u8; payload_len(0)];
    p[0] = match c {
        Command::Erase => CMD_ERASE,
        Command::Start => CMD_START,
        Command::Stop => CMD_STOP,
        Command::Dump => CMD_DUMP,
    };
    finish(&mut p, out)
}

pub fn decode_command(frame: &[u8]) -> Result<Command, DecodeError> {
    let mut payl = [0u8; payload_len(0)];
    let n = cobs_decode(frame, &mut payl)?;
    if n != payload_len(0) {
        return Err(DecodeError::Length); // type + CRC, no body
    }
    let crc = u16::from_le_bytes([payl[1], payl[2]]);
    if crc16(&payl[..1]) != crc {
        return Err(DecodeError::Crc);
    }
    match payl[0] {
        CMD_ERASE => Ok(Command::Erase),
        CMD_START => Ok(Command::Start),
        CMD_STOP => Ok(Command::Stop),
        CMD_DUMP => Ok(Command::Dump),
        t => Err(DecodeError::UnknownType(t)),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample() -> ImuSample {
        ImuSample {
            seq: 0x0102_0304,
            t_us: 123_456_789,
            temp: -384,
            gyro: [2, -2, -6],
            accel: [20, -31, 2034],
        }
    }

    fn status() -> Status {
        Status {
            t_us: 36_282_058,
            int1_edges: 34_296,
            int1_timeouts: 1535,
            read_errors: 0,
            gaps: 3,
            drops: 0,
            tx_errors: 0,
            read_us_max: 83,
            dt_us_max: 1059,
            log_imu_drops: 1,
            log_imu_hwm: 12,
            log_imu_gaps: 2,
            log_baro_drops: 0,
            log_baro_hwm: 3,
            log_baro_gaps: 1,
            freq_fine: -12,
            log_state: LOG_STATE_LOGGING,
            log_page: 0x0001_2345,
            cmd_count: 7,
            last_cmd: CMD_START,
            last_result: RESULT_OK,
        }
    }

    fn encode(s: &ImuSample) -> ([u8; SAMPLE_FRAME_LEN], usize) {
        let mut f = [0u8; SAMPLE_FRAME_LEN];
        let n = encode_sample(s, &mut f);
        (f, n)
    }

    /// Frame with a valid CRC around arbitrary type + body.
    fn raw_frame(type_and_body: &[u8]) -> ([u8; 64], usize) {
        let mut p = [0u8; 48];
        let n = type_and_body.len() + 2;
        p[..n - 2].copy_from_slice(type_and_body);
        let mut f = [0u8; 64];
        let len = finish(&mut p[..n], &mut f);
        (f, len)
    }

    #[test]
    fn crc_check_value() {
        // Standard check value for CRC-16/CCITT-FALSE.
        assert_eq!(crc16(b"123456789"), 0x29B1);
    }

    #[test]
    fn cobs_known_vectors() {
        let mut out = [0u8; 8];
        assert_eq!(cobs_encode(&[0x00], &mut out), 2);
        assert_eq!(&out[..2], &[0x01, 0x01]);

        let n = cobs_encode(&[0x11, 0x22, 0x00, 0x33], &mut out);
        assert_eq!(&out[..n], &[0x03, 0x11, 0x22, 0x02, 0x33]);
    }

    #[test]
    fn cobs_roundtrip_with_zeros() {
        let input = [0x00, 0x00, 0x05, 0x00, 0xFF, 0x00];
        let mut enc = [0u8; 16];
        let n = cobs_encode(&input, &mut enc);
        assert!(!enc[..n].contains(&0));
        let mut dec = [0u8; 16];
        let m = cobs_decode(&enc[..n], &mut dec).unwrap();
        assert_eq!(&dec[..m], &input);
    }

    #[test]
    fn sample_roundtrip() {
        let (f, n) = encode(&sample());
        assert_eq!(n, SAMPLE_FRAME_LEN);
        assert_eq!(decode(&f[..n - 1]), Ok(Packet::Sample(sample())));
    }

    #[test]
    fn sample_matches_hardware_frame() {
        // Captured from hardware.
        let hw = [
            0x04, 0x01, 0xf8, 0x85, 0x01, 0x08, 0xca, 0xa2, 0x29, 0x02, 0x2d, 0xfe, 0x02, 0x06,
            0xfc, 0xff, 0xfa, 0xff, 0x13, 0x07, 0xd5, 0xff, 0xf0, 0x07, 0x73, 0x60,
        ];
        let s = ImuSample {
            seq: 0x85F8,
            t_us: 0x0229_A2CA,
            temp: -467,
            gyro: [2, -4, -6],
            accel: [19, -43, 2032],
        };
        let (f, n) = encode(&s);
        assert_eq!(&f[..n - 1], &hw);
    }

    #[test]
    fn status_roundtrip() {
        let mut f = [0u8; STATUS_FRAME_LEN];
        let n = encode_status(&status(), &mut f);
        assert_eq!(n, STATUS_FRAME_LEN);
        assert!(!f[..n - 1].contains(&0));
        assert_eq!(decode(&f[..n - 1]), Ok(Packet::Status(status())));
    }

    #[test]
    fn only_delimiter_is_zero() {
        // Sample full of zero bytes: COBS must still remove them all.
        let s = ImuSample::default();
        let (f, n) = encode(&s);
        assert!(!f[..n - 1].contains(&0));
        assert_eq!(f[n - 1], 0);
        assert_eq!(decode(&f[..n - 1]), Ok(Packet::Sample(s)));
    }

    #[test]
    fn t_us_sends_low_32_bits() {
        let s = ImuSample {
            t_us: (1 << 32) + 7,
            ..sample()
        };
        let (f, n) = encode(&s);
        let Ok(Packet::Sample(d)) = decode(&f[..n - 1]) else {
            panic!("not a sample");
        };
        assert_eq!(d.t_us, 7);
    }

    #[test]
    fn corrupted_byte_is_rejected() {
        let (mut f, n) = encode(&sample());
        f[10] ^= 0x01; // stays nonzero for this sample, so COBS still parses
        assert_eq!(decode(&f[..n - 1]), Err(DecodeError::Crc));
    }

    #[test]
    fn truncated_frame_is_rejected() {
        let (f, n) = encode(&sample());
        assert!(decode(&f[..n - 3]).is_err());
    }

    #[test]
    fn unknown_type_is_reported() {
        let (f, n) = raw_frame(&[0x7F, 1, 2, 3]);
        assert_eq!(decode(&f[..n - 1]), Err(DecodeError::UnknownType(0x7F)));
    }

    #[test]
    fn wrong_length_for_type_is_rejected() {
        // Valid CRC, but a sample type with a 3-byte body.
        let (f, n) = raw_frame(&[TYPE_SAMPLE, 1, 2, 3]);
        assert_eq!(decode(&f[..n - 1]), Err(DecodeError::Length));
    }

    fn encode_pg(page: u32, data: &[u8; PAGE_LEN]) -> ([u8; PAGE_FRAME_LEN], usize) {
        let mut f = [0u8; PAGE_FRAME_LEN];
        let n = encode_page(page, data, &mut f);
        (f, n)
    }

    #[test]
    fn page_roundtrip() {
        let mut data = [0u8; PAGE_LEN];
        for (i, b) in data.iter_mut().enumerate() {
            *b = (i * 7) as u8; // zeros, 0xFF and everything between
        }
        let (f, n) = encode_pg(0x0001_0203, &data);
        assert!(n <= PAGE_FRAME_LEN);
        assert!(!f[..n - 1].contains(&0));
        assert_eq!(f[n - 1], 0);
        assert_eq!(
            decode(&f[..n - 1]),
            Ok(Packet::Page {
                page: 0x0001_0203,
                data
            })
        );
    }

    #[test]
    fn erased_page_needs_the_longest_frame() {
        // No zeros in the first 254 payload bytes: COBS needs a second code byte.
        let data = [0xFF; PAGE_LEN];
        let (f, n) = encode_pg(0x0101_0101, &data);
        assert_eq!(n, PAGE_FRAME_LEN);
        assert_eq!(
            decode(&f[..n - 1]),
            Ok(Packet::Page {
                page: 0x0101_0101,
                data
            })
        );
    }

    #[test]
    fn page_corrupted_byte_is_rejected() {
        let (mut f, n) = encode_pg(5, &[0xFF; PAGE_LEN]);
        f[200] ^= 0x01;
        assert_eq!(decode(&f[..n - 1]), Err(DecodeError::Crc));
    }

    #[test]
    fn page_wrong_length_is_rejected() {
        let (f, n) = raw_frame(&[TYPE_PAGE, 1, 2, 3, 4, 5]);
        assert_eq!(decode(&f[..n - 1]), Err(DecodeError::Length));
    }

    #[test]
    fn dump_end_roundtrip() {
        let mut f = [0u8; DUMP_END_FRAME_LEN];
        let n = encode_dump_end(6265, &mut f);
        assert_eq!(n, DUMP_END_FRAME_LEN);
        assert!(!f[..n - 1].contains(&0));
        assert_eq!(decode(&f[..n - 1]), Ok(Packet::DumpEnd { pages: 6265 }));
    }

    fn encode_cmd(c: Command) -> [u8; CMD_FRAME_LEN] {
        let mut f = [0u8; CMD_FRAME_LEN];
        assert_eq!(encode_command(c, &mut f), CMD_FRAME_LEN);
        f
    }

    #[test]
    fn command_known_frames() {
        // Pinned for tools/stream.py.
        assert_eq!(encode_cmd(Command::Erase), [0x04, 0x10, 0xC1, 0xF3, 0x00]);
        assert_eq!(encode_cmd(Command::Start), [0x04, 0x11, 0xE0, 0xE3, 0x00]);
        assert_eq!(encode_cmd(Command::Stop), [0x04, 0x12, 0x83, 0xD3, 0x00]);
        assert_eq!(encode_cmd(Command::Dump), [0x04, 0x13, 0xA2, 0xC3, 0x00]);
    }

    #[test]
    fn command_roundtrip() {
        for c in [Command::Erase, Command::Start, Command::Stop, Command::Dump] {
            let f = encode_cmd(c);
            assert_eq!(decode_command(&f[..CMD_FRAME_LEN - 1]), Ok(c));
        }
    }

    #[test]
    fn command_bit_flip_is_rejected() {
        // 0x10 ^ 0x01 = CMD_START: a flipped erase must not become a start.
        let mut f = encode_cmd(Command::Erase);
        f[1] ^= 0x01;
        assert_eq!(
            decode_command(&f[..CMD_FRAME_LEN - 1]),
            Err(DecodeError::Crc)
        );
    }

    #[test]
    fn command_unknown_type_is_reported() {
        for t in [0x7F, TYPE_SAMPLE, TYPE_STATUS] {
            let (f, n) = raw_frame(&[t]);
            assert_eq!(
                decode_command(&f[..n - 1]),
                Err(DecodeError::UnknownType(t))
            );
        }
    }

    #[test]
    fn command_rejects_stream_frame() {
        let mut f = [0u8; STATUS_FRAME_LEN];
        let n = encode_status(&status(), &mut f);
        assert_eq!(decode_command(&f[..n - 1]), Err(DecodeError::Cobs));
    }

    #[test]
    fn command_wrong_length_is_rejected() {
        let (f, n) = raw_frame(&[]); // CRC only, no type
        assert_eq!(decode_command(&f[..n - 1]), Err(DecodeError::Length));
        assert_eq!(decode_command(&[]), Err(DecodeError::Length));
        // Valid CRC, but a body: longer than the decode buffer.
        let (f, n) = raw_frame(&[CMD_ERASE, 0x00]);
        assert_eq!(decode_command(&f[..n - 1]), Err(DecodeError::Cobs));
    }

    #[test]
    fn command_garbage_never_panics() {
        // Every input up to 2 bytes, then pseudo-random 3..=8 byte inputs.
        for a in 0..=255u8 {
            let _ = decode_command(&[a]);
            for b in 0..=255u8 {
                let _ = decode_command(&[a, b]);
            }
        }
        let mut x: u32 = 1;
        for _ in 0..100_000 {
            let mut buf = [0u8; 8];
            for v in &mut buf {
                x = x.wrapping_mul(1_664_525).wrapping_add(1_013_904_223); // LCG
                *v = (x >> 24) as u8;
            }
            let len = 3 + (x as usize % 6);
            if decode_command(&buf[..len]).is_ok() {
                assert_eq!(buf[..len].len(), CMD_FRAME_LEN - 1);
            }
        }
    }
}
