//! Wire format for the sample stream (USART3 now, flash log later).
//!
//! Frame = COBS(payload) + 0x00. COBS removes every 0x00 from the payload,
//! so 0x00 only ever marks a frame end and a receiver can resync on it.
//!
//! Payload = type (u8) + body + CRC-16/CCITT-FALSE (LE) over type + body.
//! All multi-byte fields are little-endian.

use crate::ImuSample;

/// Packet type byte.
pub const TYPE_SAMPLE: u8 = 0x01;

/// Sample body: seq u32, t_us u32, temp i16, gyro 3×i16, accel 3×i16.
const SAMPLE_BODY_LEN: usize = 22;
/// type + body + CRC.
const SAMPLE_PAYLOAD_LEN: usize = 1 + SAMPLE_BODY_LEN + 2;
/// COBS adds 1 byte per 254 input bytes (min 1), plus the 0x00 delimiter.
pub const SAMPLE_FRAME_LEN: usize = SAMPLE_PAYLOAD_LEN + 1 + 1;

#[derive(Debug, PartialEq, Eq)]
pub enum DecodeError {
    /// Bad COBS structure (zero code byte, run past the end).
    Cobs,
    /// Decoded payload has the wrong length for its type.
    Length,
    /// CRC mismatch: corrupted frame.
    Crc,
    /// Unknown type byte.
    UnknownType(u8),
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

/// Encode one sample as a complete frame, delimiter included. Returns frame length.
pub fn encode_sample(s: &ImuSample, out: &mut [u8; SAMPLE_FRAME_LEN]) -> usize {
    let mut p = [0u8; SAMPLE_PAYLOAD_LEN];
    p[0] = TYPE_SAMPLE;
    p[1..5].copy_from_slice(&s.seq.to_le_bytes());
    // Low 32 bits only: wraps every 71.6 min, host unwraps.
    p[5..9].copy_from_slice(&(s.t_us as u32).to_le_bytes());
    p[9..11].copy_from_slice(&s.temp.to_le_bytes());
    for i in 0..3 {
        p[11 + 2 * i..13 + 2 * i].copy_from_slice(&s.gyro[i].to_le_bytes());
        p[17 + 2 * i..19 + 2 * i].copy_from_slice(&s.accel[i].to_le_bytes());
    }
    let crc = crc16(&p[..SAMPLE_PAYLOAD_LEN - 2]);
    p[SAMPLE_PAYLOAD_LEN - 2..].copy_from_slice(&crc.to_le_bytes());

    let n = cobs_encode(&p, out);
    out[n] = 0x00;
    n + 1
}

/// Decode one frame (delimiter removed) into a sample.
/// `t_us` holds only the low 32 bits sent on the wire.
pub fn decode_sample(frame: &[u8]) -> Result<ImuSample, DecodeError> {
    let mut p = [0u8; SAMPLE_PAYLOAD_LEN];
    let n = cobs_decode(frame, &mut p)?;
    if n != SAMPLE_PAYLOAD_LEN {
        return Err(DecodeError::Length);
    }
    let crc = u16::from_le_bytes([p[n - 2], p[n - 1]]);
    if crc16(&p[..n - 2]) != crc {
        return Err(DecodeError::Crc);
    }
    if p[0] != TYPE_SAMPLE {
        return Err(DecodeError::UnknownType(p[0]));
    }

    let u32_at = |i: usize| u32::from_le_bytes([p[i], p[i + 1], p[i + 2], p[i + 3]]);
    let i16_at = |i: usize| i16::from_le_bytes([p[i], p[i + 1]]);
    Ok(ImuSample {
        seq: u32_at(1),
        t_us: u32_at(5) as u64,
        temp: i16_at(9),
        gyro: [i16_at(11), i16_at(13), i16_at(15)],
        accel: [i16_at(17), i16_at(19), i16_at(21)],
    })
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

    /// Frame body without the trailing delimiter.
    fn encode(s: &ImuSample) -> ([u8; SAMPLE_FRAME_LEN], usize) {
        let mut f = [0u8; SAMPLE_FRAME_LEN];
        let n = encode_sample(s, &mut f);
        (f, n)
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
        assert_eq!(decode_sample(&f[..n - 1]), Ok(sample()));
    }

    #[test]
    fn only_delimiter_is_zero() {
        // Sample full of zero bytes: COBS must still remove them all.
        let s = ImuSample::default();
        let (f, n) = encode(&s);
        assert!(!f[..n - 1].contains(&0));
        assert_eq!(f[n - 1], 0);
        assert_eq!(decode_sample(&f[..n - 1]), Ok(s));
    }

    #[test]
    fn t_us_sends_low_32_bits() {
        let s = ImuSample {
            t_us: (1 << 32) + 7,
            ..sample()
        };
        let (f, n) = encode(&s);
        assert_eq!(decode_sample(&f[..n - 1]).unwrap().t_us, 7);
    }

    #[test]
    fn corrupted_byte_is_rejected() {
        let (mut f, n) = encode(&sample());
        f[10] ^= 0x01; // stays nonzero for this sample, so COBS still parses
        assert_eq!(decode_sample(&f[..n - 1]), Err(DecodeError::Crc));
    }

    #[test]
    fn truncated_frame_is_rejected() {
        let (f, n) = encode(&sample());
        assert!(decode_sample(&f[..n - 3]).is_err());
    }
}
