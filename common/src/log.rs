//! Flash log format.
//!
//! Page 0 holds the header, pages 1.. hold records. A record never crosses a
//! page boundary; the unused tail stays 0xFF. All fields are little-endian.
//! The header and every record end with `crc16` over the preceding bytes.

use crate::{BaroSample, ImuSample, packet::crc16};

pub const PAGE_LEN: usize = 256;
pub const MAGIC: [u8; 4] = *b"COAL";
pub const FORMAT_VERSION: u16 = 1;

/// Erased NOR reads 0xFF; never a valid record type.
pub const ERASED: u8 = 0xFF;
pub const TYPE_IMU: u8 = 0x01;
pub const TYPE_BARO: u8 = 0x02;
pub const TYPE_EVENT: u8 = 0x03;
pub const TYPE_STATUS: u8 = 0x04;

pub const HEADER_LEN: usize = 25;
pub const IMU_LEN: usize = 24;
pub const BARO_LEN: usize = 16;
pub const EVENT_LEN: usize = 16;
pub const STATUS_LEN: usize = 41;

pub const EVENT_START: u8 = 1;
pub const EVENT_STOP: u8 = 2;
pub const EVENT_FLASH_FULL: u8 = 3;
pub const EVENT_ERROR: u8 = 4;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// Unknown or invalid type byte.
    Type(u8),
    Truncated,
    Crc,
    Magic,
    Version(u16),
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Header {
    pub fw_version: [u8; 8],
    pub imu_freq_fine: i8,
    pub imu_config: [u8; 4],
    pub baro_config: [u8; 4],
}

/// 1 Hz health record
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Status {
    pub seq: u32,
    pub t_us: u32,
    pub imu_temp: i16,
    pub int1_timeouts: u32,
    pub imu_read_errors: u32,
    pub imu_drops: u32,
    pub baro_errors: u32,
    pub baro_drops: u32,
    pub flash_errors: u32,
    pub imu_hwm: u16,
    pub baro_hwm: u16,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Record {
    Imu {
        seq: u32,
        t_us: u32,
        gyro: [i16; 3],
        accel: [i16; 3],
    },
    /// pressure: u24, 1/64 Pa. temp: 1/256 °C. dropped temp from 1/65k resolution to fit in 16B
    /// record
    Baro {
        seq: u32,
        t_us: u32,
        pressure: u32,
        temp: i16,
    },
    Event {
        seq: u32,
        t_us: u32,
        code: u8,
        arg: u32,
    },
    Status(Status),
}

struct Writer<'a> {
    buf: &'a mut [u8],
    pos: usize,
}

impl Writer<'_> {
    fn put(&mut self, b: &[u8]) {
        self.buf[self.pos..self.pos + b.len()].copy_from_slice(b);
        self.pos += b.len();
    }
    fn u16(&mut self, v: u16) {
        self.put(&v.to_le_bytes());
    }
    fn u32(&mut self, v: u32) {
        self.put(&v.to_le_bytes());
    }
    fn i16s(&mut self, v: &[i16]) {
        for x in v {
            self.put(&x.to_le_bytes());
        }
    }
    fn finish(mut self) {
        let crc = crc16(&self.buf[..self.pos]);
        self.u16(crc);
    }
}

/// Callers check length and CRC first, so reads stay in bounds.
struct Reader<'a> {
    buf: &'a [u8],
    pos: usize,
}

impl Reader<'_> {
    fn take<const N: usize>(&mut self) -> [u8; N] {
        let mut a = [0; N];
        a.copy_from_slice(&self.buf[self.pos..self.pos + N]);
        self.pos += N;
        a
    }
    fn u8(&mut self) -> u8 {
        self.take::<1>()[0]
    }
    fn u16(&mut self) -> u16 {
        u16::from_le_bytes(self.take())
    }
    fn u32(&mut self) -> u32 {
        u32::from_le_bytes(self.take())
    }
    fn i16(&mut self) -> i16 {
        i16::from_le_bytes(self.take())
    }
    fn i16x3(&mut self) -> [i16; 3] {
        [self.i16(), self.i16(), self.i16()]
    }
}

fn check_crc(bytes: &[u8]) -> Result<(), Error> {
    let (body, crc) = bytes.split_at(bytes.len() - 2);
    if crc16(body) == u16::from_le_bytes([crc[0], crc[1]]) {
        Ok(())
    } else {
        Err(Error::Crc)
    }
}

impl Header {
    pub fn encode(&self) -> [u8; PAGE_LEN] {
        let mut page = [ERASED; PAGE_LEN];
        let mut w = Writer {
            buf: &mut page,
            pos: 0,
        };
        w.put(&MAGIC);
        w.u16(FORMAT_VERSION);
        w.put(&self.fw_version);
        w.put(&[self.imu_freq_fine as u8]);
        w.put(&self.imu_config);
        w.put(&self.baro_config);
        w.finish();
        page
    }

    /// Checks the version before the CRC: a newer header may have another length.
    pub fn decode(page: &[u8]) -> Result<Self, Error> {
        let bytes = page.get(..HEADER_LEN).ok_or(Error::Truncated)?;
        let mut r = Reader { buf: bytes, pos: 0 };
        if r.take::<4>() != MAGIC {
            return Err(Error::Magic);
        }
        let version = r.u16();
        if version != FORMAT_VERSION {
            return Err(Error::Version(version));
        }
        check_crc(bytes)?;
        Ok(Self {
            fw_version: r.take(),
            imu_freq_fine: r.u8() as i8,
            imu_config: r.take(),
            baro_config: r.take(),
        })
    }
}

impl Record {
    pub fn encoded_len(&self) -> usize {
        match self {
            Self::Imu { .. } => IMU_LEN,
            Self::Baro { .. } => BARO_LEN,
            Self::Event { .. } => EVENT_LEN,
            Self::Status(_) => STATUS_LEN,
        }
    }

    fn type_len(t: u8) -> Result<usize, Error> {
        match t {
            TYPE_IMU => Ok(IMU_LEN),
            TYPE_BARO => Ok(BARO_LEN),
            TYPE_EVENT => Ok(EVENT_LEN),
            TYPE_STATUS => Ok(STATUS_LEN),
            _ => Err(Error::Type(t)),
        }
    }

    /// Writes into `out[..self.encoded_len()]`.
    pub fn encode(&self, out: &mut [u8]) {
        let mut w = Writer { buf: out, pos: 0 };
        match *self {
            Self::Imu {
                seq,
                t_us,
                gyro,
                accel,
            } => {
                w.put(&[TYPE_IMU]);
                w.u32(seq);
                w.u32(t_us);
                w.i16s(&gyro);
                w.i16s(&accel);
                w.put(&[0]);
            }
            Self::Baro {
                seq,
                t_us,
                pressure,
                temp,
            } => {
                w.put(&[TYPE_BARO]);
                w.u32(seq);
                w.u32(t_us);
                w.put(&pressure.to_le_bytes()[..3]);
                w.i16s(&[temp]);
            }
            Self::Event {
                seq,
                t_us,
                code,
                arg,
            } => {
                w.put(&[TYPE_EVENT]);
                w.u32(seq);
                w.u32(t_us);
                w.put(&[code]);
                w.u32(arg);
            }
            Self::Status(s) => {
                w.put(&[TYPE_STATUS]);
                w.u32(s.seq);
                w.u32(s.t_us);
                w.i16s(&[s.imu_temp]);
                w.u32(s.int1_timeouts);
                w.u32(s.imu_read_errors);
                w.u32(s.imu_drops);
                w.u32(s.baro_errors);
                w.u32(s.baro_drops);
                w.u32(s.flash_errors);
                w.u16(s.imu_hwm);
                w.u16(s.baro_hwm);
            }
        }
        w.finish();
    }

    /// Decodes the record at the start of `buf`; returns it and its length.
    pub fn decode(buf: &[u8]) -> Result<(Self, usize), Error> {
        let t = *buf.first().ok_or(Error::Truncated)?;
        let n = Self::type_len(t)?;
        let bytes = buf.get(..n).ok_or(Error::Truncated)?;
        check_crc(bytes)?;
        let mut r = Reader { buf: bytes, pos: 1 };
        let rec = match t {
            TYPE_IMU => Self::Imu {
                seq: r.u32(),
                t_us: r.u32(),
                gyro: r.i16x3(),
                accel: r.i16x3(),
            },
            TYPE_BARO => Self::Baro {
                seq: r.u32(),
                t_us: r.u32(),
                pressure: {
                    let [a, b, c] = r.take();
                    u32::from_le_bytes([a, b, c, 0])
                },
                temp: r.i16(),
            },
            TYPE_EVENT => Self::Event {
                seq: r.u32(),
                t_us: r.u32(),
                code: r.u8(),
                arg: r.u32(),
            },
            TYPE_STATUS => Self::Status(Status {
                seq: r.u32(),
                t_us: r.u32(),
                imu_temp: r.i16(),
                int1_timeouts: r.u32(),
                imu_read_errors: r.u32(),
                imu_drops: r.u32(),
                baro_errors: r.u32(),
                baro_drops: r.u32(),
                flash_errors: r.u32(),
                imu_hwm: r.u16(),
                baro_hwm: r.u16(),
            }),
            _ => return Err(Error::Type(t)),
        };
        Ok((rec, n))
    }

    pub fn from_imu(sample: &ImuSample) -> Self {
        Self::Imu {
            seq: sample.seq,
            t_us: sample.t_us as u32,
            gyro: sample.gyro,
            accel: sample.accel,
        }
    }

    pub fn from_baro(sample: &BaroSample) -> Self {
        Self::Baro {
            seq: sample.seq,
            t_us: sample.t_us as u32,
            pressure: sample.raw.pressure,
            temp: sample.raw.temp_log(),
        }
    }
}

/// One flash page being filled with records.
pub struct Page {
    buf: [u8; PAGE_LEN],
    len: usize,
}

impl Default for Page {
    fn default() -> Self {
        Self::new()
    }
}

impl Page {
    pub const fn new() -> Self {
        Self {
            buf: [ERASED; PAGE_LEN],
            len: 0,
        }
    }

    /// Appends `rec`. Returns false if it does not fit; program the page and
    /// `clear` it first.
    pub fn push(&mut self, rec: &Record) -> bool {
        let n = rec.encoded_len();
        if self.len + n > PAGE_LEN {
            return false;
        }
        rec.encode(&mut self.buf[self.len..self.len + n]);
        self.len += n;
        true
    }

    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    pub fn bytes(&self) -> &[u8; PAGE_LEN] {
        &self.buf
    }

    pub fn clear(&mut self) {
        *self = Self::new();
    }
}

pub struct Search {
    low: u32,
    high: u32,
}

impl Search {
    pub const fn new(pages: u32) -> Self {
        Self {
            // header(0) + 1 for first data page
            low: 1,
            high: pages,
        }
    }

    pub fn probe(&self) -> Option<u32> {
        (self.low < self.high).then(|| self.low + (self.high - self.low) / 2)
    }

    pub fn record(&mut self, used: bool) {
        if let Some(mid) = self.probe() {
            match used {
                true => self.low = mid + 1,
                false => self.high = mid,
            }
        }
    }

    pub fn end(&self) -> u32 {
        self.low
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LogState {
    Ready { end: u32 },
    Full,
    NeedsErase(Reason),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Reason {
    Blank,
    Corrupt(Error),
    /// Written by another build; still readable up to `end`.
    Mismatch {
        end: u32,
    },
}

pub fn classify(header_page: &[u8], end: u32, pages: u32, current: &Header) -> LogState {
    if is_erased(header_page) {
        LogState::NeedsErase(Reason::Blank)
    } else {
        match Header::decode(header_page) {
            Ok(h) if h != *current => LogState::NeedsErase(Reason::Mismatch { end }),
            Err(e) => LogState::NeedsErase(Reason::Corrupt(e)),
            Ok(_) if end == pages => LogState::Full,
            Ok(_) => LogState::Ready { end },
        }
    }
}

/// True if the page was never programmed.
pub fn is_erased(page: &[u8]) -> bool {
    page.iter().all(|&b| b == ERASED)
}

/// Records of one page in order. Ends at the first erased byte or after the
/// first error; the rest of a torn page is lost.
pub fn records(page: &[u8]) -> Records<'_> {
    Records {
        buf: page,
        pos: 0,
        done: false,
    }
}

pub struct Records<'a> {
    buf: &'a [u8],
    pos: usize,
    done: bool,
}

impl Iterator for Records<'_> {
    type Item = Result<Record, Error>;

    fn next(&mut self) -> Option<Self::Item> {
        let rest = &self.buf[self.pos..];
        if self.done || matches!(rest.first(), None | Some(&ERASED)) {
            return None;
        }
        match Record::decode(rest) {
            Ok((rec, n)) => {
                self.pos += n;
                Some(Ok(rec))
            }
            Err(e) => {
                self.done = true;
                Some(Err(e))
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn imu(seq: u32) -> Record {
        Record::Imu {
            seq,
            t_us: seq.wrapping_mul(1058),
            gyro: [1, -2, 3],
            accel: [-4, 5, i16::MIN],
        }
    }

    fn baro(seq: u32) -> Record {
        Record::Baro {
            seq,
            t_us: 123_456,
            pressure: 0x00AB_CDEF,
            temp: -300,
        }
    }

    fn event() -> Record {
        Record::Event {
            seq: 0,
            t_us: 7,
            code: EVENT_FLASH_FULL,
            arg: 0xDEAD_BEEF,
        }
    }

    fn status() -> Record {
        Record::Status(Status {
            seq: 3,
            t_us: 3_000_000,
            imu_temp: -12,
            int1_timeouts: 1,
            imu_read_errors: 2,
            imu_drops: 3,
            baro_errors: 4,
            baro_drops: 5,
            flash_errors: 6,
            imu_hwm: 7,
            baro_hwm: 8,
        })
    }

    fn encode(rec: &Record) -> [u8; PAGE_LEN] {
        let mut buf = [ERASED; PAGE_LEN];
        rec.encode(&mut buf[..rec.encoded_len()]);
        buf
    }

    #[test]
    fn records_round_trip() {
        for rec in [imu(1), baro(2), event(), status()] {
            let buf = encode(&rec);
            assert_eq!(Record::decode(&buf), Ok((rec, rec.encoded_len())));
        }
    }

    #[test]
    fn encode_writes_exactly_encoded_len() {
        for rec in [imu(1), baro(2), event(), status()] {
            let buf = encode(&rec);
            assert!(is_erased(&buf[rec.encoded_len()..]));
        }
    }

    #[test]
    fn imu_layout() {
        let buf = encode(&imu(0x0403_0201));
        assert_eq!(buf[0], TYPE_IMU);
        assert_eq!(buf[1..5], [1, 2, 3, 4]);
        assert_eq!(buf[21], 0); // pad
    }

    #[test]
    fn baro_pressure_is_24_bit() {
        let buf = encode(&baro(0));
        assert_eq!(buf[9..12], [0xEF, 0xCD, 0xAB]);
    }

    #[test]
    fn flipped_bit_fails_crc() {
        let mut buf = encode(&imu(1));
        buf[10] ^= 0x01;
        assert_eq!(Record::decode(&buf), Err(Error::Crc));
    }

    #[test]
    fn invalid_types_rejected() {
        for t in [0x00, 0x05, ERASED] {
            assert_eq!(Record::decode(&[t; 32]), Err(Error::Type(t)));
        }
    }

    #[test]
    fn short_buffer_is_truncated() {
        let buf = encode(&imu(1));
        assert_eq!(Record::decode(&buf[..IMU_LEN - 1]), Err(Error::Truncated));
        assert_eq!(Record::decode(&[]), Err(Error::Truncated));
    }

    #[test]
    fn page_fits_ten_imu_then_one_baro() {
        let mut page = Page::new();
        for seq in 0..10 {
            assert!(page.push(&imu(seq)));
        }
        assert!(!page.push(&imu(10)));
        assert!(page.push(&baro(0)));
        assert!(!page.push(&event()));
        let got: Vec<_> = records(page.bytes()).collect();
        assert_eq!(got.len(), 11);
        assert_eq!(got[10], Ok(baro(0)));
    }

    #[test]
    fn tail_stays_erased() {
        let mut page = Page::new();
        for seq in 0..10 {
            page.push(&imu(seq));
        }
        assert!(is_erased(&page.bytes()[10 * IMU_LEN..]));
    }

    #[test]
    fn clear_resets_page() {
        let mut page = Page::new();
        page.push(&imu(0));
        page.clear();
        assert!(page.is_empty());
        assert!(is_erased(page.bytes()));
    }

    #[test]
    fn erased_page_has_no_records() {
        let page = [ERASED; PAGE_LEN];
        assert!(is_erased(&page));
        assert_eq!(records(&page).count(), 0);
    }

    #[test]
    fn torn_page_stops_at_first_bad_record() {
        let mut page = Page::new();
        for seq in 0..5 {
            page.push(&imu(seq));
        }
        let mut buf = *page.bytes();
        buf[2 * IMU_LEN + 20] &= 0x0F; // accel z high byte 0x80; NOR program only clears bits
        let got: Vec<_> = records(&buf).collect();
        assert_eq!(got, [Ok(imu(0)), Ok(imu(1)), Err(Error::Crc)]);
    }

    #[test]
    fn header_round_trip() {
        let h = Header {
            fw_version: *b"af229ae\0",
            imu_freq_fine: -12,
            imu_config: [1, 2, 3, 4],
            baro_config: [5, 6, 7, 8],
        };
        let page = h.encode();
        assert_eq!(Header::decode(&page), Ok(h));
        assert!(is_erased(&page[HEADER_LEN..]));
    }

    #[test]
    fn header_rejects_bad_magic_version_crc() {
        let good = Header::default().encode();

        let mut p = good;
        p[0] = b'X';
        assert_eq!(Header::decode(&p), Err(Error::Magic));

        let mut p = good;
        p[4] = 2;
        assert_eq!(Header::decode(&p), Err(Error::Version(2)));

        let mut p = good;
        p[10] ^= 0x80;
        assert_eq!(Header::decode(&p), Err(Error::Crc));

        assert_eq!(Header::decode(&[ERASED; PAGE_LEN]), Err(Error::Magic));
    }

    /// Runs a search over `pages` with pages `1..end` used. Returns (end, probes).
    fn search(pages: u32, end: u32) -> (u32, u32) {
        let mut s = Search::new(pages);
        let mut probes = 0;
        while let Some(p) = s.probe() {
            assert!((1..pages).contains(&p), "probe {p} outside data pages");
            s.record(p < end);
            probes += 1;
        }
        (s.end(), probes)
    }

    #[test]
    fn search_finds_every_end() {
        // 1 = empty, 64 = full.
        for end in 1..=64 {
            assert_eq!(search(64, end).0, end);
        }
    }

    #[test]
    fn search_full_chip_is_logarithmic() {
        let pages = 16 * 1024 * 1024 / PAGE_LEN as u32;
        for end in [1, 2, 3, pages / 2, pages - 1, pages] {
            let (found, probes) = search(pages, end);
            assert_eq!(found, end);
            assert!(probes <= 16, "end {end}: {probes} probes");
        }
    }

    #[test]
    fn search_record_after_done_is_noop() {
        let mut s = Search::new(8);
        while s.probe().is_some() {
            s.record(true);
        }
        s.record(false);
        assert_eq!(s.end(), 8);
    }

    #[test]
    fn search_counts_torn_page_as_used() {
        // Pages 1..3 full, page 4 torn by a power cut (one bit cleared at the end).
        let mut flash = [[ERASED; PAGE_LEN]; 8];
        for page in &mut flash[1..4] {
            page.fill(0x00);
        }
        flash[4][PAGE_LEN - 1] = 0xFE;
        assert!(!is_erased(&flash[4]));

        let mut s = Search::new(8);
        while let Some(p) = s.probe() {
            s.record(!is_erased(&flash[p as usize]));
        }
        assert_eq!(s.end(), 5); // torn page skipped, never reprogrammed
    }

    const PAGES: u32 = 64;

    fn current() -> Header {
        Header {
            fw_version: *b"2bf975d\0",
            imu_freq_fine: -12,
            imu_config: [0x09, 0x09, 0x0C, 0x03],
            baro_config: [0x60, 0xBD, 0x03, 0x00],
        }
    }

    #[test]
    fn classify_valid_header_is_ready_or_full() {
        let page = current().encode();
        for end in [1, 2, PAGES - 1] {
            assert_eq!(
                classify(&page, end, PAGES, &current()),
                LogState::Ready { end }
            );
        }
        assert_eq!(classify(&page, PAGES, PAGES, &current()), LogState::Full);
    }

    #[test]
    fn classify_blank_header_needs_erase() {
        // Fresh chip, or erase cut before the header was written (data may remain).
        let page = [ERASED; PAGE_LEN];
        for end in [1, 10, PAGES] {
            assert_eq!(
                classify(&page, end, PAGES, &current()),
                LogState::NeedsErase(Reason::Blank)
            );
        }
    }

    #[test]
    fn classify_corrupt_header_needs_erase() {
        let good = current().encode();
        let corrupt = |p: &[u8]| classify(p, 10, PAGES, &current());

        let mut p = good;
        p[0] = b'X';
        assert_eq!(
            corrupt(&p),
            LogState::NeedsErase(Reason::Corrupt(Error::Magic))
        );

        let mut p = good;
        p[4] = 2;
        assert_eq!(
            corrupt(&p),
            LogState::NeedsErase(Reason::Corrupt(Error::Version(2)))
        );

        let mut p = good;
        p[10] ^= 0x80;
        assert_eq!(
            corrupt(&p),
            LogState::NeedsErase(Reason::Corrupt(Error::Crc))
        );
    }

    #[test]
    fn classify_torn_header_needs_erase() {
        // Header program cut partway: the tail, CRC included, is still erased.
        let mut p = current().encode();
        p[12..].fill(ERASED);
        assert_eq!(
            classify(&p, 1, PAGES, &current()),
            LogState::NeedsErase(Reason::Corrupt(Error::Crc))
        );
    }

    #[test]
    fn classify_mismatch_needs_erase() {
        let mut others = [current(); 4];
        others[0].fw_version = *b"beaabb6+";
        others[1].imu_freq_fine = -11;
        others[2].imu_config[0] = 0x08;
        others[3].baro_config[2] = 0x02;
        for h in others {
            let page = h.encode();
            // Mismatch wins over both empty and full.
            for end in [1, 10, PAGES] {
                assert_eq!(
                    classify(&page, end, PAGES, &current()),
                    LogState::NeedsErase(Reason::Mismatch { end }),
                    "{h:?} end {end}"
                );
            }
        }
    }

    #[test]
    fn from_imu_truncates_time_and_drops_temp() {
        let s = ImuSample {
            seq: 0x0102_0304,
            t_us: 0x0000_0001_DEAD_BEEF,
            temp: 1234,
            gyro: [1, -2, i16::MAX],
            accel: [-4, 5, i16::MIN],
        };
        assert_eq!(
            Record::from_imu(&s),
            Record::Imu {
                seq: 0x0102_0304,
                t_us: 0xDEAD_BEEF,
                gyro: [1, -2, i16::MAX],
                accel: [-4, 5, i16::MIN],
            }
        );
    }

    #[test]
    fn from_baro_truncates_time_and_scales_temp() {
        let s = BaroSample {
            seq: 7,
            t_us: u64::from(u32::MAX) + 5,
            raw: crate::bmp581::Raw {
                pressure: 0x00FF_FFFF,
                temp: -10 * 65536 - 32768,
            },
        };
        assert_eq!(
            Record::from_baro(&s),
            Record::Baro {
                seq: 7,
                t_us: 4,
                pressure: 0x00FF_FFFF,
                temp: -10 * 256 - 128,
            }
        );
    }

    #[test]
    fn converted_records_fill_a_page_exactly() {
        let mut page = Page::new();
        let imu = Record::from_imu(&ImuSample::default());
        for _ in 0..10 {
            assert!(page.push(&imu));
        }
        assert!(!page.push(&imu));
        let baro = Record::from_baro(&BaroSample::default());
        assert!(page.push(&baro));
        assert!(!page.push(&baro));
    }
}
