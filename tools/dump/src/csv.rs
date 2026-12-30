//! CSV export: one file per record type and session. Values raw, `t_us` unwrapped to u64.

use std::fs::File;
use std::io::{self, BufWriter, Write};
use std::path::Path;

use common::log::{EVENT_ERROR, EVENT_FLASH_FULL, EVENT_START, EVENT_STOP, Header, Record};

use crate::session::Report;
use crate::walk::Item;

const IMU_COLS: &str = "seq,t_us,gx,gy,gz,ax,ay,az";
const BARO_COLS: &str = "seq,t_us,pressure_raw,temp_raw";
const STATUS_COLS: &str = "seq,t_us,imu_temp,int1_timeouts,imu_read_errors,imu_drops,\
                           baro_errors,baro_drops,flash_errors,imu_hwm,baro_hwm";
const EVENT_COLS: &str = "seq,t_us,code,name,arg";

/// Unwraps u32 µs. Signed delta: records of different types can be a few µs out of order.
struct Clock {
    raw: u32,
    t64: u64,
}

impl Clock {
    fn new(t: u32) -> Self {
        Self {
            raw: t,
            t64: t as u64,
        }
    }

    fn at(&mut self, t: u32) -> u64 {
        let d = t.wrapping_sub(self.raw) as i32 as i64;
        self.raw = t;
        self.t64 = self.t64.saturating_add_signed(d);
        self.t64
    }
}

struct Writers<W> {
    imu: W,
    baro: W,
    status: W,
    events: W,
}

fn event_name(code: u8) -> &'static str {
    match code {
        EVENT_START => "START",
        EVENT_STOP => "STOP",
        EVENT_FLASH_FULL => "FLASH_FULL",
        EVENT_ERROR => "ERROR",
        _ => "UNKNOWN",
    }
}

fn raw_t(rec: &Record) -> u32 {
    match rec {
        Record::Imu { t_us, .. } | Record::Baro { t_us, .. } | Record::Event { t_us, .. } => *t_us,
        Record::Status(s) => s.t_us,
    }
}

pub fn hex(b: &[u8]) -> String {
    b.iter()
        .map(|x| format!("{x:02X}"))
        .collect::<Vec<_>>()
        .join(" ")
}

fn write_header(out: &mut impl Write, fw: &str, h: &Header, pages: u32) -> io::Result<()> {
    writeln!(out, "key,value")?;
    writeln!(out, "fw,{fw}")?;
    writeln!(out, "imu_config,{}", hex(&h.imu_config))?;
    writeln!(out, "imu_freq_fine,{}", h.imu_freq_fine)?;
    writeln!(out, "baro_config,{}", hex(&h.baro_config))?;
    writeln!(out, "pages,{pages}")
}

/// Torn/Hole items are skipped; they are reported by the session check.
fn write_session<W: Write>(w: &mut Writers<W>, items: &[Item]) -> io::Result<()> {
    writeln!(w.imu, "{IMU_COLS}")?;
    writeln!(w.baro, "{BARO_COLS}")?;
    writeln!(w.status, "{STATUS_COLS}")?;
    writeln!(w.events, "{EVENT_COLS}")?;
    let mut clock: Option<Clock> = None;
    for item in items {
        let Item::Rec(rec) = item else { continue };
        let raw = raw_t(rec);
        let t = clock.get_or_insert_with(|| Clock::new(raw)).at(raw);
        match rec {
            Record::Imu {
                seq, gyro, accel, ..
            } => writeln!(
                w.imu,
                "{seq},{t},{},{},{},{},{},{}",
                gyro[0], gyro[1], gyro[2], accel[0], accel[1], accel[2]
            )?,
            Record::Baro {
                seq,
                pressure,
                temp,
                ..
            } => writeln!(w.baro, "{seq},{t},{pressure},{temp}")?,
            Record::Event { seq, code, arg, .. } => writeln!(
                w.events,
                "{seq},{t},{code},{},0x{arg:08X}",
                event_name(*code)
            )?,
            Record::Status(s) => writeln!(
                w.status,
                "{},{t},{},{},{},{},{},{},{},{},{}",
                s.seq,
                s.imu_temp,
                s.int1_timeouts,
                s.imu_read_errors,
                s.imu_drops,
                s.baro_errors,
                s.baro_drops,
                s.flash_errors,
                s.imu_hwm,
                s.baro_hwm
            )?,
        }
    }
    Ok(())
}

fn create(dir: &Path, name: &str) -> Result<BufWriter<File>, String> {
    let path = dir.join(name);
    File::create(&path)
        .map(BufWriter::new)
        .map_err(|e| format!("{}: {e}", path.display()))
}

/// Writes `header.csv` and `sN_{imu,baro,status,events}.csv`, overwriting existing files.
pub fn write_csv(
    dir: &Path,
    fw: &str,
    header: &Header,
    pages: u32,
    report: &Report,
    items: &[Item],
) -> Result<(), String> {
    let err = |e: io::Error| format!("{}: {e}", dir.display());
    std::fs::create_dir_all(dir).map_err(err)?;

    let mut h = create(dir, "header.csv")?;
    write_header(&mut h, fw, header, pages).map_err(err)?;
    h.flush().map_err(err)?;

    for (n, s) in report.sessions.iter().enumerate() {
        let n = n + 1;
        let mut w = Writers {
            imu: create(dir, &format!("s{n}_imu.csv"))?,
            baro: create(dir, &format!("s{n}_baro.csv"))?,
            status: create(dir, &format!("s{n}_status.csv"))?,
            events: create(dir, &format!("s{n}_events.csv"))?,
        };
        write_session(&mut w, &items[s.items.clone()]).map_err(err)?;
        for f in [&mut w.imu, &mut w.baro, &mut w.status, &mut w.events] {
            f.flush().map_err(err)?;
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::walk::Cause;
    use common::log::{Error, Status};

    fn out(w: &Writers<Vec<u8>>) -> [String; 4] {
        [&w.imu, &w.baro, &w.status, &w.events].map(|b| String::from_utf8(b.clone()).unwrap())
    }

    fn writers() -> Writers<Vec<u8>> {
        Writers {
            imu: Vec::new(),
            baro: Vec::new(),
            status: Vec::new(),
            events: Vec::new(),
        }
    }

    fn event(seq: u32, t_us: u32, code: u8, arg: u32) -> Item {
        Item::Rec(Record::Event {
            seq,
            t_us,
            code,
            arg,
        })
    }

    #[test]
    fn clock_starts_at_raw() {
        let mut c = Clock::new(1234);
        assert_eq!(c.at(1234), 1234);
        assert_eq!(c.at(2234), 2234);
    }

    #[test]
    fn clock_wraps() {
        let mut c = Clock::new(u32::MAX - 500);
        assert_eq!(c.at(500), u32::MAX as u64 + 501);
    }

    #[test]
    fn clock_small_step_back() {
        let mut c = Clock::new(10_000);
        assert_eq!(c.at(9_990), 9_990);
        assert_eq!(c.at(10_500), 10_500);
    }

    #[test]
    fn session_rows() {
        let items = [
            event(4, 1000, EVENT_START, 0x0C),
            Item::Rec(Record::Imu {
                seq: 5,
                t_us: 2000,
                gyro: [1, -2, 3],
                accel: [-4, 5, -6],
            }),
            Item::Rec(Record::Baro {
                seq: 9,
                t_us: 1990,
                pressure: 6_228_160,
                temp: 5632,
            }),
            Item::Rec(Record::Status(Status {
                seq: 5,
                t_us: 2100,
                imu_temp: -12,
                int1_timeouts: 1,
                imu_read_errors: 2,
                imu_drops: 3,
                baro_errors: 4,
                baro_drops: 5,
                flash_errors: 6,
                imu_hwm: 7,
                baro_hwm: 8,
            })),
            Item::Torn {
                page: 3,
                cause: Cause::Record(Error::Crc),
            },
            event(5, 2200, EVENT_STOP, 0),
        ];
        let mut w = writers();
        write_session(&mut w, &items).unwrap();
        let [imu, baro, status, events] = out(&w);
        assert_eq!(imu, format!("{IMU_COLS}\n5,2000,1,-2,3,-4,5,-6\n"));
        assert_eq!(baro, format!("{BARO_COLS}\n9,1990,6228160,5632\n"));
        assert_eq!(
            status,
            format!("{STATUS_COLS}\n5,2100,-12,1,2,3,4,5,6,7,8\n")
        );
        assert_eq!(
            events,
            format!("{EVENT_COLS}\n4,1000,1,START,0x0000000C\n5,2200,2,STOP,0x00000000\n")
        );
    }

    #[test]
    fn t_unwrapped_across_wrap() {
        let items = [
            event(0, u32::MAX - 500, EVENT_START, 0),
            Item::Rec(Record::Imu {
                seq: 1,
                t_us: 500,
                gyro: [0; 3],
                accel: [0; 3],
            }),
        ];
        let mut w = writers();
        write_session(&mut w, &items).unwrap();
        let [imu, ..] = out(&w);
        assert_eq!(
            imu.lines().nth(1).unwrap(),
            format!("1,{},0,0,0,0,0,0", u32::MAX as u64 + 501)
        );
    }

    #[test]
    fn unknown_event_name() {
        assert_eq!(event_name(0x7F), "UNKNOWN");
    }

    #[test]
    fn header_rows() {
        let h = Header {
            imu_freq_fine: -12,
            imu_config: [0x09, 0x09, 0x0C, 0x03],
            baro_config: [0x60, 0xBD, 0x03, 0x00],
            ..Header::default()
        };
        let mut b = Vec::new();
        write_header(&mut b, "282dbac", &h, 3413).unwrap();
        assert_eq!(
            String::from_utf8(b).unwrap(),
            "key,value\nfw,282dbac\nimu_config,09 09 0C 03\nimu_freq_fine,-12\n\
             baro_config,60 BD 03 00\npages,3413\n"
        );
    }
}
