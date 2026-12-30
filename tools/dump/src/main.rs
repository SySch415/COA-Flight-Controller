//! Converts a NOR log page image (from `stream.py --dump` or the SD card) to CSV.
//!
//! Image: raw 256 B pages, page 0 = header, then data pages in order, no framing.

mod csv;
mod session;
mod walk;

use std::path::PathBuf;
use std::process::ExitCode;

use common::log::{Header, PAGE_LEN, Record};

use walk::{Item, Walk};

const USAGE: &str = "usage: coa-dump <image> [-o <dir>]";

#[derive(Debug, PartialEq)]
struct Args {
    image: PathBuf,
    /// CSV output directory; check only if `None`.
    out: Option<PathBuf>,
}

fn parse_args(mut args: impl Iterator<Item = String>) -> Result<Args, String> {
    let mut image = None;
    let mut out = None;
    while let Some(a) = args.next() {
        match a.as_str() {
            "-o" => out = Some(args.next().ok_or(USAGE)?.into()),
            _ if image.is_none() => image = Some(a.into()),
            _ => return Err(format!("unexpected argument: {a}\n{USAGE}")),
        }
    }
    Ok(Args {
        image: image.ok_or(USAGE)?,
        out,
    })
}

/// Git hash, zero-padded to 8 bytes by the firmware.
fn fw_version(h: &Header) -> String {
    let n = h
        .fw_version
        .iter()
        .position(|&b| b == 0)
        .unwrap_or(h.fw_version.len());
    String::from_utf8_lossy(&h.fw_version[..n]).into_owned()
}

fn run(args: Args) -> Result<(), String> {
    let image = args.image;
    let img = std::fs::read(&image).map_err(|e| format!("{}: {e}", image.display()))?;
    let page0 = img.get(..PAGE_LEN).ok_or("image shorter than one page")?;
    let header = Header::decode(page0).map_err(|e| format!("header: {e:?}"))?;
    println!(
        "fw {}  imu {:02X?} freq_fine {}  baro {:02X?}",
        fw_version(&header),
        header.imu_config,
        header.imu_freq_fine,
        header.baro_config
    );
    let w = walk::walk(&img)?;
    print_walk(&w);
    let report = session::split(&w.items);
    for (i, s) in report.sessions.iter().enumerate() {
        println!(
            "s{} {} stopped {} imu: {} gaps {} t_bad {} baro {} gaps {} t_bad {} torn {} holes {}",
            i + 1,
            if s.ok() { "ok" } else { "FAIL" },
            s.stopped,
            s.imu.count,
            s.imu.gaps.len(),
            s.imu.t_bad,
            s.baro.count,
            s.baro.gaps.len(),
            s.baro.t_bad,
            s.torn.len(),
            s.holes.len()
        );
    }
    if let Some(dir) = &args.out {
        csv::write_csv(
            dir,
            &fw_version(&header),
            &header,
            w.pages,
            &report,
            &w.items,
        )?;
        println!("csv -> {}", dir.display());
    }
    Ok(())
}

fn print_walk(w: &Walk) {
    let (mut imu, mut baro, mut event, mut status) = (0, 0, 0, 0);
    for item in &w.items {
        match item {
            Item::Rec(Record::Imu { .. }) => imu += 1,
            Item::Rec(Record::Baro { .. }) => baro += 1,
            Item::Rec(Record::Event { .. }) => event += 1,
            Item::Rec(Record::Status(_)) => status += 1,
            Item::Torn { page, cause } => println!("torn page {page}: {cause:?}"),
            Item::Hole { page } => println!("hole page {page}"),
        }
    }
    println!(
        "pages {} (blank tail {})  imu {imu}  baro {baro}  event {event}  status {status}",
        w.pages, w.blank_tail
    );
}

fn main() -> ExitCode {
    match parse_args(std::env::args().skip(1)).and_then(run) {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("{e}");
            ExitCode::FAILURE
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn args(a: &[&str]) -> Result<Args, String> {
        parse_args(a.iter().map(|s| s.to_string()))
    }

    #[test]
    fn one_image_arg() {
        let a = args(&["log.bin"]).unwrap();
        assert_eq!((a.image, a.out), (PathBuf::from("log.bin"), None));
        assert!(args(&[]).is_err());
        assert!(args(&["a.bin", "b.bin"]).is_err());
    }

    #[test]
    fn out_dir_either_side() {
        let want = Args {
            image: "log.bin".into(),
            out: Some("out".into()),
        };
        assert_eq!(args(&["log.bin", "-o", "out"]).unwrap(), want);
        assert_eq!(args(&["-o", "out", "log.bin"]).unwrap(), want);
    }

    #[test]
    fn out_needs_dir_and_image() {
        assert!(args(&["log.bin", "-o"]).is_err());
        assert!(args(&["-o", "out"]).is_err());
    }

    #[test]
    fn fw_version_stops_at_padding() {
        let h = Header {
            fw_version: *b"6d6bc14\0",
            ..Header::default()
        };
        assert_eq!(fw_version(&h), "6d6bc14");
    }

    #[test]
    fn fw_version_full_width() {
        let h = Header {
            fw_version: *b"6d6bc14+",
            ..Header::default()
        };
        assert_eq!(fw_version(&h), "6d6bc14+");
    }
}
