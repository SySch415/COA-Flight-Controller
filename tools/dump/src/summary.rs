//! Per-session summary and the pass/fail verdict.

use std::ops::RangeInclusive;

use crate::session::{Gap, Report, Session, Stream};

/// Crit 8: baro rate within M-7.
const BARO_HZ: RangeInclusive<f64> = 20.0..=100.0;
/// RCC_CSR reset flags (bit, name).
const RESET_FLAGS: [(u32, &str); 7] = [
    (25, "BOR"),
    (26, "PIN"),
    (27, "POR"),
    (28, "SFT"),
    (29, "IWDG"),
    (30, "WWDG"),
    (31, "LPWR"),
];
const GAPS_SHOWN: usize = 5;

fn rate(s: &Stream) -> Option<f64> {
    (s.count >= 2 && s.last_t > s.first_t)
        .then(|| (s.count - 1) as f64 * 1e6 / (s.last_t - s.first_t) as f64)
}

fn reset_names(flags: u32) -> String {
    let names: Vec<&str> = RESET_FLAGS
        .iter()
        .filter(|(bit, _)| flags >> bit & 1 == 1)
        .map(|(_, name)| *name)
        .collect();
    if names.is_empty() {
        "none".into()
    } else {
        names.join("|")
    }
}

fn gap_line(g: &Gap, t0: u64) -> String {
    let n = g.got.wrapping_sub(g.expected);
    let what = if n > u32::MAX / 2 {
        "backwards".to_string()
    } else {
        format!("{n} missing")
    };
    format!(
        "seq {} -> {} ({what}) at {:.3} s",
        g.expected.wrapping_sub(1),
        g.got,
        g.t_us.saturating_sub(t0) as f64 / 1e6
    )
}

fn session_failures(n: usize, s: &Session) -> Vec<String> {
    let mut f = Vec::new();
    for (name, st) in [("imu", &s.imu), ("baro", &s.baro)] {
        if !st.gaps.is_empty() {
            f.push(format!("s{n} {name} seq gaps {}", st.gaps.len()));
        }
        if st.t_bad > 0 {
            f.push(format!("s{n} {name} t_us not increasing {}", st.t_bad));
        }
    }
    if !s.holes.is_empty() {
        f.push(format!("s{n} holes {}", s.holes.len()));
    }
    if !s.torn.is_empty() && !s.torn_ok {
        f.push(format!("s{n} torn pages {}", s.torn.len()));
    }
    if s.stop_seq_bad {
        f.push(format!("s{n} STOP seq != last IMU seq"));
    }
    if let Some(hz) = rate(&s.baro)
        && !BARO_HZ.contains(&hz)
    {
        f.push(format!("s{n} baro rate {hz:.1} Hz"));
    }
    f
}

/// Reasons the log fails crit 2/3/6/8; empty = pass.
pub fn failures(r: &Report) -> Vec<String> {
    let mut f = Vec::new();
    if r.sessions.is_empty() {
        f.push("no sessions".into());
    }
    if r.orphans > 0 {
        f.push(format!("{} items outside a session", r.orphans));
    }
    for (i, s) in r.sessions.iter().enumerate() {
        f.extend(session_failures(i + 1, s));
    }
    f
}

fn print_stream(name: &str, st: &Stream, t0: u64) {
    let hz = rate(st).map_or("-".into(), |hz| format!("{hz:.1}"));
    println!(
        "    {name:<4} {:>7}  {hz:>6} Hz  gaps {}  t_bad {}",
        st.count,
        st.gaps.len(),
        st.t_bad
    );
    for g in st.gaps.iter().take(GAPS_SHOWN) {
        println!("         {}", gap_line(g, t0));
    }
    if st.gaps.len() > GAPS_SHOWN {
        println!("         … {} more", st.gaps.len() - GAPS_SHOWN);
    }
}

pub fn print_sessions(r: &Report) {
    for (i, s) in r.sessions.iter().enumerate() {
        let main = if s.imu.count > 0 { &s.imu } else { &s.baro };
        let t0 = main.first_t;
        println!(
            "\ns{}  {}  {:.1} s  {}  reset {}",
            i + 1,
            if s.ok() { "ok" } else { "FAIL" },
            (main.last_t - main.first_t) as f64 / 1e6,
            if s.stopped { "stopped" } else { "no STOP" },
            reset_names(s.reset_flags)
        );
        print_stream("imu", &s.imu, t0);
        print_stream("baro", &s.baro, t0);
        println!("    torn {}  holes {}", s.torn.len(), s.holes.len());
        for (page, cause) in &s.torn {
            let note = if s.torn_ok {
                " (last page of unstopped session: allowed)"
            } else {
                ""
            };
            println!("         torn page {page}: {cause:?}{note}");
        }
        for page in s.holes.iter().take(GAPS_SHOWN) {
            println!("         hole page {page}");
        }
    }
}

/// Prints PASS or FAIL with reasons; true on pass.
pub fn verdict(r: &Report) -> bool {
    let f = failures(r);
    if f.is_empty() {
        println!("\nPASS  {} session(s)", r.sessions.len());
    } else {
        println!("\nFAIL");
        for reason in &f {
            println!("    {reason}");
        }
    }
    f.is_empty()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::session::split;
    use crate::walk::Item;
    use common::log::{EVENT_START, Record};

    fn imu(seq: u32) -> Item {
        Item::Rec(Record::Imu {
            seq,
            t_us: seq * 1000,
            gyro: [0; 3],
            accel: [0; 3],
        })
    }

    fn baro(seq: u32, t_us: u32) -> Item {
        Item::Rec(Record::Baro {
            seq,
            t_us,
            pressure: 0,
            temp: 0,
        })
    }

    fn start() -> Item {
        Item::Rec(Record::Event {
            seq: 0,
            t_us: 0,
            code: EVENT_START,
            arg: 0,
        })
    }

    /// START, 100 IMU at 1 kHz, `n` baro records `dt_us` apart (rate = 1e6 / dt_us).
    fn log_baro(n: u32, dt_us: u32) -> Vec<Item> {
        let mut items = vec![start()];
        items.extend((1..=100).map(imu));
        items.extend((0..n).map(|i| baro(i, 1000 + i * dt_us)));
        items
    }

    fn clean() -> Vec<Item> {
        log_baro(5, 20_000)
    }

    #[test]
    fn clean_log_passes() {
        assert!(failures(&split(&clean())).is_empty());
    }

    #[test]
    fn baro_rate_out_of_range() {
        assert_eq!(
            failures(&split(&log_baro(3, 100_000))),
            ["s1 baro rate 10.0 Hz"]
        );
        assert_eq!(
            failures(&split(&log_baro(20, 5_000))),
            ["s1 baro rate 200.0 Hz"]
        );
        assert!(failures(&split(&log_baro(3, 50_000))).is_empty());
    }

    #[test]
    fn no_sessions_fails() {
        assert_eq!(failures(&split(&[])), ["no sessions"]);
    }

    #[test]
    fn orphans_fail() {
        let mut items = vec![imu(1)];
        items.extend(clean());
        assert_eq!(failures(&split(&items)), ["1 items outside a session"]);
    }

    #[test]
    fn imu_gap_fails() {
        let mut items = clean();
        items.remove(50);
        assert_eq!(failures(&split(&items)), ["s1 imu seq gaps 1"]);
    }

    #[test]
    fn failing_session_always_has_a_reason() {
        let mut gap = clean();
        gap.remove(50);
        let mut hole = clean();
        hole.insert(50, Item::Hole { page: 4 });
        for items in [gap, hole] {
            let r = split(&items);
            assert!(!r.sessions[0].ok());
            assert!(!session_failures(1, &r.sessions[0]).is_empty());
        }
    }

    #[test]
    fn reset_flag_names() {
        assert_eq!(reset_names(0x1400_0000), "PIN|SFT");
        assert_eq!(reset_names(0), "none");
        assert_eq!(reset_names(0xFE00_0000), "BOR|PIN|POR|SFT|IWDG|WWDG|LPWR");
    }

    #[test]
    fn gap_lines() {
        let g = Gap {
            expected: 1204,
            got: 1207,
            t_us: 12_345_000,
        };
        assert_eq!(gap_line(&g, 0), "seq 1203 -> 1207 (3 missing) at 12.345 s");
        let back = Gap {
            expected: 11,
            got: 3,
            t_us: 2_000_000,
        };
        assert_eq!(
            gap_line(&back, 1_000_000),
            "seq 10 -> 3 (backwards) at 1.000 s"
        );
    }
}
