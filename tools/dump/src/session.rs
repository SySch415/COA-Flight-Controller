use std::ops::Range;

use common::log::{EVENT_START, EVENT_STOP, Record};

use crate::walk::{Cause, Item};

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Report {
    pub sessions: Vec<Session>,
    pub orphans: usize,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Session {
    pub items: Range<usize>,
    pub start_seq: u32,
    pub stop_seq_bad: bool,
    pub reset_flags: u32,
    pub stopped: bool,
    pub imu: Stream,
    pub baro: Stream,
    pub torn: Vec<(u32, Cause)>,
    pub torn_ok: bool,
    pub holes: Vec<u32>,
    rec_after_torn: bool,
}

impl Session {
    fn new(start: usize, reset_flag: u32, start_seq: u32) -> Self {
        Self {
            items: start..start,
            start_seq,
            stop_seq_bad: false,
            reset_flags: reset_flag,
            stopped: false,
            imu: Stream::default(),
            baro: Stream::default(),
            torn: Vec::new(),
            torn_ok: false,
            holes: Vec::new(),
            rec_after_torn: false,
        }
    }
    fn close(mut self, end: usize, stopped: bool) -> Self {
        self.stopped = stopped;
        self.items.end = end;
        self.torn_ok = !stopped && self.torn.len() == 1 && !self.rec_after_torn;
        self
    }

    /// Crit 2/3/6: continuity, no holes, torn only as the last page of an unstopped session.
    pub fn ok(&self) -> bool {
        let stream_ok = |s: &Stream| s.gaps.is_empty() && s.t_bad == 0;
        stream_ok(&self.imu)
            && stream_ok(&self.baro)
            && self.holes.is_empty()
            && (self.torn.is_empty() || self.torn_ok)
            && !self.stop_seq_bad
    }
}

#[derive(Default, Clone, Debug, PartialEq, Eq)]
pub struct Stream {
    pub count: u32,
    pub gaps: Vec<Gap>,
    pub t_bad: u32,
    pub first_t: u64,
    pub last_t: u64,
    prev: Option<(u32, u32)>,
}

impl Stream {
    pub fn push(&mut self, seq: u32, t: u32) {
        self.count += 1;
        match self.prev {
            None => {
                self.last_t = t as u64;
                self.first_t = self.last_t;
            }
            Some((ps, pt)) => {
                let dt = t.wrapping_sub(pt);
                if dt == 0 || dt > u32::MAX / 2 {
                    self.t_bad += 1;
                } else {
                    self.last_t += dt as u64;
                }

                if seq != ps.wrapping_add(1) {
                    self.gaps.push(Gap {
                        expected: ps.wrapping_add(1),
                        got: seq,
                        t_us: self.last_t,
                    });
                }
            }
        }
        self.prev = Some((seq, t));
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Gap {
    pub expected: u32,
    pub got: u32,
    pub t_us: u64,
}

pub fn split(items: &[Item]) -> Report {
    let mut sessions = Vec::new();
    let mut orphans = 0;
    let mut current: Option<Session> = None;

    for (i, item) in items.iter().enumerate() {
        if let Some(session) = current.as_mut()
            && let Item::Rec(rec) = item
            && !matches!(
                rec,
                Record::Event {
                    code: EVENT_START,
                    ..
                }
            )
            && !session.torn.is_empty()
        {
            session.rec_after_torn = true;
        }
        match item {
            Item::Rec(Record::Event {
                code: EVENT_START,
                seq,
                arg,
                ..
            }) => {
                if let Some(session) = current.take() {
                    sessions.push(session.close(i, false));
                }
                current = Some(Session::new(i, *arg, *seq));
            }
            Item::Rec(Record::Imu { seq, t_us, .. }) => {
                if let Some(session) = current.as_mut() {
                    let expected = session.start_seq.wrapping_add(1);
                    if session.imu.count == 0 && session.start_seq != 0 && *seq != expected {
                        session.imu.gaps.push(Gap {
                            expected,
                            got: *seq,
                            t_us: *t_us as u64,
                        });
                    }
                    session.imu.push(*seq, *t_us);
                } else {
                    orphans += 1;
                }
            }
            Item::Rec(Record::Baro { seq, t_us, .. }) => {
                if let Some(session) = current.as_mut() {
                    session.baro.push(*seq, *t_us);
                } else {
                    orphans += 1;
                }
            }
            Item::Rec(Record::Event {
                code: EVENT_STOP,
                seq,
                ..
            }) => {
                if let Some(mut session) = current.take() {
                    let last = session.imu.prev.map_or(session.start_seq, |(last, _)| last);
                    session.stop_seq_bad = *seq != last;
                    sessions.push(session.close(i + 1, true));
                } else {
                    orphans += 1;
                }
            }
            Item::Torn { page, cause } => {
                if let Some(session) = current.as_mut() {
                    session.torn.push((*page, *cause));
                } else {
                    orphans += 1;
                }
            }
            Item::Hole { page } => {
                if let Some(session) = current.as_mut() {
                    session.holes.push(*page);
                } else {
                    orphans += 1;
                }
            }
            _ => {
                if current.is_none() {
                    orphans += 1
                };
            }
        }
    }
    if let Some(session) = current.take() {
        sessions.push(session.close(items.len(), false));
    }
    Report { sessions, orphans }
}

#[cfg(test)]
mod tests {
    use super::*;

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

    fn stream(pushes: &[(u32, u32)]) -> Stream {
        let mut s = Stream::default();
        for &(seq, t) in pushes {
            s.push(seq, t);
        }
        s
    }

    fn start(seq: u32, flags: u32) -> Item {
        Item::Rec(Record::Event {
            seq,
            t_us: seq * 1000,
            code: EVENT_START,
            arg: flags,
        })
    }

    fn stop(seq: u32) -> Item {
        Item::Rec(Record::Event {
            seq,
            t_us: seq * 1000,
            code: EVENT_STOP,
            arg: 0,
        })
    }

    const TORN: Item = Item::Torn {
        page: 9,
        cause: Cause::Record(common::log::Error::Crc),
    };

    fn ranges(r: &Report) -> Vec<Range<usize>> {
        r.sessions.iter().map(|s| s.items.clone()).collect()
    }

    #[test]
    fn splits_on_start() {
        let r = split(&[start(0, 0), imu(1), imu(2), start(0, 0), imu(1)]);
        assert_eq!(ranges(&r), [0..3, 3..5]);
        assert_eq!(r.orphans, 0);
    }

    #[test]
    fn records_before_first_start_are_orphans() {
        let r = split(&[imu(7), start(0, 0), imu(1)]);
        assert_eq!(r.sessions.len(), 1);
        assert_eq!(r.sessions[0].items, 1..3);
        assert_eq!(r.orphans, 1);
    }

    #[test]
    fn start_arg_is_reset_flags() {
        let r = split(&[start(0, 0x0C), start(0, 0x40)]);
        let flags: Vec<u32> = r.sessions.iter().map(|s| s.reset_flags).collect();
        assert_eq!(flags, [0x0C, 0x40]);
        assert_eq!(ranges(&r), [0..1, 1..2]);
    }

    #[test]
    fn empty() {
        let r = split(&[]);
        assert!(r.sessions.is_empty());
        assert_eq!(r.orphans, 0);
    }

    #[test]
    fn no_start_all_orphans() {
        let r = split(&[imu(1), imu(2)]);
        assert!(r.sessions.is_empty());
        assert_eq!(r.orphans, 2);
    }

    #[test]
    fn first_sets_times() {
        let s = stream(&[(5, 1000)]);
        assert_eq!((s.count, s.first_t, s.last_t), (1, 1000, 1000));
        assert!(s.gaps.is_empty());
    }

    #[test]
    fn consecutive_ok() {
        let s = stream(&[(1, 1000), (2, 2000), (3, 3000)]);
        assert_eq!((s.count, s.last_t, s.t_bad), (3, 3000, 0));
        assert!(s.gaps.is_empty());
    }

    #[test]
    fn seq_gap() {
        let s = stream(&[(1, 1000), (2, 2000), (5, 5000)]);
        assert_eq!(
            s.gaps,
            [Gap {
                expected: 3,
                got: 5,
                t_us: 5000
            }]
        );
    }

    #[test]
    fn seq_backwards() {
        let s = stream(&[(10, 1000), (3, 2000)]);
        assert_eq!(
            s.gaps,
            [Gap {
                expected: 11,
                got: 3,
                t_us: 2000
            }]
        );
    }

    #[test]
    fn seq_wraps() {
        let s = stream(&[(u32::MAX, 1000), (0, 2000)]);
        assert!(s.gaps.is_empty());
    }

    #[test]
    fn t_wraps() {
        let s = stream(&[(1, u32::MAX - 500), (2, 500)]);
        assert_eq!(s.t_bad, 0);
        assert_eq!(s.last_t - s.first_t, 1001);
    }

    #[test]
    fn t_equal() {
        let s = stream(&[(1, 1000), (2, 1000)]);
        assert_eq!((s.t_bad, s.last_t), (1, 1000));
    }

    #[test]
    fn t_backwards() {
        let s = stream(&[(1, 1000), (2, 500)]);
        assert_eq!((s.t_bad, s.last_t), (1, 1000));
    }

    #[test]
    fn follows_after_bad_t() {
        let s = stream(&[(1, 1000), (2, 500), (3, 1500)]);
        assert_eq!((s.t_bad, s.last_t), (1, 2000));
    }

    #[test]
    fn streams_are_separate() {
        let r = split(&[start(0, 0), imu(1), baro(1, 1500), imu(2), baro(2, 2500)]);
        let s = &r.sessions[0];
        assert_eq!((s.imu.count, s.baro.count), (2, 2));
        assert!(s.imu.gaps.is_empty() && s.baro.gaps.is_empty());
    }

    #[test]
    fn orphan_not_in_stream() {
        let r = split(&[imu(1), start(0, 0), imu(2)]);
        assert_eq!(r.orphans, 1);
        assert_eq!(r.sessions[0].imu.count, 1);
    }

    #[test]
    fn stop_closes_session() {
        let r = split(&[start(4, 0), imu(5), imu(6), stop(6)]);
        assert_eq!(r.sessions.len(), 1);
        let s = &r.sessions[0];
        assert_eq!(s.items, 0..4);
        assert!(s.stopped && s.ok());
    }

    #[test]
    fn after_stop_is_orphan() {
        let r = split(&[start(0, 0), imu(1), stop(1), imu(2)]);
        assert_eq!(r.orphans, 1);
        assert!(r.sessions[0].ok());
    }

    #[test]
    fn start_anchor() {
        assert!(split(&[start(5, 0), imu(6)]).sessions[0].ok());
        let r = split(&[start(5, 0), imu(8)]);
        assert_eq!(
            r.sessions[0].imu.gaps,
            [Gap {
                expected: 6,
                got: 8,
                t_us: 8000
            }]
        );
        assert!(!r.sessions[0].ok());
    }

    #[test]
    fn start_seq_zero_no_anchor() {
        assert!(split(&[start(0, 0), imu(42)]).sessions[0].ok());
    }

    #[test]
    fn stop_anchor_bad() {
        let s = &split(&[start(0, 0), imu(1), imu(2), stop(5)]).sessions[0];
        assert!(s.stop_seq_bad && !s.ok());
    }

    #[test]
    fn stop_without_imu_uses_start_seq() {
        assert!(split(&[start(3, 0), stop(3)]).sessions[0].ok());
    }

    #[test]
    fn torn_at_end_unstopped_ok() {
        let r = split(&[start(0, 0), imu(1), TORN, start(0, 0), imu(1)]);
        let s = &r.sessions[0];
        assert!(s.torn_ok && s.ok());
        assert_eq!(s.torn, [(9, Cause::Record(common::log::Error::Crc))]);
    }

    #[test]
    fn torn_at_end_of_image_ok() {
        assert!(split(&[start(0, 0), imu(1), TORN]).sessions[0].ok());
    }

    #[test]
    fn torn_then_rec_fails() {
        assert!(!split(&[start(0, 0), imu(1), TORN, imu(2)]).sessions[0].ok());
    }

    #[test]
    fn torn_then_stop_fails() {
        assert!(!split(&[start(0, 0), imu(1), TORN, stop(1)]).sessions[0].ok());
    }

    #[test]
    fn two_torn_fails() {
        assert!(!split(&[start(0, 0), imu(1), TORN, TORN]).sessions[0].ok());
    }

    #[test]
    fn hole_fails() {
        let r = split(&[start(0, 0), imu(1), Item::Hole { page: 3 }, imu(2)]);
        assert_eq!(r.sessions[0].holes, [3]);
        assert!(!r.sessions[0].ok());
    }

    #[test]
    fn torn_or_hole_outside_session_is_orphan() {
        let r = split(&[TORN, Item::Hole { page: 2 }, start(0, 0), imu(1)]);
        assert_eq!(r.orphans, 2);
        assert!(r.sessions[0].ok());
    }
}
