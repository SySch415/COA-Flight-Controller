//! Hardware-independent code shared by the firmware and host tools.
//! Nothing in here may touch registers or peripherals; drivers go through embedded-hal traits.

#![cfg_attr(not(test), no_std)] // applies no_std when build is not in test

use core::sync::atomic::{AtomicU32, Ordering};

pub mod attitude;
pub mod bmp581;
pub mod log;
pub mod packet;
pub mod spike;
pub mod w25q;

/// One raw IMU sample, as read from the LSM6DSV320X output registers.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ImuSample {
    /// Increments by 1 per INT1 edge; a gap means a failed read.
    pub seq: u32,
    /// MCU time the IMU task woke (~2 µs after INT1), µs since boot.
    pub t_us: u64,
    /// Die temperature, raw counts (256 LSB/°C, 0 = 25 °C).
    pub temp: i16,
    /// Gyro X/Y/Z, raw counts.
    pub gyro: [i16; 3],
    /// Low-g accel X/Y/Z, raw counts.
    pub accel: [i16; 3],
}

impl Sequenced for ImuSample {
    fn seq(&self) -> u32 {
        self.seq
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct BaroSample {
    /// increments per baro_int edge
    pub seq: u32,
    pub t_us: u64,
    // raw pressure and temp data
    pub raw: bmp581::Raw,
}

impl Sequenced for BaroSample {
    fn seq(&self) -> u32 {
        self.seq
    }
}

/// Nominal IMU output data rate, Hz.
pub const ODR_NOMINAL_HZ: f32 = 960.0;

/// Real ODR of this IMU: nominal corrected by INTERNAL_FREQ_FINE (0.13 % per LSB).
pub fn odr_hz(freq_fine: i8) -> f32 {
    ODR_NOMINAL_HZ * (1.0 + 0.0013 * freq_fine as f32)
}

/// Sample period for `freq_fine`, rounded to the nearest µs.
pub fn period_us(freq_fine: i8) -> u32 {
    (1_000_000.0 / odr_hz(freq_fine) + 0.5) as u32
}

/// True if `dt_us` between two samples means at least one sample is missing
/// (more than 1.5 periods).
pub fn is_gap(dt_us: u32, period_us: u32) -> bool {
    // dt > 1.5 * period, in integers: 2 * dt > 3 * period.
    2 * dt_us as u64 > 3 * period_us as u64
}

pub struct WakeStats {
    pub gaps: AtomicU32,
    pub dt_us_max: AtomicU32,
    pub dt_us_min: AtomicU32,
}

impl Default for WakeStats {
    fn default() -> Self {
        Self::new()
    }
}

impl WakeStats {
    pub const fn new() -> Self {
        Self {
            gaps: AtomicU32::new(0),
            dt_us_max: AtomicU32::new(0),
            dt_us_min: AtomicU32::new(u32::MAX),
        }
    }

    pub fn record(&self, prev_us: &mut Option<u64>, now_us: u64, period_us: u32) {
        if let Some(prev) = *prev_us {
            let dt_us = (now_us - prev) as u32;
            self.dt_us_max.fetch_max(dt_us, Ordering::Relaxed);
            self.dt_us_min.fetch_min(dt_us, Ordering::Relaxed);
            if is_gap(dt_us, period_us) {
                self.gaps.fetch_add(1, Ordering::Relaxed);
            }
        }
        *prev_us = Some(now_us);
    }
}

/// Per-channel counters. Producer: `record_send`; consumer: `record_recv`.
pub struct QueueStats {
    /// Samples lost to a full channel.
    pub drops: AtomicU32,
    /// Most samples queued at once.
    pub hwm: AtomicU32,
    /// Samples missing in the received seq.
    pub gaps: AtomicU32,
}

impl Default for QueueStats {
    fn default() -> Self {
        Self::new()
    }
}

impl QueueStats {
    pub const fn new() -> Self {
        Self {
            drops: AtomicU32::new(0),
            hwm: AtomicU32::new(0),
            gaps: AtomicU32::new(0),
        }
    }

    /// `len`: channel length right after the send.
    pub fn record_send(&self, sent: bool, len: usize) {
        if sent {
            self.hwm.fetch_max(len as u32, Ordering::Relaxed);
        } else {
            self.drops.fetch_add(1, Ordering::Relaxed);
        }
    }

    pub fn record_recv<T: Sequenced + Copy>(&self, prev: &mut Option<T>, sample: &T) {
        if let Some(p) = prev {
            self.gaps.fetch_add(sample.gap_since(p), Ordering::Relaxed);
        }
        *prev = Some(*sample);
    }
}

pub trait Sequenced {
    fn seq(&self) -> u32;

    fn gap_since(&self, prev: &Self) -> u32 {
        self.seq().wrapping_sub(prev.seq()).wrapping_sub(1)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn period_nominal() {
        assert_eq!(period_us(0), 1042); // 1041.67
    }

    #[test]
    fn period_breadboard_unit() {
        assert_eq!(period_us(-12), 1058); // 945.02 Hz -> 1058.17
    }

    #[test]
    fn normal_jitter_is_not_a_gap() {
        assert!(!is_gap(1058, 1058));
        assert!(!is_gap(1587, 1058)); // just under 1.5 periods
    }

    #[test]
    fn one_missed_sample_is_a_gap() {
        assert!(is_gap(2116, 1058));
    }

    #[test]
    fn first_wake_sets_prev_only() {
        let w = WakeStats::new();
        let mut prev = None;
        w.record(&mut prev, 5000, 1000);
        assert_eq!(prev, Some(5000));
        assert_eq!(w.gaps.load(Ordering::Relaxed), 0);
        assert_eq!(w.dt_us_max.load(Ordering::Relaxed), 0);
        assert_eq!(w.dt_us_min.load(Ordering::Relaxed), u32::MAX);
    }

    #[test]
    fn normal_wake_sets_min_max() {
        let w = WakeStats::new();
        let mut prev = Some(5000);
        w.record(&mut prev, 6000, 1000);
        assert_eq!(prev, Some(6000));
        assert_eq!(w.gaps.load(Ordering::Relaxed), 0);
        assert_eq!(w.dt_us_max.load(Ordering::Relaxed), 1000);
        assert_eq!(w.dt_us_min.load(Ordering::Relaxed), 1000);
    }

    #[test]
    fn missed_wake_counts_gap() {
        let w = WakeStats::new();
        let mut prev = Some(0);
        w.record(&mut prev, 2000, 1000);
        assert_eq!(w.gaps.load(Ordering::Relaxed), 1);
    }

    #[test]
    fn min_max_track_extremes() {
        let w = WakeStats::new();
        let mut prev = None;
        for t in [0, 1000, 1900, 3100, 4100] {
            w.record(&mut prev, t, 1000);
        }
        assert_eq!(w.dt_us_min.load(Ordering::Relaxed), 900);
        assert_eq!(w.dt_us_max.load(Ordering::Relaxed), 1200);
        assert_eq!(w.gaps.load(Ordering::Relaxed), 0);
    }

    fn check_gaps<T: Sequenced>(make: impl Fn(u32) -> T) {
        assert_eq!(make(11).gap_since(&make(10)), 0);
        assert_eq!(make(13).gap_since(&make(10)), 2);
        assert_eq!(make(0).gap_since(&make(u32::MAX)), 0);
    }

    #[test]
    fn imu_gaps() {
        check_gaps(|seq| ImuSample {
            seq,
            ..Default::default()
        });
    }

    #[test]
    fn baro_gaps() {
        check_gaps(|seq| BaroSample {
            seq,
            ..Default::default()
        });
    }

    fn load(a: &AtomicU32) -> u32 {
        a.load(Ordering::Relaxed)
    }

    #[test]
    fn send_tracks_high_water_mark() {
        let q = QueueStats::new();
        q.record_send(true, 3);
        q.record_send(true, 7);
        q.record_send(true, 2);
        assert_eq!(load(&q.hwm), 7);
        assert_eq!(load(&q.drops), 0);
    }

    #[test]
    fn failed_send_counts_drop_not_hwm() {
        let q = QueueStats::new();
        q.record_send(true, 4);
        q.record_send(false, 64);
        q.record_send(false, 64);
        assert_eq!(load(&q.drops), 2);
        assert_eq!(load(&q.hwm), 4);
    }

    #[test]
    fn recv_counts_missing_samples() {
        let q = QueueStats::new();
        let mut prev = None;
        for seq in [5, 6, 9, 10] {
            q.record_recv(
                &mut prev,
                &BaroSample {
                    seq,
                    ..Default::default()
                },
            );
        }
        assert_eq!(load(&q.gaps), 2);
        assert_eq!(prev.map(|s| s.seq), Some(10));
    }

    #[test]
    fn first_recv_sets_prev_only() {
        let q = QueueStats::new();
        let mut prev = None;
        q.record_recv(
            &mut prev,
            &ImuSample {
                seq: 1000,
                ..Default::default()
            },
        );
        assert_eq!(load(&q.gaps), 0);
        assert!(prev.is_some());
    }
}
