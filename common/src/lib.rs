//! Hardware-independent code shared by the firmware and host tools.
//! Nothing in here may touch registers or peripherals; drivers go through embedded-hal traits.

#![cfg_attr(not(test), no_std)] // applies no_std when build is not in test

pub mod bmp581;
pub mod log;
pub mod packet;
pub mod w25q;

/// One raw IMU sample, as read from the LSM6DSV320X output registers.
/// Values are left as raw counts; scaling to dps / g happens elsewhere so the
/// log keeps exactly what the sensor produced.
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

impl ImuSample {
    /// Number of samples missing between `prev` and `self`.
    /// `wrapping_sub` keeps this correct when `seq` rolls over at u32::MAX.
    pub fn gap_since(&self, prev: &ImuSample) -> u32 {
        self.seq.wrapping_sub(prev.seq).wrapping_sub(1)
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

    fn s(seq: u32) -> ImuSample {
        ImuSample {
            seq,
            ..Default::default()
        }
    }

    #[test]
    fn consecutive_samples_have_no_gap() {
        assert_eq!(s(11).gap_since(&s(10)), 0);
    }

    #[test]
    fn gap_counts_missing_samples() {
        assert_eq!(s(13).gap_since(&s(10)), 2);
    }

    #[test]
    fn gap_survives_wraparound() {
        assert_eq!(s(0).gap_since(&s(u32::MAX)), 0);
    }
}
