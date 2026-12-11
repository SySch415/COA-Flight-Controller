//! Hardware-independent code shared by the firmware and host tools.
//! Nothing in here may touch registers or peripherals.

#![cfg_attr(not(test), no_std)] // applies no_std when build is not in test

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

#[cfg(test)]
mod tests {
    use super::*;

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
