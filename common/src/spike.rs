//! Single-sample IMU outlier detector, for bench diagnostics of the 1-bit
//! shift. Real flight dynamics can trip it; do not use it to reject data.

use crate::ImuSample;

/// Accel jump that counts: 1000 LSB ≈ 0.49 g at ±16 g.
pub const ACCEL_JUMP: i32 = 1000;
/// Gyro jump that counts: 200 LSB ≈ 14 dps at ±2000 dps.
pub const GYRO_JUMP: i32 = 200;

/// Flags a sample that jumps away from both neighbours on at least one
/// axis. Decides one sample late: the push of sample n+1 reports sample n.
#[derive(Clone, Copy, Debug, Default)]
pub struct SpikeDetector {
    prev: Option<ImuSample>,
    cur: Option<ImuSample>,
}

impl SpikeDetector {
    pub const fn new() -> Self {
        Self {
            prev: None,
            cur: None,
        }
    }

    /// Feed the next sample. Returns the seq of the previous sample if it
    /// was a spike. A seq gap on either side means no verdict for it.
    pub fn push(&mut self, next: ImuSample) -> Option<u32> {
        let verdict = match (self.prev, self.cur) {
            (Some(p), Some(c))
                if c.seq == p.seq.wrapping_add(1)
                    && next.seq == c.seq.wrapping_add(1)
                    && is_spike(&p, &c, &next) =>
            {
                Some(c.seq)
            }
            _ => None,
        };
        self.prev = self.cur;
        self.cur = Some(next);
        verdict
    }
}

fn is_spike(p: &ImuSample, c: &ImuSample, n: &ImuSample) -> bool {
    let gyro = (0..3).any(|i| away_and_back(p.gyro[i], c.gyro[i], n.gyro[i], GYRO_JUMP));
    let accel = (0..3).any(|i| away_and_back(p.accel[i], c.accel[i], n.accel[i], ACCEL_JUMP));
    gyro || accel
}

/// `c` is more than `limit` from both neighbours, on the same side of both.
fn away_and_back(p: i16, c: i16, n: i16, limit: i32) -> bool {
    let up = c as i32 - p as i32;
    let down = c as i32 - n as i32;
    up.abs() > limit && down.abs() > limit && (up > 0) == (down > 0)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn s(seq: u32, gyro: [i16; 3], accel: [i16; 3]) -> ImuSample {
        ImuSample {
            seq,
            gyro,
            accel,
            ..Default::default()
        }
    }

    const G0: [i16; 3] = [2, -2, -4];
    const A0: [i16; 3] = [10, -18, 2035];

    fn run(samples: &[ImuSample]) -> Option<u32> {
        let mut d = SpikeDetector::new();
        samples.iter().filter_map(|x| d.push(*x)).next()
    }

    #[test]
    fn steady_is_not_a_spike() {
        assert_eq!(run(&[s(1, G0, A0), s(2, G0, A0), s(3, G0, A0)]), None);
    }

    #[test]
    fn full2_accel_spike_is_found() {
        // full2 seq 5974604: az 2031 → 3810 → 2032
        let spike = s(5974604, [1, -1, -3], [6, -23, 3810]);
        let samples = [
            s(5974603, [2, -4, -3], [8, -22, 2031]),
            spike,
            s(5974605, [3, -2, -5], [9, -18, 2032]),
        ];
        assert_eq!(run(&samples), Some(5974604));
    }

    #[test]
    fn full2_gyro_spike_is_found() {
        // full2 seq 5689581: gz -4 → -260 → -4
        let samples = [
            s(5689580, [2, -2, -4], [11, -17, 2032]),
            s(5689581, [2, -2, -260], [264, -41, 3814]),
            s(5689582, [3, -3, -4], [6, -19, 2037]),
        ];
        assert_eq!(run(&samples), Some(5689581));
    }

    #[test]
    fn step_is_not_a_spike() {
        let high = [10, -18, 4000];
        assert_eq!(run(&[s(1, G0, A0), s(2, G0, high), s(3, G0, high)]), None);
    }

    #[test]
    fn steep_ramp_is_not_a_spike() {
        let a = |z| [10, -18, z];
        let samples = [s(1, G0, a(0)), s(2, G0, a(1500)), s(3, G0, a(3000))];
        assert_eq!(run(&samples), None);
    }

    #[test]
    fn jump_at_limit_is_not_a_spike() {
        let z = |v| [10, -18, v];
        let samples = [s(1, G0, z(2000)), s(2, G0, z(3000)), s(3, G0, z(2000))];
        assert_eq!(run(&samples), None);
    }

    #[test]
    fn seq_gap_gives_no_verdict() {
        let spike = [10, -18, 3810];
        assert_eq!(run(&[s(1, G0, A0), s(2, G0, spike), s(4, G0, A0)]), None);
        assert_eq!(run(&[s(1, G0, A0), s(3, G0, spike), s(4, G0, A0)]), None);
    }

    #[test]
    fn seq_wrap_is_consecutive() {
        let spike = [10, -18, 3810];
        let samples = [s(u32::MAX, G0, A0), s(0, G0, spike), s(1, G0, A0)];
        assert_eq!(run(&samples), Some(0));
    }

    #[test]
    fn first_two_pushes_give_no_verdict() {
        let mut d = SpikeDetector::new();
        assert_eq!(d.push(s(1, G0, A0)), None);
        assert_eq!(d.push(s(2, G0, A0)), None);
    }

    #[test]
    fn extreme_values_do_not_overflow() {
        let hi = [i16::MAX; 3];
        let lo = [i16::MIN; 3];
        assert_eq!(run(&[s(1, lo, lo), s(2, hi, hi), s(3, lo, lo)]), Some(2));
    }
}
