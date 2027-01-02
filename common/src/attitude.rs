//! Strapdown attitude (M3 step 2).
//! Nav frame: level, z up; horizontal axes follow the pad heading
//! Body frame: the IMU axes. `q` rotates body vectors into the nav frame: `v_nav = q * v_body`.

use core::f32::consts::PI;

use nalgebra::{Quaternion, Unit, UnitQuaternion, Vector3};

use crate::ImuSample;

/// ±2000 dps: 70 mdps/LSB (LSM6DSV320X DS, Table 3).
pub const GYRO_RAD_S_PER_LSB: f32 = 0.070 * PI / 180.0;
/// ±16 g: 0.488 mg/LSB (DS Table 3).
pub const ACCEL_G_PER_LSB: f32 = 0.000_488;

/// Peak-to-peak limits over one pad window, raw counts. full2 static, 2 s windows: gyro 7, accel 14–18 (median).
pub const GYRO_STILL_PP: i32 = 30; // 2.1 dps
pub const ACCEL_STILL_PP: i32 = 100; // 49 mg

pub const GRAVITY_MIN_G: f32 = 0.9;
pub const GRAVITY_MAX_G: f32 = 1.1;

pub fn gyro_rad_s(raw: [i16; 3]) -> Vector3<f32> {
    to_vector(raw) * GYRO_RAD_S_PER_LSB
}

pub fn accel_g(raw: [i16; 3]) -> Vector3<f32> {
    to_vector(raw) * ACCEL_G_PER_LSB
}

fn to_vector(raw: [i16; 3]) -> Vector3<f32> {
    Vector3::new(raw[0] as f32, raw[1] as f32, raw[2] as f32)
}

/// Means over one still window.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PadAverage {
    /// rad/s.
    pub gyro_bias: Vector3<f32>,
    /// g. Points up in the body frame: the pad pushes the board up.
    pub accel: Vector3<f32>,
}

/// Sum and spread of one axis triple over a window.
#[derive(Clone, Copy, Debug)]
struct Window {
    sum: [i64; 3],
    min: [i16; 3],
    max: [i16; 3],
}

impl Window {
    const EMPTY: Self = Self {
        sum: [0; 3],
        min: [i16::MAX; 3],
        max: [i16::MIN; 3],
    };

    /// False once any axis spreads more than `limit` counts.
    fn push(&mut self, v: [i16; 3], limit: i32) -> bool {
        for (i, &x) in v.iter().enumerate() {
            self.sum[i] += x as i64;
            self.min[i] = self.min[i].min(x);
            self.max[i] = self.max[i].max(x);
        }
        (0..3).all(|i| self.max[i] as i32 - self.min[i] as i32 <= limit)
    }

    /// Counts. f64 because the sums pass f32's 2^24 exact-integer limit.
    fn mean(&self, n: u32) -> Vector3<f32> {
        let m = |i: usize| (self.sum[i] as f64 / n as f64) as f32;
        Vector3::new(m(0), m(1), m(2))
    }
}

/// Averages consecutive still samples; motion restarts the window.
#[derive(Clone, Copy, Debug)]
pub struct PadAverager {
    len: u32,
    count: u32,
    gyro: Window,
    accel: Window,
}

impl PadAverager {
    /// `len` samples per window; 0 acts as 1.
    pub const fn new(len: u32) -> Self {
        Self {
            len,
            count: 0,
            gyro: Window::EMPTY,
            accel: Window::EMPTY,
        }
    }

    /// Some at the end of each still window, then starts the next one.
    pub fn push(&mut self, s: &ImuSample) -> Option<PadAverage> {
        let still =
            self.gyro.push(s.gyro, GYRO_STILL_PP) && self.accel.push(s.accel, ACCEL_STILL_PP);
        if !still {
            *self = Self::new(self.len);
            return None;
        }
        self.count += 1;
        if self.count < self.len {
            return None;
        }
        let avg = PadAverage {
            gyro_bias: self.gyro.mean(self.count) * GYRO_RAD_S_PER_LSB,
            accel: self.accel.mean(self.count) * ACCEL_G_PER_LSB,
        };
        *self = Self::new(self.len);
        Some(avg)
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Estimator {
    /// Body to nav.
    q: UnitQuaternion<f32>,
    /// rad/s.
    bias: Vector3<f32>,
}

impl Estimator {
    /// Levels the body frame with the shortest rotation from measured up to nav +z.
    /// None if |accel| is outside GRAVITY_MIN_G..=GRAVITY_MAX_G.
    pub fn align(avg: &PadAverage) -> Option<Self> {
        let g = avg.accel.norm();
        if !(GRAVITY_MIN_G..=GRAVITY_MAX_G).contains(&g) {
            return None;
        }

        let a = avg.accel / g;
        let raw = Quaternion::from_parts(1.0 + a.z, a.cross(&Vector3::z()));
        let q = UnitQuaternion::try_new(raw, 1e-6)
            // Exactly upside down: the axis is undefined
            .unwrap_or_else(|| UnitQuaternion::from_axis_angle(&Vector3::x_axis(), PI));
        Some(Self {
            q,
            bias: avg.gyro_bias,
        })
    }

    pub fn attitude(&self) -> UnitQuaternion<f32> {
        self.q
    }

    pub fn gyro_bias(&self) -> Vector3<f32> {
        self.bias
    }

    /// Angle between a body axis and nav up, rad; 0 = pointing straight up.
    pub fn tilt(&self, axis: &Unit<Vector3<f32>>) -> f32 {
        angle_between(&(self.q * axis.into_inner()), &Vector3::z())
    }
}

/// atan2 form: full precision near 0 and π, where acos loses it.
fn angle_between(a: &Vector3<f32>, b: &Vector3<f32>) -> f32 {
    libm::atan2f(a.cross(b).norm(), a.dot(b))
}

#[cfg(test)]
mod tests {
    use super::*;

    const DEG: f32 = PI / 180.0;

    fn sample(gyro: [i16; 3], accel: [i16; 3]) -> ImuSample {
        ImuSample {
            gyro,
            accel,
            ..Default::default()
        }
    }

    /// Raw accel counts for 1 g along a unit direction.
    fn gravity_counts(dir: Vector3<f32>) -> [i16; 3] {
        let c = dir.normalize() / ACCEL_G_PER_LSB;
        [c.x.round() as i16, c.y.round() as i16, c.z.round() as i16]
    }

    fn aligned(accel: Vector3<f32>) -> Estimator {
        Estimator::align(&PadAverage {
            gyro_bias: Vector3::zeros(),
            accel,
        })
        .unwrap()
    }

    #[test]
    fn scale_matches_datasheet() {
        // 1000 dps = 14286 counts at 70 mdps/LSB.
        let w = gyro_rad_s([14286, 0, -14286]);
        assert!((w.x - 1000.0 * DEG).abs() < 0.001);
        assert!((w.z + 1000.0 * DEG).abs() < 0.001);
        // full2 az mean 2035.6 counts = 0.993 g.
        assert!((accel_g([0, 0, 2036]).z - 0.9936).abs() < 1e-4);
    }

    #[test]
    fn averager_returns_means_after_len() {
        let mut p = PadAverager::new(4);
        let gz = [-3, -4, -5, -4]; // mean -4 counts, full2 gz bias
        let mut out = None;
        for (i, &z) in gz.iter().enumerate() {
            out = p.push(&sample([0, 0, z], [0, 0, 2048]));
            assert_eq!(out.is_some(), i == 3);
        }
        let avg = out.unwrap();
        assert!((avg.gyro_bias.z - -4.0 * GYRO_RAD_S_PER_LSB).abs() < 1e-7);
        assert!((avg.accel.z - 2048.0 * ACCEL_G_PER_LSB).abs() < 1e-6);
    }

    #[test]
    fn averager_starts_next_window() {
        let mut p = PadAverager::new(2);
        let s = sample([0; 3], [0, 0, 2048]);
        let results: Vec<bool> = (0..6).map(|_| p.push(&s).is_some()).collect();
        assert_eq!(results, [false, true, false, true, false, true]);
    }

    #[test]
    fn motion_restarts_window() {
        let mut p = PadAverager::new(3);
        let still = sample([0; 3], [0, 0, 2048]);
        let bumped = sample([GYRO_STILL_PP as i16 + 1, 0, 0], [0, 0, 2048]);
        assert!(p.push(&still).is_none());
        assert!(p.push(&bumped).is_none()); // spread 31 > 30: restart
        assert!(p.push(&still).is_none());
        assert!(p.push(&still).is_none());
        assert!(p.push(&still).is_some()); // 3 still samples after the bump
    }

    #[test]
    fn spread_at_limit_is_still() {
        let mut p = PadAverager::new(2);
        assert!(p.push(&sample([0; 3], [0, 0, 2048])).is_none());
        let edge = sample([0; 3], [0, 0, 2048 + ACCEL_STILL_PP as i16]);
        assert!(p.push(&edge).is_some());
    }

    #[test]
    fn bit_slip_spike_restarts_window() {
        // full2 seq 5974604: az 2031 -> 3810 -> 2032.
        let mut p = PadAverager::new(3);
        assert!(p.push(&sample([0; 3], [0, 0, 2031])).is_none());
        assert!(p.push(&sample([0; 3], [0, 0, 3810])).is_none());
        assert!(p.push(&sample([0; 3], [0, 0, 2032])).is_none());
    }

    #[test]
    fn extreme_counts_do_not_overflow() {
        let mut p = PadAverager::new(100_000);
        let s = sample([i16::MIN; 3], [i16::MAX; 3]);
        let mut out = None;
        for _ in 0..100_000 {
            out = p.push(&s);
        }
        assert!((out.unwrap().accel.x - i16::MAX as f32 * ACCEL_G_PER_LSB).abs() < 1e-3);
    }

    #[test]
    fn level_board_aligns_to_identity() {
        let e = aligned(Vector3::z());
        assert!(e.attitude().angle() < 1e-6);
        assert!(e.tilt(&Vector3::z_axis()) < 1e-6);
    }

    #[test]
    fn measured_up_maps_to_nav_up() {
        let up = Vector3::new(0.3, -0.5, 0.8);
        let e = aligned(up.normalize());
        let nav = e.attitude() * up.normalize();
        assert!((nav - Vector3::z()).norm() < 1e-6);
    }

    #[test]
    fn tilt_matches_known_angles() {
        for deg in [0.001_f32, 0.01, 5.0, 45.0, 90.0, 135.0, 179.0] {
            // Gravity tilted by `deg` in the body x–z plane: the board's z axis is tilted by `deg`.
            let up = Vector3::new(libm::sinf(deg * DEG), 0.0, libm::cosf(deg * DEG));
            let e = aligned(up);
            let err = (e.tilt(&Vector3::z_axis()) - deg * DEG).abs();
            assert!(err < 1e-4 * DEG + 1e-6 * deg * DEG, "{deg}°: err {err}");
        }
    }

    #[test]
    fn nose_along_x_reads_vertical() {
        // Rocket on the pad with the IMU x axis along the nose: accel reads +1 g on x.
        let e = aligned(Vector3::x());
        assert!(e.tilt(&Vector3::x_axis()) < 1e-6);
        assert!((e.tilt(&Vector3::z_axis()) - 90.0 * DEG).abs() < 1e-6);
    }

    #[test]
    fn upside_down_aligns() {
        let e = aligned(-Vector3::z());
        assert!((e.attitude() * -Vector3::z() - Vector3::z()).norm() < 1e-6);
        assert!((e.tilt(&Vector3::z_axis()) - PI).abs() < 1e-6);
    }

    #[test]
    fn bad_gravity_is_rejected() {
        for g in [0.0, 0.5, 0.89, 1.11, 2.0] {
            let avg = PadAverage {
                gyro_bias: Vector3::zeros(),
                accel: Vector3::z() * g,
            };
            assert!(Estimator::align(&avg).is_none(), "{g} g accepted");
        }
    }

    #[test]
    fn bias_is_carried() {
        let bias = Vector3::new(0.1, -0.2, -0.38) * DEG; // M1 bias, dps
        let e = Estimator::align(&PadAverage {
            gyro_bias: bias,
            accel: Vector3::z(),
        })
        .unwrap();
        assert_eq!(e.gyro_bias(), bias);
    }

    #[test]
    fn raw_pad_samples_end_to_end() {
        // 5° tilt, bias -4 counts on z, through the averager.
        let up = Vector3::new(libm::sinf(5.0 * DEG), 0.0, libm::cosf(5.0 * DEG));
        let mut p = PadAverager::new(10);
        let counts = gravity_counts(up);
        let s = sample([1, -3, -4], counts);
        let avg = (0..10).find_map(|_| p.push(&s)).unwrap();
        let e = Estimator::align(&avg).unwrap();
        // Expected from the rounded counts; rounding alone moves it up to ~0.014°.
        let expected = angle_between(&to_vector(counts), &Vector3::z());
        assert!((expected - 5.0 * DEG).abs() < 0.02 * DEG);
        assert!((e.tilt(&Vector3::z_axis()) - expected).abs() < 1e-6);
        assert!((e.gyro_bias().z - -4.0 * GYRO_RAD_S_PER_LSB).abs() < 1e-7);
    }
}
