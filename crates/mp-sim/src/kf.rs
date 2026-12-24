//! A small, deterministic 9-state navigation Kalman filter (NED position, NED velocity, NED
//! accelerometer bias) used by [`crate::estimator::Estimator`] in place of fixed complementary gains.
//!
//! Attitude comes from the (assumed good) AHRS, which keeps the model linear: the "EKF" is a linear KF
//! with sequential scalar updates of direct position/velocity observations. Innovation test ratios
//! follow EKF3's convention: `ratio = sqrt(innov² / (gate² · S))`, a measurement is fused when
//! `ratio < 1`, and EKF_STATUS_REPORT carries these ratios.

use nalgebra::{SMatrix, SVector};

use crate::physics::V3;

/// Number of states.
pub const N: usize = 9;
type Mat = SMatrix<f64, N, N>;
type Vec9 = SVector<f64, N>;

/// Observed quantity (state index).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Obs {
    PosN = 0,
    PosE = 1,
    PosD = 2,
    VelN = 3,
    VelE = 4,
    VelD = 5,
}

/// Process noise configuration.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct KfNoise {
    /// Accelerometer noise (m/s², EK3_ACC_P_NSE).
    pub accel: f64,
    /// Accelerometer bias random walk (m/s³, EK3_ABIAS_P_NSE).
    pub accel_bias: f64,
}

impl Default for KfNoise {
    fn default() -> Self {
        Self {
            accel: 0.35,
            accel_bias: 0.003,
        }
    }
}

/// The filter. Position and velocity live in the caller (so resets elsewhere stay authoritative);
/// the filter owns the covariance and the accelerometer bias.
#[derive(Debug, Clone, PartialEq)]
pub struct NavKf {
    pub p: Mat,
    pub bias: V3,
    pub noise: KfNoise,
}

impl Default for NavKf {
    fn default() -> Self {
        Self::new(KfNoise::default())
    }
}

/// Result of one scalar fusion.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Fusion {
    pub innovation: f64,
    /// Innovation variance S.
    pub s: f64,
    /// sqrt(innov² / (gate² S)).
    pub ratio: f64,
    pub fused: bool,
}

impl NavKf {
    pub fn new(noise: KfNoise) -> Self {
        let mut p = Mat::zeros();
        for i in 0..3 {
            p[(i, i)] = 100.0;
            p[(i + 3, i + 3)] = 4.0;
            p[(i + 6, i + 6)] = 0.01;
        }
        Self {
            p,
            bias: V3::zeros(),
            noise,
        }
    }

    /// Standard deviation of a state.
    pub fn sigma(&self, i: usize) -> f64 {
        if i < N {
            self.p[(i, i)].max(0.0).sqrt()
        } else {
            f64::NAN
        }
    }

    /// Horizontal position standard deviation (m).
    pub fn pos_h_sigma(&self) -> f64 {
        (self.p[(0, 0)] + self.p[(1, 1)]).max(0.0).sqrt()
    }

    /// Horizontal velocity standard deviation (m/s).
    pub fn vel_h_sigma(&self) -> f64 {
        (self.p[(3, 3)] + self.p[(4, 4)]).max(0.0).sqrt()
    }

    /// Propagate with the NED specific force + gravity (`accel`, m/s²) over `dt`.
    pub fn predict(&mut self, pos: &mut V3, vel: &mut V3, accel: &V3, dt: f64) {
        if dt.is_nan() || dt <= 0.0 {
            return;
        }
        let a = accel - self.bias;
        *pos += *vel * dt + a * (0.5 * dt * dt);
        *vel += a * dt;
        let mut f = Mat::identity();
        for i in 0..3 {
            f[(i, i + 3)] = dt;
            f[(i, i + 6)] = -0.5 * dt * dt;
            f[(i + 3, i + 6)] = -dt;
        }
        let mut q = Mat::zeros();
        let qa = self.noise.accel * self.noise.accel * dt;
        let qb = self.noise.accel_bias * self.noise.accel_bias * dt;
        for i in 0..3 {
            q[(i + 3, i + 3)] = qa;
            q[(i, i)] = qa * dt * dt / 3.0;
            q[(i, i + 3)] = qa * dt / 2.0;
            q[(i + 3, i)] = qa * dt / 2.0;
            q[(i + 6, i + 6)] = qb;
        }
        self.p = f * self.p * f.transpose() + q;
        self.condition();
    }

    fn condition(&mut self) {
        self.p = (self.p + self.p.transpose()) * 0.5;
        for i in 0..N {
            let cap = if i < 3 {
                1e6
            } else if i < 6 {
                1e4
            } else {
                1.0
            };
            self.p[(i, i)] = self.p[(i, i)].clamp(1e-9, cap);
        }
    }

    /// Innovation test ratio of an observation without fusing it.
    pub fn ratio(&self, pos: &V3, vel: &V3, obs: Obs, z: f64, sigma: f64, gate: f64) -> f64 {
        let i = obs as usize;
        let current = if i < 3 { pos[i] } else { vel[i - 3] };
        let innovation = z - current;
        let s = self.p[(i, i)] + sigma.max(1e-3).powi(2);
        (innovation * innovation / (gate.max(0.1).powi(2) * s)).sqrt()
    }

    /// Fuse a direct observation `z` of `obs` with noise `sigma` and gate `gate` (in sigma).
    /// When `force`, the measurement is fused even if it fails the gate (used for resets).
    #[allow(clippy::too_many_arguments)]
    pub fn fuse(
        &mut self,
        pos: &mut V3,
        vel: &mut V3,
        obs: Obs,
        z: f64,
        sigma: f64,
        gate: f64,
        force: bool,
    ) -> Fusion {
        let i = obs as usize;
        let current = if i < 3 { pos[i] } else { vel[i - 3] };
        let innovation = z - current;
        let r = sigma.max(1e-3).powi(2);
        let s = self.p[(i, i)] + r;
        let ratio = (innovation * innovation / (gate.max(0.1).powi(2) * s)).sqrt();
        let fused = (ratio < 1.0 || force) && innovation.is_finite();
        if fused {
            let k: Vec9 = self.p.column(i) / s;
            let dx = k * innovation;
            for j in 0..3 {
                pos[j] += dx[j];
                vel[j] += dx[j + 3];
                self.bias[j] += dx[j + 6];
            }
            self.bias = self.bias.map(|b| b.clamp(-1.0, 1.0));
            let row = self.p.row(i).into_owned();
            self.p -= k * row;
            self.condition();
        }
        Fusion {
            innovation,
            s,
            ratio,
            fused,
        }
    }

    /// Re-initialise the horizontal position uncertainty after a reset to a measurement.
    pub fn reset_pos_h(&mut self, sigma: f64) {
        for i in 0..2 {
            for j in 0..N {
                self.p[(i, j)] = 0.0;
                self.p[(j, i)] = 0.0;
            }
            self.p[(i, i)] = sigma * sigma;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rand::{Rng, SeedableRng, rngs::StdRng};

    #[test]
    fn converges_estimates_bias_and_grows_when_unaided() {
        let mut kf = NavKf::default();
        let (mut pos, mut vel) = (V3::new(5.0, -3.0, 0.0), V3::zeros());
        let true_bias = V3::new(0.2, -0.1, 0.05);
        let mut rng = StdRng::seed_from_u64(3);
        let dt = 0.01;
        let (mut tp, mut tv) = (V3::zeros(), V3::zeros());
        for k in 0..6000 {
            let ta = V3::new((k as f64 * 0.01).sin() * 0.5, 0.0, 0.0);
            tv += ta * dt;
            tp += tv * dt;
            kf.predict(&mut pos, &mut vel, &(ta + true_bias), dt);
            if k % 20 == 0 {
                for (o, z) in [(Obs::PosN, tp.x), (Obs::PosE, tp.y), (Obs::PosD, tp.z)] {
                    kf.fuse(
                        &mut pos,
                        &mut vel,
                        o,
                        z + rng.random_range(-0.3..0.3),
                        0.5,
                        5.0,
                        false,
                    );
                }
                for (o, z) in [(Obs::VelN, tv.x), (Obs::VelE, tv.y), (Obs::VelD, tv.z)] {
                    kf.fuse(
                        &mut pos,
                        &mut vel,
                        o,
                        z + rng.random_range(-0.1..0.1),
                        0.3,
                        5.0,
                        false,
                    );
                }
            }
        }
        assert!((pos - tp).norm() < 0.5, "pos err {}", (pos - tp).norm());
        assert!((kf.bias - true_bias).norm() < 0.05, "bias {:?}", kf.bias);
        let s0 = kf.pos_h_sigma();
        assert!(s0 < 0.6 && kf.vel_h_sigma() < 0.5);
        for _ in 0..1000 {
            kf.predict(&mut pos, &mut vel, &true_bias, dt);
        }
        assert!(kf.pos_h_sigma() > 3.0 * s0, "{} vs {s0}", kf.pos_h_sigma());
        assert!(kf.sigma(0) > 0.0 && kf.sigma(99).is_nan());
        // dt <= 0 is ignored
        let before = kf.clone();
        kf.predict(&mut pos, &mut vel, &V3::zeros(), 0.0);
        assert_eq!(kf, before);
    }

    #[test]
    fn gate_rejects_outliers_unless_forced_and_reset() {
        let mut kf = NavKf::default();
        let (mut pos, mut vel) = (V3::zeros(), V3::zeros());
        for _ in 0..50 {
            kf.predict(&mut pos, &mut vel, &V3::zeros(), 0.1);
            kf.fuse(&mut pos, &mut vel, Obs::PosN, 0.0, 0.5, 5.0, false);
        }
        assert!(kf.ratio(&pos, &vel, Obs::PosN, 100.0, 0.5, 5.0) > 1.0);
        assert!(kf.ratio(&pos, &vel, Obs::PosN, 0.1, 0.5, 5.0) < 1.0);
        let f = kf.fuse(&mut pos, &mut vel, Obs::PosN, 100.0, 0.5, 5.0, false);
        assert!(!f.fused && f.ratio > 1.0 && pos.x == 0.0);
        let f = kf.fuse(&mut pos, &mut vel, Obs::PosN, 100.0, 0.5, 5.0, true);
        assert!(f.fused && pos.x > 0.0 && pos.x < 100.0);
        kf.reset_pos_h(0.5);
        assert!((kf.sigma(0) - 0.5).abs() < 1e-9 && kf.p[(0, 3)] == 0.0);
        let f = kf.fuse(&mut pos, &mut vel, Obs::VelE, f64::NAN, 0.5, 5.0, true);
        assert!(!f.fused);
        assert_eq!(Obs::VelD as usize, 5);
    }
}
