//! Sensor models with noise, bias and scenario effects: IMU, baro, magnetometer, GPS (fix type,
//! satellites, HDOP, jamming / spoofing / multipath / urban canyon), rangefinder, optical flow, VIO
//! (drift, scale error, tracking loss, features, quality, latency, frame mistakes) and LiDAR-SLAM pose.

use std::collections::VecDeque;

use rand::Rng;
use rand::rngs::StdRng;
use rand_distr::{Distribution, Normal};
use serde::{Deserialize, Serialize};

use crate::geo::{Lla, wrap_pi};
use crate::params::ParamStore;
use crate::physics::{Quat, RigidState, V3};
use crate::scenario::Environment;

/// Gaussian sample; returns 0 for invalid sigma.
pub fn gauss(rng: &mut StdRng, sigma: f64) -> f64 {
    if !(sigma.is_finite() && sigma > 0.0) {
        return 0.0;
    }
    Normal::new(0.0, sigma)
        .map(|n| n.sample(rng))
        .unwrap_or(0.0)
}

fn gauss3(rng: &mut StdRng, sigma: f64) -> V3 {
    V3::new(gauss(rng, sigma), gauss(rng, sigma), gauss(rng, sigma))
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct ImuReading {
    pub accel: V3,
    pub gyro: V3,
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct BaroReading {
    /// Height above the simulation origin (m).
    pub height: f64,
    pub pressure_hpa: f64,
    pub temperature_c: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct MagReading {
    /// Magnetic heading (rad, 0 = north).
    pub heading: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct GpsReading {
    pub t: f64,
    pub lla: Lla,
    pub vel: V3,
    /// 0/1 no fix, 3 = 3D fix.
    pub fix_type: u8,
    pub sats: u8,
    pub hdop: f64,
    pub hacc: f64,
    pub vacc: f64,
    pub jamming: u8,
}

impl GpsReading {
    pub fn has_3d_fix(&self) -> bool {
        self.fix_type >= 3
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct RangeReading {
    pub distance: f64,
    pub valid: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct FlowReading {
    /// Body-frame velocity estimate from flow (m/s, x forward, y right).
    pub comp_m: (f64, f64),
    /// Angular flow rates (rad/s).
    pub rate: (f64, f64),
    pub quality: u8,
    pub ground_distance: f64,
}

/// Simulated frame mistake applied to external-nav output (for testing the setup wizard).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, Default)]
pub enum FrameError {
    #[default]
    None,
    /// Companion sends ENU as if it were NED.
    EnuAsNed,
    /// Camera yaw misconfigured by this many degrees.
    YawOffsetDeg(f64),
    /// z axis up instead of down.
    ZFlipped,
}

/// External navigation output (VIO / SLAM) in its own frame.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct ExtNavReading {
    /// Time the pose was valid (sim s).
    pub t_sample: f64,
    /// Time it was delivered (sim s).
    pub t_delivered: f64,
    pub pos: V3,
    pub vel: V3,
    pub yaw: f64,
    /// 0..100, -1 = tracking lost.
    pub quality: i8,
    pub features: u32,
    pub reset_counter: u8,
}

/// Configuration of an external-nav source.
#[derive(Debug, Clone, PartialEq)]
pub struct ExtNavConfig {
    pub rate_hz: f64,
    pub latency_s: f64,
    /// Random-walk drift (m/√s).
    pub drift: f64,
    /// Drift per metre travelled (fraction).
    pub drift_per_m: f64,
    pub scale: f64,
    pub noise_m: f64,
    pub nominal_features: f64,
    pub frame_error: FrameError,
}

impl ExtNavConfig {
    pub fn vio() -> Self {
        Self {
            rate_hz: 30.0,
            latency_s: 0.05,
            drift: 0.01,
            drift_per_m: 0.005,
            scale: 1.0,
            noise_m: 0.01,
            nominal_features: 180.0,
            frame_error: FrameError::None,
        }
    }
    pub fn lidar_slam() -> Self {
        Self {
            rate_hz: 10.0,
            latency_s: 0.1,
            drift: 0.002,
            drift_per_m: 0.001,
            scale: 1.0,
            noise_m: 0.02,
            nominal_features: 800.0,
            frame_error: FrameError::None,
        }
    }
}

/// VIO or LiDAR-SLAM source.
#[derive(Debug, Clone, PartialEq)]
pub struct ExtNavSensor {
    pub config: ExtNavConfig,
    origin: Option<(V3, f64)>,
    drift: V3,
    last_pos: Option<V3>,
    next_t: f64,
    queue: VecDeque<ExtNavReading>,
    reset_counter: u8,
    was_lost: bool,
    last_out: Option<ExtNavReading>,
}

impl ExtNavSensor {
    pub fn new(config: ExtNavConfig) -> Self {
        Self {
            config,
            origin: None,
            drift: V3::zeros(),
            last_pos: None,
            next_t: 0.0,
            queue: VecDeque::new(),
            reset_counter: 0,
            was_lost: false,
            last_out: None,
        }
    }

    fn apply_frame_error(&self, p: V3, yaw: f64) -> (V3, f64) {
        match self.config.frame_error {
            FrameError::None => (p, yaw),
            FrameError::EnuAsNed => (
                V3::new(p.y, p.x, -p.z),
                wrap_pi(std::f64::consts::FRAC_PI_2 - yaw),
            ),
            FrameError::YawOffsetDeg(d) => {
                let r = Quat::from_euler_angles(0.0, 0.0, d.to_radians());
                (r.transform_vector(&p), wrap_pi(yaw + d.to_radians()))
            }
            FrameError::ZFlipped => (V3::new(p.x, p.y, -p.z), yaw),
        }
    }

    /// Advance; returns readings delivered at time `t`.
    pub fn update(
        &mut self,
        t: f64,
        truth: &RigidState,
        lost: bool,
        rng: &mut StdRng,
    ) -> Vec<ExtNavReading> {
        let (_, _, yaw) = truth.euler();
        if lost {
            self.was_lost = true;
        }
        if t + 1e-9 >= self.next_t && self.config.rate_hz > 0.0 {
            self.next_t = t + 1.0 / self.config.rate_hz;
            if !lost && (self.was_lost || self.origin.is_none()) {
                if self.was_lost {
                    self.reset_counter = self.reset_counter.wrapping_add(1);
                }
                self.origin = Some((truth.pos, yaw));
                self.drift = V3::zeros();
                self.last_pos = None;
                self.was_lost = false;
            }
            let reading = match self.origin {
                Some((p0, y0)) if !lost => {
                    let dist = self
                        .last_pos
                        .map(|lp| (truth.pos - lp).norm())
                        .unwrap_or(0.0);
                    self.last_pos = Some(truth.pos);
                    let dt = 1.0 / self.config.rate_hz;
                    self.drift += gauss3(rng, self.config.drift * dt.sqrt())
                        + gauss3(rng, self.config.drift_per_m * dist);
                    self.drift.z *= 0.5;
                    let rot = Quat::from_euler_angles(0.0, 0.0, -y0);
                    let rel = rot.transform_vector(&(truth.pos - p0)) * self.config.scale
                        + self.drift
                        + gauss3(rng, self.config.noise_m);
                    let vel = rot.transform_vector(&truth.vel) * self.config.scale;
                    let (pos, yaw_r) = self.apply_frame_error(rel, wrap_pi(yaw - y0));
                    let (vel, _) = self.apply_frame_error(vel, 0.0);
                    let features = (self.config.nominal_features
                        + gauss(rng, self.config.nominal_features * 0.1))
                    .max(0.0) as u32;
                    let quality = (f64::from(features) / self.config.nominal_features * 95.0)
                        .clamp(0.0, 100.0) as i8;
                    ExtNavReading {
                        t_sample: t,
                        t_delivered: t + self.config.latency_s,
                        pos,
                        vel,
                        yaw: yaw_r,
                        quality,
                        features,
                        reset_counter: self.reset_counter,
                    }
                }
                _ => ExtNavReading {
                    t_sample: t,
                    t_delivered: t + self.config.latency_s,
                    pos: self.last_out.map(|r| r.pos).unwrap_or_default(),
                    vel: V3::zeros(),
                    yaw: self.last_out.map(|r| r.yaw).unwrap_or_default(),
                    quality: -1,
                    features: 0,
                    reset_counter: self.reset_counter,
                },
            };
            self.queue.push_back(reading);
        }
        let mut out = Vec::new();
        while self
            .queue
            .front()
            .is_some_and(|r| r.t_delivered <= t + 1e-9)
        {
            if let Some(r) = self.queue.pop_front() {
                self.last_out = Some(r);
                out.push(r);
            }
        }
        out
    }

    /// Latest delivered reading.
    pub fn latest(&self) -> Option<ExtNavReading> {
        self.last_out
    }
}

/// All sensors of one vehicle.
#[derive(Debug, Clone)]
pub struct Sensors {
    pub imu: ImuReading,
    pub baro: BaroReading,
    pub mag: MagReading,
    pub gps: Option<GpsReading>,
    pub gps_new: bool,
    pub range: RangeReading,
    pub range_new: bool,
    pub flow: Option<FlowReading>,
    pub flow_new: bool,
    pub vio: ExtNavSensor,
    pub slam: ExtNavSensor,
    /// Readings delivered this step from the active external-nav source.
    pub ext_nav_new: Vec<ExtNavReading>,
    pub vibration: V3,
    /// Antenna under water (ArduSub below ~0.3 m): no GPS reception.
    pub underwater: bool,
    accel_bias: V3,
    gyro_bias: V3,
    baro_drift: f64,
    gps_wander: V3,
    next_gps: f64,
    next_range: f64,
    next_flow: f64,
}

impl Sensors {
    pub fn new(rng: &mut StdRng) -> Self {
        Self {
            imu: ImuReading::default(),
            baro: BaroReading::default(),
            mag: MagReading::default(),
            gps: None,
            gps_new: false,
            range: RangeReading::default(),
            range_new: false,
            flow: None,
            flow_new: false,
            vio: ExtNavSensor::new(ExtNavConfig::vio()),
            slam: ExtNavSensor::new(ExtNavConfig::lidar_slam()),
            ext_nav_new: Vec::new(),
            vibration: V3::zeros(),
            underwater: false,
            accel_bias: V3::new(gauss(rng, 0.03), gauss(rng, 0.03), gauss(rng, 0.02)),
            gyro_bias: gauss3(rng, 0.001),
            baro_drift: 0.0,
            gps_wander: V3::zeros(),
            next_gps: 0.0,
            next_range: 0.0,
            next_flow: 0.0,
        }
    }

    /// True IMU accelerometer bias (for tests).
    pub fn accel_bias(&self) -> V3 {
        self.accel_bias
    }

    /// Update all sensors for time `t`.
    #[allow(clippy::too_many_arguments)]
    pub fn update(
        &mut self,
        t: f64,
        dt: f64,
        truth: &RigidState,
        env: &Environment,
        params: &ParamStore,
        origin: &Lla,
        throttle: f64,
        rng: &mut StdRng,
    ) {
        let (roll, pitch, yaw) = truth.euler();
        // IMU
        self.vibration = V3::new(
            1.0 + 12.0 * throttle,
            1.0 + 12.0 * throttle,
            2.0 + 15.0 * throttle,
        ) * 0.1;
        self.imu = ImuReading {
            accel: truth.specific_force_body() + self.accel_bias + gauss3(rng, 0.05),
            gyro: truth.rates + self.gyro_bias + gauss3(rng, 0.002),
        };
        // Baro
        self.baro_drift += gauss(rng, 0.002 * dt.sqrt());
        let h = truth.height() + self.baro_drift + gauss(rng, 0.05);
        let alt_msl = origin.alt + h;
        self.baro = BaroReading {
            height: h,
            pressure_hpa: 1013.25 * (1.0 - 2.25577e-5 * alt_msl).max(0.01).powf(5.25588),
            temperature_c: 25.0,
        };
        // Mag
        self.mag = MagReading {
            heading: wrap_pi(
                yaw + params.f("SIM_MAG_ERR", 0.0).to_radians()
                    + env.compass_offset_rad
                    + gauss(rng, 0.01),
            ),
        };
        // GPS 5 Hz
        self.gps_new = false;
        if t + 1e-9 >= self.next_gps {
            self.next_gps = t + 0.2;
            self.gps_new = true;
            let nominal_sats = params.f("SIM_GPS_NUMSATS", 16.0);
            let jam = if self.underwater { 1.0 } else { env.gps_jam };
            let sats = (nominal_sats - f64::from(env.urban_sat_loss) - jam * nominal_sats)
                .round()
                .max(0.0);
            let hdop = (0.7 * 16.0 / sats.max(1.0) + jam * 20.0).min(99.99);
            let disabled = params.i("SIM_GPS_DISABLE", 0) != 0 || params.i("GPS1_TYPE", 1) == 0;
            let dropout =
                env.urban_dropout_prob > 0.0 && rng.random::<f64>() < env.urban_dropout_prob;
            let fix = if disabled || jam >= 0.7 || sats < 4.0 || dropout {
                1
            } else {
                3
            };
            let sigma = params.f("SIM_GPS_NOISE", 0.3) * (1.0 + jam * 10.0);
            self.gps_wander = self.gps_wander * 0.98 + gauss3(rng, sigma * 0.2);
            let noise = self.gps_wander + gauss3(rng, 0.05 + env.multipath_noise_m);
            let spoof = env.spoof_offset(t);
            let spoof_vel = env
                .spoof
                .map(|s| V3::new(s.drift[0], s.drift[1], 0.0))
                .unwrap_or_default();
            let p = truth.pos + V3::new(noise.x, noise.y, noise.z * 1.5) + spoof;
            self.gps = if disabled {
                None
            } else {
                Some(GpsReading {
                    t,
                    lla: origin.offset(&p),
                    vel: truth.vel + gauss3(rng, 0.05 + 0.3 * jam) + spoof_vel,
                    fix_type: fix,
                    sats: sats as u8,
                    hdop,
                    hacc: hdop * 0.7 + env.multipath_noise_m,
                    vacc: hdop * 1.2 + env.multipath_noise_m,
                    jamming: (jam * 255.0) as u8,
                })
            };
        }
        // Rangefinder 20 Hz (downward)
        self.range_new = false;
        if t + 1e-9 >= self.next_range {
            self.next_range = t + 0.05;
            let enabled = params.i("RNGFND1_TYPE", 0) != 0;
            let tilt = (roll.cos() * pitch.cos()).max(0.2);
            let d = truth.height_agl().max(0.0) / tilt + gauss(rng, 0.02);
            let min = params.f("RNGFND1_MIN_CM", 20.0) / 100.0;
            let max = params.f("RNGFND1_MAX_CM", 4000.0) / 100.0;
            self.range = RangeReading {
                distance: d.clamp(min, max),
                valid: enabled && d >= min && d <= max,
            };
            self.range_new = enabled;
        }
        // Optical flow 20 Hz
        self.flow_new = false;
        if t + 1e-9 >= self.next_flow && params.i("SIM_FLOW_ENABLE", 1) != 0 {
            self.next_flow = t + 0.05;
            let vb = truth.att.inverse_transform_vector(&truth.vel);
            let agl = truth.height_agl();
            let hgt = agl.max(0.05);
            let quality = if agl < 0.1 {
                0
            } else if agl > 30.0 {
                50
            } else {
                200
            };
            self.flow = Some(FlowReading {
                comp_m: (vb.x + gauss(rng, 0.05), vb.y + gauss(rng, 0.05)),
                rate: (vb.y / hgt + truth.rates.x, -vb.x / hgt + truth.rates.y),
                quality,
                ground_distance: hgt,
            });
            self.flow_new = true;
        }
        // External nav
        self.vio.config.rate_hz = params.f("SIM_VIO_RATE", 30.0);
        self.vio.config.drift = params.f("SIM_VIO_DRIFT", 0.01);
        self.vio.config.scale = params.f("SIM_VIO_SCALE", 1.0);
        self.vio.config.latency_s = params.f("SIM_VIO_LATENCY", 0.05);
        let use_slam = params.i("SIM_SLAM_ENABLE", 0) != 0;
        let use_vio = params.i("SIM_VIO_ENABLE", 1) != 0;
        self.ext_nav_new = if use_slam {
            self.slam.update(t, truth, false, rng)
        } else if use_vio {
            self.vio.update(t, truth, env.vio_lost, rng)
        } else {
            Vec::new()
        };
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rand::SeedableRng;

    fn setup() -> (StdRng, Sensors, ParamStore, Lla) {
        let mut rng = StdRng::seed_from_u64(42);
        let s = Sensors::new(&mut rng);
        (rng, s, ParamStore::new(), Lla::new(-35.0, 149.0, 500.0))
    }

    #[test]
    fn gauss_edge_cases() {
        let mut rng = StdRng::seed_from_u64(1);
        assert_eq!(gauss(&mut rng, 0.0), 0.0);
        assert_eq!(gauss(&mut rng, f64::NAN), 0.0);
        assert!(gauss(&mut rng, 1.0).abs() < 10.0);
    }

    #[test]
    fn nominal_sensors() {
        let (mut rng, mut s, p, o) = setup();
        let truth = RigidState {
            pos: V3::new(10.0, 5.0, -20.0),
            on_ground: false,
            ..Default::default()
        };
        let env = Environment::default();
        let mut gps_count = 0;
        for i in 0..100 {
            s.update(
                f64::from(i) * 0.01,
                0.01,
                &truth,
                &env,
                &p,
                &o,
                0.4,
                &mut rng,
            );
            gps_count += usize::from(s.gps_new);
        }
        assert_eq!(gps_count, 5);
        let g = s.gps.unwrap();
        assert!(g.has_3d_fix());
        assert_eq!(g.sats, 16);
        let ned = o.ned_to(&g.lla);
        assert!((ned - truth.pos).norm() < 3.0, "{ned:?}");
        assert!((s.baro.height - 20.0).abs() < 1.0);
        assert!(s.baro.pressure_hpa > 900.0 && s.baro.pressure_hpa < 1013.25);
        assert!(s.range.valid && (s.range.distance - 20.0).abs() < 0.5);
        assert!(s.flow.unwrap().quality > 100);
        assert!((s.imu.accel.z + 9.8).abs() < 0.5);
        assert!(s.mag.heading.abs() < 0.1);
        assert!(s.vio.latest().is_some());
        assert!(s.accel_bias().norm() < 0.2);
        assert!(s.vibration.z > 0.0);
    }

    #[test]
    fn gps_effects() {
        let (mut rng, mut s, mut p, o) = setup();
        let truth = RigidState::default();
        let mut env = Environment {
            gps_jam: 1.0,
            ..Default::default()
        };
        s.update(0.0, 0.01, &truth, &env, &p, &o, 0.0, &mut rng);
        let g = s.gps.unwrap();
        assert_eq!(g.fix_type, 1);
        assert_eq!(g.sats, 0);
        assert!(g.jamming > 200);
        env.gps_jam = 0.0;
        env.apply(
            &crate::scenario::ScenarioEvent::SpoofStart {
                offset_n: 0.0,
                offset_e: 50.0,
                offset_d: 0.0,
                drift_n: 0.0,
                drift_e: 0.0,
            },
            0.0,
        );
        s.update(0.2, 0.01, &truth, &env, &p, &o, 0.0, &mut rng);
        let g = s.gps.unwrap();
        assert!(g.has_3d_fix());
        assert!((o.ned_to(&g.lla).y - 50.0).abs() < 3.0);
        env.spoof = None;
        env.urban_sat_loss = 14;
        s.update(0.4, 0.01, &truth, &env, &p, &o, 0.0, &mut rng);
        assert_eq!(s.gps.unwrap().fix_type, 1);
        p.set("SIM_GPS_DISABLE", 1.0).unwrap();
        s.update(
            0.6,
            0.01,
            &truth,
            &Environment::default(),
            &p,
            &o,
            0.0,
            &mut rng,
        );
        assert!(s.gps.is_none());
    }

    #[test]
    fn vio_latency_loss_reset_and_frame_errors() {
        let mut rng = StdRng::seed_from_u64(3);
        let mut v = ExtNavSensor::new(ExtNavConfig::vio());
        let mut truth = RigidState::default();
        let mut got = Vec::new();
        for i in 0..30 {
            let t = f64::from(i) * 0.01;
            truth.pos.x = t;
            got.extend(v.update(t, &truth, false, &mut rng));
        }
        assert!(!got.is_empty());
        assert!((got[0].t_delivered - got[0].t_sample - 0.05).abs() < 1e-9);
        assert!(got.iter().all(|r| r.quality > 50));
        // loss
        let mut lost = Vec::new();
        for i in 30..60 {
            lost.extend(v.update(f64::from(i) * 0.01, &truth, true, &mut rng));
        }
        assert!(lost.iter().any(|r| r.quality == -1));
        let mut after = Vec::new();
        for i in 60..100 {
            after.extend(v.update(f64::from(i) * 0.01, &truth, false, &mut rng));
        }
        assert!(after.last().unwrap().reset_counter == 1);
        // frame errors
        let mut e = ExtNavSensor::new(ExtNavConfig {
            frame_error: FrameError::EnuAsNed,
            noise_m: 0.0,
            drift: 0.0,
            drift_per_m: 0.0,
            latency_s: 0.0,
            ..ExtNavConfig::vio()
        });
        let mut st = RigidState::default();
        e.update(0.0, &st, false, &mut rng);
        st.pos = V3::new(1.0, 0.0, -0.5);
        let r = e.update(1.0, &st, false, &mut rng);
        let p = r.last().unwrap().pos;
        assert!(
            (p.y - 1.0).abs() < 0.05 && p.x.abs() < 0.05 && (p.z - 0.5).abs() < 0.05,
            "{p:?}"
        );
        let mut z = ExtNavSensor::new(ExtNavConfig {
            frame_error: FrameError::ZFlipped,
            noise_m: 0.0,
            drift: 0.0,
            drift_per_m: 0.0,
            latency_s: 0.0,
            ..ExtNavConfig::vio()
        });
        z.update(0.0, &RigidState::default(), false, &mut rng);
        assert!(z.update(1.0, &st, false, &mut rng).last().unwrap().pos.z > 0.4);
        let mut y = ExtNavSensor::new(ExtNavConfig {
            frame_error: FrameError::YawOffsetDeg(90.0),
            noise_m: 0.0,
            drift: 0.0,
            drift_per_m: 0.0,
            latency_s: 0.0,
            ..ExtNavConfig::vio()
        });
        y.update(0.0, &RigidState::default(), false, &mut rng);
        assert!(y.update(1.0, &st, false, &mut rng).last().unwrap().pos.y > 0.9);
        assert!(ExtNavConfig::lidar_slam().drift < ExtNavConfig::vio().drift);
    }
}
