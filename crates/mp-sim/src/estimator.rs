//! Simplified EKF3-like estimator: IMU dead-reckoning corrected by the sources of the active source set
//! (`EK3_SRCn_*`), innovation gating, external-nav alignment on source switch, and EKF_STATUS_REPORT-style
//! normalised variances that grow when the active source is lost.
//!
//! `SIM_EKF_TYPE = 1` (default) fuses through the 9-state Kalman filter in [`crate::kf`]: gains and
//! innovation test ratios come from the propagated covariance. `SIM_EKF_TYPE = 0` uses the original
//! fixed complementary gains.

use serde::{Deserialize, Serialize};

use crate::geo::{GRAVITY, Lla, wrap_pi};
use crate::kf::{KfNoise, NavKf, Obs};
use crate::params::ParamStore;
use crate::physics::{Quat, RigidState, V3};
use crate::sensors::{ExtNavReading, Sensors};

/// Source codes (subset of EK3_SRCx_* values).
pub mod src {
    pub const NONE: i64 = 0;
    pub const BARO: i64 = 1;
    pub const RANGEFINDER: i64 = 2;
    pub const GPS: i64 = 3;
    pub const BEACON: i64 = 4;
    pub const OPTFLOW: i64 = 5;
    pub const EXTNAV: i64 = 6;
    pub const WHEEL: i64 = 7;
    pub const COMPASS: i64 = 1;
}

/// One source set read from parameters.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct SourceSet {
    pub posxy: i64,
    pub velxy: i64,
    pub posz: i64,
    pub velz: i64,
    pub yaw: i64,
}

impl SourceSet {
    pub fn from_params(p: &ParamStore, set: u8) -> SourceSet {
        let g = |axis: &str, d: i64| p.i(&format!("EK3_SRC{set}_{axis}"), d);
        SourceSet {
            posxy: g("POSXY", 0),
            velxy: g("VELXY", 0),
            posz: g("POSZ", 1),
            velz: g("VELZ", 0),
            yaw: g("YAW", 0),
        }
    }
    pub fn uses_extnav(&self) -> bool {
        self.posxy == src::EXTNAV || self.velxy == src::EXTNAV || self.posz == src::EXTNAV
    }
    pub fn uses_gps(&self) -> bool {
        self.posxy == src::GPS
            || self.velxy == src::GPS
            || self.posz == src::GPS
            || self.velz == src::GPS
    }
}

/// EKF_STATUS_REPORT-like output.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct EkfReport {
    pub velocity_variance: f32,
    pub pos_horiz_variance: f32,
    pub pos_vert_variance: f32,
    pub compass_variance: f32,
    pub terrain_alt_variance: f32,
    pub flags: u16,
}

pub mod flags {
    pub const ATTITUDE: u16 = 1;
    pub const VELOCITY_HORIZ: u16 = 2;
    pub const VELOCITY_VERT: u16 = 4;
    pub const POS_HORIZ_REL: u16 = 8;
    pub const POS_HORIZ_ABS: u16 = 16;
    pub const POS_VERT_ABS: u16 = 32;
    pub const POS_VERT_AGL: u16 = 64;
    pub const CONST_POS_MODE: u16 = 128;
    pub const PRED_POS_HORIZ_REL: u16 = 256;
    pub const PRED_POS_HORIZ_ABS: u16 = 512;
    pub const UNINITIALIZED: u16 = 1024;
    pub const GPS_GLITCHING: u16 = 32768;
}

#[derive(Debug, Clone, PartialEq)]
pub struct Estimator {
    /// EKF origin (None until set from GPS or SET_GPS_GLOBAL_ORIGIN).
    pub origin: Option<Lla>,
    /// Simulation origin (truth frame zero).
    pub sim_origin: Lla,
    /// Estimated position/velocity in the simulation NED frame.
    pub pos: V3,
    pub vel: V3,
    pub yaw: f64,
    pub active_set: u8,
    last_posxy: f64,
    last_velxy: f64,
    last_posz: f64,
    pos_ratio: f64,
    vel_ratio: f64,
    hgt_ratio: f64,
    mag_ratio: f64,
    gps_glitch: bool,
    /// Switched to a GPS source set without a fix: reset XY on the first fix.
    gps_reset_pending: bool,
    gps_reject_since: Option<f64>,
    /// External-nav alignment: rotation (yaw) and offset mapping ext-nav frame → sim NED.
    ext_align: Option<(f64, V3)>,
    ext_last: Option<(f64, V3)>,
    ext_reset_counter: Option<u8>,
    initialised: bool,
    /// Status texts to publish.
    pub messages: Vec<String>,
    now: f64,
    /// Kalman filter (SIM_EKF_TYPE = 1).
    pub kf: Option<NavKf>,
}

impl Estimator {
    pub fn new(sim_origin: Lla) -> Self {
        Self {
            origin: None,
            sim_origin,
            pos: V3::zeros(),
            vel: V3::zeros(),
            yaw: 0.0,
            active_set: 1,
            last_posxy: f64::NEG_INFINITY,
            last_velxy: f64::NEG_INFINITY,
            last_posz: f64::NEG_INFINITY,
            pos_ratio: 0.0,
            vel_ratio: 0.0,
            hgt_ratio: 0.0,
            mag_ratio: 0.0,
            gps_glitch: false,
            gps_reset_pending: false,
            gps_reject_since: None,
            ext_align: None,
            ext_last: None,
            ext_reset_counter: None,
            initialised: false,
            messages: Vec::new(),
            now: 0.0,
            kf: None,
        }
    }

    /// Fuse an XY pair through the KF when both pass `accept`. Returns (ratio, fused), or None when
    /// the KF is disabled.
    fn kf_xy(
        &mut self,
        obs: [Obs; 2],
        z: [f64; 2],
        sigma: f64,
        gate: f64,
        accept: f64,
    ) -> Option<(f64, bool)> {
        let kf = self.kf.as_mut()?;
        let r = kf
            .ratio(&self.pos, &self.vel, obs[0], z[0], sigma, gate)
            .max(kf.ratio(&self.pos, &self.vel, obs[1], z[1], sigma, gate));
        let ok = r < accept;
        if ok {
            for (o, v) in obs.iter().zip(z) {
                kf.fuse(&mut self.pos, &mut self.vel, *o, v, sigma, gate, true);
            }
        }
        Some((r, ok))
    }

    /// Scalar KF fusion (always fused); None when the KF is disabled.
    fn kf_one(&mut self, obs: Obs, z: f64, sigma: f64, gate: f64) -> Option<f64> {
        let kf = self.kf.as_mut()?;
        Some(
            kf.fuse(&mut self.pos, &mut self.vel, obs, z, sigma, gate, true)
                .ratio,
        )
    }

    fn kf_reset_h(&mut self, sigma: f64) {
        if let Some(kf) = self.kf.as_mut() {
            kf.reset_pos_h(sigma);
        }
    }

    /// Set the EKF origin explicitly (SET_GPS_GLOBAL_ORIGIN).
    pub fn set_origin(&mut self, o: Lla) {
        if self.origin.is_none() {
            self.messages
                .push(format!("EKF3 IMU0 origin set to {:.7} {:.7}", o.lat, o.lon));
        }
        self.origin = Some(o);
    }

    /// Switch the active source set (1..=3). Returns false for an invalid set.
    pub fn set_source(&mut self, set: u8, params: &ParamStore, sensors: &Sensors) -> bool {
        if !(1..=3).contains(&set) {
            return false;
        }
        self.active_set = set;
        self.gps_reset_pending = false;
        let s = SourceSet::from_params(params, set);
        if s.uses_extnav() {
            self.ext_align = None; // re-align to the current estimate on next reading
            if let Some(r) = sensors
                .ext_nav_new
                .last()
                .copied()
                .or_else(|| sensors.vio.latest())
            {
                self.align(&r);
            }
        }
        if s.posxy == src::GPS {
            if let Some(g) = sensors.gps.filter(|g| g.has_3d_fix()) {
                let p = self.sim_origin.ned_to(&g.lla);
                self.pos.x = p.x;
                self.pos.y = p.y;
                self.kf_reset_h(g.hacc.max(0.5));
            } else {
                self.gps_reset_pending = true;
            }
        }
        self.messages.push(format!("EKF3 IMU0 source set {set}"));
        true
    }

    fn align(&mut self, r: &ExtNavReading) {
        let rot = wrap_pi(self.yaw - r.yaw);
        let q = Quat::from_euler_angles(0.0, 0.0, rot);
        let off = self.pos - q.transform_vector(&r.pos);
        self.ext_align = Some((rot, off));
        self.ext_last = None;
        self.ext_reset_counter = Some(r.reset_counter);
    }

    fn ext_to_ned(&self, r: &ExtNavReading) -> Option<V3> {
        let (rot, off) = self.ext_align?;
        Some(Quat::from_euler_angles(0.0, 0.0, rot).transform_vector(&r.pos) + off)
    }

    /// Current source set from parameters.
    pub fn source_set(&self, params: &ParamStore) -> SourceSet {
        SourceSet::from_params(params, self.active_set)
    }

    /// Advance the estimator with the latest sensor data.
    pub fn update(
        &mut self,
        t: f64,
        dt: f64,
        truth: &RigidState,
        sensors: &Sensors,
        params: &ParamStore,
    ) {
        self.now = t;
        let set = self.source_set(params);
        // Attitude is assumed good (AHRS); predict with the IMU.
        let att = truth.att;
        let a = att.transform_vector(&sensors.imu.accel) + V3::new(0.0, 0.0, GRAVITY);
        match (params.i("SIM_EKF_TYPE", 1), self.kf.is_some()) {
            (1, false) => {
                self.kf = Some(NavKf::new(KfNoise {
                    accel: params.f("EK3_ACC_P_NSE", 0.35),
                    accel_bias: params.f("EK3_ABIAS_P_NSE", 0.003),
                }))
            }
            (t, true) if t != 1 => self.kf = None,
            _ => {}
        }
        // zero-velocity update only while landed and stationary (land detector); ground rolls still integrate
        let landed = truth.on_ground && truth.vel.norm() < 0.2 && self.initialised;
        if let Some(kf) = self.kf.as_mut() {
            kf.predict(&mut self.pos, &mut self.vel, &a, dt);
            if landed {
                for o in [Obs::VelN, Obs::VelE, Obs::VelD] {
                    kf.fuse(&mut self.pos, &mut self.vel, o, 0.0, 0.1, 5.0, true);
                }
            }
        } else if !landed {
            self.vel += a * dt;
            self.pos += self.vel * dt;
        } else {
            // zero-velocity update while landed
            self.vel *= 0.9;
        }

        // Origin from first good GPS fix.
        if let Some(g) = sensors.gps.filter(|g| g.has_3d_fix() && sensors.gps_new) {
            if self.origin.is_none() {
                let off = self.sim_origin.ned_to(&g.lla) - self.pos;
                self.set_origin(self.sim_origin.offset(&off));
            }
        }

        // ---- yaw
        match set.yaw {
            src::EXTNAV => {
                if let (Some(r), Some((rot, _))) = (sensors.ext_nav_new.last(), self.ext_align) {
                    if r.quality > 0 {
                        self.yaw = wrap_pi(r.yaw + rot);
                    }
                }
                self.mag_ratio *= 0.99;
            }
            _ => {
                let innov = wrap_pi(sensors.mag.heading - truth.euler().2);
                self.yaw = sensors.mag.heading;
                self.mag_ratio = self.mag_ratio * 0.95 + 0.05 * (innov.abs() / 0.3);
            }
        }
        if set.yaw == src::EXTNAV && self.ext_align.is_none() {
            self.yaw = truth.euler().2;
        }

        // ---- GPS
        if sensors.gps_new {
            if let Some(g) = sensors.gps.filter(|g| g.has_3d_fix()) {
                let gp = self.sim_origin.ned_to(&g.lla);
                let sigma = params.f("EK3_POSNE_M_NSE", 0.5).max(g.hacc).max(0.1);
                let gate = 5.0 * sigma.max(1.0);
                if set.posxy == src::GPS {
                    if self.gps_reset_pending {
                        self.pos.x = gp.x;
                        self.pos.y = gp.y;
                        self.kf_reset_h(sigma);
                        self.gps_reset_pending = false;
                        self.messages.push("EKF3 IMU0 reset position to GPS".into());
                    }
                    let innov = V3::new(gp.x - self.pos.x, gp.y - self.pos.y, 0.0);
                    let (ratio, accepted) =
                        match self.kf_xy([Obs::PosN, Obs::PosE], [gp.x, gp.y], sigma, 5.0, 1.0) {
                            Some(r) => r,
                            None => {
                                let r = innov.norm() / gate;
                                if r < 1.0 {
                                    self.pos += innov * 0.25;
                                    self.vel += innov * 0.15;
                                }
                                (r, r < 1.0)
                            }
                        };
                    self.pos_ratio = self.pos_ratio * 0.8 + 0.2 * ratio.min(2.0);
                    if accepted {
                        self.last_posxy = t;
                        self.gps_reject_since = None;
                        self.gps_glitch = false;
                    } else {
                        self.gps_glitch = true;
                        let since = *self.gps_reject_since.get_or_insert(t);
                        if t - since > 10.0 {
                            self.pos.x = gp.x;
                            self.pos.y = gp.y;
                            self.kf_reset_h(sigma);
                            self.gps_reject_since = None;
                            self.messages
                                .push("EKF3 IMU0 GPS Glitch: reset to GPS position".into());
                        }
                    }
                }
                if set.velxy == src::GPS {
                    let vsig = params.f("EK3_VELNE_M_NSE", 0.3).max(0.05);
                    let (ratio, accepted) = match self.kf_xy(
                        [Obs::VelN, Obs::VelE],
                        [g.vel.x, g.vel.y],
                        vsig,
                        5.0,
                        1.0,
                    ) {
                        Some(r) => r,
                        None => {
                            let innov = V3::new(g.vel.x - self.vel.x, g.vel.y - self.vel.y, 0.0);
                            let r = innov.norm() / 2.5;
                            if r < 1.0 {
                                self.vel += innov * 0.3;
                            }
                            (r, r < 1.0)
                        }
                    };
                    self.vel_ratio = self.vel_ratio * 0.8 + 0.2 * ratio.min(2.0);
                    if accepted {
                        self.last_velxy = t;
                    }
                }
                if set.velz == src::GPS
                    && self
                        .kf_one(
                            Obs::VelD,
                            g.vel.z,
                            params.f("EK3_VELD_M_NSE", 0.5).max(0.05),
                            5.0,
                        )
                        .is_none()
                {
                    self.vel.z += (g.vel.z - self.vel.z) * 0.2;
                }
                if set.posz == src::GPS {
                    let innov = gp.z - self.pos.z;
                    let ratio = match self.kf_one(Obs::PosD, gp.z, g.vacc.max(0.5), 5.0) {
                        Some(r) => r,
                        None => {
                            self.pos.z += innov * 0.2;
                            innov.abs() / 5.0
                        }
                    };
                    self.hgt_ratio = self.hgt_ratio * 0.8 + 0.2 * ratio.min(2.0);
                    self.last_posz = t;
                }
            }
        }

        // ---- external nav
        let min_q = params.i("VISO_QUAL_MIN", 0);
        for r in &sensors.ext_nav_new {
            if !set.uses_extnav() || params.i("VISO_TYPE", 0) == 0 {
                break;
            }
            if i64::from(r.quality) <= min_q.max(0) && r.quality < 1 {
                continue;
            }
            if self.ext_align.is_none() || self.ext_reset_counter != Some(r.reset_counter) {
                if self.ext_reset_counter.is_some()
                    && self.ext_reset_counter != Some(r.reset_counter)
                {
                    self.messages.push("EKF3 IMU0 external nav reset".into());
                }
                self.align(r);
            }
            let Some(m) = self.ext_to_ned(r) else {
                continue;
            };
            // compensate latency using current velocity
            let lag = (t - r.t_sample).clamp(0.0, 0.5);
            let m_now = m + self.vel * lag;
            let sigma = params.f("VISO_POS_M_NSE", 0.2).max(0.05);
            if set.posxy == src::EXTNAV {
                let innov = V3::new(m_now.x - self.pos.x, m_now.y - self.pos.y, 0.0);
                let (ratio, accepted) =
                    match self.kf_xy([Obs::PosN, Obs::PosE], [m_now.x, m_now.y], sigma, 5.0, 1.5) {
                        Some(r) => r,
                        None => {
                            let r = innov.norm() / (5.0 * sigma.max(0.5));
                            if r < 1.5 {
                                self.pos += innov * 0.3;
                                self.vel += innov * 0.3;
                            }
                            (r, r < 1.5)
                        }
                    };
                self.pos_ratio = self.pos_ratio * 0.9 + 0.1 * ratio.min(2.0);
                if accepted {
                    self.last_posxy = t;
                }
            }
            if set.posz == src::EXTNAV {
                if self.kf_one(Obs::PosD, m_now.z, sigma, 5.0).is_none() {
                    self.pos.z += (m_now.z - self.pos.z) * 0.2;
                }
                self.last_posz = t;
            }
            if let Some((tp, pp)) = self.ext_last {
                let dtm = r.t_sample - tp;
                let vsig = params.f("VISO_VEL_M_NSE", 0.1).max(0.05) * 3.0;
                if dtm > 1e-3 && set.velxy == src::EXTNAV {
                    let v = (m - pp) / dtm;
                    let innov = V3::new(v.x - self.vel.x, v.y - self.vel.y, 0.0);
                    let ratio = match self.kf_xy([Obs::VelN, Obs::VelE], [v.x, v.y], vsig, 5.0, 1.0)
                    {
                        Some((r, _)) => r,
                        None => {
                            self.vel += innov * 0.1;
                            innov.norm() / 2.5
                        }
                    };
                    self.vel_ratio = self.vel_ratio * 0.9 + 0.1 * ratio.min(2.0);
                    self.last_velxy = t;
                }
                if dtm > 1e-3
                    && set.velz == src::EXTNAV
                    && self
                        .kf_one(Obs::VelD, (m.z - pp.z) / dtm, vsig, 5.0)
                        .is_none()
                {
                    self.vel.z += ((m.z - pp.z) / dtm - self.vel.z) * 0.1;
                }
            }
            self.ext_last = Some((r.t_sample, m));
        }

        // ---- optical flow (velocity)
        if set.velxy == src::OPTFLOW && sensors.flow_new && params.i("FLOW_TYPE", 0) != 0 {
            if let Some(f) = sensors
                .flow
                .filter(|f| f.quality > 50 && sensors.range.valid)
            {
                let vb = V3::new(f.comp_m.0, f.comp_m.1, 0.0);
                let (_, _, yaw) = truth.euler();
                let v = Quat::from_euler_angles(0.0, 0.0, yaw).transform_vector(&vb);
                let innov = V3::new(v.x - self.vel.x, v.y - self.vel.y, 0.0);
                let ratio = match self.kf_xy([Obs::VelN, Obs::VelE], [v.x, v.y], 0.5, 5.0, 1.0) {
                    Some((r, _)) => r,
                    None => {
                        self.vel += innov * 0.3;
                        innov.norm() / 2.5
                    }
                };
                self.vel_ratio = self.vel_ratio * 0.9 + 0.1 * ratio.min(2.0);
                self.last_velxy = t;
            }
        }

        // ---- height
        match set.posz {
            src::BARO => {
                let innov = -sensors.baro.height - self.pos.z;
                let ratio = match self.kf_one(
                    Obs::PosD,
                    -sensors.baro.height,
                    params.f("EK3_ALT_M_NSE", 2.0).max(0.1),
                    5.0,
                ) {
                    Some(r) => r,
                    None => {
                        self.pos.z += innov * 0.05;
                        self.vel.z += innov * 0.02;
                        innov.abs() / 5.0
                    }
                };
                self.hgt_ratio = self.hgt_ratio * 0.95 + 0.05 * ratio.min(2.0);
                self.last_posz = t;
            }
            src::RANGEFINDER if sensors.range_new && sensors.range.valid => {
                let innov = -sensors.range.distance - self.pos.z;
                let ratio = match self.kf_one(Obs::PosD, -sensors.range.distance, 0.5, 5.0) {
                    Some(r) => r,
                    None => {
                        self.pos.z += innov * 0.2;
                        self.vel.z += innov * 0.05;
                        innov.abs() / 5.0
                    }
                };
                self.hgt_ratio = self.hgt_ratio * 0.9 + 0.1 * ratio.min(2.0);
                self.last_posz = t;
            }
            _ => {}
        }
        if truth.on_ground && self.pos.z > 0.0 {
            self.pos.z = 0.0;
        }

        if !self.initialised && (self.last_posxy.is_finite() || self.last_velxy.is_finite()) {
            self.initialised = true;
        }
        // Without any aiding the velocity must not grow unbounded in the sim.
        self.vel = self.vel.map(|v| {
            if v.is_finite() {
                v.clamp(-100.0, 100.0)
            } else {
                0.0
            }
        });
        if !self.pos.iter().all(|v| v.is_finite()) {
            self.pos = truth.pos;
        }
    }

    fn growth(&self, last: f64) -> f64 {
        let dt = self.now - last;
        if dt.is_finite() {
            ((dt - 1.0).max(0.0) * 0.1).min(2.0)
        } else {
            2.0
        }
    }

    /// Seconds since horizontal position was last aided.
    pub fn time_since_posxy(&self) -> f64 {
        self.now - self.last_posxy
    }

    /// EKF_STATUS_REPORT-style report.
    pub fn report(&self) -> EkfReport {
        let (kf_vel, kf_pos) = self
            .kf
            .as_ref()
            .map(|k| {
                (
                    (k.vel_h_sigma() / 5.0).min(2.0),
                    (k.pos_h_sigma() / 10.0).min(2.0),
                )
            })
            .unwrap_or((0.0, 0.0));
        let vel = self
            .vel_ratio
            .max(self.growth(self.last_velxy.max(self.last_posxy)))
            .max(kf_vel);
        let posh = self
            .pos_ratio
            .max(self.growth(self.last_posxy.max(self.last_velxy)))
            .max(kf_pos);
        let posv = self.hgt_ratio.max(self.growth(self.last_posz));
        let aided_h = self.now - self.last_posxy < 1.0 || self.now - self.last_velxy < 1.0;
        let aided_pos = self.now - self.last_posxy < 1.0;
        let mut f = flags::ATTITUDE;
        if self.now - self.last_velxy < 1.0 || self.now - self.last_posxy < 1.0 {
            f |= flags::VELOCITY_HORIZ | flags::VELOCITY_VERT;
        }
        if aided_h || (self.initialised && self.now - self.last_velxy.max(self.last_posxy) < 5.0) {
            f |= flags::POS_HORIZ_REL | flags::PRED_POS_HORIZ_REL;
        }
        if aided_pos && self.origin.is_some() {
            f |= flags::POS_HORIZ_ABS | flags::PRED_POS_HORIZ_ABS;
        }
        if self.now - self.last_posz < 1.0 {
            f |= flags::POS_VERT_ABS | flags::POS_VERT_AGL;
        }
        if self.initialised && self.now - self.last_velxy.max(self.last_posxy) > 5.0 {
            f |= flags::CONST_POS_MODE;
            f &= !(flags::POS_HORIZ_REL | flags::PRED_POS_HORIZ_REL);
        }
        if !self.initialised {
            f |= flags::UNINITIALIZED;
        }
        if self.gps_glitch {
            f |= flags::GPS_GLITCHING;
        }
        EkfReport {
            velocity_variance: vel as f32,
            pos_horiz_variance: posh as f32,
            pos_vert_variance: posv as f32,
            compass_variance: self.mag_ratio.min(2.0) as f32,
            terrain_alt_variance: 0.0,
            flags: f,
        }
    }

    /// True if horizontal position is usable (for position modes and arming).
    pub fn position_ok(&self) -> bool {
        let r = self.report();
        self.origin.is_some()
            && r.flags & flags::POS_HORIZ_REL != 0
            && r.flags & flags::CONST_POS_MODE == 0
    }

    /// Estimated position in the EKF-origin NED frame (LOCAL_POSITION_NED).
    pub fn local_ned(&self) -> V3 {
        match self.origin {
            Some(o) => self.pos - self.sim_origin.ned_to(&o),
            None => self.pos,
        }
    }

    /// Estimated global position.
    pub fn global(&self) -> Option<Lla> {
        self.origin.map(|_| self.sim_origin.offset(&self.pos))
    }

    /// Take pending status messages.
    pub fn take_messages(&mut self) -> Vec<String> {
        std::mem::take(&mut self.messages)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scenario::Environment;
    use rand::SeedableRng;
    use rand::rngs::StdRng;

    struct Rig {
        rng: StdRng,
        sensors: Sensors,
        params: ParamStore,
        est: Estimator,
        truth: RigidState,
        env: Environment,
        origin: Lla,
        t: f64,
    }

    impl Rig {
        fn new() -> Self {
            let mut rng = StdRng::seed_from_u64(7);
            let sensors = Sensors::new(&mut rng);
            let origin = Lla::new(-35.0, 149.0, 600.0);
            Self {
                rng,
                sensors,
                params: ParamStore::new(),
                est: Estimator::new(origin),
                truth: RigidState {
                    on_ground: false,
                    ..Default::default()
                },
                env: Environment::default(),
                origin,
                t: 0.0,
            }
        }
        /// Fly north at `v` m/s for `secs`.
        fn run(&mut self, secs: f64, v: f64) {
            let dt = 0.01;
            let n = (secs / dt) as usize;
            for _ in 0..n {
                self.t += dt;
                self.truth.vel = V3::new(v, 0.0, 0.0);
                self.truth.pos += self.truth.vel * dt;
                self.truth.pos.z = -10.0;
                self.env.update(self.t);
                self.sensors.update(
                    self.t,
                    dt,
                    &self.truth,
                    &self.env,
                    &self.params,
                    &self.origin,
                    0.4,
                    &mut self.rng,
                );
                self.est
                    .update(self.t, dt, &self.truth, &self.sensors, &self.params);
            }
        }
        fn err(&self) -> f64 {
            (self.est.pos - self.truth.pos).xy().norm()
        }
    }

    #[test]
    fn gps_tracks_and_reports_healthy() {
        let mut r = Rig::new();
        r.est.pos.z = -10.0;
        r.run(20.0, 2.0);
        assert!(r.err() < 2.0, "err {}", r.err());
        assert!(r.est.origin.is_some());
        let rep = r.est.report();
        assert!(rep.pos_horiz_variance < 0.5, "{rep:?}");
        assert!(rep.flags & flags::POS_HORIZ_ABS != 0);
        assert!(r.est.position_ok());
        assert!(r.est.global().is_some());
        assert!(r.est.take_messages().iter().any(|m| m.contains("origin")));
        assert!((r.est.local_ned() - r.est.pos).norm() < 5.0);
    }

    #[test]
    fn complementary_and_kalman_modes_both_track() {
        for ty in [0.0, 1.0] {
            let mut r = Rig::new();
            r.params.set("SIM_EKF_TYPE", ty).unwrap();
            r.est.pos.z = -10.0;
            r.run(20.0, 2.0);
            assert_eq!(r.est.kf.is_some(), ty == 1.0);
            assert!(r.err() < 2.0, "type {ty}: err {}", r.err());
            assert!(r.est.report().pos_horiz_variance < 0.5);
        }
        // KF covariance grows while GPS is jammed and shows in the report
        let mut r = Rig::new();
        r.est.pos.z = -10.0;
        r.run(10.0, 2.0);
        let s0 = r.est.kf.as_ref().unwrap().pos_h_sigma();
        r.env.gps_jam = 1.0;
        r.run(15.0, 2.0);
        assert!(r.est.kf.as_ref().unwrap().pos_h_sigma() > 5.0 * s0);
        // switching the type at runtime drops / recreates the filter
        r.params.set("SIM_EKF_TYPE", 0.0).unwrap();
        r.run(0.1, 2.0);
        assert!(r.est.kf.is_none());
    }

    #[test]
    fn jam_grows_variance_and_vio_switch_bounds_error() {
        let mut r = Rig::new();
        r.est.pos.z = -10.0;
        r.run(10.0, 2.0);
        r.env.gps_jam = 1.0;
        r.run(12.0, 2.0);
        let rep = r.est.report();
        assert!(rep.pos_horiz_variance > 0.8, "{rep:?}");
        assert!(rep.flags & flags::CONST_POS_MODE != 0);
        assert!(!r.est.position_ok());
        let err_before = r.err();
        let (p, s) = (r.params.clone(), r.sensors.clone());
        assert!(r.est.set_source(2, &p, &s));
        assert!(!r.est.set_source(4, &p, &s));
        r.run(30.0, 2.0);
        let rep = r.est.report();
        assert!(rep.pos_horiz_variance < 0.5, "{rep:?}");
        // error does not grow much beyond what it was at the switch
        assert!(
            r.err() < err_before + 3.0,
            "err {} before {}",
            r.err(),
            err_before
        );
        assert!(
            r.est
                .take_messages()
                .iter()
                .any(|m| m.contains("source set 2"))
        );
        // back to GPS resets to GPS position
        r.env.gps_jam = 0.0;
        r.run(1.0, 2.0);
        let (p, s) = (r.params.clone(), r.sensors.clone());
        r.est.set_source(1, &p, &s);
        r.run(5.0, 2.0);
        // the estimate follows GPS again (GPS itself carries its own post-jam error)
        let g = r.sensors.gps.unwrap();
        let gps_err = (r.est.pos - r.origin.ned_to(&g.lla)).xy().norm();
        assert!(gps_err < 1.5, "estimate vs GPS {gps_err}");
        assert!(r.est.position_ok());
    }

    #[test]
    fn glitch_rejected_then_reset() {
        let mut r = Rig::new();
        r.est.pos.z = -10.0;
        r.run(5.0, 0.0);
        r.env.apply(
            &crate::scenario::ScenarioEvent::SpoofStart {
                offset_n: 100.0,
                offset_e: 0.0,
                offset_d: 0.0,
                drift_n: 0.0,
                drift_e: 0.0,
            },
            r.t,
        );
        r.run(3.0, 0.0);
        assert!(r.est.report().flags & flags::GPS_GLITCHING != 0);
        assert!(r.err() < 3.0);
        r.run(10.0, 0.0);
        assert!(r.est.take_messages().iter().any(|m| m.contains("Glitch")));
    }

    #[test]
    fn source_set_parsing_and_optflow() {
        let p = ParamStore::new();
        let s1 = SourceSet::from_params(&p, 1);
        assert!(s1.uses_gps() && !s1.uses_extnav());
        let s2 = SourceSet::from_params(&p, 2);
        assert!(s2.uses_extnav());
        let mut r = Rig::new();
        r.params.set("FLOW_TYPE", 6.0).unwrap();
        r.est.pos.z = -10.0;
        r.run(5.0, 1.0);
        let (p, s) = (r.params.clone(), r.sensors.clone());
        r.est.set_source(3, &p, &s);
        r.env.gps_jam = 1.0;
        r.run(10.0, 1.0);
        // velocity aided by flow: horizontal rel position stays valid
        assert!(r.est.report().flags & flags::VELOCITY_HORIZ != 0);
        assert!((r.est.vel.x - 1.0).abs() < 0.5);
        assert!(r.est.time_since_posxy() > 5.0);
    }
}
