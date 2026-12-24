//! Vehicle physics: multicopter rigid body (quad-X, motor lag, expo thrust curve, drag), a simple
//! fixed-wing point-mass model, a rover bicycle model, wind/turbulence and a battery.
//!
//! Frames: position/velocity in NED relative to the simulation origin (ground at d = 0); attitude is the
//! body→NED rotation; body axes x forward, y right, z down.

use nalgebra::{UnitQuaternion, Vector3};
use rand::Rng;
use rand_distr::{Distribution, Normal};
use serde::{Deserialize, Serialize};

use crate::geo::GRAVITY;

pub type V3 = Vector3<f64>;
pub type Quat = UnitQuaternion<f64>;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum VehicleKind {
    #[default]
    Copter,
    Plane,
    Rover,
}

impl VehicleKind {
    pub fn parse(s: &str) -> Option<VehicleKind> {
        match s.to_ascii_lowercase().as_str() {
            "copter" | "quad" | "multicopter" => Some(VehicleKind::Copter),
            "plane" | "fixedwing" | "fixed-wing" => Some(VehicleKind::Plane),
            "rover" | "car" => Some(VehicleKind::Rover),
            _ => None,
        }
    }
}

/// Rigid-body state shared by all models.
#[derive(Debug, Clone, PartialEq)]
pub struct RigidState {
    pub pos: V3,
    pub vel: V3,
    pub att: Quat,
    /// Body rates (rad/s).
    pub rates: V3,
    /// Linear acceleration in NED (m/s², gravity included in dynamics, i.e. dv/dt).
    pub accel: V3,
    pub on_ground: bool,
}

impl Default for RigidState {
    fn default() -> Self {
        Self { pos: V3::zeros(), vel: V3::zeros(), att: Quat::identity(), rates: V3::zeros(), accel: V3::zeros(), on_ground: true }
    }
}

impl RigidState {
    /// (roll, pitch, yaw) in radians.
    pub fn euler(&self) -> (f64, f64, f64) {
        self.att.euler_angles()
    }
    /// Specific force in body frame (what an accelerometer measures, m/s²).
    pub fn specific_force_body(&self) -> V3 {
        let f_ned = self.accel - V3::new(0.0, 0.0, GRAVITY);
        self.att.inverse_transform_vector(&f_ned)
    }
    /// Height above ground (m, up positive).
    pub fn height(&self) -> f64 {
        -self.pos.z
    }
    fn ground_contact(&mut self) {
        if self.pos.z >= 0.0 {
            self.pos.z = 0.0;
            if self.vel.z > 0.0 {
                self.vel.z = 0.0;
            }
            self.on_ground = true;
        } else {
            self.on_ground = false;
        }
    }
}

/// Thrust fraction (0..1 of max) from motor command with ArduPilot's MOT_THST_EXPO curve.
pub fn thrust_curve(cmd: f64, expo: f64) -> f64 {
    let u = cmd.clamp(0.0, 1.0);
    (1.0 - expo) * u + expo * u * u
}

/// Inverse of [`thrust_curve`].
pub fn inverse_thrust_curve(frac: f64, expo: f64) -> f64 {
    let f = frac.clamp(0.0, 1.0);
    if expo.abs() < 1e-6 {
        return f;
    }
    ((-(1.0 - expo) + ((1.0 - expo).powi(2) + 4.0 * expo * f).sqrt()) / (2.0 * expo)).clamp(0.0, 1.0)
}

/// Quad-X multicopter (ArduCopter motor order: 1 front-right CCW, 2 back-left CCW, 3 front-left CW,
/// 4 back-right CW).
#[derive(Debug, Clone, PartialEq)]
pub struct CopterModel {
    pub mass: f64,
    /// Distance from centre to motor (m).
    pub arm: f64,
    pub inertia: V3,
    /// Max thrust per motor (N).
    pub tmax: f64,
    pub expo: f64,
    pub motor_tau: f64,
    /// Yaw torque per newton of thrust (N·m/N).
    pub yaw_coeff: f64,
    pub drag_lin: f64,
    pub drag_quad: f64,
    /// Current motor commands after lag (0..1).
    pub motors: [f64; 4],
}

/// Per-motor (roll, pitch, yaw) mixing factors.
pub const QUAD_X_MIX: [(f64, f64, f64); 4] = [(-1.0, 1.0, 1.0), (1.0, -1.0, 1.0), (1.0, 1.0, -1.0), (-1.0, -1.0, -1.0)];

impl Default for CopterModel {
    fn default() -> Self {
        let mass = 1.5;
        let expo = 0.65;
        // choose tmax so hover is at MOT_THST_HOVER ≈ 0.35 thrust fraction... cmd ~0.45
        let hover_frac = 0.32;
        Self {
            mass,
            arm: 0.25,
            inertia: V3::new(0.015, 0.015, 0.028),
            tmax: mass * GRAVITY / (4.0 * hover_frac),
            expo,
            motor_tau: 0.02,
            yaw_coeff: 0.02,
            drag_lin: 0.15,
            drag_quad: 0.06,
            motors: [0.0; 4],
        }
    }
}

impl CopterModel {
    /// Motor commands (0..1) producing total thrust `t` (N) and body torques.
    pub fn mix(&self, t: f64, torque: V3) -> [f64; 4] {
        let a = self.arm / std::f64::consts::SQRT_2;
        let mut out = [0.0; 4];
        for (i, (r, p, y)) in QUAD_X_MIX.iter().enumerate() {
            let ti = t / 4.0 + r * torque.x / (4.0 * a) + p * torque.y / (4.0 * a) + y * torque.z / (4.0 * self.yaw_coeff);
            out[i] = inverse_thrust_curve(ti / self.tmax, self.expo);
        }
        out
    }

    /// Thrust per motor (N) from current motor states.
    pub fn motor_thrusts(&self) -> [f64; 4] {
        self.motors.map(|m| thrust_curve(m, self.expo) * self.tmax)
    }

    /// Hover thrust fraction of max.
    pub fn hover_throttle(&self) -> f64 {
        inverse_thrust_curve(self.mass * GRAVITY / (4.0 * self.tmax), self.expo)
    }

    /// Integrate one step with motor commands `cmd` and air velocity `wind` (NED).
    pub fn step(&mut self, s: &mut RigidState, cmd: [f64; 4], wind: V3, dt: f64) {
        let k = if self.motor_tau > 0.0 { (dt / self.motor_tau).min(1.0) } else { 1.0 };
        for (m, c) in self.motors.iter_mut().zip(cmd) {
            let c = if c.is_finite() { c.clamp(0.0, 1.0) } else { 0.0 };
            *m += (c - *m) * k;
        }
        let th = self.motor_thrusts();
        let total: f64 = th.iter().sum();
        let a = self.arm / std::f64::consts::SQRT_2;
        let mut torque = V3::zeros();
        for (ti, (r, p, y)) in th.iter().zip(QUAD_X_MIX) {
            torque.x += r * a * ti;
            torque.y += p * a * ti;
            torque.z += y * self.yaw_coeff * ti;
        }
        // rotational dynamics with light aerodynamic damping
        let iw = self.inertia.component_mul(&s.rates);
        let wdot = (torque - s.rates.cross(&iw) - s.rates * 0.002).component_div(&self.inertia);
        s.rates += wdot * dt;
        let dq = Quat::from_scaled_axis(s.rates * dt);
        s.att = s.att * dq;
        // translational
        let thrust_ned = s.att.transform_vector(&V3::new(0.0, 0.0, -total));
        let air = s.vel - wind;
        let drag = -air * self.drag_lin - air * air.norm() * self.drag_quad;
        let mut acc = (thrust_ned + drag) / self.mass + V3::new(0.0, 0.0, GRAVITY);
        if s.on_ground && acc.z > 0.0 && s.pos.z >= 0.0 {
            // resting on the ground: normal force cancels downward acceleration; friction
            acc = V3::new(0.0, 0.0, 0.0);
            s.vel = V3::zeros();
            let (_, _, yaw) = s.euler();
            s.att = Quat::from_euler_angles(0.0, 0.0, yaw);
            s.rates = V3::zeros();
        }
        s.accel = acc;
        s.vel += acc * dt;
        s.pos += s.vel * dt;
        s.ground_contact();
    }

    /// Electrical current estimate (A) from thrust.
    pub fn current(&self) -> f64 {
        0.5 + self.motor_thrusts().iter().map(|t| 0.9 * t.max(0.0).powf(1.5)).sum::<f64>()
    }
}

/// Fixed-wing point-mass model with first-order bank/flight-path response.
#[derive(Debug, Clone, PartialEq)]
pub struct PlaneModel {
    pub mass: f64,
    pub max_thrust: f64,
    pub drag_k: f64,
    pub stall_speed: f64,
    pub airspeed: f64,
    pub bank: f64,
    pub gamma: f64,
    pub heading: f64,
}

impl Default for PlaneModel {
    fn default() -> Self {
        Self { mass: 2.5, max_thrust: 20.0, drag_k: 0.035, stall_speed: 10.0, airspeed: 0.0, bank: 0.0, gamma: 0.0, heading: 0.0 }
    }
}

/// Plane control inputs.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct PlaneCmd {
    pub bank: f64,
    pub gamma: f64,
    pub throttle: f64,
}

impl PlaneModel {
    pub fn step(&mut self, s: &mut RigidState, cmd: PlaneCmd, wind: V3, dt: f64) {
        let bank_cmd = if cmd.bank.is_finite() { cmd.bank.clamp(-0.8, 0.8) } else { 0.0 };
        let gamma_cmd = if cmd.gamma.is_finite() { cmd.gamma.clamp(-0.35, 0.35) } else { 0.0 };
        let thr = if cmd.throttle.is_finite() { cmd.throttle.clamp(0.0, 1.0) } else { 0.0 };
        let flying = self.airspeed > self.stall_speed * 1.1 || !s.on_ground;
        self.bank += (if flying { bank_cmd } else { 0.0 } - self.bank) * (dt / 0.6).min(1.0);
        let gamma_target = if flying { gamma_cmd } else { 0.0 };
        self.gamma += (gamma_target - self.gamma) * (dt / 1.0).min(1.0);
        if self.airspeed < self.stall_speed && !s.on_ground {
            // stalled: nose drops
            self.gamma = (self.gamma - 0.5 * dt).max(-0.5);
        }
        let drag = self.drag_k * self.airspeed * self.airspeed + if s.on_ground { 0.8 * self.airspeed } else { 0.0 };
        let vdot = (thr * self.max_thrust - drag) / self.mass - GRAVITY * self.gamma.sin();
        self.airspeed = (self.airspeed + vdot * dt).max(0.0);
        if self.airspeed > 1.0 {
            self.heading = crate::geo::wrap_pi(self.heading + GRAVITY * self.bank.tan() / self.airspeed.max(5.0) * dt);
        }
        let v_air = V3::new(
            self.airspeed * self.gamma.cos() * self.heading.cos(),
            self.airspeed * self.gamma.cos() * self.heading.sin(),
            -self.airspeed * self.gamma.sin(),
        );
        let new_vel = if s.on_ground && self.gamma <= 0.0 { V3::new(v_air.x, v_air.y, 0.0) } else { v_air + wind };
        s.accel = (new_vel - s.vel) / dt.max(1e-6);
        let old_rates = s.att.euler_angles();
        s.vel = new_vel;
        s.pos += s.vel * dt;
        s.att = Quat::from_euler_angles(self.bank, self.gamma + 0.05, self.heading);
        s.rates = V3::new((self.bank - old_rates.0) / dt.max(1e-6), 0.0, GRAVITY * self.bank.tan() / self.airspeed.max(5.0));
        s.ground_contact();
        if s.on_ground {
            self.gamma = self.gamma.max(0.0);
        }
    }
}

/// Rover: kinematic bicycle with speed dynamics.
#[derive(Debug, Clone, PartialEq)]
pub struct RoverModel {
    pub wheelbase: f64,
    pub max_accel: f64,
    pub max_speed: f64,
    pub max_steer: f64,
    pub speed: f64,
    pub heading: f64,
}

impl Default for RoverModel {
    fn default() -> Self {
        Self { wheelbase: 0.5, max_accel: 3.0, max_speed: 8.0, max_steer: 0.6, speed: 0.0, heading: 0.0 }
    }
}

/// Rover inputs: throttle -1..1, steering -1..1.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct RoverCmd {
    pub throttle: f64,
    pub steering: f64,
}

impl RoverModel {
    pub fn step(&mut self, s: &mut RigidState, cmd: RoverCmd, dt: f64) {
        let thr = if cmd.throttle.is_finite() { cmd.throttle.clamp(-1.0, 1.0) } else { 0.0 };
        let steer = if cmd.steering.is_finite() { cmd.steering.clamp(-1.0, 1.0) } else { 0.0 } * self.max_steer;
        let target = thr * self.max_speed;
        let dv = (target - self.speed).clamp(-self.max_accel * dt, self.max_accel * dt);
        self.speed += dv;
        let yaw_rate = self.speed * steer.tan() / self.wheelbase;
        self.heading = crate::geo::wrap_pi(self.heading + yaw_rate * dt);
        let new_vel = V3::new(self.speed * self.heading.cos(), self.speed * self.heading.sin(), 0.0);
        s.accel = (new_vel - s.vel) / dt.max(1e-6);
        s.vel = new_vel;
        s.pos += s.vel * dt;
        s.pos.z = 0.0;
        s.att = Quat::from_euler_angles(0.0, 0.0, self.heading);
        s.rates = V3::new(0.0, 0.0, yaw_rate);
        s.on_ground = true;
    }
}

/// Wind with first-order turbulence.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Turbulence {
    pub state: V3,
}

impl Turbulence {
    /// Update turbulence of 1-sigma `sigma` (m/s) with ~2 s correlation; returns the turbulent component.
    pub fn step<R: Rng>(&mut self, sigma: f64, dt: f64, rng: &mut R) -> V3 {
        if sigma <= 0.0 || !sigma.is_finite() {
            self.state = V3::zeros();
            return self.state;
        }
        let tau = 2.0;
        let a = (dt / tau).min(1.0);
        let n = Normal::new(0.0, sigma * (2.0 * a).sqrt()).ok();
        let mut w = || n.map(|d| d.sample(rng)).unwrap_or(0.0);
        self.state = self.state * (1.0 - a) + V3::new(w(), w(), w() * 0.3);
        self.state
    }
}

/// Lithium battery: open-circuit voltage from state of charge, internal resistance, sag.
#[derive(Debug, Clone, PartialEq)]
pub struct Battery {
    pub cells: u32,
    pub capacity_mah: f64,
    pub consumed_mah: f64,
    pub internal_r: f64,
    pub voltage: f64,
    pub current: f64,
}

impl Default for Battery {
    fn default() -> Self {
        Self { cells: 4, capacity_mah: 5000.0, consumed_mah: 0.0, internal_r: 0.015, voltage: 16.8, current: 0.0 }
    }
}

impl Battery {
    /// Remaining fraction 0..1.
    pub fn soc(&self) -> f64 {
        if self.capacity_mah <= 0.0 { 0.0 } else { (1.0 - self.consumed_mah / self.capacity_mah).clamp(0.0, 1.0) }
    }
    pub fn step(&mut self, current_a: f64, sag_v: f64, dt: f64) {
        let i = if current_a.is_finite() { current_a.max(0.0) } else { 0.0 };
        self.current = i;
        self.consumed_mah += i * dt / 3.6;
        let soc = self.soc();
        let ocv = 3.3 + 0.9 * soc - if soc < 0.1 { (0.1 - soc) * 4.0 } else { 0.0 };
        self.voltage = (f64::from(self.cells) * ocv - i * self.internal_r - sag_v).max(0.0);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;
    use rand::SeedableRng;

    #[test]
    fn kinds_and_curves() {
        assert_eq!(VehicleKind::parse("Quad"), Some(VehicleKind::Copter));
        assert_eq!(VehicleKind::parse("plane"), Some(VehicleKind::Plane));
        assert_eq!(VehicleKind::parse("rover"), Some(VehicleKind::Rover));
        assert_eq!(VehicleKind::parse("boat"), None);
        for u in [0.0, 0.2, 0.5, 0.9, 1.0] {
            assert_relative_eq!(inverse_thrust_curve(thrust_curve(u, 0.65), 0.65), u, epsilon = 1e-9);
        }
        assert_relative_eq!(inverse_thrust_curve(0.3, 0.0), 0.3);
        assert_eq!(thrust_curve(2.0, 0.5), 1.0);
    }

    #[test]
    fn rigid_state_helpers() {
        let mut s = RigidState::default();
        assert_relative_eq!(s.specific_force_body().z, -GRAVITY);
        s.pos.z = -3.0;
        assert_relative_eq!(s.height(), 3.0);
        assert_eq!(s.euler(), (0.0, 0.0, 0.0));
    }

    #[test]
    fn copter_hovers_with_hover_throttle_and_mixes_torques() {
        let mut m = CopterModel::default();
        let mut s = RigidState { pos: V3::new(0.0, 0.0, -10.0), on_ground: false, ..Default::default() };
        let h = m.hover_throttle();
        m.motors = [h; 4];
        for _ in 0..400 {
            m.step(&mut s, [h; 4], V3::zeros(), 0.0025);
        }
        assert!(s.vel.norm() < 0.05, "{:?}", s.vel);
        let mix = m.mix(m.mass * GRAVITY, V3::zeros());
        for v in mix {
            assert_relative_eq!(v, h, epsilon = 1e-9);
        }
        // positive roll torque increases left motors (2,3)
        let r = m.mix(m.mass * GRAVITY, V3::new(0.1, 0.0, 0.0));
        assert!(r[1] > r[0] && r[2] > r[3]);
        let y = m.mix(m.mass * GRAVITY, V3::new(0.0, 0.0, 0.05));
        assert!(y[0] > y[2]);
        assert!(m.current() > 5.0);
        // falls and rests on the ground without going below it
        for _ in 0..4000 {
            m.step(&mut s, [0.0; 4], V3::zeros(), 0.0025);
        }
        assert!(s.on_ground);
        assert_eq!(s.pos.z, 0.0);
        m.step(&mut s, [f64::NAN; 4], V3::zeros(), 0.0025);
        assert_eq!(s.pos.z, 0.0);
    }

    #[test]
    fn plane_takes_off_and_turns() {
        let mut p = PlaneModel::default();
        let mut s = RigidState::default();
        for _ in 0..2000 {
            p.step(&mut s, PlaneCmd { bank: 0.0, gamma: 0.15, throttle: 1.0 }, V3::zeros(), 0.01);
        }
        assert!(s.height() > 5.0, "h={}", s.height());
        let h0 = p.heading;
        for _ in 0..200 {
            p.step(&mut s, PlaneCmd { bank: 0.5, gamma: 0.0, throttle: 0.7 }, V3::zeros(), 0.01);
        }
        assert!(p.heading > h0);
        // throttle off: stalls & comes down eventually
        for _ in 0..20000 {
            p.step(&mut s, PlaneCmd { bank: 0.0, gamma: -0.1, throttle: 0.0 }, V3::zeros(), 0.01);
        }
        assert!(s.on_ground);
    }

    #[test]
    fn rover_drives() {
        let mut r = RoverModel::default();
        let mut s = RigidState::default();
        for _ in 0..300 {
            r.step(&mut s, RoverCmd { throttle: 0.5, steering: 0.0 }, 0.01);
        }
        assert!(s.pos.x > 5.0);
        for _ in 0..100 {
            r.step(&mut s, RoverCmd { throttle: 0.5, steering: 1.0 }, 0.01);
        }
        assert!(r.heading > 0.5);
        assert_eq!(s.pos.z, 0.0);
    }

    #[test]
    fn turbulence_and_battery() {
        let mut rng = rand::rngs::StdRng::seed_from_u64(1);
        let mut t = Turbulence::default();
        assert_eq!(t.step(0.0, 0.01, &mut rng), V3::zeros());
        let mut maxv: f64 = 0.0;
        for _ in 0..1000 {
            maxv = maxv.max(t.step(2.0, 0.01, &mut rng).norm());
        }
        assert!(maxv > 0.1 && maxv < 20.0);
        let mut b = Battery::default();
        b.step(20.0, 0.0, 1.0);
        assert!(b.voltage < 16.8 && b.voltage > 15.0);
        b.step(f64::NAN, 1.0, 1.0);
        assert_eq!(b.current, 0.0);
        b.consumed_mah = 4900.0;
        b.step(10.0, 0.0, 1.0);
        assert!(b.voltage < 14.0);
        assert!(b.soc() < 0.05);
        b.capacity_mah = 0.0;
        assert_eq!(b.soc(), 0.0);
    }
}
