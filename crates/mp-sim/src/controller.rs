//! Flight control laws. Copter: ArduCopter-like cascade (position → velocity → acceleration →
//! attitude + thrust → body rates → torques → motor mix). Plane / rover: simple guidance to a point.
//! Position and velocity come from the estimator; attitude and rates from the (assumed good) AHRS.

use crate::geo::{GRAVITY, wrap_pi};
use crate::physics::{CopterModel, PlaneCmd, Quat, RigidState, RoverCmd, V3};

/// What the autopilot wants the vehicle to do this step (sim NED frame).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Setpoint {
    /// Motors stopped (disarmed).
    Idle,
    /// Armed but idling on the ground (spin at MOT_SPIN_ARM).
    SpinArm,
    /// Stabilize: lean angles (rad), yaw rate (rad/s), throttle 0..1 (0.5 ≈ hover).
    Manual {
        roll: f64,
        pitch: f64,
        yaw_rate: f64,
        throttle: f64,
    },
    /// AltHold: lean angles, yaw rate, climb rate (m/s, up positive).
    AltHold {
        roll: f64,
        pitch: f64,
        yaw_rate: f64,
        climb: f64,
    },
    /// Velocity in NED with optional yaw.
    Velocity { vel: V3, yaw: Option<f64> },
    /// Position target with speed limits (m/s) and optional yaw (rad).
    Position {
        pos: V3,
        yaw: Option<f64>,
        speed_xy: f64,
        speed_up: f64,
        speed_down: f64,
    },
    /// Hold horizontal position, descend at `rate` (m/s).
    Land { xy: V3, rate: f64, yaw: Option<f64> },
}

/// Estimated navigation state passed to controllers.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NavState {
    pub pos: V3,
    pub vel: V3,
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct CopterController {
    vel_int: V3,
    yaw_target: Option<f64>,
    /// Last commanded throttle fraction (for vibration / battery).
    pub throttle: f64,
    /// Last horizontal target for NAV_CONTROLLER_OUTPUT.
    pub last_target: Option<V3>,
    pub angle_max: f64,
    /// Tricopter yaw-servo command (rad) from the last update.
    pub tri_servo: f64,
}

impl CopterController {
    pub fn new() -> Self {
        Self {
            angle_max: 30f64.to_radians(),
            ..Default::default()
        }
    }

    fn vel_to_accel(&mut self, nav: &NavState, vel_des: V3, dt: f64) -> V3 {
        let err = vel_des - nav.vel;
        self.vel_int += V3::new(err.x * 0.5, err.y * 0.5, err.z * 1.0) * dt;
        self.vel_int = self.vel_int.map(|v| v.clamp(-3.0, 3.0));
        let mut a = V3::new(err.x * 2.0, err.y * 2.0, err.z * 4.0) + self.vel_int;
        let amax = GRAVITY * self.angle_max.tan();
        let h = a.xy().norm();
        if h > amax {
            a.x *= amax / h;
            a.y *= amax / h;
        }
        a.z = a.z.clamp(-8.0, 8.0);
        a
    }

    /// Desired attitude and collective thrust (N) for an acceleration demand.
    fn accel_to_att(&self, a: V3, yaw: f64, mass: f64) -> (Quat, f64) {
        let f = (a - V3::new(0.0, 0.0, GRAVITY)) * mass; // required thrust force (NED)
        let mut zb = -f;
        if zb.norm() < 1e-6 {
            zb = V3::new(0.0, 0.0, 1.0);
        }
        let zb = zb.normalize();
        let xc = V3::new(yaw.cos(), yaw.sin(), 0.0);
        let mut yb = zb.cross(&xc);
        if yb.norm() < 1e-6 {
            yb = V3::new(0.0, 1.0, 0.0);
        }
        let yb = yb.normalize();
        let xb = yb.cross(&zb);
        let m = nalgebra::Matrix3::from_columns(&[xb, yb, zb]);
        let q = Quat::from_rotation_matrix(&nalgebra::Rotation3::from_matrix_unchecked(m));
        (q, f.norm())
    }

    fn att_rate_to_motors(
        &mut self,
        model: &CopterModel,
        s: &RigidState,
        q_des: Quat,
        yaw_rate_ff: f64,
        thrust: f64,
    ) -> Vec<f64> {
        let q_err = s.att.inverse() * q_des;
        let (w, v) = (q_err.w, q_err.imag());
        let sign = if w < 0.0 { -1.0 } else { 1.0 };
        let mut rate_des = v * 2.0 * sign * 7.0;
        rate_des.z = rate_des.z.clamp(-1.5, 1.5) * 0.6 + yaw_rate_ff;
        rate_des = rate_des.map(|r| r.clamp(-4.0, 4.0));
        let torque = model.inertia.component_mul(&((rate_des - s.rates) * 25.0));
        // tilt compensation of thrust
        let (roll, pitch, _) = s.euler();
        let tilt = (roll.cos() * pitch.cos()).max(0.5);
        let t = (thrust / tilt).clamp(0.0, model.motor_count() as f64 * model.tmax * 0.95);
        let out = model.mix(t, torque);
        if model.frame == crate::physics::MotorFrame::Tri {
            let rear = out
                .get(2)
                .map(|c| crate::physics::thrust_curve(*c, model.expo) * model.tmax)
                .unwrap_or(0.0);
            self.tri_servo = model.tri_servo_for(torque.z, rear);
        }
        out
    }

    /// Compute motor commands for `sp`.
    pub fn update(
        &mut self,
        model: &CopterModel,
        s: &RigidState,
        nav: &NavState,
        sp: Setpoint,
        dt: f64,
    ) -> Vec<f64> {
        let n = model.motor_count();
        self.tri_servo = 0.0;
        let (_, _, yaw_now) = s.euler();
        let weight = model.mass * GRAVITY;
        let yaw_hold = |this: &mut Self, yaw: Option<f64>| -> f64 {
            let y = yaw.or(this.yaw_target).unwrap_or(yaw_now);
            this.yaw_target = Some(y);
            y
        };
        let out = match sp {
            Setpoint::Idle => {
                self.vel_int = V3::zeros();
                self.yaw_target = None;
                self.last_target = None;
                vec![0.0; n]
            }
            Setpoint::SpinArm => {
                self.vel_int = V3::zeros();
                self.yaw_target = Some(yaw_now);
                vec![0.1; n]
            }
            Setpoint::Manual {
                roll,
                pitch,
                yaw_rate,
                throttle,
            } => {
                self.yaw_target = None;
                let q = Quat::from_euler_angles(
                    roll.clamp(-self.angle_max, self.angle_max),
                    pitch.clamp(-self.angle_max, self.angle_max),
                    yaw_now,
                );
                let thrust = weight * (throttle.clamp(0.0, 1.0) / 0.5);
                if throttle <= 0.02 && s.on_ground {
                    vec![0.1; n]
                } else {
                    self.att_rate_to_motors(model, s, q, yaw_rate, thrust)
                }
            }
            Setpoint::AltHold {
                roll,
                pitch,
                yaw_rate,
                climb,
            } => {
                self.yaw_target = None;
                let vz_des = -climb;
                let err = vz_des - nav.vel.z;
                self.vel_int.z = (self.vel_int.z + err * dt).clamp(-3.0, 3.0);
                let az = (err * 4.0 + self.vel_int.z).clamp(-8.0, 8.0);
                let thrust = model.mass * (GRAVITY - az);
                let q = Quat::from_euler_angles(
                    roll.clamp(-self.angle_max, self.angle_max),
                    pitch.clamp(-self.angle_max, self.angle_max),
                    yaw_now,
                );
                if s.on_ground && climb <= 0.0 {
                    vec![0.1; n]
                } else {
                    self.att_rate_to_motors(model, s, q, yaw_rate, thrust)
                }
            }
            Setpoint::Velocity { vel, yaw } => {
                let y = yaw_hold(self, yaw);
                let a = self.vel_to_accel(nav, vel, dt);
                let (q, t) = self.accel_to_att(a, y, model.mass);
                self.att_rate_to_motors(model, s, q, 0.0, t)
            }
            Setpoint::Position {
                pos,
                yaw,
                speed_xy,
                speed_up,
                speed_down,
            } => {
                self.last_target = Some(pos);
                let y = yaw_hold(self, yaw);
                let e = pos - nav.pos;
                // sqrt controller horizontally for smooth arrival
                let dist = e.xy().norm();
                let v_xy = if dist > 1e-6 {
                    let sp = (dist * 1.0)
                        .min((2.0 * 2.5 * dist).sqrt())
                        .min(speed_xy.max(0.1));
                    e.xy() / dist * sp
                } else {
                    nalgebra::Vector2::zeros()
                };
                let vz = (e.z * 1.0).clamp(-speed_up.max(0.1), speed_down.max(0.1));
                let a = self.vel_to_accel(nav, V3::new(v_xy.x, v_xy.y, vz), dt);
                let (q, t) = self.accel_to_att(a, y, model.mass);
                self.att_rate_to_motors(model, s, q, 0.0, t)
            }
            Setpoint::Land { xy, rate, yaw } => {
                self.last_target = Some(xy);
                let y = yaw_hold(self, yaw);
                let e = xy - nav.pos;
                let vxy = V3::new(e.x, e.y, 0.0) * 0.8;
                let a = self.vel_to_accel(
                    nav,
                    V3::new(vxy.x.clamp(-2.0, 2.0), vxy.y.clamp(-2.0, 2.0), rate.abs()),
                    dt,
                );
                let (q, t) = self.accel_to_att(a, y, model.mass);
                if s.on_ground {
                    vec![0.1; n]
                } else {
                    self.att_rate_to_motors(model, s, q, 0.0, t)
                }
            }
        };
        self.throttle = out.iter().sum::<f64>() / n.max(1) as f64;
        out
    }
}

/// Fixed-wing guidance: fly toward `target` at `alt_d` (NED down) and `speed` (m/s airspeed).
pub fn plane_guidance(
    s: &RigidState,
    nav: &NavState,
    airspeed: f64,
    target: V3,
    speed: f64,
) -> PlaneCmd {
    let d = target - nav.pos;
    let bearing = d.y.atan2(d.x);
    let (_, _, yaw) = s.euler();
    let err = wrap_pi(bearing - yaw);
    let bank = (err * 1.2).clamp(-0.7, 0.7);
    let alt_err = -(target.z - nav.pos.z); // positive = need to climb
    let gamma = (alt_err * 0.03).clamp(-0.2, 0.25);
    let throttle = (0.55 + 0.12 * (speed - airspeed) + gamma * 1.5).clamp(0.0, 1.0);
    PlaneCmd {
        bank,
        gamma,
        throttle,
    }
}

/// Fixed-wing loiter around `center` with `radius` (positive = clockwise).
pub fn plane_loiter(
    s: &RigidState,
    nav: &NavState,
    airspeed: f64,
    center: V3,
    radius: f64,
    speed: f64,
) -> PlaneCmd {
    let r = nav.pos - center;
    let ang = r.y.atan2(r.x);
    let dir = if radius >= 0.0 { 1.0 } else { -1.0 };
    let lead = ang + dir * 0.6;
    let rad = radius.abs().max(20.0);
    let tgt = center + V3::new(rad * lead.cos(), rad * lead.sin(), 0.0);
    plane_guidance(s, nav, airspeed, V3::new(tgt.x, tgt.y, center.z), speed)
}

/// Rover guidance to `target` at `speed` (m/s) with maximum speed `max_speed`.
pub fn rover_guidance(
    s: &RigidState,
    nav: &NavState,
    target: V3,
    speed: f64,
    max_speed: f64,
) -> RoverCmd {
    let d = target - nav.pos;
    let dist = d.xy().norm();
    if dist < 0.5 {
        return RoverCmd {
            throttle: 0.0,
            steering: 0.0,
        };
    }
    let (_, _, yaw) = s.euler();
    let err = wrap_pi(d.y.atan2(d.x) - yaw);
    let sp = speed.min(dist * 0.8).min(max_speed);
    RoverCmd {
        throttle: (sp / max_speed.max(0.1)) * err.cos().max(0.2),
        steering: (err * 1.5).clamp(-1.0, 1.0),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::physics::{PlaneModel, RoverModel};

    fn sim_copter(sp: Setpoint, secs: f64, start: RigidState) -> RigidState {
        let mut m = CopterModel::default();
        let mut c = CopterController::new();
        let mut s = start;
        m.motors = vec![m.hover_throttle(); 4];
        let dt = 0.0025;
        for _ in 0..(secs / dt) as usize {
            let nav = NavState {
                pos: s.pos,
                vel: s.vel,
            };
            let cmd = c.update(&m, &s, &nav, sp, dt);
            m.step(&mut s, &cmd, c.tri_servo, V3::zeros(), dt);
        }
        s
    }

    #[test]
    fn every_motor_frame_flies_a_position_move_with_yaw() {
        for f in crate::physics::MotorFrame::ALL {
            let mut m = CopterModel::for_frame(f);
            let mut c = CopterController::new();
            let mut s = airborne(-10.0);
            m.motors = vec![m.hover_throttle(); m.motor_count()];
            let dt = 0.0025;
            let sp = Setpoint::Position {
                pos: V3::new(8.0, -4.0, -12.0),
                yaw: Some(1.0),
                speed_xy: 5.0,
                speed_up: 2.5,
                speed_down: 1.5,
            };
            let mut servo_seen = 0.0f64;
            for _ in 0..(15.0 / dt) as usize {
                let nav = NavState {
                    pos: s.pos,
                    vel: s.vel,
                };
                let cmd = c.update(&m, &s, &nav, sp, dt);
                assert_eq!(cmd.len(), m.motor_count());
                servo_seen = servo_seen.max(c.tri_servo.abs());
                m.step(&mut s, &cmd, c.tri_servo, V3::zeros(), dt);
            }
            assert!(
                (s.pos - V3::new(8.0, -4.0, -12.0)).norm() < 0.5,
                "{f:?} at {:?}",
                s.pos
            );
            assert!((s.euler().2 - 1.0).abs() < 0.1, "{f:?} yaw {}", s.euler().2);
            if f == crate::physics::MotorFrame::Tri {
                assert!(servo_seen > 0.0);
            }
        }
    }

    fn airborne(z: f64) -> RigidState {
        RigidState {
            pos: V3::new(0.0, 0.0, z),
            on_ground: false,
            ..Default::default()
        }
    }

    #[test]
    fn position_hold_and_move() {
        let s = sim_copter(
            Setpoint::Position {
                pos: V3::new(0.0, 0.0, -10.0),
                yaw: None,
                speed_xy: 5.0,
                speed_up: 2.5,
                speed_down: 1.5,
            },
            10.0,
            airborne(-10.0),
        );
        assert!(
            (s.pos - V3::new(0.0, 0.0, -10.0)).norm() < 0.2,
            "{:?}",
            s.pos
        );
        let s = sim_copter(
            Setpoint::Position {
                pos: V3::new(20.0, -10.0, -15.0),
                yaw: Some(1.0),
                speed_xy: 5.0,
                speed_up: 2.5,
                speed_down: 1.5,
            },
            20.0,
            airborne(-10.0),
        );
        assert!(
            (s.pos - V3::new(20.0, -10.0, -15.0)).norm() < 0.5,
            "{:?}",
            s.pos
        );
        assert!((s.euler().2 - 1.0).abs() < 0.1);
    }

    #[test]
    fn takeoff_from_ground_and_land() {
        let s = sim_copter(
            Setpoint::Position {
                pos: V3::new(0.0, 0.0, -5.0),
                yaw: None,
                speed_xy: 5.0,
                speed_up: 2.5,
                speed_down: 1.5,
            },
            8.0,
            RigidState::default(),
        );
        assert!((s.pos.z + 5.0).abs() < 0.3, "{:?}", s.pos);
        let s = sim_copter(
            Setpoint::Land {
                xy: V3::zeros(),
                rate: 1.0,
                yaw: None,
            },
            10.0,
            s,
        );
        assert!(s.on_ground);
    }

    #[test]
    fn velocity_althold_manual() {
        let s = sim_copter(
            Setpoint::Velocity {
                vel: V3::new(3.0, 0.0, 0.0),
                yaw: None,
            },
            5.0,
            airborne(-10.0),
        );
        assert!((s.vel.x - 3.0).abs() < 0.3, "{:?}", s.vel);
        let s = sim_copter(
            Setpoint::AltHold {
                roll: 0.0,
                pitch: 0.0,
                yaw_rate: 0.0,
                climb: 1.0,
            },
            3.0,
            airborne(-10.0),
        );
        assert!((s.vel.z + 1.0).abs() < 0.3, "{:?}", s.vel);
        let s = sim_copter(
            Setpoint::Manual {
                roll: 0.0,
                pitch: 0.0,
                yaw_rate: 0.5,
                throttle: 0.5,
            },
            2.0,
            airborne(-10.0),
        );
        assert!(s.rates.z > 0.3, "{:?}", s.rates);
        let s = sim_copter(
            Setpoint::Manual {
                roll: 0.0,
                pitch: 0.0,
                yaw_rate: 0.0,
                throttle: 0.0,
            },
            1.0,
            RigidState::default(),
        );
        assert!(s.on_ground);
        let s = sim_copter(Setpoint::Idle, 0.5, RigidState::default());
        assert!(s.on_ground);
        let s = sim_copter(Setpoint::SpinArm, 0.5, RigidState::default());
        assert!(s.on_ground);
    }

    #[test]
    fn plane_and_rover_guidance() {
        let mut p = PlaneModel {
            airspeed: 18.0,
            ..Default::default()
        };
        let mut s = RigidState {
            pos: V3::new(0.0, 0.0, -50.0),
            on_ground: false,
            ..Default::default()
        };
        let target = V3::new(0.0, 500.0, -60.0);
        for _ in 0..3000 {
            let nav = NavState {
                pos: s.pos,
                vel: s.vel,
            };
            let cmd = plane_guidance(&s, &nav, p.airspeed, target, 18.0);
            p.step(&mut s, cmd, V3::zeros(), 0.01);
        }
        assert!((s.pos - target).xy().norm() < 200.0, "{:?}", s.pos);
        for _ in 0..3000 {
            let nav = NavState {
                pos: s.pos,
                vel: s.vel,
            };
            let cmd = plane_loiter(&s, &nav, p.airspeed, target, 60.0, 18.0);
            p.step(&mut s, cmd, V3::zeros(), 0.01);
        }
        assert!((s.pos - target).xy().norm() < 150.0);
        let mut r = RoverModel::default();
        let mut s = RigidState::default();
        for _ in 0..3000 {
            let nav = NavState {
                pos: s.pos,
                vel: s.vel,
            };
            let cmd = rover_guidance(&s, &nav, V3::new(10.0, 10.0, 0.0), 3.0, r.max_speed);
            r.step(&mut s, cmd, 0.01);
        }
        assert!(
            (s.pos - V3::new(10.0, 10.0, 0.0)).norm() < 1.0,
            "{:?}",
            s.pos
        );
    }
}
