//! The simulator: physics + sensors + estimator + autopilot + scenario, stepped at a fixed rate.
//! Deterministic for a given seed; runs as fast as the CPU allows (tests) or paced by the server.

use rand::SeedableRng;
use rand::rngs::StdRng;
use serde::{Deserialize, Serialize};

use crate::autopilot::{ApContext, ApEvent, Autopilot, CameraCommand, CameraShot, Mode, severity};
use crate::calibration::{AccelCal, MagCal};
use crate::controller::{
    CopterController, NavState, Setpoint, plane_guidance, plane_loiter, rover_guidance,
};
use crate::dataflash::{FlightRecorder, Sample};
use crate::estimator::Estimator;
use crate::geo::{GRAVITY, Lla};
use crate::mission::MissionStore;
use crate::params::ParamStore;
use crate::physics::{
    Battery, CopterModel, MotorFrame, PlaneCmd, PlaneModel, RigidState, RoverCmd, RoverModel,
    SubCmd, SubModel, Turbulence, V3, VehicleKind,
};
use crate::scenario::{Environment, Scenario, ScenarioRunner};
use crate::sensors::{FrameError, Sensors};
use crate::terrain::{self, TerrainFn};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SimConfig {
    pub kind: VehicleKind,
    /// Simulation origin / takeoff point (ground level).
    pub home: Lla,
    pub seed: u64,
    /// Physics rate (Hz).
    pub physics_hz: f64,
    /// Simulated frame mistake in the external-nav output.
    pub ext_nav_frame_error: FrameError,
    pub sysid: u8,
    /// Multicopter frame (ignored for other kinds).
    #[serde(default)]
    pub frame: MotorFrame,
}

impl Default for SimConfig {
    fn default() -> Self {
        Self {
            kind: VehicleKind::Copter,
            // ArduPilot SITL default location (CMAC, Canberra).
            home: Lla::new(-35.363261, 149.165230, 584.0),
            seed: 1,
            physics_hz: 400.0,
            ext_nav_frame_error: FrameError::None,
            sysid: 1,
            frame: MotorFrame::QuadX,
        }
    }
}

/// The complete simulated vehicle.
pub struct Sim {
    pub config: SimConfig,
    pub t: f64,
    pub truth: RigidState,
    pub copter: CopterModel,
    pub plane: PlaneModel,
    pub rover: RoverModel,
    pub sub: SubModel,
    pub sensors: Sensors,
    pub est: Estimator,
    pub ap: Autopilot,
    pub params: ParamStore,
    pub missions: MissionStore,
    pub env: Environment,
    pub battery: Battery,
    pub last_setpoint: Setpoint,
    /// Motor / thruster outputs 0..1 (copter: one per motor; plane: throttle; rover: throttle,
    /// steering; sub: forward, lateral, vertical, yaw), as shown in SERVO_OUTPUT_RAW.
    pub motor_out: Vec<f64>,
    /// Tricopter yaw servo (rad).
    pub tri_servo: f64,
    /// Active MAV_CMD_DO_MOTOR_TEST: (motor index 0-based, throttle 0..1, end time).
    pub motor_test: Option<(usize, f64, f64)>,
    /// Camera: distance trigger (m, 0 = off), photos taken, last trigger position.
    pub cam_trigger_dist: f64,
    pub cam_count: u16,
    cam_last_pos: Option<V3>,
    /// DataFlash logs of the simulated flights (one per arming).
    pub recorder: FlightRecorder,
    pub accel_cal: AccelCal,
    pub mag_cal: MagCal,
    terrain: TerrainFn,
    events_logged: usize,
    was_armed: bool,
    scenario: Option<ScenarioRunner>,
    scenario_t0: f64,
    rng: StdRng,
    turbulence: Turbulence,
    ctrl: CopterController,
    events: Vec<ApEvent>,
    plane_loiter_center: Option<V3>,
}

/// Build an autopilot context from split borrows.
macro_rules! ctx {
    ($s:expr) => {
        ApContext {
            t: $s.t,
            est: &$s.est,
            truth: &$s.truth,
            params: &$s.params,
            missions: &$s.missions,
            battery_v: $s.battery.voltage,
            sim_origin: $s.config.home,
            gps_3d_fix: $s.sensors.gps.is_some_and(|g| g.has_3d_fix()),
            gps_sats: $s.sensors.gps.map(|g| g.sats).unwrap_or(0),
            terrain: &*$s.terrain,
        }
    };
}

impl Sim {
    pub fn new(config: SimConfig) -> Self {
        let mut rng = StdRng::seed_from_u64(config.seed);
        let mut sensors = Sensors::new(&mut rng);
        sensors.vio.config.frame_error = config.ext_nav_frame_error;
        sensors.slam.config.frame_error = config.ext_nav_frame_error;
        let mut params = ParamStore::new();
        let _ = params.set("SYSID_THISMAV", f32::from(config.sysid));
        if config.kind == VehicleKind::Plane {
            let _ = params.set("WPNAV_SPEED", 1800.0);
        }
        if config.kind == VehicleKind::Copter {
            let _ = params.set("FRAME_CLASS", f32::from(config.frame.frame_class()));
            let _ = params.set("FRAME_TYPE", f32::from(config.frame.frame_type()));
        }
        if config.kind == VehicleKind::Sub {
            // underwater there is no GPS: the "VIO" sensor stands in for a DVL / USBL position source
            for (n, v) in [
                ("EK3_SRC1_POSXY", 6.0),
                ("EK3_SRC1_VELXY", 6.0),
                ("EK3_SRC1_POSZ", 1.0),
                ("EK3_SRC1_VELZ", 0.0),
                ("EK3_SRC1_YAW", 1.0),
                ("WPNAV_SPEED", 100.0),
            ] {
                let _ = params.set(n, v);
            }
        }
        let terrain = if config.kind == VehicleKind::Sub {
            terrain::flat(-30.0)
        } else {
            terrain::flat(0.0)
        };
        let mut ap = Autopilot::new(config.kind);
        ap.wp_speed = params.f("WPNAV_SPEED", 500.0) / 100.0;
        Self {
            t: 0.0,
            copter: CopterModel::for_frame(config.frame),
            plane: PlaneModel::default(),
            rover: RoverModel::default(),
            sub: SubModel::default(),
            sensors,
            est: Estimator::new(config.home),
            ap,
            params,
            missions: MissionStore::default(),
            env: Environment::default(),
            battery: Battery::default(),
            last_setpoint: Setpoint::Idle,
            motor_out: vec![
                0.0;
                if config.kind == VehicleKind::Copter {
                    config.frame.motor_count()
                } else {
                    4
                }
            ],
            tri_servo: 0.0,
            motor_test: None,
            cam_trigger_dist: 0.0,
            cam_count: 0,
            cam_last_pos: None,
            recorder: FlightRecorder::new(),
            accel_cal: AccelCal::default(),
            mag_cal: MagCal::new([18.0, -42.0, 11.0]),
            events_logged: 0,
            was_armed: false,
            truth: RigidState {
                ground_d: -terrain(0.0, 0.0),
                pos: V3::new(0.0, 0.0, -terrain(0.0, 0.0)),
                on_ground: config.kind != VehicleKind::Sub,
                ..Default::default()
            },
            terrain,
            scenario: None,
            scenario_t0: 0.0,
            rng,
            turbulence: Turbulence::default(),
            ctrl: CopterController::new(),
            events: Vec::new(),
            plane_loiter_center: None,
            config,
        }
    }

    /// Load a scenario: applies its parameters now and schedules its events relative to now.
    pub fn load_scenario(&mut self, sc: Scenario) {
        for (n, v) in &sc.params {
            if self.params.set(n, *v).is_err() {
                self.params.insert(n, *v, crate::params::ParamType::Real32);
            }
        }
        self.events.push(ApEvent::StatusText(
            severity::INFO,
            format!("Scenario: {}", sc.name),
        ));
        self.scenario = Some(ScenarioRunner::new(sc));
        self.scenario_t0 = self.t;
    }

    /// Physics time step (s).
    pub fn dt(&self) -> f64 {
        let hz = match self.config.kind {
            VehicleKind::Copter => self.config.physics_hz,
            _ => self.config.physics_hz.min(100.0),
        };
        1.0 / hz.clamp(10.0, 2000.0)
    }

    /// Advance one physics step.
    pub fn step(&mut self) {
        let dt = self.dt();
        self.t += dt;
        let t = self.t;
        // scenario
        if let Some(r) = self.scenario.as_mut() {
            for e in r.due(t - self.scenario_t0) {
                self.env.apply(&e, t);
            }
        }
        self.env.update(t);
        for (n, v) in std::mem::take(&mut self.env.pending_params) {
            let _ = self.params.set(&n, v);
        }
        // terrain under the vehicle
        self.truth.ground_d = -(self.terrain)(self.truth.pos.x, self.truth.pos.y);
        self.sensors.underwater = self.config.kind == VehicleKind::Sub && self.truth.pos.z > 0.3;
        // sensors & estimator
        self.sensors.update(
            t,
            dt,
            &self.truth,
            &self.env,
            &self.params,
            &self.config.home,
            self.ctrl.throttle,
            &mut self.rng,
        );
        self.est
            .update(t, dt, &self.truth, &self.sensors, &self.params);
        if self.ap.home.is_none() && !self.ap.armed && self.est.position_ok() {
            if let Some(g) = self.est.global() {
                self.ap.set_home(g);
            }
        }
        for m in self.est.take_messages() {
            self.events.push(ApEvent::StatusText(severity::INFO, m));
        }
        // autopilot
        let sp = {
            let ctx = ctx!(self);
            self.ap.step(&ctx)
        };
        for e in self.ap.take_events() {
            match e {
                ApEvent::Camera(c) => self.camera_command(c),
                other => self.events.push(other),
            }
        }
        self.camera_distance_trigger();
        self.last_setpoint = sp;
        // wind
        let base = if self.env.wind_speed > 0.0 || !self.env.gusts.is_empty() {
            self.env.wind()
        } else {
            let spd = self.params.f("SIM_WIND_SPD", 0.0);
            let from = self.params.f("SIM_WIND_DIR", 180.0).to_radians();
            V3::new(-spd * from.cos(), -spd * from.sin(), 0.0)
        };
        let turb_sigma = self.env.turbulence.max(self.params.f("SIM_WIND_TURB", 0.0));
        let wind = base + self.turbulence.step(turb_sigma, dt, &mut self.rng);
        let nav = NavState {
            pos: self.est.pos,
            vel: self.est.vel,
        };
        let motor_test = self
            .motor_test
            .filter(|(_, _, until)| t < *until && !self.ap.armed);
        if self.motor_test.is_some() && motor_test.is_none() {
            self.motor_test = None;
        }
        let current = match self.config.kind {
            VehicleKind::Copter => {
                let mut cmd = self.ctrl.update(&self.copter, &self.truth, &nav, sp, dt);
                if let Some((m, thr, _)) = motor_test {
                    cmd = vec![0.0; self.copter.motor_count()];
                    if let Some(c) = cmd.get_mut(m) {
                        *c = thr;
                    }
                }
                self.tri_servo = self.ctrl.tri_servo;
                self.copter
                    .step(&mut self.truth, &cmd, self.tri_servo, wind, dt);
                self.motor_out = cmd;
                if self.ap.armed || motor_test.is_some() {
                    self.copter.current()
                } else {
                    0.3
                }
            }
            VehicleKind::Plane => {
                let cmd = self.plane_cmd(sp, &nav);
                self.motor_out = vec![cmd.throttle, 0.0, 0.0, 0.0];
                self.ctrl.throttle = cmd.throttle;
                self.plane.step(&mut self.truth, cmd, wind, dt);
                0.3 + cmd.throttle * 25.0
            }
            VehicleKind::Rover => {
                let cmd = self.rover_cmd(sp, &nav);
                self.motor_out = vec![cmd.throttle, cmd.steering, 0.0, 0.0];
                self.ctrl.throttle = cmd.throttle.abs();
                self.rover.step(&mut self.truth, cmd, dt);
                0.3 + cmd.throttle.abs() * 10.0
            }
            VehicleKind::Sub => {
                let cmd = if self.ap.armed {
                    self.sub_cmd(sp, &nav)
                } else {
                    SubCmd::default()
                };
                self.motor_out = vec![cmd.forward, cmd.lateral, cmd.vertical, cmd.yaw_rate];
                self.ctrl.throttle =
                    (cmd.forward.abs() + cmd.lateral.abs() + cmd.vertical.abs()) / 3.0;
                self.sub.step(&mut self.truth, cmd, wind * 0.05, dt);
                self.sub.current()
            }
        };
        self.battery.step(current, self.env.batt_sag_v, dt);
        self.record();
    }

    fn record(&mut self) {
        let armed = self.ap.armed;
        if armed && !self.was_armed {
            let params: Vec<(String, f32)> = self
                .params
                .iter()
                .map(|p| (p.name.clone(), p.value))
                .collect();
            self.recorder
                .start(self.t, &params, &format!("{:?}", self.config.kind));
        }
        for e in self.events.get(self.events_logged..).unwrap_or_default() {
            if let ApEvent::StatusText(_, txt) = e {
                self.recorder.message(self.t, txt);
            }
        }
        self.events_logged = self.events.len();
        if self.recorder.recording() {
            let (roll, pitch, yaw) = self.truth.euler();
            let g = self.sensors.gps.as_ref();
            let est = self.est.global().unwrap_or(self.config.home);
            let rep = self.est.report();
            let vio = self
                .sensors
                .vio
                .latest()
                .map(|r| ([r.pos.x, r.pos.y, r.pos.z], r.quality));
            let sample = Sample {
                t: self.t,
                roll: roll.to_degrees(),
                pitch: pitch.to_degrees(),
                yaw: crate::geo::wrap_2pi(yaw).to_degrees(),
                des_roll: roll.to_degrees(),
                des_pitch: pitch.to_degrees(),
                des_yaw: crate::geo::wrap_2pi(yaw).to_degrees(),
                lat: est.lat,
                lon: est.lon,
                alt: est.alt,
                rel_alt: self.relative_alt(),
                gps_fix: g.map(|g| g.fix_type).unwrap_or(0),
                gps_sats: g.map(|g| g.sats).unwrap_or(0),
                gps_hdop: g.map(|g| g.hdop).unwrap_or(99.0),
                gps_lat: g.map(|g| g.lla.lat).unwrap_or(0.0),
                gps_lon: g.map(|g| g.lla.lon).unwrap_or(0.0),
                gps_alt: g.map(|g| g.lla.alt).unwrap_or(0.0),
                gps_spd: g.map(|g| g.vel.xy().norm()).unwrap_or(0.0),
                volt: self.battery.voltage,
                curr: self.battery.current,
                curr_tot: self.battery.consumed_mah,
                ekf_vel_var: f64::from(rep.velocity_variance),
                ekf_pos_var: f64::from(rep.pos_horiz_variance),
                ekf_hgt_var: f64::from(rep.pos_vert_variance),
                ekf_mag_var: f64::from(rep.compass_variance),
                source_set: self.est.active_set,
                throttle: self.throttle(),
                vio,
                rcou: self.servo_pwm(),
                mode: self.ap.mode.custom_mode(self.config.kind).unwrap_or(0) as u8,
                mode_name: self.ap.mode.name_for(self.config.kind).to_string(),
            };
            self.recorder.sample(&sample);
        }
        if !armed && self.was_armed {
            self.recorder.stop();
        }
        self.was_armed = armed;
    }

    /// SERVO_OUTPUT_RAW channels 1-8 (PWM µs). Copter motors map 0..1 → 1000..2000 (1000 when disarmed
    /// unless a motor test runs); tricopter yaw servo on channel 7; plane throttle on 3; rover
    /// throttle/steering on 3/1; sub thrusters centred at 1500.
    pub fn servo_pwm(&self) -> [u16; 8] {
        use crate::geo::sat_u16;
        let mut out = [0u16; 8];
        let unipolar = |x: f64| sat_u16(1000.0 + 1000.0 * x.clamp(0.0, 1.0));
        let bipolar = |x: f64| sat_u16(1500.0 + 500.0 * x.clamp(-1.0, 1.0));
        let live = self.ap.armed || self.motor_test.is_some();
        match self.config.kind {
            VehicleKind::Copter => {
                for (i, m) in self.motor_out.iter().take(8).enumerate() {
                    out[i] = if live { unipolar(*m) } else { 1000 };
                }
                if self.config.frame == MotorFrame::Tri {
                    out[6] = bipolar(self.tri_servo / crate::physics::TRI_SERVO_MAX);
                }
            }
            VehicleKind::Plane => {
                out[0] = 1500;
                out[1] = 1500;
                out[2] = if live {
                    unipolar(self.motor_out.first().copied().unwrap_or(0.0))
                } else {
                    1000
                };
                out[3] = 1500;
            }
            VehicleKind::Rover => {
                out[0] = bipolar(self.motor_out.get(1).copied().unwrap_or(0.0));
                out[2] = if live {
                    bipolar(self.motor_out.first().copied().unwrap_or(0.0))
                } else {
                    1500
                };
            }
            VehicleKind::Sub => {
                for (i, m) in self.motor_out.iter().take(6).enumerate() {
                    out[i] = bipolar(*m);
                }
            }
        }
        out
    }

    fn plane_cmd(&mut self, sp: Setpoint, nav: &NavState) -> PlaneCmd {
        let v = self.plane.airspeed;
        let s = &self.truth;
        match sp {
            Setpoint::Idle | Setpoint::SpinArm => PlaneCmd::default(),
            Setpoint::Manual {
                roll,
                pitch,
                throttle,
                ..
            } => PlaneCmd {
                bank: roll,
                gamma: pitch * 0.5,
                throttle,
            },
            Setpoint::AltHold { roll, climb, .. } => PlaneCmd {
                bank: roll,
                gamma: (climb / v.max(5.0)).atan(),
                throttle: 0.6,
            },
            Setpoint::Velocity { vel, .. } => {
                if vel.norm() < 0.5 {
                    let c = *self.plane_loiter_center.get_or_insert(nav.pos);
                    plane_loiter(s, nav, v, c, 60.0, 18.0)
                } else {
                    self.plane_loiter_center = None;
                    plane_guidance(s, nav, v, nav.pos + vel * 20.0, vel.norm().max(15.0))
                }
            }
            Setpoint::Position { pos, speed_xy, .. } => {
                let holding = self
                    .plane_loiter_center
                    .is_some_and(|c| (c - pos).norm() < 1.0);
                if !holding {
                    self.plane_loiter_center = None;
                }
                let speed = speed_xy.max(14.0);
                if s.on_ground {
                    let rotate = v > self.plane.stall_speed * 1.3;
                    PlaneCmd {
                        bank: 0.0,
                        gamma: if rotate { 0.15 } else { 0.0 },
                        throttle: 1.0,
                    }
                } else if s.height_agl() < 15.0 && (pos.z - nav.pos.z) < -5.0 {
                    // initial climb-out: wings level
                    PlaneCmd {
                        bank: 0.0,
                        gamma: 0.15,
                        throttle: 1.0,
                    }
                } else if holding || (pos - nav.pos).xy().norm() < 30.0 {
                    // arrived: circle the point (hysteresis until the target changes)
                    self.plane_loiter_center = Some(pos);
                    plane_loiter(s, nav, v, pos, 60.0, speed)
                } else {
                    plane_guidance(s, nav, v, pos, speed)
                }
            }
            Setpoint::Land { xy, .. } => {
                let h = s.height_agl();
                if s.on_ground {
                    PlaneCmd::default()
                } else if h < 3.0 {
                    PlaneCmd {
                        bank: 0.0,
                        gamma: -0.03,
                        throttle: 0.0,
                    }
                } else {
                    let mut c = plane_guidance(s, nav, v, V3::new(xy.x, xy.y, 0.0), 14.0);
                    c.gamma = c.gamma.clamp(-0.1, 0.0);
                    c.throttle = c.throttle.min(0.35);
                    c
                }
            }
        }
    }

    fn rover_cmd(&mut self, sp: Setpoint, nav: &NavState) -> RoverCmd {
        let maxs = self.rover.max_speed;
        match sp {
            Setpoint::Position { pos, speed_xy, .. } => {
                rover_guidance(&self.truth, nav, pos, speed_xy.min(maxs), maxs)
            }
            Setpoint::Velocity { vel, .. } if vel.xy().norm() > 0.1 => {
                rover_guidance(&self.truth, nav, nav.pos + vel * 5.0, vel.xy().norm(), maxs)
            }
            Setpoint::Manual {
                yaw_rate,
                throttle,
                pitch,
                ..
            } => {
                let thr = if throttle > 0.02 {
                    (throttle - 0.5) * 2.0
                } else {
                    -pitch
                };
                RoverCmd {
                    throttle: thr,
                    steering: (yaw_rate / 3.5).clamp(-1.0, 1.0),
                }
            }
            _ => RoverCmd::default(),
        }
    }

    fn sub_cmd(&mut self, sp: Setpoint, nav: &NavState) -> SubCmd {
        let heading = self.sub.heading;
        let (sh, ch) = heading.sin_cos();
        let to_body = |v: V3| V3::new(v.x * ch + v.y * sh, -v.x * sh + v.y * ch, v.z);
        let max = V3::new(self.sub.max_speed, self.sub.max_speed, self.sub.max_vz);
        let yaw_to = |y: Option<f64>| {
            y.map(|y| (crate::geo::wrap_pi(y - heading) * 1.5).clamp(-1.0, 1.0))
                .unwrap_or(0.0)
        };
        let from_vel = |v: V3, yaw: Option<f64>| {
            let b = to_body(v);
            SubCmd {
                forward: b.x / max.x,
                lateral: b.y / max.y,
                vertical: b.z / max.z,
                yaw_rate: yaw_to(yaw),
            }
        };
        match sp {
            Setpoint::Idle | Setpoint::SpinArm => SubCmd::default(),
            Setpoint::Manual {
                roll,
                pitch,
                yaw_rate,
                throttle,
            } => SubCmd {
                forward: -pitch / 0.5,
                lateral: roll / 0.5,
                vertical: (0.5 - throttle) * 2.0,
                yaw_rate,
            },
            Setpoint::AltHold {
                roll,
                pitch,
                yaw_rate,
                climb,
            } => SubCmd {
                forward: -pitch / 0.5,
                lateral: roll / 0.5,
                vertical: (-climb / max.z).clamp(-1.0, 1.0),
                yaw_rate,
            },
            Setpoint::Velocity { vel, yaw } => from_vel(vel, yaw),
            Setpoint::Position {
                pos, yaw, speed_xy, ..
            } => {
                let e = pos - nav.pos;
                let mut v = e * 0.6;
                let lim = speed_xy.min(max.x).max(0.1);
                if v.xy().norm() > lim {
                    let k = lim / v.xy().norm();
                    v.x *= k;
                    v.y *= k;
                }
                v.z = v.z.clamp(-max.z, max.z);
                from_vel(v - nav.vel * 0.2, yaw)
            }
            Setpoint::Land { xy, yaw, .. } => {
                // SURFACE: ascend, hold horizontal position
                let e = xy - nav.pos;
                let mut c = from_vel(V3::new(e.x * 0.5, e.y * 0.5, 0.0), yaw);
                c.vertical = -1.0;
                c
            }
        }
    }

    /// Execute a camera command (trigger now / distance trigger).
    pub fn camera_command(&mut self, c: CameraCommand) {
        match c {
            CameraCommand::TriggerNow => self.take_photo(),
            CameraCommand::TriggerDistance(d) => {
                self.cam_trigger_dist = d.max(0.0);
                self.cam_last_pos = None;
                if d > 0.0 {
                    self.take_photo();
                }
            }
        }
    }

    fn camera_distance_trigger(&mut self) {
        if self.cam_trigger_dist <= 0.0 || !self.ap.armed {
            return;
        }
        let p = self.est.pos;
        match self.cam_last_pos {
            Some(l) if (p - l).xy().norm() >= self.cam_trigger_dist => self.take_photo(),
            None => self.cam_last_pos = Some(p),
            _ => {}
        }
    }

    /// Take a photo now (CAMERA_FEEDBACK is sent by the server).
    pub fn take_photo(&mut self) {
        let (roll, pitch, yaw) = self.truth.euler();
        self.cam_last_pos = Some(self.est.pos);
        let lla = self
            .est
            .global()
            .unwrap_or_else(|| self.config.home.offset(&self.truth.pos));
        let shot = CameraShot {
            seq: self.cam_count,
            t: self.t,
            lla,
            alt_rel: self.relative_alt(),
            roll,
            pitch,
            yaw,
        };
        self.cam_count = self.cam_count.wrapping_add(1);
        self.events.push(ApEvent::CameraShot(shot));
    }

    /// MAV_CMD_DO_MOTOR_TEST: spin motor `motor` (1-based) at `throttle` 0..1 for `secs` (disarmed only).
    pub fn motor_test(&mut self, motor: usize, throttle: f64, secs: f64) -> Result<(), String> {
        if self.ap.armed {
            return Err("Motor test: vehicle is armed".into());
        }
        let n = self.motor_out.len();
        if motor == 0 || motor > n {
            return Err(format!("Motor test: motor {motor} out of range 1..{n}"));
        }
        self.motor_test = Some((
            motor - 1,
            throttle.clamp(0.0, 1.0),
            self.t + secs.clamp(0.0, 30.0),
        ));
        self.events.push(ApEvent::StatusText(
            severity::INFO,
            format!("starting motor test {motor}"),
        ));
        Ok(())
    }

    /// Replace the terrain model (height above the simulation origin at local north/east).
    pub fn set_terrain(&mut self, t: TerrainFn) {
        self.terrain = t;
        let g = -(self.terrain)(self.truth.pos.x, self.truth.pos.y);
        self.truth.ground_d = g;
        if self.truth.on_ground || self.truth.pos.z > g {
            self.truth.pos.z = g;
        }
    }

    /// Terrain height above the simulation origin (m) at local (north, east).
    pub fn terrain_height(&self, n: f64, e: f64) -> f64 {
        (self.terrain)(n, e)
    }

    /// Terrain height (m above the origin) at a global location.
    pub fn terrain_at(&self, lla: &Lla) -> f64 {
        let p = self.config.home.ned_to(lla);
        self.terrain_height(p.x, p.y)
    }

    /// Run for `secs` of simulated time.
    pub fn run_for(&mut self, secs: f64) {
        let n = (secs / self.dt()).round().max(0.0) as u64;
        for _ in 0..n {
            self.step();
        }
    }

    /// Step until `cond` is true or `max_secs` elapse; returns true if the condition was met.
    pub fn run_until(&mut self, max_secs: f64, mut cond: impl FnMut(&Sim) -> bool) -> bool {
        let end = self.t + max_secs;
        while self.t < end {
            self.step();
            if cond(self) {
                return true;
            }
        }
        false
    }

    /// Drain pending events (status text, mode/arming changes, mission progress).
    pub fn take_events(&mut self) -> Vec<ApEvent> {
        self.events_logged = 0;
        std::mem::take(&mut self.events)
    }

    pub fn arm(&mut self, force: bool) -> Result<(), String> {
        let ctx = ctx!(self);
        let r = self.ap.arm(force, &ctx);
        self.events.extend(self.ap.take_events());
        r
    }

    pub fn disarm(&mut self, force: bool) -> Result<(), String> {
        let ctx = ctx!(self);
        let r = self.ap.disarm(force, &ctx);
        self.events.extend(self.ap.take_events());
        r
    }

    pub fn set_mode(&mut self, mode: Mode) -> Result<(), String> {
        let ctx = ctx!(self);
        let r = self.ap.set_mode(mode, &ctx);
        if let Err(e) = &r {
            self.events
                .push(ApEvent::StatusText(severity::WARNING, e.clone()));
        }
        self.events.extend(self.ap.take_events());
        r
    }

    pub fn takeoff(&mut self, alt_m: f64) -> Result<(), String> {
        let ctx = ctx!(self);
        let r = self.ap.takeoff(alt_m, &ctx);
        self.events.extend(self.ap.take_events());
        r
    }

    pub fn set_mission_current(&mut self, seq: u16) -> Result<(), String> {
        let ctx = ctx!(self);
        let r = self.ap.set_mission_current(seq, &ctx);
        self.events.extend(self.ap.take_events());
        r
    }

    /// Guided position target in the EKF-origin local NED frame (SET_POSITION_TARGET_LOCAL_NED).
    pub fn guided_local(&mut self, local: V3, yaw: Option<f64>) -> Result<(), String> {
        let off = self
            .est
            .origin
            .map(|o| self.config.home.ned_to(&o))
            .unwrap_or_default();
        self.ap.guided_position(local + off, yaw)
    }

    /// Guided position target at a global location.
    pub fn guided_global(&mut self, lla: Lla, yaw: Option<f64>) -> Result<(), String> {
        let p = self.config.home.ned_to(&lla);
        self.ap.guided_position(p, yaw)
    }

    pub fn guided_velocity(&mut self, vel: V3, yaw: Option<f64>) -> Result<(), String> {
        self.ap.guided_velocity(vel, yaw, self.t)
    }

    /// MAV_CMD_SET_EKF_SOURCE_SET.
    pub fn set_source_set(&mut self, set: u8) -> bool {
        let ok = self.est.set_source(set, &self.params, &self.sensors);
        for m in self.est.take_messages() {
            self.events.push(ApEvent::StatusText(severity::INFO, m));
        }
        ok
    }

    /// SET_GPS_GLOBAL_ORIGIN.
    pub fn set_ekf_origin(&mut self, lla: Lla) {
        self.est.set_origin(lla);
        for m in self.est.take_messages() {
            self.events.push(ApEvent::StatusText(severity::INFO, m));
        }
    }

    /// Estimated position above home (m).
    pub fn relative_alt(&self) -> f64 {
        self.ap.home_ned(&self.config.home).z - self.est.pos.z
    }

    /// Horizontal error of the estimate vs truth (m).
    pub fn estimate_error(&self) -> f64 {
        (self.est.pos - self.truth.pos).xy().norm()
    }

    /// Hover throttle estimate for the GCS (0..1).
    pub fn throttle(&self) -> f64 {
        self.ctrl.throttle
    }

    /// Ground speed of the truth (m/s).
    pub fn groundspeed(&self) -> f64 {
        self.truth.vel.xy().norm()
    }

    /// Airspeed (plane) or ground speed relative to air.
    pub fn airspeed(&self) -> f64 {
        match self.config.kind {
            VehicleKind::Plane => self.plane.airspeed,
            _ => self.groundspeed(),
        }
    }

    /// Last controller target (for NAV_CONTROLLER_OUTPUT).
    pub fn nav_target(&self) -> Option<V3> {
        match self.last_setpoint {
            Setpoint::Position { pos, .. } => Some(pos),
            Setpoint::Land { xy, .. } => Some(xy),
            _ => self.ctrl.last_target,
        }
    }

    /// Weight-normalised thrust demand (diagnostics).
    pub fn thrust_to_weight(&self) -> f64 {
        self.copter.motor_thrusts().iter().sum::<f64>() / (self.copter.mass * GRAVITY)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mission::MissionItem;
    use mavlink::dialects::ardupilotmega::{MavCmd, MavMissionType};

    fn ready_copter() -> Sim {
        let mut s = Sim::new(SimConfig::default());
        s.run_for(3.0); // GPS fix, origin, EKF converge
        s
    }

    #[test]
    fn idle_on_ground_and_estimator_converges() {
        let s = ready_copter();
        assert!(s.truth.on_ground);
        assert!(s.est.origin.is_some());
        assert!(s.est.position_ok());
        assert!(s.estimate_error() < 2.0);
        assert!(s.dt() > 0.0);
    }

    #[test]
    fn guided_takeoff_hover_and_land() {
        let mut s = ready_copter();
        s.set_mode(Mode::Guided).unwrap();
        s.arm(false).unwrap();
        assert!(s.takeoff(-1.0).is_err());
        s.takeoff(10.0).unwrap();
        assert!(
            s.run_until(20.0, |s| s.relative_alt() > 9.5),
            "alt {}",
            s.relative_alt()
        );
        // hover stable
        let p0 = s.truth.pos;
        s.run_for(10.0);
        assert!(
            (s.truth.pos - p0).norm() < 1.5,
            "drift {:?}",
            s.truth.pos - p0
        );
        assert!((s.relative_alt() - 10.0).abs() < 0.6);
        assert!((s.thrust_to_weight() - 1.0).abs() < 0.2);
        // guided local move
        s.guided_local(V3::new(15.0, 5.0, -10.0), None).unwrap();
        s.run_for(15.0);
        let local = s.est.local_ned();
        assert!(
            (local - V3::new(15.0, 5.0, -10.0)).norm() < 1.5,
            "{local:?}"
        );
        assert!(s.nav_target().is_some());
        // land
        s.set_mode(Mode::Land).unwrap();
        assert!(
            s.run_until(40.0, |s| !s.ap.armed),
            "landed? alt {}",
            s.relative_alt()
        );
        assert!(s.truth.on_ground);
        let ev = s.take_events();
        assert!(
            ev.iter()
                .any(|e| matches!(e, ApEvent::StatusText(_, t) if t.contains("Land complete")))
        );
    }

    #[test]
    fn auto_mission_completes_with_rtl() {
        let mut s = ready_copter();
        let h = s.config.home;
        let o = |n: f64, e: f64| h.offset(&V3::new(n, e, 0.0));
        let a = o(30.0, 0.0);
        let b = o(30.0, 30.0);
        s.missions.set(
            MavMissionType::MAV_MISSION_TYPE_MISSION,
            vec![
                MissionItem::nav(0, MavCmd::MAV_CMD_NAV_WAYPOINT, h.lat, h.lon, 0.0),
                MissionItem {
                    z: 10.0,
                    command: MavCmd::MAV_CMD_NAV_TAKEOFF,
                    ..Default::default()
                },
                MissionItem {
                    command: MavCmd::MAV_CMD_DO_CHANGE_SPEED,
                    param2: 6.0,
                    ..Default::default()
                },
                MissionItem::nav(3, MavCmd::MAV_CMD_NAV_WAYPOINT, a.lat, a.lon, 15.0),
                MissionItem::nav(4, MavCmd::MAV_CMD_NAV_WAYPOINT, b.lat, b.lon, 15.0),
                MissionItem {
                    command: MavCmd::MAV_CMD_DO_JUMP,
                    param1: 3.0,
                    param2: 1.0,
                    ..Default::default()
                },
                MissionItem {
                    command: MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH,
                    ..Default::default()
                },
            ],
        );
        s.set_mode(Mode::Auto).unwrap();
        s.arm(false).unwrap();
        let mut reached = Vec::new();
        let done = s.run_until(240.0, |s| !s.ap.armed && s.t > 10.0);
        for e in s.take_events() {
            if let ApEvent::ItemReached(n) = e {
                reached.push(n);
            }
        }
        assert!(
            done,
            "mission did not finish; mode {:?} idx {} alt {}",
            s.ap.mode,
            s.ap.mission_index,
            s.relative_alt()
        );
        assert_eq!(
            reached.iter().filter(|n| **n == 3).count(),
            2,
            "{reached:?}"
        );
        assert!(reached.contains(&1) && reached.contains(&4));
        assert!(s.truth.pos.xy().norm() < 3.0, "landed at {:?}", s.truth.pos);
        assert_eq!(s.ap.wp_speed, 6.0);
    }

    #[test]
    fn deterministic_for_seed() {
        let fly = |seed| {
            let mut s = Sim::new(SimConfig {
                seed,
                ..Default::default()
            });
            s.run_for(3.0);
            s.set_mode(Mode::Guided).unwrap();
            s.arm(false).unwrap();
            s.takeoff(5.0).unwrap();
            s.run_for(5.0);
            (s.truth.pos, s.est.pos)
        };
        assert_eq!(fly(3), fly(3));
        assert_ne!(fly(3).1, fly(4).1);
    }

    #[test]
    fn mode_and_arming_rejections() {
        let mut s = Sim::new(SimConfig::default());
        // no position yet
        assert!(s.set_mode(Mode::Guided).is_err());
        s.run_for(3.0);
        assert!(s.set_mode(Mode::Auto).is_err()); // no mission
        assert!(s.set_mode(Mode::SmartRtl).is_err());
        s.set_mode(Mode::Land).unwrap();
        assert!(s.arm(false).is_err());
        assert!(s.arm(true).is_ok());
        assert!(s.disarm(false).is_ok());
        assert!(s.set_mission_current(5).is_err());
        assert!(s.guided_velocity(V3::zeros(), None).is_err());
        assert!(s.guided_global(s.config.home, None).is_err());
    }

    #[test]
    fn gps_jam_then_switch_to_vio_bounds_error() {
        let mut s = ready_copter();
        s.set_mode(Mode::Guided).unwrap();
        s.arm(false).unwrap();
        s.takeoff(10.0).unwrap();
        s.run_for(12.0);
        s.guided_local(V3::new(10.0, 0.0, -10.0), None).unwrap();
        s.run_for(8.0);
        s.load_scenario(Scenario {
            name: "jam".into(),
            events: vec![crate::scenario::TimedEvent {
                at_s: 0.0,
                event: crate::scenario::ScenarioEvent::GpsJamStart { strength: 1.0 },
            }],
            ..Default::default()
        });
        s.run_for(2.0);
        assert!(s.sensors.gps.is_some_and(|g| !g.has_3d_fix()));
        assert!(s.set_source_set(2));
        s.run_for(40.0);
        assert!(s.ap.armed);
        assert_eq!(
            s.ap.mode,
            Mode::Guided,
            "EKF failsafe should not trigger on VIO"
        );
        let target_truth = s.config.home.ned_to(&s.est.origin.unwrap()) + V3::new(10.0, 0.0, -10.0);
        assert!(
            (s.truth.pos - target_truth).xy().norm() < 3.0,
            "pos err {}",
            (s.truth.pos - target_truth).xy().norm()
        );
        assert!(s.est.report().pos_horiz_variance < 0.5);
    }

    #[test]
    fn gps_jam_without_switch_triggers_ekf_failsafe() {
        let mut s = ready_copter();
        s.set_mode(Mode::Guided).unwrap();
        s.arm(false).unwrap();
        s.takeoff(10.0).unwrap();
        s.run_for(12.0);
        s.env.gps_jam = 1.0;
        assert!(
            s.run_until(30.0, |s| s.ap.mode == Mode::Land),
            "mode {:?} var {:?}",
            s.ap.mode,
            s.est.report()
        );
        assert!(
            s.take_events()
                .iter()
                .any(|e| matches!(e, ApEvent::StatusText(_, t) if t.contains("EKF Failsafe")))
        );
    }
}
