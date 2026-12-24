//! ArduCopter-like autopilot: flight modes, arming checks, failsafes (battery, GCS loss, EKF), geofence,
//! Guided targets and AUTO mission execution. Produces a [`Setpoint`] for the controllers each step.

use std::collections::HashMap;

use mavlink::dialects::ardupilotmega::{MavCmd, MavMissionType};
use serde::{Deserialize, Serialize};

use crate::controller::Setpoint;
use crate::estimator::Estimator;
use crate::geo::{Lla, e7_to_deg, wrap_pi};
use crate::mission::{MissionItem, MissionStore};
use crate::params::ParamStore;
use crate::physics::{RigidState, V3, VehicleKind};

/// Flight modes (ArduCopter names; mapped to Plane / Rover equivalents where they exist).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum Mode {
    Stabilize,
    AltHold,
    Auto,
    Guided,
    Loiter,
    Rtl,
    Land,
    PosHold,
    Brake,
    SmartRtl,
}

impl Mode {
    pub const ALL: [Mode; 10] = [
        Mode::Stabilize,
        Mode::AltHold,
        Mode::Auto,
        Mode::Guided,
        Mode::Loiter,
        Mode::Rtl,
        Mode::Land,
        Mode::PosHold,
        Mode::Brake,
        Mode::SmartRtl,
    ];

    /// HEARTBEAT custom_mode for this vehicle kind.
    pub fn custom_mode(self, kind: VehicleKind) -> Option<u32> {
        match kind {
            VehicleKind::Copter => Some(match self {
                Mode::Stabilize => 0,
                Mode::AltHold => 2,
                Mode::Auto => 3,
                Mode::Guided => 4,
                Mode::Loiter => 5,
                Mode::Rtl => 6,
                Mode::Land => 9,
                Mode::PosHold => 16,
                Mode::Brake => 17,
                Mode::SmartRtl => 21,
            }),
            VehicleKind::Plane => match self {
                Mode::Stabilize => Some(2),
                Mode::AltHold => Some(6),
                Mode::Auto => Some(10),
                Mode::Rtl => Some(11),
                Mode::Loiter => Some(12),
                Mode::Guided => Some(15),
                _ => None,
            },
            VehicleKind::Rover => match self {
                Mode::Stabilize => Some(0),
                Mode::Brake => Some(4),
                Mode::Loiter => Some(5),
                Mode::Auto => Some(10),
                Mode::Rtl => Some(11),
                Mode::SmartRtl => Some(12),
                Mode::Guided => Some(15),
                _ => None,
            },
            VehicleKind::Sub => match self {
                Mode::Stabilize => Some(0),
                Mode::AltHold => Some(2),
                Mode::Auto => Some(3),
                Mode::Guided => Some(4),
                Mode::Land => Some(9),
                Mode::PosHold => Some(16),
                _ => None,
            },
        }
    }

    pub fn from_custom(kind: VehicleKind, m: u32) -> Option<Mode> {
        Mode::ALL
            .iter()
            .copied()
            .find(|x| x.custom_mode(kind) == Some(m))
    }

    pub fn name(self) -> &'static str {
        match self {
            Mode::Stabilize => "STABILIZE",
            Mode::AltHold => "ALT_HOLD",
            Mode::Auto => "AUTO",
            Mode::Guided => "GUIDED",
            Mode::Loiter => "LOITER",
            Mode::Rtl => "RTL",
            Mode::Land => "LAND",
            Mode::PosHold => "POSHOLD",
            Mode::Brake => "BRAKE",
            Mode::SmartRtl => "SMART_RTL",
        }
    }

    /// Mode name as the vehicle's firmware reports it (ArduCopter / ArduPlane / Rover / ArduSub).
    pub fn name_for(self, kind: VehicleKind) -> &'static str {
        match (kind, self) {
            (VehicleKind::Plane, Mode::AltHold) => "FBWB",
            (VehicleKind::Rover, Mode::Stabilize) => "MANUAL",
            (VehicleKind::Rover, Mode::Brake) => "HOLD",
            (VehicleKind::Sub, Mode::AltHold) => "ALT_HOLD",
            (VehicleKind::Sub, Mode::Land) => "SURFACE",
            _ => self.name(),
        }
    }

    /// Parse a mode name for a vehicle kind (case-insensitive, either firmware or ArduCopter names).
    pub fn from_name(kind: VehicleKind, name: &str) -> Option<Mode> {
        let n = name.trim().to_ascii_uppercase().replace([' ', '-'], "_");
        Mode::ALL
            .iter()
            .copied()
            .filter(|m| m.custom_mode(kind).is_some())
            .find(|m| m.name_for(kind) == n || m.name() == n)
    }

    /// Every (mode, custom_mode number, name) available on a vehicle kind.
    pub fn table(kind: VehicleKind) -> Vec<(Mode, u32, &'static str)> {
        Mode::ALL
            .iter()
            .filter_map(|m| m.custom_mode(kind).map(|c| (*m, c, m.name_for(kind))))
            .collect()
    }

    /// Modes that need a horizontal position estimate.
    pub fn requires_position(self) -> bool {
        matches!(
            self,
            Mode::Auto
                | Mode::Guided
                | Mode::Loiter
                | Mode::Rtl
                | Mode::PosHold
                | Mode::Brake
                | Mode::SmartRtl
        )
    }
}

/// Things the server should tell the GCS about.
#[derive(Debug, Clone, PartialEq)]
pub enum ApEvent {
    /// MAV_SEVERITY value and text.
    StatusText(u8, String),
    MissionCurrent(u16),
    ItemReached(u16),
    ModeChanged(Mode),
    Armed(bool),
    HomeSet,
    /// Camera command from a mission item (executed by the simulator's camera).
    Camera(CameraCommand),
    /// A photo was taken (→ CAMERA_FEEDBACK).
    CameraShot(CameraShot),
}

/// Camera control from mission items / commands.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum CameraCommand {
    /// Take one photo now.
    TriggerNow,
    /// Trigger every `d` metres travelled (0 stops).
    TriggerDistance(f64),
}

/// One simulated photo.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CameraShot {
    pub seq: u16,
    pub t: f64,
    pub lla: Lla,
    /// Altitude above home (m).
    pub alt_rel: f64,
    pub roll: f64,
    pub pitch: f64,
    pub yaw: f64,
}

pub mod severity {
    pub const CRITICAL: u8 = 2;
    pub const WARNING: u8 = 4;
    pub const NOTICE: u8 = 5;
    pub const INFO: u8 = 6;
}

/// Mission item altitude is relative to terrain.
pub fn is_terrain_frame(it: &MissionItem) -> bool {
    matches!(
        it.frame,
        mavlink::dialects::ardupilotmega::MavFrame::MAV_FRAME_GLOBAL_TERRAIN_ALT
            | mavlink::dialects::ardupilotmega::MavFrame::MAV_FRAME_GLOBAL_TERRAIN_ALT_INT
    )
}

/// Read-only view of the simulation passed to the autopilot each step.
pub struct ApContext<'a> {
    pub t: f64,
    pub est: &'a Estimator,
    pub truth: &'a RigidState,
    pub params: &'a ParamStore,
    pub missions: &'a MissionStore,
    pub battery_v: f64,
    pub sim_origin: Lla,
    pub gps_3d_fix: bool,
    pub gps_sats: u8,
    /// Terrain height above the simulation origin (m) at local (north, east).
    pub terrain: &'a dyn Fn(f64, f64) -> f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum GuidedTarget {
    Hold,
    Position {
        pos: V3,
        yaw: Option<f64>,
    },
    Velocity {
        vel: V3,
        yaw: Option<f64>,
        until: f64,
    },
    Takeoff {
        alt_d: f64,
    },
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum RtlStage {
    Climb,
    Return,
    Loiter { until: f64 },
    Descend,
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct ItemState {
    started: f64,
    reached: Option<f64>,
    target: V3,
    /// Altitude above terrain for terrain-frame items (terrain following).
    terrain_alt: Option<f64>,
}

/// The autopilot.
#[derive(Debug, Clone)]
pub struct Autopilot {
    pub kind: VehicleKind,
    pub mode: Mode,
    pub armed: bool,
    pub home: Option<Lla>,
    pub rc: [u16; 16],
    rc_seen: bool,
    pub last_gcs_heartbeat: Option<f64>,
    pub guided: GuidedTarget,
    pub mission_index: u16,
    pub wp_speed: f64,
    item: Option<ItemState>,
    jump_counts: HashMap<u16, i32>,
    mission_done: bool,
    rtl: Option<(RtlStage, V3, f64)>,
    hold_pos: Option<V3>,
    land_xy: Option<V3>,
    landed_since: Option<f64>,
    smart_rtl: Vec<V3>,
    smart_idx: Option<usize>,
    batt_low_since: Option<f64>,
    batt_low_done: bool,
    batt_crt_done: bool,
    gcs_fs_done: bool,
    ekf_bad_since: Option<f64>,
    ekf_fs_done: bool,
    fence_breached: bool,
    pub fence_enabled_cmd: Option<bool>,
    events: Vec<ApEvent>,
    armed_at: f64,
}

/// ArduPilot force-arm/disarm magic number.
pub const FORCE_MAGIC: f32 = 21196.0;

fn norm(pwm: u16) -> f64 {
    ((f64::from(pwm) - 1500.0) / 500.0).clamp(-1.0, 1.0)
}

fn deadzone(x: f64, dz: f64) -> f64 {
    if x.abs() < dz {
        0.0
    } else {
        (x - dz * x.signum()) / (1.0 - dz)
    }
}

impl Autopilot {
    pub fn new(kind: VehicleKind) -> Self {
        let mut rc = [1500u16; 16];
        rc[2] = 1000;
        Self {
            kind,
            mode: match kind {
                VehicleKind::Copter
                | VehicleKind::Plane
                | VehicleKind::Rover
                | VehicleKind::Sub => Mode::Stabilize,
            },
            armed: false,
            home: None,
            rc,
            rc_seen: false,
            last_gcs_heartbeat: None,
            guided: GuidedTarget::Hold,
            mission_index: 0,
            wp_speed: 5.0,
            item: None,
            jump_counts: HashMap::new(),
            mission_done: false,
            rtl: None,
            hold_pos: None,
            land_xy: None,
            landed_since: None,
            smart_rtl: Vec::new(),
            smart_idx: None,
            batt_low_since: None,
            batt_low_done: false,
            batt_crt_done: false,
            gcs_fs_done: false,
            ekf_bad_since: None,
            ekf_fs_done: false,
            fence_breached: false,
            fence_enabled_cmd: None,
            events: Vec::new(),
            armed_at: 0.0,
        }
    }

    pub fn take_events(&mut self) -> Vec<ApEvent> {
        std::mem::take(&mut self.events)
    }

    fn text(&mut self, sev: u8, s: impl Into<String>) {
        self.events.push(ApEvent::StatusText(sev, s.into()));
    }

    /// Home in the sim NED frame.
    pub fn home_ned(&self, origin: &Lla) -> V3 {
        self.home.map(|h| origin.ned_to(&h)).unwrap_or_default()
    }

    pub fn set_home(&mut self, h: Lla) {
        self.home = Some(h);
        self.events.push(ApEvent::HomeSet);
    }

    pub fn set_rc_override(&mut self, ch: &[u16]) {
        for (i, v) in ch.iter().enumerate().take(16) {
            // 0 = release, 65535 / u16::MAX = ignore
            if *v != 0 && *v != u16::MAX {
                if let Some(c) = self.rc.get_mut(i) {
                    *c = (*v).clamp(800, 2200);
                }
            }
        }
        self.rc_seen = true;
    }

    pub fn gcs_heartbeat(&mut self, t: f64) {
        self.last_gcs_heartbeat = Some(t);
        self.gcs_fs_done = false;
    }

    /// Mode change with ArduPilot-like checks.
    pub fn set_mode(&mut self, mode: Mode, ctx: &ApContext) -> Result<(), String> {
        if mode.custom_mode(self.kind).is_none() {
            return Err(format!(
                "Mode {} not available on this vehicle",
                mode.name()
            ));
        }
        if mode.requires_position() && !ctx.est.position_ok() {
            return Err(format!(
                "Mode change to {} failed: requires position",
                mode.name()
            ));
        }
        // AP_Mission::present(): more than just home. Per ArduPilot: Plane enters AUTO anyway (the empty
        // mission completes at once → RTL), Rover refuses with "No Mission. Can't set AUTO.", Copter and
        // Sub refuse; Copter also refuses when armed on the ground without a leading takeoff.
        if mode == Mode::Auto && ctx.missions.mission.len() < 2 {
            match self.kind {
                VehicleKind::Plane => {}
                VehicleKind::Rover => return Err("No Mission. Can't set AUTO.".into()),
                _ => return Err("Mode change to AUTO failed: no mission".into()),
            }
        }
        if mode == Mode::Auto
            && self.kind == VehicleKind::Copter
            && self.armed
            && ctx.truth.on_ground
        {
            let first = ctx.missions.mission.get(1).map(|it| it.command);
            if !matches!(
                first,
                Some(MavCmd::MAV_CMD_NAV_TAKEOFF) | Some(MavCmd::MAV_CMD_NAV_VTOL_TAKEOFF)
            ) {
                return Err("Auto: Missing Takeoff Cmd".into());
            }
        }
        if mode == Mode::SmartRtl && self.smart_rtl.is_empty() {
            return Err("SmartRTL unavailable: no path".into());
        }
        self.enter_mode(mode, ctx);
        if mode == Mode::Auto && self.kind == VehicleKind::Plane && ctx.missions.mission.len() < 2 {
            // AP_Mission::start() on an empty mission completes at once → Plane::exit_mission_callback
            self.mission_done = true;
            self.text(severity::INFO, "Mission complete, changing mode to RTL");
            self.enter_mode(Mode::Rtl, ctx);
        }
        Ok(())
    }

    fn enter_mode(&mut self, mode: Mode, ctx: &ApContext) {
        let pos = ctx.est.pos;
        self.mode = mode;
        self.hold_pos = Some(pos);
        self.land_xy = None;
        self.rtl = None;
        match mode {
            Mode::Guided => self.guided = GuidedTarget::Hold,
            Mode::Auto => {
                self.mission_done = false;
                if self.mission_index == 0 {
                    self.mission_index = 1;
                }
                self.item = None;
                self.events
                    .push(ApEvent::MissionCurrent(self.mission_index));
            }
            Mode::Land => self.land_xy = Some(pos),
            Mode::SmartRtl => self.smart_idx = Some(self.smart_rtl.len()),
            Mode::Rtl => self.start_rtl(ctx),
            _ => {}
        }
        self.events.push(ApEvent::ModeChanged(mode));
    }

    fn start_rtl(&mut self, ctx: &ApContext) {
        let home = self.home_ned(&ctx.sim_origin);
        // nearest of home and rally points
        let mut dest = home;
        let mut best = (ctx.est.pos - home).xy().norm();
        for r in &ctx.missions.rally {
            if let Some(l) = r.location(&self.home.unwrap_or(ctx.sim_origin)) {
                let p = ctx.sim_origin.ned_to(&l);
                let d = (ctx.est.pos - p).xy().norm();
                if d < best {
                    best = d;
                    dest = V3::new(p.x, p.y, home.z);
                }
            }
        }
        let rtl_alt = ctx.params.f("RTL_ALT", 1500.0) / 100.0;
        let alt_d = if rtl_alt <= 0.0 {
            ctx.est.pos.z
        } else {
            ctx.est.pos.z.min(dest.z - rtl_alt)
        };
        self.rtl = Some((RtlStage::Climb, dest, alt_d));
    }

    /// Run arming checks; returns the first failure.
    pub fn prearm_check(&self, ctx: &ApContext) -> Result<(), String> {
        if ctx.params.i("ARMING_CHECK", 1) == 0 {
            return Ok(());
        }
        if matches!(self.mode, Mode::Rtl | Mode::Land | Mode::SmartRtl) {
            return Err(format!("Arm: Mode {} not armable", self.mode.name()));
        }
        let set = ctx.est.source_set(ctx.params);
        if self.mode.requires_position() {
            if !ctx.est.position_ok() {
                return Err("PreArm: Need Position Estimate".into());
            }
            if set.posxy == crate::estimator::src::GPS && (!ctx.gps_3d_fix || ctx.gps_sats < 6) {
                return Err("PreArm: GPS 1: Bad fix".into());
            }
            let r = ctx.est.report();
            let th = ctx.params.f("FS_EKF_THRESH", 0.8) as f32;
            if r.pos_horiz_variance > th || r.velocity_variance > th {
                return Err("PreArm: EKF3 variance too high".into());
            }
        }
        let arm_v = ctx.params.f("BATT_ARM_VOLT", 0.0);
        if arm_v > 0.0 && ctx.battery_v < arm_v {
            return Err(format!(
                "PreArm: Battery below minimum arming voltage {arm_v:.1}"
            ));
        }
        if self.fence_enabled(ctx.params) && self.fence_breach(ctx).is_some() {
            return Err("PreArm: vehicle outside fence".into());
        }
        Ok(())
    }

    pub fn arm(&mut self, force: bool, ctx: &ApContext) -> Result<(), String> {
        if self.armed {
            return Ok(());
        }
        if !force {
            if let Err(e) = self.prearm_check(ctx) {
                self.text(severity::CRITICAL, e.clone());
                return Err(e);
            }
        }
        self.armed = true;
        self.armed_at = ctx.t;
        self.landed_since = None;
        self.batt_low_done = false;
        self.batt_crt_done = false;
        self.ekf_fs_done = false;
        self.smart_rtl.clear();
        if let Some(g) = ctx.est.global() {
            if self.home.is_none() || ctx.truth.on_ground {
                self.set_home(Lla::new(
                    g.lat,
                    g.lon,
                    ctx.sim_origin.alt + ctx.truth.height().min(0.0),
                ));
            }
        }
        self.hold_pos = Some(ctx.est.pos);
        self.events.push(ApEvent::Armed(true));
        self.text(severity::INFO, "Arming motors");
        Ok(())
    }

    pub fn disarm(&mut self, force: bool, ctx: &ApContext) -> Result<(), String> {
        if !self.armed {
            return Ok(());
        }
        if !force
            && !ctx.truth.on_ground
            && !matches!(self.kind, VehicleKind::Rover | VehicleKind::Sub)
        {
            return Err("Disarm: vehicle is flying (use force)".into());
        }
        self.armed = false;
        self.events.push(ApEvent::Armed(false));
        self.text(severity::INFO, "Disarming motors");
        Ok(())
    }

    /// Guided takeoff to `alt_m` above home.
    pub fn takeoff(&mut self, alt_m: f64, ctx: &ApContext) -> Result<(), String> {
        if !self.armed {
            return Err("Takeoff: not armed".into());
        }
        if self.mode != Mode::Guided {
            return Err("Takeoff: not in GUIDED".into());
        }
        if !(alt_m.is_finite() && alt_m > 0.0) {
            return Err("Takeoff: bad altitude".into());
        }
        let home = self.home_ned(&ctx.sim_origin);
        self.guided = GuidedTarget::Takeoff {
            alt_d: home.z - alt_m,
        };
        self.hold_pos = Some(ctx.est.pos);
        Ok(())
    }

    pub fn guided_position(&mut self, pos: V3, yaw: Option<f64>) -> Result<(), String> {
        if self.mode != Mode::Guided {
            return Err("not in GUIDED".into());
        }
        if !pos.iter().all(|v| v.is_finite()) {
            return Err("bad target".into());
        }
        self.guided = GuidedTarget::Position { pos, yaw };
        Ok(())
    }

    pub fn guided_velocity(&mut self, vel: V3, yaw: Option<f64>, t: f64) -> Result<(), String> {
        if self.mode != Mode::Guided {
            return Err("not in GUIDED".into());
        }
        if !vel.iter().all(|v| v.is_finite()) {
            return Err("bad velocity".into());
        }
        self.guided = GuidedTarget::Velocity {
            vel,
            yaw,
            until: t + 3.0,
        };
        Ok(())
    }

    pub fn set_mission_current(&mut self, seq: u16, ctx: &ApContext) -> Result<(), String> {
        if usize::from(seq) >= ctx.missions.mission.len() {
            return Err("invalid sequence".into());
        }
        self.mission_index = seq.max(1);
        self.item = None;
        self.mission_done = false;
        self.events
            .push(ApEvent::MissionCurrent(self.mission_index));
        Ok(())
    }

    pub fn change_speed(&mut self, speed: f64) {
        if speed.is_finite() && speed > 0.0 {
            self.wp_speed = speed;
        }
    }

    fn fence_enabled(&self, p: &ParamStore) -> bool {
        self.fence_enabled_cmd
            .unwrap_or(p.i("FENCE_ENABLE", 0) != 0)
    }

    /// Fence breach description, if any.
    pub fn fence_breach(&self, ctx: &ApContext) -> Option<String> {
        let p = ctx.params;
        let ft = p.i("FENCE_TYPE", 7);
        let home = self.home_ned(&ctx.sim_origin);
        let pos = ctx.est.pos;
        let alt = home.z - pos.z;
        if ft & 1 != 0 && alt > p.f("FENCE_ALT_MAX", 100.0) {
            return Some(format!("Fence Breach: altitude {alt:.0} m"));
        }
        if ft & 8 != 0 && self.armed && !ctx.truth.on_ground && alt < p.f("FENCE_ALT_MIN", -10.0) {
            return Some("Fence Breach: minimum altitude".into());
        }
        if ft & 2 != 0 && (pos - home).xy().norm() > p.f("FENCE_RADIUS", 300.0) {
            return Some("Fence Breach: circle".into());
        }
        if ft & 4 != 0 && !ctx.missions.fence.is_empty() {
            let hl = self.home.unwrap_or(ctx.sim_origin);
            let to_ned = |it: &MissionItem| {
                ctx.sim_origin
                    .ned_to(&Lla::new(e7_to_deg(it.x), e7_to_deg(it.y), hl.alt))
            };
            let items = &ctx.missions.fence;
            let mut i = 0;
            while i < items.len() {
                let it = &items[i];
                match it.command {
                    MavCmd::MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION
                    | MavCmd::MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION => {
                        let n = (it.param1.max(0.0) as usize).max(1);
                        let poly: Vec<V3> = items.iter().skip(i).take(n).map(to_ned).collect();
                        let inside = point_in_poly(pos, &poly);
                        let inclusion =
                            it.command == MavCmd::MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION;
                        if poly.len() >= 3 && inside != inclusion {
                            return Some("Fence Breach: polygon".into());
                        }
                        i += n;
                        continue;
                    }
                    MavCmd::MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION
                    | MavCmd::MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION => {
                        let inside = (pos - to_ned(it)).xy().norm() <= f64::from(it.param1);
                        let inclusion = it.command == MavCmd::MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION;
                        if inside != inclusion {
                            return Some("Fence Breach: circle zone".into());
                        }
                    }
                    _ => {}
                }
                i += 1;
            }
        }
        None
    }

    fn failsafe_mode(&mut self, action: i64, ctx: &ApContext, why: &str) {
        let mode = match action {
            1 => Mode::Land,
            2 => Mode::Rtl,
            3 | 4 if !self.smart_rtl.is_empty() => Mode::SmartRtl,
            3 => Mode::Rtl,
            4 => Mode::Land,
            5 => {
                self.armed = false;
                self.events.push(ApEvent::Armed(false));
                self.text(severity::CRITICAL, format!("{why}: terminating"));
                return;
            }
            _ => {
                self.text(severity::WARNING, why.to_string());
                return;
            }
        };
        let mode = if mode.requires_position() && !ctx.est.position_ok() {
            Mode::Land
        } else {
            mode
        };
        self.text(severity::CRITICAL, format!("{why}: {}", mode.name()));
        if self.mode != mode {
            self.enter_mode(mode, ctx);
        }
    }

    fn check_failsafes(&mut self, ctx: &ApContext) {
        if !self.armed {
            return;
        }
        let p = ctx.params;
        let t = ctx.t;
        // Battery
        let low = p.f("BATT_LOW_VOLT", 0.0);
        let crt = p.f("BATT_CRT_VOLT", 0.0);
        if crt > 0.0 && ctx.battery_v < crt && !self.batt_crt_done {
            self.batt_crt_done = true;
            self.failsafe_mode(p.i("BATT_FS_CRT_ACT", 1), ctx, "Battery critical");
        } else if low > 0.0 && ctx.battery_v < low {
            let since = *self.batt_low_since.get_or_insert(t);
            if t - since > 10.0 && !self.batt_low_done {
                self.batt_low_done = true;
                self.failsafe_mode(p.i("BATT_FS_LOW_ACT", 2), ctx, "Battery low");
            }
        } else {
            self.batt_low_since = None;
        }
        // GCS
        let fs_gcs = p.i("FS_GCS_ENABLE", 0);
        if fs_gcs > 0 && !self.gcs_fs_done {
            if let Some(last) = self.last_gcs_heartbeat {
                if t - last > p.f("FS_GCS_TIMEOUT", 5.0) {
                    self.gcs_fs_done = true;
                    let act = match fs_gcs {
                        2 if self.mode == Mode::Auto => 0,
                        3 => 3,
                        5 => 1,
                        _ => 2,
                    };
                    self.failsafe_mode(act, ctx, "GCS Failsafe");
                }
            }
        }
        // EKF
        let r = ctx.est.report();
        let th = p.f("FS_EKF_THRESH", 0.8) as f32;
        let bad = [
            r.velocity_variance,
            r.pos_horiz_variance,
            r.compass_variance,
        ]
        .iter()
        .filter(|v| **v > th)
        .count()
            >= 2;
        let pos_mode = self.mode.requires_position();
        if th > 0.0 && bad && pos_mode && !ctx.truth.on_ground {
            let since = *self.ekf_bad_since.get_or_insert(t);
            if t - since > 1.0 && !self.ekf_fs_done {
                self.ekf_fs_done = true;
                let act = p.i("FS_EKF_ACTION", 1);
                self.text(severity::CRITICAL, "EKF variance");
                match act {
                    2 => {
                        self.text(severity::CRITICAL, "EKF Failsafe: ALT_HOLD");
                        self.enter_mode(Mode::AltHold, ctx);
                    }
                    _ => self.failsafe_mode(1, ctx, "EKF Failsafe"),
                }
            }
        } else if !bad {
            self.ekf_bad_since = None;
            self.ekf_fs_done = false;
        }
        // Fence
        if self.fence_enabled(p) {
            match self.fence_breach(ctx) {
                Some(why) if !self.fence_breached => {
                    self.fence_breached = true;
                    let act = match p.i("FENCE_ACTION", 1) {
                        0 => 0,
                        2 => 1,
                        3 => 3,
                        4 => 1,
                        _ => 2,
                    };
                    if !matches!(self.mode, Mode::Rtl | Mode::Land) || act == 0 {
                        self.failsafe_mode(act, ctx, &why);
                    }
                }
                None => self.fence_breached = false,
                _ => {}
            }
        }
    }

    fn sticks(&self, kind_center_throttle: bool) -> (f64, f64, f64, f64) {
        let thr = if !self.rc_seen && kind_center_throttle {
            1500
        } else {
            self.rc[2]
        };
        (
            norm(self.rc[0]),
            norm(self.rc[1]),
            norm(thr),
            norm(self.rc[3]),
        )
    }

    fn arrival_radius(&self, p: &ParamStore) -> f64 {
        match self.kind {
            VehicleKind::Copter => (p.f("WPNAV_RADIUS", 200.0) / 100.0).max(0.5),
            VehicleKind::Plane => 30.0,
            VehicleKind::Rover | VehicleKind::Sub => 2.0,
        }
    }

    fn pos_sp(&self, pos: V3, yaw: Option<f64>, speed: f64, p: &ParamStore) -> Setpoint {
        Setpoint::Position {
            pos,
            yaw,
            speed_xy: speed,
            speed_up: p.f("WPNAV_SPEED_UP", 250.0) / 100.0,
            speed_down: p.f("WPNAV_SPEED_DN", 150.0) / 100.0,
        }
    }

    fn land_rate(&self, ctx: &ApContext) -> f64 {
        let h = self.home_ned(&ctx.sim_origin).z - ctx.est.pos.z;
        let low = ctx.params.f("LAND_ALT_LOW", 1000.0) / 100.0;
        if h > low {
            let high = ctx.params.f("LAND_SPEED_HIGH", 0.0);
            if high > 0.0 {
                high / 100.0
            } else {
                ctx.params.f("WPNAV_SPEED_DN", 150.0) / 100.0
            }
        } else {
            ctx.params.f("LAND_SPEED", 50.0) / 100.0
        }
    }

    /// RTL state machine; returns the setpoint and whether landing has started.
    fn run_rtl(&mut self, ctx: &ApContext) -> Setpoint {
        let p = ctx.params;
        let Some((stage, dest, alt_d)) = self.rtl else {
            self.start_rtl(ctx);
            return Setpoint::Velocity {
                vel: V3::zeros(),
                yaw: None,
            };
        };
        let speed = {
            let s = p.f("RTL_SPEED", 0.0);
            if s > 0.0 {
                s / 100.0
            } else {
                p.f("WPNAV_SPEED", 500.0) / 100.0
            }
        };
        let pos = ctx.est.pos;
        let (next, sp) = match stage {
            RtlStage::Climb => {
                let tgt = V3::new(pos.x, pos.y, alt_d);
                let tgt = self
                    .hold_pos
                    .map(|h| V3::new(h.x, h.y, alt_d))
                    .unwrap_or(tgt);
                if (pos.z - alt_d).abs() < 1.0 || self.kind != VehicleKind::Copter {
                    (RtlStage::Return, self.pos_sp(tgt, None, speed, p))
                } else {
                    (RtlStage::Climb, self.pos_sp(tgt, None, speed, p))
                }
            }
            RtlStage::Return => {
                let tgt = V3::new(dest.x, dest.y, alt_d);
                if (pos - tgt).xy().norm() < self.arrival_radius(p) {
                    let lt = p.f("RTL_LOIT_TIME", 2000.0) / 1000.0;
                    (
                        RtlStage::Loiter { until: ctx.t + lt },
                        self.pos_sp(tgt, None, speed, p),
                    )
                } else {
                    (RtlStage::Return, self.pos_sp(tgt, None, speed, p))
                }
            }
            RtlStage::Loiter { until } => {
                let tgt = V3::new(dest.x, dest.y, alt_d);
                if ctx.t >= until && self.kind != VehicleKind::Plane {
                    (RtlStage::Descend, self.pos_sp(tgt, None, speed, p))
                } else {
                    (RtlStage::Loiter { until }, self.pos_sp(tgt, None, speed, p))
                }
            }
            RtlStage::Descend => {
                let final_alt = p.f("RTL_ALT_FINAL", 0.0) / 100.0;
                if final_alt > 0.0 {
                    (
                        RtlStage::Descend,
                        self.pos_sp(V3::new(dest.x, dest.y, dest.z - final_alt), None, speed, p),
                    )
                } else {
                    (
                        RtlStage::Descend,
                        Setpoint::Land {
                            xy: dest,
                            rate: self.land_rate(ctx),
                            yaw: None,
                        },
                    )
                }
            }
        };
        self.rtl = Some((next, dest, alt_d));
        sp
    }

    fn item_target(&self, it: &MissionItem, ctx: &ApContext) -> V3 {
        let home = self.home.unwrap_or(ctx.sim_origin);
        match it.location(&home) {
            Some(l) if !it.has_no_location() && is_terrain_frame(it) => {
                let p = ctx.sim_origin.ned_to(&l);
                V3::new(p.x, p.y, -((ctx.terrain)(p.x, p.y) + f64::from(it.z)))
            }
            Some(l) if !it.has_no_location() => ctx.sim_origin.ned_to(&l),
            Some(l) => {
                let p = ctx.est.pos;
                V3::new(p.x, p.y, ctx.sim_origin.ned_to(&l).z)
            }
            None => ctx.est.pos,
        }
    }

    fn advance(&mut self, ctx: &ApContext) {
        self.mission_index = self.mission_index.saturating_add(1);
        self.item = None;
        if usize::from(self.mission_index) < ctx.missions.mission.len() {
            self.events
                .push(ApEvent::MissionCurrent(self.mission_index));
        }
    }

    fn run_auto(&mut self, ctx: &ApContext) -> Setpoint {
        let p = ctx.params;
        // process DO commands and jumps without consuming time (bounded to avoid loops)
        for _ in 0..64 {
            let Some(it) = ctx
                .missions
                .mission
                .get(usize::from(self.mission_index))
                .copied()
            else {
                if !self.mission_done {
                    self.mission_done = true;
                    if self.kind == VehicleKind::Plane {
                        // Plane::exit_mission_callback
                        self.text(severity::INFO, "Mission complete, changing mode to RTL");
                        self.enter_mode(Mode::Rtl, ctx);
                        return self.run_rtl(ctx);
                    }
                    self.text(severity::INFO, "Mission complete");
                }
                let h = self.hold_pos.unwrap_or(ctx.est.pos);
                return if ctx.truth.on_ground {
                    Setpoint::SpinArm
                } else {
                    self.pos_sp(h, None, self.wp_speed, p)
                };
            };
            match it.command {
                MavCmd::MAV_CMD_DO_CHANGE_SPEED => {
                    self.change_speed(f64::from(it.param2));
                    self.advance(ctx);
                }
                MavCmd::MAV_CMD_DO_SET_CAM_TRIGG_DIST => {
                    self.events
                        .push(ApEvent::Camera(CameraCommand::TriggerDistance(f64::from(
                            it.param1,
                        ))));
                    if it.param3 > 0.5 {
                        self.events.push(ApEvent::Camera(CameraCommand::TriggerNow));
                    }
                    self.advance(ctx);
                }
                MavCmd::MAV_CMD_DO_DIGICAM_CONTROL => {
                    if it.x != 0 {
                        self.events.push(ApEvent::Camera(CameraCommand::TriggerNow));
                    }
                    self.advance(ctx);
                }
                MavCmd::MAV_CMD_DO_JUMP => {
                    let count = self.jump_counts.entry(it.seq).or_insert(0);
                    let repeat = it.param2 as i32;
                    if repeat < 0 || *count < repeat {
                        *count += 1;
                        let target = (it.param1.max(1.0) as u16).max(1);
                        self.mission_index = target;
                        self.item = None;
                        self.events.push(ApEvent::MissionCurrent(target));
                    } else {
                        self.advance(ctx);
                    }
                }
                MavCmd::MAV_CMD_NAV_TAKEOFF
                | MavCmd::MAV_CMD_NAV_WAYPOINT
                | MavCmd::MAV_CMD_NAV_LOITER_UNLIM
                | MavCmd::MAV_CMD_NAV_LOITER_TIME
                | MavCmd::MAV_CMD_NAV_LOITER_TURNS
                | MavCmd::MAV_CMD_NAV_LAND
                | MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH => break,
                _ => self.advance(ctx),
            }
        }
        let Some(it) = ctx
            .missions
            .mission
            .get(usize::from(self.mission_index))
            .copied()
        else {
            return Setpoint::Velocity {
                vel: V3::zeros(),
                yaw: None,
            };
        };
        let t = ctx.t;
        let pos = ctx.est.pos;
        let home = self.home_ned(&ctx.sim_origin);
        let state = match self.item {
            Some(s) => s,
            None => {
                let target = match it.command {
                    MavCmd::MAV_CMD_NAV_TAKEOFF => {
                        V3::new(pos.x, pos.y, home.z - f64::from(it.z).max(1.0))
                    }
                    MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH => home,
                    _ => self.item_target(&it, ctx),
                };
                if it.command == MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH {
                    self.hold_pos = Some(pos);
                    self.start_rtl(ctx);
                }
                let terrain_alt = is_terrain_frame(&it).then_some(f64::from(it.z));
                let s = ItemState {
                    started: t,
                    reached: None,
                    target,
                    terrain_alt,
                };
                self.item = Some(s);
                s
            }
        };
        let radius = self.arrival_radius(p);
        match it.command {
            MavCmd::MAV_CMD_NAV_TAKEOFF => {
                if matches!(self.kind, VehicleKind::Rover | VehicleKind::Sub) {
                    self.advance(ctx);
                    return Setpoint::Velocity {
                        vel: V3::zeros(),
                        yaw: None,
                    };
                }
                if (pos.z - state.target.z).abs()
                    < if self.kind == VehicleKind::Plane {
                        5.0
                    } else {
                        0.5
                    }
                {
                    self.events.push(ApEvent::ItemReached(it.seq));
                    self.hold_pos = Some(state.target);
                    self.advance(ctx);
                }
                self.pos_sp(state.target, None, self.wp_speed, p)
            }
            MavCmd::MAV_CMD_NAV_WAYPOINT
            | MavCmd::MAV_CMD_NAV_LOITER_TIME
            | MavCmd::MAV_CMD_NAV_LOITER_UNLIM
            | MavCmd::MAV_CMD_NAV_LOITER_TURNS => {
                let dz_ok =
                    self.kind != VehicleKind::Copter || (pos.z - state.target.z).abs() < 1.5;
                let reached = state
                    .reached
                    .or_else(|| ((pos - state.target).xy().norm() < radius && dz_ok).then_some(t));
                if reached.is_some() && state.reached.is_none() {
                    self.events.push(ApEvent::ItemReached(it.seq));
                }
                self.item = Some(ItemState { reached, ..state });
                let hold = match it.command {
                    MavCmd::MAV_CMD_NAV_WAYPOINT => f64::from(it.param1).max(0.0),
                    MavCmd::MAV_CMD_NAV_LOITER_TIME => f64::from(it.param1).max(0.0),
                    MavCmd::MAV_CMD_NAV_LOITER_TURNS => {
                        let r =
                            f64::from(it.param3)
                                .abs()
                                .max(if self.kind == VehicleKind::Plane {
                                    60.0
                                } else {
                                    5.0
                                });
                        f64::from(it.param1).max(0.0) * std::f64::consts::TAU * r
                            / self.wp_speed.max(1.0)
                    }
                    _ => f64::INFINITY,
                };
                if let Some(rt) = reached {
                    if t - rt >= hold {
                        self.hold_pos = Some(state.target);
                        self.advance(ctx);
                    } else if it.command == MavCmd::MAV_CMD_NAV_LOITER_TURNS
                        && self.kind == VehicleKind::Copter
                    {
                        let r = f64::from(it.param3).abs().max(5.0);
                        let ang = (t - rt) * self.wp_speed.max(1.0) / r;
                        let c = state.target;
                        return self.pos_sp(
                            V3::new(c.x + r * ang.cos() - r, c.y + r * ang.sin(), c.z),
                            None,
                            self.wp_speed,
                            p,
                        );
                    }
                }
                match state.terrain_alt {
                    // terrain following: hold the altitude above the ground under the vehicle
                    Some(alt) => {
                        let here = -((ctx.terrain)(pos.x, pos.y) + alt);
                        self.pos_sp(
                            V3::new(state.target.x, state.target.y, here),
                            None,
                            self.wp_speed,
                            p,
                        )
                    }
                    None => self.pos_sp(state.target, None, self.wp_speed, p),
                }
            }
            MavCmd::MAV_CMD_NAV_LAND => {
                let tgt = V3::new(state.target.x, state.target.y, pos.z);
                if state.reached.is_none()
                    && (pos - tgt).xy().norm() > radius.min(1.0)
                    && !it.has_no_location()
                    && self.kind == VehicleKind::Copter
                {
                    return self.pos_sp(tgt, None, self.wp_speed, p);
                }
                if state.reached.is_none() {
                    self.item = Some(ItemState {
                        reached: Some(t),
                        ..state
                    });
                }
                Setpoint::Land {
                    xy: state.target,
                    rate: self.land_rate(ctx),
                    yaw: None,
                }
            }
            MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH => self.run_rtl(ctx),
            _ => Setpoint::Velocity {
                vel: V3::zeros(),
                yaw: None,
            },
        }
    }

    fn record_breadcrumb(&mut self, ctx: &ApContext) {
        if !self.armed
            || ctx.truth.on_ground
            || !ctx.est.position_ok()
            || self.mode == Mode::SmartRtl
        {
            return;
        }
        let p = ctx.est.pos;
        if self.smart_rtl.last().is_none_or(|l| (l - p).norm() > 3.0) {
            if self.smart_rtl.len() >= 300 {
                self.smart_rtl.remove(0);
            }
            self.smart_rtl.push(p);
        }
    }

    /// SmartRTL breadcrumbs recorded so far.
    pub fn smart_rtl_path(&self) -> &[V3] {
        &self.smart_rtl
    }

    /// One control step.
    pub fn step(&mut self, ctx: &ApContext) -> Setpoint {
        self.check_failsafes(ctx);
        self.record_breadcrumb(ctx);
        if !self.armed {
            return Setpoint::Idle;
        }
        let p = ctx.params;
        let angle_max = (p.f("ANGLE_MAX", 3000.0) / 100.0).to_radians();
        let pos = ctx.est.pos;
        let sp = match self.mode {
            Mode::Stabilize => {
                let (r, pi, _, y) = self.sticks(false);
                let thr = ((f64::from(self.rc[2]) - 1000.0) / 1000.0).clamp(0.0, 1.0);
                Setpoint::Manual {
                    roll: r * angle_max,
                    pitch: pi * angle_max,
                    yaw_rate: y * 3.5,
                    throttle: thr,
                }
            }
            Mode::AltHold => {
                let (r, pi, thr, y) = self.sticks(true);
                let climb = deadzone(thr, 0.1) * p.f("PILOT_SPEED_UP", 250.0) / 100.0;
                Setpoint::AltHold {
                    roll: r * angle_max,
                    pitch: pi * angle_max,
                    yaw_rate: y * 3.5,
                    climb,
                }
            }
            Mode::Loiter | Mode::PosHold => {
                let (r, pi, thr, y) = self.sticks(true);
                let (r, pi, thr, y) = (
                    deadzone(r, 0.05),
                    deadzone(pi, 0.05),
                    deadzone(thr, 0.1),
                    deadzone(y, 0.05),
                );
                let mut hold = self.hold_pos.unwrap_or(pos);
                if r != 0.0 || pi != 0.0 || thr != 0.0 || y != 0.0 {
                    let (_, _, yaw) = ctx.truth.euler();
                    let sp = p.f("LOIT_SPEED", 1250.0) / 100.0;
                    let fwd = -pi * sp;
                    let right = r * sp;
                    let v = V3::new(
                        fwd * yaw.cos() - right * yaw.sin(),
                        fwd * yaw.sin() + right * yaw.cos(),
                        -thr * p.f("PILOT_SPEED_UP", 250.0) / 100.0,
                    );
                    hold = V3::new(pos.x, pos.y, if thr != 0.0 { pos.z } else { hold.z });
                    self.hold_pos = Some(hold);
                    if ctx.truth.on_ground && thr <= 0.0 {
                        Setpoint::SpinArm
                    } else {
                        Setpoint::Velocity {
                            vel: v,
                            yaw: Some(wrap_pi(yaw + y * 0.05)),
                        }
                    }
                } else if ctx.truth.on_ground {
                    Setpoint::SpinArm
                } else {
                    self.pos_sp(hold, None, p.f("LOIT_SPEED", 1250.0) / 100.0, p)
                }
            }
            Mode::Guided => match self.guided {
                GuidedTarget::Hold => {
                    if ctx.truth.on_ground {
                        Setpoint::SpinArm
                    } else {
                        self.pos_sp(self.hold_pos.unwrap_or(pos), None, self.wp_speed, p)
                    }
                }
                GuidedTarget::Takeoff { alt_d } => {
                    let h = self.hold_pos.unwrap_or(pos);
                    let tgt = V3::new(h.x, h.y, alt_d);
                    if (pos.z - alt_d).abs() < 0.5 {
                        self.guided = GuidedTarget::Position {
                            pos: tgt,
                            yaw: None,
                        };
                        self.text(severity::INFO, "Takeoff complete");
                    }
                    self.pos_sp(tgt, None, self.wp_speed, p)
                }
                GuidedTarget::Position { pos: tgt, yaw } => self.pos_sp(tgt, yaw, self.wp_speed, p),
                GuidedTarget::Velocity { vel, yaw, until } => {
                    if ctx.t > until {
                        self.guided = GuidedTarget::Position { pos, yaw };
                        self.pos_sp(pos, yaw, self.wp_speed, p)
                    } else {
                        Setpoint::Velocity { vel, yaw }
                    }
                }
            },
            Mode::Auto => self.run_auto(ctx),
            Mode::Rtl => self.run_rtl(ctx),
            Mode::Land => Setpoint::Land {
                xy: self.land_xy.unwrap_or(pos),
                rate: self.land_rate(ctx),
                yaw: None,
            },
            Mode::Brake => {
                if ctx.est.vel.norm() > 0.3 && self.hold_pos.is_some_and(|h| (h - pos).norm() > 0.1)
                {
                    self.hold_pos = Some(pos);
                    Setpoint::Velocity {
                        vel: V3::zeros(),
                        yaw: None,
                    }
                } else if ctx.truth.on_ground {
                    Setpoint::SpinArm
                } else {
                    self.pos_sp(self.hold_pos.unwrap_or(pos), None, 1.0, p)
                }
            }
            Mode::SmartRtl => {
                let idx = self.smart_idx.unwrap_or(0);
                match idx
                    .checked_sub(1)
                    .and_then(|i| self.smart_rtl.get(i).copied().map(|pt| (i, pt)))
                {
                    Some((i, pt)) => {
                        if (pt - pos).norm() < 1.5 {
                            self.smart_idx = Some(i);
                        }
                        self.pos_sp(pt, None, self.wp_speed, p)
                    }
                    None => Setpoint::Land {
                        xy: self.smart_rtl.first().copied().unwrap_or(pos),
                        rate: self.land_rate(ctx),
                        yaw: None,
                    },
                }
            }
        };
        // landing detection → auto disarm
        let is_land = matches!(sp, Setpoint::Land { .. });
        let idle = matches!(sp, Setpoint::SpinArm);
        let disarm_delay = p.f("DISARM_DELAY", 10.0);
        if ctx.truth.on_ground
            && (is_land || (idle && disarm_delay > 0.0))
            && ctx.t - self.armed_at > 2.0
        {
            let since = *self.landed_since.get_or_insert(ctx.t);
            let delay = if is_land { 1.0 } else { disarm_delay };
            if ctx.t - since > delay {
                self.armed = false;
                self.landed_since = None;
                self.events.push(ApEvent::Armed(false));
                self.text(
                    severity::INFO,
                    if is_land {
                        "Land complete, disarming"
                    } else {
                        "Disarming: landed"
                    },
                );
                return Setpoint::Idle;
            }
        } else {
            self.landed_since = None;
        }
        sp
    }

    /// Current mission item index for MISSION_CURRENT.
    pub fn mission_current(&self) -> u16 {
        self.mission_index
    }

    /// Mission type helper for completeness of the MAVLink server.
    pub fn mission_types() -> [MavMissionType; 3] {
        [
            MavMissionType::MAV_MISSION_TYPE_MISSION,
            MavMissionType::MAV_MISSION_TYPE_FENCE,
            MavMissionType::MAV_MISSION_TYPE_RALLY,
        ]
    }
}

/// Point-in-polygon on N/E.
pub fn point_in_poly(p: V3, poly: &[V3]) -> bool {
    if poly.len() < 3 {
        return false;
    }
    let mut inside = false;
    let mut j = poly.len() - 1;
    for i in 0..poly.len() {
        let (a, b) = (poly[i], poly[j]);
        if (a.y > p.y) != (b.y > p.y) {
            let x = (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x;
            if p.x < x {
                inside = !inside;
            }
        }
        j = i;
    }
    inside
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mode_tables() {
        for m in Mode::ALL {
            let c = m.custom_mode(VehicleKind::Copter).unwrap();
            assert_eq!(Mode::from_custom(VehicleKind::Copter, c), Some(m));
            assert!(!m.name().is_empty());
        }
        assert_eq!(Mode::Auto.custom_mode(VehicleKind::Plane), Some(10));
        assert_eq!(Mode::Land.custom_mode(VehicleKind::Plane), None);
        assert_eq!(Mode::from_custom(VehicleKind::Rover, 4), Some(Mode::Brake));
        assert_eq!(Mode::from_custom(VehicleKind::Copter, 99), None);
        assert!(Mode::Guided.requires_position());
        assert!(!Mode::Stabilize.requires_position());
        assert_eq!(Autopilot::mission_types().len(), 3);
    }

    #[test]
    fn per_vehicle_mode_names_and_numbers() {
        // ArduPlane
        assert_eq!(Mode::AltHold.custom_mode(VehicleKind::Plane), Some(6));
        assert_eq!(Mode::AltHold.name_for(VehicleKind::Plane), "FBWB");
        assert_eq!(Mode::Loiter.custom_mode(VehicleKind::Plane), Some(12));
        assert_eq!(Mode::Guided.custom_mode(VehicleKind::Plane), Some(15));
        // Rover
        assert_eq!(Mode::Stabilize.name_for(VehicleKind::Rover), "MANUAL");
        assert_eq!(Mode::Brake.name_for(VehicleKind::Rover), "HOLD");
        assert_eq!(
            Mode::from_name(VehicleKind::Rover, "hold"),
            Some(Mode::Brake)
        );
        assert_eq!(Mode::SmartRtl.custom_mode(VehicleKind::Rover), Some(12));
        // ArduSub
        assert_eq!(Mode::Land.custom_mode(VehicleKind::Sub), Some(9));
        assert_eq!(Mode::Land.name_for(VehicleKind::Sub), "SURFACE");
        assert_eq!(Mode::PosHold.custom_mode(VehicleKind::Sub), Some(16));
        assert_eq!(Mode::Rtl.custom_mode(VehicleKind::Sub), None);
        assert_eq!(
            Mode::from_name(VehicleKind::Sub, "Surface"),
            Some(Mode::Land)
        );
        // Copter
        assert_eq!(
            Mode::from_name(VehicleKind::Copter, "smart rtl"),
            Some(Mode::SmartRtl)
        );
        assert_eq!(Mode::from_name(VehicleKind::Copter, "bogus"), None);
        for k in VehicleKind::ALL {
            let t = Mode::table(k);
            assert!(t.len() >= 6, "{k:?}");
            for (m, c, n) in t {
                assert_eq!(Mode::from_custom(k, c), Some(m));
                assert_eq!(Mode::from_name(k, n), Some(m));
            }
        }
    }

    #[test]
    fn terrain_frame_detection() {
        let mut it = MissionItem::default();
        assert!(!is_terrain_frame(&it));
        it.frame = mavlink::dialects::ardupilotmega::MavFrame::MAV_FRAME_GLOBAL_TERRAIN_ALT_INT;
        assert!(is_terrain_frame(&it));
    }

    #[test]
    fn helpers() {
        assert_eq!(norm(2000), 1.0);
        assert_eq!(norm(1000), -1.0);
        assert_eq!(deadzone(0.05, 0.1), 0.0);
        assert!((deadzone(1.0, 0.1) - 1.0).abs() < 1e-9);
        let sq = [
            V3::new(0.0, 0.0, 0.0),
            V3::new(10.0, 0.0, 0.0),
            V3::new(10.0, 10.0, 0.0),
            V3::new(0.0, 10.0, 0.0),
        ];
        assert!(point_in_poly(V3::new(5.0, 5.0, 0.0), &sq));
        assert!(!point_in_poly(V3::new(15.0, 5.0, 0.0), &sq));
        assert!(!point_in_poly(V3::zeros(), &sq[..2]));
        let mut ap = Autopilot::new(VehicleKind::Copter);
        ap.set_rc_override(&[1600, 0, 1200, u16::MAX, 3000]);
        assert_eq!(ap.rc[0], 1600);
        assert_eq!(ap.rc[1], 1500);
        assert_eq!(ap.rc[2], 1200);
        assert_eq!(ap.rc[4], 2200);
        ap.change_speed(-1.0);
        assert_eq!(ap.wp_speed, 5.0);
        ap.change_speed(7.0);
        assert_eq!(ap.wp_speed, 7.0);
        ap.gcs_heartbeat(3.0);
        assert_eq!(ap.last_gcs_heartbeat, Some(3.0));
        ap.set_home(Lla::new(1.0, 2.0, 3.0));
        assert!(ap.take_events().contains(&ApEvent::HomeSet));
        assert!(ap.guided_position(V3::zeros(), None).is_err());
        assert!(ap.guided_velocity(V3::zeros(), None, 0.0).is_err());
        assert!(ap.smart_rtl_path().is_empty());
        assert_eq!(ap.mission_current(), 0);
        let o = Lla::new(0.0, 0.0, 0.0);
        assert!(ap.home_ned(&o).norm() > 1000.0);
    }
}
