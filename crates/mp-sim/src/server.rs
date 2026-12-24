//! MAVLink server: makes a [`Sim`] look like an ArduPilot vehicle over any [`MavTransport`]
//! (in-memory link for tests / the built-in GCS, UDP for Mission Planner / QGC / MAVProxy).
//!
//! Implements: heartbeat, parameter protocol (list / read / set), mission / fence / rally protocol
//! (upload with retries, download, clear, set current), COMMAND_LONG / COMMAND_INT (arm, mode, takeoff,
//! land, RTL, reposition, change speed, mission start, set home, message interval / request message,
//! autopilot capabilities, `MAV_CMD_SET_EKF_SOURCE_SET` 42007, fence enable, ...), SET_MODE,
//! REQUEST_DATA_STREAM, SET_POSITION_TARGET_LOCAL_NED / GLOBAL_INT, RC_CHANNELS_OVERRIDE,
//! MANUAL_CONTROL, SET_GPS_GLOBAL_ORIGIN, TIMESYNC and full telemetry streams.

use std::collections::{HashMap, VecDeque};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use crossbeam_channel::{Receiver, Sender};
use mavlink::MessageData;
use mavlink::dialects::ardupilotmega::*;
use mp_mavlink::{Frame, MavHeader, MavMsg, MavTransport};
use parking_lot::RwLock;
use serde::{Deserialize, Serialize};

use crate::autopilot::{ApEvent, FORCE_MAGIC, Mode};
use crate::estimator::EkfReport;
use crate::geo::{Lla, deg_to_e7, e7_to_deg, sat_i16, sat_i32, sat_u16, wrap_2pi};
use crate::mission::MissionItem;
use crate::params::ParamType;
use crate::physics::{V3, VehicleKind};
use crate::scenario::{Scenario, ScenarioEvent};
use crate::sim::Sim;

/// Component id used for forwarded visual-odometry messages (MAV_COMP_ID_VISUAL_INERTIAL_ODOMETRY).
pub const VIO_COMPID: u8 = 197;

/// Telemetry messages the server can stream.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum Stream {
    Heartbeat,
    SysStatus,
    SystemTime,
    GpsRawInt,
    Attitude,
    LocalPositionNed,
    GlobalPositionInt,
    ServoOutputRaw,
    MissionCurrent,
    NavControllerOutput,
    RcChannels,
    VfrHud,
    OpticalFlow,
    DistanceSensor,
    BatteryStatus,
    EkfStatusReport,
    Vibration,
    HomePosition,
    VisionPositionEstimate,
    Odometry,
    GpsGlobalOrigin,
    AutopilotVersion,
}

impl Stream {
    pub const ALL: [Stream; 22] = [
        Stream::Heartbeat,
        Stream::SysStatus,
        Stream::SystemTime,
        Stream::GpsRawInt,
        Stream::Attitude,
        Stream::LocalPositionNed,
        Stream::GlobalPositionInt,
        Stream::ServoOutputRaw,
        Stream::MissionCurrent,
        Stream::NavControllerOutput,
        Stream::RcChannels,
        Stream::VfrHud,
        Stream::OpticalFlow,
        Stream::DistanceSensor,
        Stream::BatteryStatus,
        Stream::EkfStatusReport,
        Stream::Vibration,
        Stream::HomePosition,
        Stream::VisionPositionEstimate,
        Stream::Odometry,
        Stream::GpsGlobalOrigin,
        Stream::AutopilotVersion,
    ];

    pub fn message_id(self) -> u32 {
        match self {
            Stream::Heartbeat => HEARTBEAT_DATA::ID,
            Stream::SysStatus => SYS_STATUS_DATA::ID,
            Stream::SystemTime => SYSTEM_TIME_DATA::ID,
            Stream::GpsRawInt => GPS_RAW_INT_DATA::ID,
            Stream::Attitude => ATTITUDE_DATA::ID,
            Stream::LocalPositionNed => LOCAL_POSITION_NED_DATA::ID,
            Stream::GlobalPositionInt => GLOBAL_POSITION_INT_DATA::ID,
            Stream::ServoOutputRaw => SERVO_OUTPUT_RAW_DATA::ID,
            Stream::MissionCurrent => MISSION_CURRENT_DATA::ID,
            Stream::NavControllerOutput => NAV_CONTROLLER_OUTPUT_DATA::ID,
            Stream::RcChannels => RC_CHANNELS_DATA::ID,
            Stream::VfrHud => VFR_HUD_DATA::ID,
            Stream::OpticalFlow => OPTICAL_FLOW_DATA::ID,
            Stream::DistanceSensor => DISTANCE_SENSOR_DATA::ID,
            Stream::BatteryStatus => BATTERY_STATUS_DATA::ID,
            Stream::EkfStatusReport => EKF_STATUS_REPORT_DATA::ID,
            Stream::Vibration => VIBRATION_DATA::ID,
            Stream::HomePosition => HOME_POSITION_DATA::ID,
            Stream::VisionPositionEstimate => VISION_POSITION_ESTIMATE_DATA::ID,
            Stream::Odometry => ODOMETRY_DATA::ID,
            Stream::GpsGlobalOrigin => GPS_GLOBAL_ORIGIN_DATA::ID,
            Stream::AutopilotVersion => AUTOPILOT_VERSION_DATA::ID,
        }
    }

    pub fn from_message_id(id: u32) -> Option<Stream> {
        Stream::ALL.iter().copied().find(|s| s.message_id() == id)
    }

    /// ArduPilot SRx_ parameter group.
    pub fn group(self) -> Option<&'static str> {
        Some(match self {
            Stream::SysStatus
            | Stream::GpsRawInt
            | Stream::MissionCurrent
            | Stream::NavControllerOutput => "EXT_STAT",
            Stream::RcChannels | Stream::ServoOutputRaw => "RC_CHAN",
            Stream::GlobalPositionInt | Stream::LocalPositionNed => "POSITION",
            Stream::Attitude => "EXTRA1",
            Stream::VfrHud => "EXTRA2",
            Stream::SystemTime
            | Stream::BatteryStatus
            | Stream::EkfStatusReport
            | Stream::Vibration
            | Stream::OpticalFlow
            | Stream::DistanceSensor => "EXTRA3",
            _ => return None,
        })
    }
}

fn group_for_stream_id(id: MavDataStream) -> Vec<&'static str> {
    match id {
        MavDataStream::MAV_DATA_STREAM_ALL => vec![
            "EXT_STAT", "RC_CHAN", "POSITION", "EXTRA1", "EXTRA2", "EXTRA3", "RAW_SENS",
        ],
        MavDataStream::MAV_DATA_STREAM_RAW_SENSORS => vec!["RAW_SENS"],
        MavDataStream::MAV_DATA_STREAM_EXTENDED_STATUS => vec!["EXT_STAT"],
        MavDataStream::MAV_DATA_STREAM_RC_CHANNELS => vec!["RC_CHAN"],
        MavDataStream::MAV_DATA_STREAM_POSITION => vec!["POSITION"],
        MavDataStream::MAV_DATA_STREAM_EXTRA1 => vec!["EXTRA1"],
        MavDataStream::MAV_DATA_STREAM_EXTRA2 => vec!["EXTRA2"],
        MavDataStream::MAV_DATA_STREAM_EXTRA3 => vec!["EXTRA3"],
        _ => vec![],
    }
}

/// HEARTBEAT type for the simulated vehicle.
pub fn mav_type(sim: &Sim) -> MavType {
    match sim.config.kind {
        VehicleKind::Copter => match sim.config.frame.mav_type() {
            13 => MavType::MAV_TYPE_HEXAROTOR,
            14 => MavType::MAV_TYPE_OCTOROTOR,
            15 => MavType::MAV_TYPE_TRICOPTER,
            _ => MavType::MAV_TYPE_QUADROTOR,
        },
        VehicleKind::Plane => MavType::MAV_TYPE_FIXED_WING,
        VehicleKind::Rover => MavType::MAV_TYPE_GROUND_ROVER,
        VehicleKind::Sub => MavType::MAV_TYPE_SUBMARINE,
    }
}

fn severity(s: u8) -> MavSeverity {
    match s {
        0 => MavSeverity::MAV_SEVERITY_EMERGENCY,
        1 => MavSeverity::MAV_SEVERITY_ALERT,
        2 => MavSeverity::MAV_SEVERITY_CRITICAL,
        3 => MavSeverity::MAV_SEVERITY_ERROR,
        4 => MavSeverity::MAV_SEVERITY_WARNING,
        5 => MavSeverity::MAV_SEVERITY_NOTICE,
        7 => MavSeverity::MAV_SEVERITY_DEBUG,
        _ => MavSeverity::MAV_SEVERITY_INFO,
    }
}

fn param_type(t: ParamType) -> MavParamType {
    match t {
        ParamType::Int8 => MavParamType::MAV_PARAM_TYPE_INT8,
        ParamType::Int16 => MavParamType::MAV_PARAM_TYPE_INT16,
        ParamType::Int32 => MavParamType::MAV_PARAM_TYPE_INT32,
        ParamType::Real32 => MavParamType::MAV_PARAM_TYPE_REAL32,
    }
}

#[derive(Debug, Clone)]
struct Upload {
    mtype: MavMissionType,
    count: u16,
    items: Vec<MissionItem>,
    last_req: f64,
    retries: u8,
    partner: (u8, u8),
}

/// Messages to the server thread.
#[derive(Debug, Clone)]
pub enum SimControl {
    LoadScenario(Scenario),
    Event(ScenarioEvent),
    SetSpeedup(f64),
    Pause(bool),
    SetSourceSet(u8),
}

/// What the GUI shows about the simulation (ground truth included).
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct SimSnapshot {
    pub t: f64,
    pub truth_lla: Lla,
    pub truth_ned: [f64; 3],
    pub est_ned: [f64; 3],
    pub estimate_error_m: f64,
    pub armed: bool,
    pub mode: String,
    pub gps_fix: u8,
    pub gps_sats: u8,
    pub ekf: EkfReport,
    pub active_source_set: u8,
    pub battery_v: f64,
    pub gps_jam: f64,
    pub spoofing: bool,
    pub vio_lost: bool,
    pub paused: bool,
    pub speedup: f64,
}

/// The MAVLink-speaking simulator.
pub struct SimServer {
    pub sim: Sim,
    pub(crate) link: Arc<dyn MavTransport>,
    rx: Receiver<Frame>,
    intervals: HashMap<Stream, f64>,
    overrides: HashMap<Stream, f64>,
    next_due: HashMap<Stream, f64>,
    param_queue: VecDeque<usize>,
    upload: Option<Upload>,
    pub(crate) gcs: (u8, u8),
    /// A GCS heartbeat has been received.
    pub(crate) gcs_seen: bool,
    sent: u64,
    last_vio_sent: f64,
    /// FTP, logs, terrain, ADS-B and calibration services (see `services.rs`).
    pub(crate) svc: crate::services::Services,
}

impl SimServer {
    pub fn new(sim: Sim, link: Arc<dyn MavTransport>) -> Self {
        let rx = link.subscribe();
        let mut s = Self {
            sim,
            link,
            rx,
            intervals: HashMap::new(),
            overrides: HashMap::new(),
            next_due: HashMap::new(),
            param_queue: VecDeque::new(),
            upload: None,
            gcs: (255, 190),
            gcs_seen: false,
            sent: 0,
            last_vio_sent: f64::NEG_INFINITY,
            svc: crate::services::Services::default(),
        };
        s.recompute_intervals();
        s
    }

    /// Number of messages sent so far.
    pub fn sent_count(&self) -> u64 {
        self.sent
    }

    pub(crate) fn sysid(&self) -> u8 {
        self.sim.params.i("SYSID_THISMAV", 1).clamp(1, 255) as u8
    }

    pub(crate) fn send_from(&mut self, compid: u8, msg: MavMsg) {
        let h = MavHeader {
            system_id: u32::from(self.sysid()),
            component_id: compid,
            sequence: 0,
        };
        if self.link.send(h, &msg).is_ok() {
            self.sent += 1;
        }
    }

    pub(crate) fn send(&mut self, msg: MavMsg) {
        self.send_from(1, msg);
    }

    /// Effective stream interval (s) or None if disabled.
    pub fn interval(&self, s: Stream) -> Option<f64> {
        let v = self
            .overrides
            .get(&s)
            .or_else(|| self.intervals.get(&s))
            .copied()?;
        if v > 0.0 { Some(v) } else { None }
    }

    fn recompute_intervals(&mut self) {
        self.intervals.clear();
        for s in Stream::ALL {
            let iv = match s {
                Stream::Heartbeat => 1.0,
                Stream::HomePosition => 5.0,
                Stream::GpsGlobalOrigin => 10.0,
                Stream::Odometry | Stream::VisionPositionEstimate => {
                    if self.sim.params.i("VISO_TYPE", 0) != 0 {
                        1.0 / 15.0
                    } else {
                        0.0
                    }
                }
                Stream::AutopilotVersion => 0.0,
                _ => match s.group() {
                    Some(g) => {
                        let hz = self.sim.params.f(&format!("SR0_{g}"), 0.0);
                        if hz > 0.0 { 1.0 / hz } else { 0.0 }
                    }
                    None => 0.0,
                },
            };
            self.intervals.insert(s, iv);
        }
    }

    fn set_group_rate(&mut self, group: &str, hz: f64) {
        let _ = self.sim.params.set(&format!("SR0_{group}"), hz as f32);
        for s in Stream::ALL {
            if s.group() == Some(group) {
                self.overrides.remove(&s);
            }
        }
        self.recompute_intervals();
    }

    /// Process inbound messages, advance the simulation by `dt` seconds and send telemetry.
    pub fn tick(&mut self, dt: f64) {
        while let Ok(f) = self.rx.try_recv() {
            self.handle(f);
        }
        let steps = (dt / self.sim.dt()).round().max(1.0) as u64;
        for _ in 0..steps {
            self.sim.step();
        }
        self.forward_events();
        self.pump_params();
        self.mission_retries();
        self.stream_telemetry();
        self.service_tick();
    }

    /// Run `secs` of simulated time in ticks of `tick_dt` (faster than real time).
    pub fn run_for(&mut self, secs: f64, tick_dt: f64) {
        let n = (secs / tick_dt.max(1e-3)).round() as u64;
        for _ in 0..n {
            self.tick(tick_dt);
        }
    }

    fn forward_events(&mut self) {
        for e in self.sim.take_events() {
            match e {
                ApEvent::StatusText(sev, text) => self.send_statustext(sev, &text),
                ApEvent::MissionCurrent(seq) => self.send(self.mission_current_msg(seq)),
                ApEvent::ItemReached(seq) => self.send(MavMessage::MISSION_ITEM_REACHED(
                    MISSION_ITEM_REACHED_DATA { seq },
                )),
                ApEvent::HomeSet => {
                    if let Some(m) = self.build(Stream::HomePosition) {
                        self.send(m);
                    }
                }
                ApEvent::CameraShot(c) => {
                    self.send(MavMessage::CAMERA_FEEDBACK(CAMERA_FEEDBACK_DATA {
                        time_usec: (c.t * 1e6) as u64,
                        lat: c.lla.lat_e7(),
                        lng: c.lla.lon_e7(),
                        alt_msl: c.lla.alt as f32,
                        alt_rel: c.alt_rel as f32,
                        roll: c.roll.to_degrees() as f32,
                        pitch: c.pitch.to_degrees() as f32,
                        yaw: crate::geo::wrap_2pi(c.yaw).to_degrees() as f32,
                        foc_len: 0.0,
                        img_idx: c.seq,
                        target_system: 0,
                        cam_idx: 0,
                        flags: CameraFeedbackFlags::CAMERA_FEEDBACK_PHOTO,
                        completed_captures: c.seq.wrapping_add(1),
                    }))
                }
                ApEvent::Camera(_) => {}
                ApEvent::ModeChanged(_) | ApEvent::Armed(_) => {
                    if let Some(m) = self.build(Stream::Heartbeat) {
                        self.send(m);
                    }
                }
            }
        }
    }

    pub fn send_statustext(&mut self, sev: u8, text: &str) {
        let msg = MavMessage::STATUSTEXT(STATUSTEXT_DATA {
            severity: severity(sev),
            text: text.into(),
            ..Default::default()
        });
        self.send(msg);
    }

    fn pump_params(&mut self) {
        for _ in 0..40 {
            let Some(i) = self.param_queue.pop_front() else {
                break;
            };
            if let Some(m) = self.param_value(i) {
                self.send(m);
            }
        }
    }

    fn param_value(&self, idx: usize) -> Option<MavMsg> {
        let p = self.sim.params.by_index(idx)?;
        Some(MavMessage::PARAM_VALUE(PARAM_VALUE_DATA {
            param_value: p.value,
            param_count: u16::try_from(self.sim.params.len()).unwrap_or(u16::MAX),
            param_index: u16::try_from(idx).unwrap_or(u16::MAX),
            param_id: p.name.as_str().into(),
            param_type: param_type(p.ptype),
        }))
    }

    fn mission_retries(&mut self) {
        let t = self.sim.t;
        let Some(u) = self.upload.as_mut() else {
            return;
        };
        if t - u.last_req > 1.0 {
            u.retries += 1;
            u.last_req = t;
            if u.retries > 5 {
                let (mtype, partner) = (u.mtype, u.partner);
                self.upload = None;
                self.send(MavMessage::MISSION_ACK(MISSION_ACK_DATA {
                    target_system: partner.0,
                    target_component: partner.1,
                    mavtype: MavMissionResult::MAV_MISSION_OPERATION_CANCELLED,
                    mission_type: mtype,
                    ..Default::default()
                }));
            } else {
                let (seq, mtype, partner) = (
                    u16::try_from(u.items.len()).unwrap_or(u16::MAX),
                    u.mtype,
                    u.partner,
                );
                self.request_item(seq, mtype, partner);
            }
        }
    }

    fn stream_telemetry(&mut self) {
        let t = self.sim.t;
        for s in Stream::ALL {
            let Some(iv) = self.interval(s) else { continue };
            let due = self.next_due.get(&s).copied().unwrap_or(0.0);
            if t + 1e-9 < due {
                continue;
            }
            self.next_due
                .insert(s, if t - due > iv { t + iv } else { due + iv });
            if matches!(s, Stream::Odometry | Stream::VisionPositionEstimate) {
                // only forward fresh external-nav data
                let latest = self
                    .sim
                    .sensors
                    .vio
                    .latest()
                    .map(|r| r.t_delivered)
                    .unwrap_or(f64::NEG_INFINITY);
                if latest <= self.last_vio_sent && s == Stream::Odometry {
                    continue;
                }
                if s == Stream::Odometry {
                    self.last_vio_sent = latest;
                }
            }
            if let Some(m) = self.build(s) {
                let comp = if matches!(s, Stream::Odometry | Stream::VisionPositionEstimate) {
                    VIO_COMPID
                } else {
                    1
                };
                self.send_from(comp, m);
            }
        }
    }

    fn mission_current_msg(&self, seq: u16) -> MavMsg {
        MavMessage::MISSION_CURRENT(MISSION_CURRENT_DATA {
            seq,
            total: u16::try_from(self.sim.missions.mission.len()).unwrap_or(u16::MAX),
            ..Default::default()
        })
    }

    fn time_boot_ms(&self) -> u32 {
        (self.sim.t * 1000.0).clamp(0.0, f64::from(u32::MAX)) as u32
    }

    /// Build one telemetry message.
    pub fn build(&self, s: Stream) -> Option<MavMsg> {
        let sim = &self.sim;
        let tb = self.time_boot_ms();
        let tus = (sim.t * 1e6) as u64;
        let (roll, pitch, yaw) = sim.truth.euler();
        let home = sim.ap.home.unwrap_or(sim.config.home);
        let est_global = sim.est.global();
        let alt_msl = est_global
            .map(|g| g.alt)
            .unwrap_or(sim.config.home.alt + sim.truth.height());
        Some(match s {
            Stream::Heartbeat => {
                let mut base = MavModeFlag::MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
                    | MavModeFlag::MAV_MODE_FLAG_STABILIZE_ENABLED;
                if sim.ap.armed {
                    base |= MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED;
                }
                if matches!(sim.ap.mode, Mode::Guided | Mode::Auto) {
                    base |= MavModeFlag::MAV_MODE_FLAG_GUIDED_ENABLED;
                }
                if sim.ap.mode == Mode::Auto {
                    base |= MavModeFlag::MAV_MODE_FLAG_AUTO_ENABLED;
                }
                MavMessage::HEARTBEAT(HEARTBEAT_DATA {
                    custom_mode: sim.ap.mode.custom_mode(sim.config.kind).unwrap_or(0),
                    mavtype: mav_type(sim),
                    autopilot: MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA,
                    base_mode: base,
                    system_status: if sim.ap.armed {
                        MavState::MAV_STATE_ACTIVE
                    } else {
                        MavState::MAV_STATE_STANDBY
                    },
                    mavlink_version: 3,
                })
            }
            Stream::SysStatus => {
                let mut present = MavSysStatusSensor::MAV_SYS_STATUS_SENSOR_3D_GYRO
                    | MavSysStatusSensor::MAV_SYS_STATUS_SENSOR_3D_ACCEL
                    | MavSysStatusSensor::MAV_SYS_STATUS_SENSOR_3D_MAG
                    | MavSysStatusSensor::MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE
                    | MavSysStatusSensor::MAV_SYS_STATUS_SENSOR_GPS
                    | MavSysStatusSensor::MAV_SYS_STATUS_SENSOR_MOTOR_OUTPUTS
                    | MavSysStatusSensor::MAV_SYS_STATUS_AHRS
                    | MavSysStatusSensor::MAV_SYS_STATUS_SENSOR_BATTERY;
                if sim.params.i("VISO_TYPE", 0) != 0 {
                    present |= MavSysStatusSensor::MAV_SYS_STATUS_SENSOR_VISION_POSITION;
                }
                if sim.params.i("RNGFND1_TYPE", 0) != 0 {
                    present |= MavSysStatusSensor::MAV_SYS_STATUS_SENSOR_LASER_POSITION;
                }
                let mut health = present;
                if !sim.sensors.gps.is_some_and(|g| g.has_3d_fix()) {
                    health.remove(MavSysStatusSensor::MAV_SYS_STATUS_SENSOR_GPS);
                }
                if !sim.est.position_ok() {
                    health.remove(MavSysStatusSensor::MAV_SYS_STATUS_AHRS);
                }
                if sim.env.vio_lost {
                    health.remove(MavSysStatusSensor::MAV_SYS_STATUS_SENSOR_VISION_POSITION);
                }
                MavMessage::SYS_STATUS(SYS_STATUS_DATA {
                    onboard_control_sensors_present: present,
                    onboard_control_sensors_enabled: present,
                    onboard_control_sensors_health: health,
                    load: 250,
                    voltage_battery: sat_u16(sim.battery.voltage * 1000.0),
                    current_battery: sat_i16(sim.battery.current * 100.0),
                    battery_remaining: (sim.battery.soc() * 100.0).round().clamp(0.0, 100.0) as i8,
                    ..Default::default()
                })
            }
            Stream::SystemTime => MavMessage::SYSTEM_TIME(SYSTEM_TIME_DATA {
                time_unix_usec: 1_766_534_400_000_000 + tus,
                time_boot_ms: tb,
            }),
            Stream::GpsRawInt => {
                let g = sim.sensors.gps;
                let (lat, lon, alt, fix, sats, eph, vel, cog, hacc) = match g {
                    Some(g) => (
                        g.lla.lat_e7(),
                        g.lla.lon_e7(),
                        sat_i32(g.lla.alt * 1000.0),
                        if g.has_3d_fix() {
                            GpsFixType::GPS_FIX_TYPE_3D_FIX
                        } else {
                            GpsFixType::GPS_FIX_TYPE_NO_FIX
                        },
                        g.sats,
                        sat_u16(g.hdop * 100.0),
                        sat_u16(g.vel.xy().norm() * 100.0),
                        sat_u16(wrap_2pi(g.vel.y.atan2(g.vel.x)).to_degrees() * 100.0),
                        (g.hacc * 1000.0) as u32,
                    ),
                    None => (
                        0,
                        0,
                        0,
                        GpsFixType::GPS_FIX_TYPE_NO_GPS,
                        0,
                        u16::MAX,
                        0,
                        0,
                        0,
                    ),
                };
                MavMessage::GPS_RAW_INT(GPS_RAW_INT_DATA {
                    time_usec: tus,
                    lat,
                    lon,
                    alt,
                    eph,
                    epv: eph,
                    vel,
                    cog,
                    fix_type: fix,
                    satellites_visible: sats,
                    h_acc: hacc,
                    v_acc: hacc * 2,
                    ..Default::default()
                })
            }
            Stream::Attitude => MavMessage::ATTITUDE(ATTITUDE_DATA {
                time_boot_ms: tb,
                roll: roll as f32,
                pitch: pitch as f32,
                yaw: yaw as f32,
                rollspeed: sim.truth.rates.x as f32,
                pitchspeed: sim.truth.rates.y as f32,
                yawspeed: sim.truth.rates.z as f32,
            }),
            Stream::LocalPositionNed => {
                let p = sim.est.local_ned();
                let v = sim.est.vel;
                MavMessage::LOCAL_POSITION_NED(LOCAL_POSITION_NED_DATA {
                    time_boot_ms: tb,
                    x: p.x as f32,
                    y: p.y as f32,
                    z: p.z as f32,
                    vx: v.x as f32,
                    vy: v.y as f32,
                    vz: v.z as f32,
                })
            }
            Stream::GlobalPositionInt => {
                let g = est_global.unwrap_or_default();
                let v = sim.est.vel;
                MavMessage::GLOBAL_POSITION_INT(GLOBAL_POSITION_INT_DATA {
                    time_boot_ms: tb,
                    lat: if est_global.is_some() { g.lat_e7() } else { 0 },
                    lon: if est_global.is_some() { g.lon_e7() } else { 0 },
                    alt: sat_i32(alt_msl * 1000.0),
                    relative_alt: sat_i32(sim.relative_alt() * 1000.0),
                    vx: sat_i16(v.x * 100.0),
                    vy: sat_i16(v.y * 100.0),
                    vz: sat_i16(v.z * 100.0),
                    hdg: sat_u16(wrap_2pi(yaw).to_degrees() * 100.0),
                })
            }
            Stream::ServoOutputRaw => {
                let out = sim.servo_pwm();
                MavMessage::SERVO_OUTPUT_RAW(SERVO_OUTPUT_RAW_DATA {
                    time_usec: tus as u32,
                    servo1_raw: out[0],
                    servo2_raw: out[1],
                    servo3_raw: out[2],
                    servo4_raw: out[3],
                    servo5_raw: out[4],
                    servo6_raw: out[5],
                    servo7_raw: out[6],
                    servo8_raw: out[7],
                    ..Default::default()
                })
            }
            Stream::MissionCurrent => self.mission_current_msg(sim.ap.mission_current()),
            Stream::NavControllerOutput => {
                let (bearing, dist, alt_err) = match sim.nav_target() {
                    Some(tg) => {
                        let d = tg - sim.est.pos;
                        (wrap_2pi(d.y.atan2(d.x)).to_degrees(), d.xy().norm(), -(d.z))
                    }
                    None => (wrap_2pi(yaw).to_degrees(), 0.0, 0.0),
                };
                MavMessage::NAV_CONTROLLER_OUTPUT(NAV_CONTROLLER_OUTPUT_DATA {
                    nav_roll: roll.to_degrees() as f32,
                    nav_pitch: pitch.to_degrees() as f32,
                    alt_error: alt_err as f32,
                    aspd_error: 0.0,
                    xtrack_error: 0.0,
                    nav_bearing: sat_i16(bearing),
                    target_bearing: sat_i16(bearing),
                    wp_dist: sat_u16(dist),
                })
            }
            Stream::RcChannels => {
                let r = sim.ap.rc;
                MavMessage::RC_CHANNELS(RC_CHANNELS_DATA {
                    time_boot_ms: tb,
                    chan1_raw: r[0],
                    chan2_raw: r[1],
                    chan3_raw: r[2],
                    chan4_raw: r[3],
                    chan5_raw: r[4],
                    chan6_raw: r[5],
                    chan7_raw: r[6],
                    chan8_raw: r[7],
                    chan9_raw: r[8],
                    chan10_raw: r[9],
                    chan11_raw: r[10],
                    chan12_raw: r[11],
                    chan13_raw: r[12],
                    chan14_raw: r[13],
                    chan15_raw: r[14],
                    chan16_raw: r[15],
                    chancount: 16,
                    rssi: 255,
                    ..Default::default()
                })
            }
            Stream::VfrHud => MavMessage::VFR_HUD(VFR_HUD_DATA {
                airspeed: sim.airspeed() as f32,
                groundspeed: sim.groundspeed() as f32,
                alt: alt_msl as f32,
                climb: (-sim.est.vel.z) as f32,
                heading: sat_i16(wrap_2pi(yaw).to_degrees()),
                throttle: sat_u16(sim.throttle() * 100.0),
            }),
            Stream::OpticalFlow => {
                if sim.params.i("FLOW_TYPE", 0) == 0 {
                    return None;
                }
                let f = sim.sensors.flow?;
                MavMessage::OPTICAL_FLOW(OPTICAL_FLOW_DATA {
                    time_usec: tus,
                    flow_comp_m_x: f.comp_m.0 as f32,
                    flow_comp_m_y: f.comp_m.1 as f32,
                    ground_distance: f.ground_distance as f32,
                    flow_x: sat_i16(f.rate.0 * 100.0),
                    flow_y: sat_i16(f.rate.1 * 100.0),
                    sensor_id: 0,
                    quality: f.quality,
                    flow_rate_x: f.rate.0 as f32,
                    flow_rate_y: f.rate.1 as f32,
                })
            }
            Stream::DistanceSensor => {
                if sim.params.i("RNGFND1_TYPE", 0) == 0 {
                    return None;
                }
                let r = sim.sensors.range;
                MavMessage::DISTANCE_SENSOR(DISTANCE_SENSOR_DATA {
                    time_boot_ms: tb,
                    min_distance: sat_u16(sim.params.f("RNGFND1_MIN_CM", 20.0)),
                    max_distance: sat_u16(sim.params.f("RNGFND1_MAX_CM", 4000.0)),
                    current_distance: sat_u16(r.distance * 100.0),
                    mavtype: MavDistanceSensor::MAV_DISTANCE_SENSOR_LASER,
                    id: 0,
                    orientation: MavSensorOrientation::MAV_SENSOR_ROTATION_PITCH_270,
                    covariance: 0,
                    signal_quality: if r.valid { 100 } else { 1 },
                    ..Default::default()
                })
            }
            Stream::BatteryStatus => {
                let mut voltages = [u16::MAX; 10];
                voltages[0] = sat_u16(sim.battery.voltage * 1000.0);
                MavMessage::BATTERY_STATUS(BATTERY_STATUS_DATA {
                    current_consumed: sat_i32(sim.battery.consumed_mah),
                    energy_consumed: -1,
                    temperature: i16::MAX,
                    voltages,
                    current_battery: sat_i16(sim.battery.current * 100.0),
                    id: 0,
                    battery_function: MavBatteryFunction::MAV_BATTERY_FUNCTION_ALL,
                    mavtype: MavBatteryType::MAV_BATTERY_TYPE_LIPO,
                    battery_remaining: (sim.battery.soc() * 100.0).round().clamp(0.0, 100.0) as i8,
                    ..Default::default()
                })
            }
            Stream::EkfStatusReport => {
                let r = sim.est.report();
                MavMessage::EKF_STATUS_REPORT(EKF_STATUS_REPORT_DATA {
                    velocity_variance: r.velocity_variance,
                    pos_horiz_variance: r.pos_horiz_variance,
                    pos_vert_variance: r.pos_vert_variance,
                    compass_variance: r.compass_variance,
                    terrain_alt_variance: r.terrain_alt_variance,
                    flags: EkfStatusFlags::from_bits_truncate(r.flags),
                    ..Default::default()
                })
            }
            Stream::Vibration => {
                let v = sim.sensors.vibration;
                MavMessage::VIBRATION(VIBRATION_DATA {
                    time_usec: tus,
                    vibration_x: v.x as f32,
                    vibration_y: v.y as f32,
                    vibration_z: v.z as f32,
                    ..Default::default()
                })
            }
            Stream::HomePosition => {
                sim.ap.home?;
                let local = sim.config.home.ned_to(&home)
                    - sim
                        .est
                        .origin
                        .map(|o| sim.config.home.ned_to(&o))
                        .unwrap_or_default();
                MavMessage::HOME_POSITION(HOME_POSITION_DATA {
                    latitude: home.lat_e7(),
                    longitude: home.lon_e7(),
                    altitude: sat_i32(home.alt * 1000.0),
                    x: local.x as f32,
                    y: local.y as f32,
                    z: local.z as f32,
                    q: [1.0, 0.0, 0.0, 0.0],
                    time_usec: tus,
                    ..Default::default()
                })
            }
            Stream::VisionPositionEstimate | Stream::Odometry => {
                if sim.params.i("VISO_TYPE", 0) == 0 {
                    return None;
                }
                let r = if sim.params.i("SIM_SLAM_ENABLE", 0) != 0 {
                    sim.sensors.slam.latest()
                } else {
                    sim.sensors.vio.latest()
                }?;
                let usec = (r.t_sample.max(0.0) * 1e6) as u64;
                if s == Stream::VisionPositionEstimate {
                    if r.quality < 0 {
                        return None;
                    }
                    let mut cov = [0.0f32; 21];
                    cov[0] = f32::NAN;
                    MavMessage::VISION_POSITION_ESTIMATE(VISION_POSITION_ESTIMATE_DATA {
                        usec,
                        x: r.pos.x as f32,
                        y: r.pos.y as f32,
                        z: r.pos.z as f32,
                        roll: 0.0,
                        pitch: 0.0,
                        yaw: r.yaw as f32,
                        covariance: cov,
                        reset_counter: r.reset_counter,
                    })
                } else {
                    let (sy, cy) = (r.yaw / 2.0).sin_cos();
                    let mut pc = [0.0f32; 21];
                    pc[0] = f32::NAN;
                    MavMessage::ODOMETRY(ODOMETRY_DATA {
                        time_usec: usec,
                        x: r.pos.x as f32,
                        y: r.pos.y as f32,
                        z: r.pos.z as f32,
                        q: [cy as f32, 0.0, 0.0, sy as f32],
                        vx: r.vel.x as f32,
                        vy: r.vel.y as f32,
                        vz: r.vel.z as f32,
                        pose_covariance: pc,
                        velocity_covariance: pc,
                        frame_id: MavFrame::MAV_FRAME_LOCAL_FRD,
                        child_frame_id: MavFrame::MAV_FRAME_BODY_FRD,
                        reset_counter: r.reset_counter,
                        estimator_type: if sim.params.i("SIM_SLAM_ENABLE", 0) != 0 {
                            MavEstimatorType::MAV_ESTIMATOR_TYPE_LIDAR
                        } else {
                            MavEstimatorType::MAV_ESTIMATOR_TYPE_VIO
                        },
                        quality: r.quality,
                        ..Default::default()
                    })
                }
            }
            Stream::GpsGlobalOrigin => {
                let o = sim.est.origin?;
                MavMessage::GPS_GLOBAL_ORIGIN(GPS_GLOBAL_ORIGIN_DATA {
                    latitude: o.lat_e7(),
                    longitude: o.lon_e7(),
                    altitude: sat_i32(o.alt * 1000.0),
                    time_usec: tus,
                })
            }
            Stream::AutopilotVersion => MavMessage::AUTOPILOT_VERSION(AUTOPILOT_VERSION_DATA {
                capabilities: MavProtocolCapability::MAV_PROTOCOL_CAPABILITY_MISSION_FLOAT
                    | MavProtocolCapability::MAV_PROTOCOL_CAPABILITY_PARAM_FLOAT
                    | MavProtocolCapability::MAV_PROTOCOL_CAPABILITY_MISSION_INT
                    | MavProtocolCapability::MAV_PROTOCOL_CAPABILITY_COMMAND_INT
                    | MavProtocolCapability::MAV_PROTOCOL_CAPABILITY_SET_POSITION_TARGET_LOCAL_NED
                    | MavProtocolCapability::MAV_PROTOCOL_CAPABILITY_SET_POSITION_TARGET_GLOBAL_INT
                    | MavProtocolCapability::MAV_PROTOCOL_CAPABILITY_MAVLINK2
                    | MavProtocolCapability::MAV_PROTOCOL_CAPABILITY_MISSION_FENCE
                    | MavProtocolCapability::MAV_PROTOCOL_CAPABILITY_MISSION_RALLY
                    | MavProtocolCapability::MAV_PROTOCOL_CAPABILITY_PARAM_ENCODE_C_CAST
                    | MavProtocolCapability::MAV_PROTOCOL_CAPABILITY_FTP
                    | MavProtocolCapability::MAV_PROTOCOL_CAPABILITY_TERRAIN
                    | MavProtocolCapability::MAV_PROTOCOL_CAPABILITY_COMPASS_CALIBRATION
                    | MavProtocolCapability::MAV_PROTOCOL_CAPABILITY_SET_ATTITUDE_TARGET
                    | MavProtocolCapability::MAV_PROTOCOL_CAPABILITY_FLIGHT_TERMINATION,
                uid: 0x4d50_5253_494d_0001,
                flight_sw_version: 0x0406_00ff,
                middleware_sw_version: 0,
                os_sw_version: 0,
                board_version: 0,
                vendor_id: 0x1209,
                product_id: 0x5741,
                ..Default::default()
            }),
        })
    }

    pub(crate) fn ack(&mut self, command: MavCmd, result: MavResult) {
        let (ts, tc) = self.gcs;
        self.send(MavMessage::COMMAND_ACK(COMMAND_ACK_DATA {
            command,
            result,
            target_system: ts,
            target_component: tc,
            ..Default::default()
        }));
    }

    pub(crate) fn for_us(&self, target_system: u8) -> bool {
        target_system == 0 || target_system == self.sysid()
    }

    fn handle(&mut self, f: Frame) {
        let src = (
            u8::try_from(f.header.system_id).unwrap_or(u8::MAX),
            f.header.component_id,
        );
        if self.service_handle(&f) {
            return;
        }
        match f.msg {
            MavMessage::HEARTBEAT(h) => {
                if h.mavtype == MavType::MAV_TYPE_GCS {
                    self.gcs = src;
                    self.gcs_seen = true;
                    self.sim.ap.gcs_heartbeat(self.sim.t);
                }
            }
            MavMessage::PARAM_REQUEST_LIST(d) if self.for_us(d.target_system) => {
                self.gcs = src;
                self.param_queue = (0..self.sim.params.len()).collect();
            }
            MavMessage::PARAM_REQUEST_READ(d) if self.for_us(d.target_system) => {
                let idx = if d.param_index >= 0 {
                    Some(d.param_index as usize)
                } else {
                    d.param_id
                        .to_str()
                        .ok()
                        .and_then(|n| self.sim.params.index_of(n))
                };
                if let Some(m) = idx.and_then(|i| self.param_value(i)) {
                    self.send(m);
                }
            }
            MavMessage::PARAM_SET(d) if self.for_us(d.target_system) => {
                let Ok(name) = d.param_id.to_str() else {
                    return;
                };
                let name = name.to_string();
                if self.sim.params.set(&name, d.param_value).is_ok() {
                    self.on_param_changed(&name);
                    if let Some(m) = self
                        .sim
                        .params
                        .index_of(&name)
                        .and_then(|i| self.param_value(i))
                    {
                        self.send(m);
                    }
                }
            }
            MavMessage::MISSION_COUNT(d) if self.for_us(d.target_system) => {
                self.on_mission_count(d, src)
            }
            MavMessage::MISSION_ITEM_INT(d) if self.for_us(d.target_system) => {
                self.on_mission_item(MissionItem::from_int(&d), src)
            }
            MavMessage::MISSION_ITEM(d) if self.for_us(d.target_system) => {
                self.on_mission_item(MissionItem::from_float(&d), src)
            }
            MavMessage::MISSION_REQUEST_LIST(d) if self.for_us(d.target_system) => {
                let count =
                    u16::try_from(self.sim.missions.get(d.mission_type).len()).unwrap_or(u16::MAX);
                self.send(MavMessage::MISSION_COUNT(MISSION_COUNT_DATA {
                    count,
                    target_system: src.0,
                    target_component: src.1,
                    mission_type: d.mission_type,
                    ..Default::default()
                }));
            }
            MavMessage::MISSION_REQUEST_INT(d) if self.for_us(d.target_system) => {
                self.send_item(d.seq, d.mission_type, src, true)
            }
            MavMessage::MISSION_REQUEST(d) if self.for_us(d.target_system) => {
                self.send_item(d.seq, d.mission_type, src, false)
            }
            MavMessage::MISSION_CLEAR_ALL(d) if self.for_us(d.target_system) => {
                self.sim.missions.clear(d.mission_type);
                self.mission_ack(src, d.mission_type, MavMissionResult::MAV_MISSION_ACCEPTED);
            }
            MavMessage::MISSION_SET_CURRENT(d) if self.for_us(d.target_system) => {
                if self.sim.set_mission_current(d.seq).is_ok() {
                    self.send(self.mission_current_msg(d.seq));
                }
            }
            MavMessage::COMMAND_LONG(d) if self.for_us(d.target_system) => {
                self.gcs = src;
                let r = self.command(
                    d.command,
                    [
                        d.param1, d.param2, d.param3, d.param4, d.param5, d.param6, d.param7,
                    ],
                    None,
                );
                self.ack(d.command, r);
            }
            MavMessage::COMMAND_INT(d) if self.for_us(d.target_system) => {
                self.gcs = src;
                let p = [
                    d.param1,
                    d.param2,
                    d.param3,
                    d.param4,
                    e7_to_deg(d.x) as f32,
                    e7_to_deg(d.y) as f32,
                    d.z,
                ];
                let r = self.command(d.command, p, Some((d.frame, d.x, d.y, d.z)));
                self.ack(d.command, r);
            }
            MavMessage::SET_MODE(d) if self.for_us(d.target_system) => {
                if let Some(m) = Mode::from_custom(self.sim.config.kind, d.custom_mode) {
                    let _ = self.sim.set_mode(m);
                }
            }
            MavMessage::REQUEST_DATA_STREAM(d) if self.for_us(d.target_system) => {
                let hz = if d.start_stop == 0 {
                    0.0
                } else {
                    f64::from(d.req_message_rate)
                };
                for g in group_for_stream_id(d.req_stream_id) {
                    self.set_group_rate(g, hz);
                }
            }
            MavMessage::SET_POSITION_TARGET_LOCAL_NED(d) if self.for_us(d.target_system) => {
                self.on_local_target(&d)
            }
            MavMessage::SET_POSITION_TARGET_GLOBAL_INT(d) if self.for_us(d.target_system) => {
                let tm = d.type_mask;
                let yaw = (!tm
                    .contains(PositionTargetTypemask::POSITION_TARGET_TYPEMASK_YAW_IGNORE))
                .then_some(f64::from(d.yaw));
                if !tm.contains(PositionTargetTypemask::POSITION_TARGET_TYPEMASK_X_IGNORE) {
                    let home = self.sim.ap.home.unwrap_or(self.sim.config.home);
                    let alt = match d.coordinate_frame {
                        MavFrame::MAV_FRAME_GLOBAL_INT | MavFrame::MAV_FRAME_GLOBAL => {
                            f64::from(d.alt)
                        }
                        _ => home.alt + f64::from(d.alt),
                    };
                    let _ = self.sim.guided_global(
                        Lla::new(e7_to_deg(d.lat_int), e7_to_deg(d.lon_int), alt),
                        yaw,
                    );
                } else if !tm.contains(PositionTargetTypemask::POSITION_TARGET_TYPEMASK_VX_IGNORE) {
                    let _ = self.sim.guided_velocity(
                        V3::new(f64::from(d.vx), f64::from(d.vy), f64::from(d.vz)),
                        yaw,
                    );
                }
            }
            MavMessage::RC_CHANNELS_OVERRIDE(d) if self.for_us(d.target_system) => {
                self.sim.ap.set_rc_override(&[
                    d.chan1_raw,
                    d.chan2_raw,
                    d.chan3_raw,
                    d.chan4_raw,
                    d.chan5_raw,
                    d.chan6_raw,
                    d.chan7_raw,
                    d.chan8_raw,
                ]);
                self.check_rc_source_switch();
            }
            MavMessage::MANUAL_CONTROL(d) if self.for_us(d.target) => {
                let pwm = |v: i16| sat_u16(1500.0 + f64::from(v) / 2.0);
                let thr = sat_u16(1000.0 + f64::from(d.z));
                self.sim
                    .ap
                    .set_rc_override(&[pwm(d.y), pwm(d.x), thr, pwm(d.r)]);
            }
            MavMessage::SET_GPS_GLOBAL_ORIGIN(d) if self.for_us(d.target_system) => {
                self.sim.set_ekf_origin(Lla::new(
                    e7_to_deg(d.latitude),
                    e7_to_deg(d.longitude),
                    f64::from(d.altitude) / 1000.0,
                ));
                if let Some(m) = self.build(Stream::GpsGlobalOrigin) {
                    self.send(m);
                }
            }
            MavMessage::TIMESYNC(d) if d.tc1 == 0 => {
                self.send(MavMessage::TIMESYNC(TIMESYNC_DATA {
                    tc1: (self.sim.t * 1e9) as i64,
                    ts1: d.ts1,
                    ..Default::default()
                }));
            }
            _ => {}
        }
    }

    fn check_rc_source_switch(&mut self) {
        // RCx_OPTION = 90: EKF source set from switch position (low/mid/high = 1/2/3)
        let mut chosen = None;
        for ch in 1..=16usize {
            if self.sim.params.i(&format!("RC{ch}_OPTION"), 0) == 90 {
                chosen = Some(ch);
            }
        }
        let Some(ch) = chosen else { return };
        let Some(&pwm) = self.sim.ap.rc.get(ch - 1) else {
            return;
        };
        let set = if pwm < 1200 {
            1
        } else if pwm > 1800 {
            3
        } else {
            2
        };
        if set != self.sim.est.active_set {
            self.sim.set_source_set(set);
        }
    }

    fn on_param_changed(&mut self, name: &str) {
        if name.starts_with("SR0_") || name == "VISO_TYPE" {
            self.overrides.clear();
            self.recompute_intervals();
        }
        if name == "WPNAV_SPEED" {
            self.sim.ap.wp_speed = self.sim.params.f("WPNAV_SPEED", 500.0) / 100.0;
        }
        if name == "FENCE_ENABLE" {
            self.sim.ap.fence_enabled_cmd = None;
        }
    }

    fn on_local_target(&mut self, d: &SET_POSITION_TARGET_LOCAL_NED_DATA) {
        let tm = d.type_mask;
        let yaw = (!tm.contains(PositionTargetTypemask::POSITION_TARGET_TYPEMASK_YAW_IGNORE))
            .then_some(f64::from(d.yaw));
        let (_, _, cur_yaw) = self.sim.truth.euler();
        let rot = |v: V3| {
            V3::new(
                v.x * cur_yaw.cos() - v.y * cur_yaw.sin(),
                v.x * cur_yaw.sin() + v.y * cur_yaw.cos(),
                v.z,
            )
        };
        let p = V3::new(f64::from(d.x), f64::from(d.y), f64::from(d.z));
        let v = V3::new(f64::from(d.vx), f64::from(d.vy), f64::from(d.vz));
        if !tm.contains(PositionTargetTypemask::POSITION_TARGET_TYPEMASK_X_IGNORE) {
            let local_now = self.sim.est.local_ned();
            let target = match d.coordinate_frame {
                MavFrame::MAV_FRAME_LOCAL_OFFSET_NED => local_now + p,
                MavFrame::MAV_FRAME_BODY_NED
                | MavFrame::MAV_FRAME_BODY_OFFSET_NED
                | MavFrame::MAV_FRAME_BODY_FRD => local_now + rot(p),
                _ => p,
            };
            let _ = self.sim.guided_local(target, yaw);
        } else if !tm.contains(PositionTargetTypemask::POSITION_TARGET_TYPEMASK_VX_IGNORE) {
            let vel = match d.coordinate_frame {
                MavFrame::MAV_FRAME_BODY_NED
                | MavFrame::MAV_FRAME_BODY_OFFSET_NED
                | MavFrame::MAV_FRAME_BODY_FRD => rot(v),
                _ => v,
            };
            let _ = self.sim.guided_velocity(vel, yaw);
        }
    }

    fn mission_ack(&mut self, to: (u8, u8), mtype: MavMissionType, r: MavMissionResult) {
        self.send(MavMessage::MISSION_ACK(MISSION_ACK_DATA {
            target_system: to.0,
            target_component: to.1,
            mavtype: r,
            mission_type: mtype,
            ..Default::default()
        }));
    }

    fn request_item(&mut self, seq: u16, mtype: MavMissionType, to: (u8, u8)) {
        self.send(MavMessage::MISSION_REQUEST_INT(MISSION_REQUEST_INT_DATA {
            seq,
            target_system: to.0,
            target_component: to.1,
            mission_type: mtype,
        }));
    }

    fn on_mission_count(&mut self, d: MISSION_COUNT_DATA, src: (u8, u8)) {
        if d.mission_type == MavMissionType::MAV_MISSION_TYPE_ALL {
            self.mission_ack(
                src,
                d.mission_type,
                MavMissionResult::MAV_MISSION_UNSUPPORTED,
            );
            return;
        }
        if d.count == 0 {
            self.sim.missions.clear(d.mission_type);
            self.mission_ack(src, d.mission_type, MavMissionResult::MAV_MISSION_ACCEPTED);
            return;
        }
        self.upload = Some(Upload {
            mtype: d.mission_type,
            count: d.count,
            items: Vec::new(),
            last_req: self.sim.t,
            retries: 0,
            partner: src,
        });
        self.request_item(0, d.mission_type, src);
    }

    fn on_mission_item(&mut self, item: MissionItem, src: (u8, u8)) {
        // GCS_MAVLINK::handle_mission_item_int: current = 2 is a guided "fly to here" target and
        // current = 3 an altitude change; both are handled outside any upload.
        if item.mission_type == MavMissionType::MAV_MISSION_TYPE_MISSION
            && (item.current == 2 || item.current == 3)
        {
            let r = self.guided_mission_item(&item);
            self.mission_ack(src, item.mission_type, r);
            return;
        }
        // As ArduPilot (GCS_Common.cpp: `if (!prot->receiving) { send_mission_ack(msg, type,
        // MAV_MISSION_ERROR); return; }`), an item outside an upload is answered with an ERROR ack.
        let Some(u) = self.upload.as_mut() else {
            self.mission_ack(src, item.mission_type, MavMissionResult::MAV_MISSION_ERROR);
            return;
        };
        if item.mission_type != u.mtype {
            return;
        }
        let expected = u16::try_from(u.items.len()).unwrap_or(u16::MAX);
        if item.seq == expected {
            u.items.push(item);
            u.last_req = self.sim.t;
            u.retries = 0;
        }
        let (mtype, count, partner) = (u.mtype, u.count, u.partner);
        let have = u16::try_from(u.items.len()).unwrap_or(u16::MAX);
        if have >= count {
            let items = std::mem::take(&mut u.items);
            self.upload = None;
            self.sim.missions.set(mtype, items);
            if mtype == MavMissionType::MAV_MISSION_TYPE_FENCE {
                let _ = self.sim.params.set("FENCE_TOTAL", f32::from(count));
            }
            self.mission_ack(partner, mtype, MavMissionResult::MAV_MISSION_ACCEPTED);
        } else {
            self.request_item(have, mtype, partner);
        }
    }

    fn guided_mission_item(&mut self, item: &MissionItem) -> MavMissionResult {
        let home = self.sim.ap.home.unwrap_or(self.sim.config.home);
        let Some(loc) = item.location(&home) else {
            return MavMissionResult::MAV_MISSION_UNSUPPORTED_FRAME;
        };
        if item.current == 3 {
            // handle_change_alt_request: keep the horizontal target, change altitude
            let cur = self.sim.est.global().unwrap_or(home);
            let target = self
                .sim
                .nav_target()
                .map(|t| self.sim.config.home.offset(&t))
                .unwrap_or(cur);
            if self.sim.ap.mode == Mode::Guided {
                let _ = self
                    .sim
                    .guided_global(Lla::new(target.lat, target.lon, loc.alt), None);
            }
            return MavMissionResult::MAV_MISSION_ACCEPTED;
        }
        // handle_guided_request: Plane switches to GUIDED itself; the others need GUIDED already
        if self.sim.ap.mode != Mode::Guided
            && (self.sim.config.kind != VehicleKind::Plane
                || self.sim.set_mode(Mode::Guided).is_err())
        {
            return MavMissionResult::MAV_MISSION_ERROR;
        }
        if self.sim.guided_global(loc, None).is_ok() {
            MavMissionResult::MAV_MISSION_ACCEPTED
        } else {
            MavMissionResult::MAV_MISSION_ERROR
        }
    }

    fn send_item(&mut self, seq: u16, mtype: MavMissionType, to: (u8, u8), int: bool) {
        match self.sim.missions.get(mtype).get(usize::from(seq)).copied() {
            Some(mut it) => {
                it.current = u8::from(
                    mtype == MavMissionType::MAV_MISSION_TYPE_MISSION
                        && seq == self.sim.ap.mission_current(),
                );
                let m = if int {
                    MavMessage::MISSION_ITEM_INT(it.to_int(to.0, to.1))
                } else {
                    MavMessage::MISSION_ITEM(it.to_float(to.0, to.1))
                };
                self.send(m);
            }
            None => self.mission_ack(to, mtype, MavMissionResult::MAV_MISSION_INVALID_SEQUENCE),
        }
    }

    /// Execute a command; returns the MAV_RESULT.
    fn command(
        &mut self,
        cmd: MavCmd,
        p: [f32; 7],
        int: Option<(MavFrame, i32, i32, f32)>,
    ) -> MavResult {
        if let Some(r) = self.service_command(cmd, p) {
            return r;
        }
        let ok = |r: Result<(), String>| {
            if r.is_ok() {
                MavResult::MAV_RESULT_ACCEPTED
            } else {
                MavResult::MAV_RESULT_FAILED
            }
        };
        match cmd {
            MavCmd::MAV_CMD_COMPONENT_ARM_DISARM => {
                let force = (p[1] - FORCE_MAGIC).abs() < 0.5;
                if p[0] > 0.5 {
                    ok(self.sim.arm(force))
                } else {
                    ok(self.sim.disarm(force))
                }
            }
            MavCmd::MAV_CMD_DO_SET_MODE => {
                match Mode::from_custom(self.sim.config.kind, p[1].max(0.0) as u32) {
                    Some(m) => ok(self.sim.set_mode(m)),
                    None => MavResult::MAV_RESULT_UNSUPPORTED,
                }
            }
            MavCmd::MAV_CMD_NAV_TAKEOFF => ok(self.sim.takeoff(f64::from(p[6]))),
            MavCmd::MAV_CMD_NAV_LAND => ok(self.sim.set_mode(Mode::Land)),
            MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH => ok(self.sim.set_mode(Mode::Rtl)),
            MavCmd::MAV_CMD_MISSION_START => {
                let r = self.sim.set_mode(Mode::Auto);
                if r.is_ok() && p[0] > 0.0 {
                    let _ = self.sim.set_mission_current(p[0] as u16);
                }
                ok(r)
            }
            MavCmd::MAV_CMD_DO_CHANGE_SPEED => {
                if p[1] > 0.0 {
                    self.sim.ap.change_speed(f64::from(p[1]));
                    MavResult::MAV_RESULT_ACCEPTED
                } else {
                    MavResult::MAV_RESULT_DENIED
                }
            }
            MavCmd::MAV_CMD_DO_REPOSITION => {
                let Some((frame, x, y, z)) = int else {
                    return MavResult::MAV_RESULT_COMMAND_INT_ONLY;
                };
                if self.sim.ap.mode != Mode::Guided && self.sim.set_mode(Mode::Guided).is_err() {
                    return MavResult::MAV_RESULT_FAILED;
                }
                let home = self.sim.ap.home.unwrap_or(self.sim.config.home);
                let alt = match frame {
                    MavFrame::MAV_FRAME_GLOBAL | MavFrame::MAV_FRAME_GLOBAL_INT => f64::from(z),
                    _ => home.alt + f64::from(z),
                };
                ok(self
                    .sim
                    .guided_global(Lla::new(e7_to_deg(x), e7_to_deg(y), alt), None))
            }
            MavCmd::MAV_CMD_DO_SET_HOME => {
                if p[0] > 0.5 {
                    match self.sim.est.global() {
                        Some(g) => {
                            self.sim.ap.set_home(g);
                            MavResult::MAV_RESULT_ACCEPTED
                        }
                        None => MavResult::MAV_RESULT_FAILED,
                    }
                } else {
                    self.sim.ap.set_home(Lla::new(
                        f64::from(p[4]),
                        f64::from(p[5]),
                        f64::from(p[6]),
                    ));
                    MavResult::MAV_RESULT_ACCEPTED
                }
            }
            MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL => {
                match Stream::from_message_id(p[0].max(0.0) as u32) {
                    Some(s) => {
                        let us = p[1];
                        if us < 0.0 {
                            self.overrides.insert(s, 0.0);
                        } else if us == 0.0 {
                            self.overrides.remove(&s);
                        } else {
                            self.overrides.insert(s, f64::from(us) / 1e6);
                        }
                        self.next_due.insert(s, self.sim.t);
                        MavResult::MAV_RESULT_ACCEPTED
                    }
                    None => MavResult::MAV_RESULT_UNSUPPORTED,
                }
            }
            MavCmd::MAV_CMD_REQUEST_MESSAGE => {
                match Stream::from_message_id(p[0].max(0.0) as u32).and_then(|s| self.build(s)) {
                    Some(m) => {
                        self.send(m);
                        MavResult::MAV_RESULT_ACCEPTED
                    }
                    None => MavResult::MAV_RESULT_UNSUPPORTED,
                }
            }
            MavCmd::MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES => {
                if let Some(m) = self.build(Stream::AutopilotVersion) {
                    self.send(m);
                }
                MavResult::MAV_RESULT_ACCEPTED
            }
            MavCmd::MAV_CMD_GET_HOME_POSITION => match self.build(Stream::HomePosition) {
                Some(m) => {
                    self.send(m);
                    MavResult::MAV_RESULT_ACCEPTED
                }
                None => MavResult::MAV_RESULT_FAILED,
            },
            MavCmd::MAV_CMD_SET_EKF_SOURCE_SET => {
                let set = p[0].round();
                if (1.0..=3.0).contains(&set) && self.sim.set_source_set(set as u8) {
                    MavResult::MAV_RESULT_ACCEPTED
                } else {
                    MavResult::MAV_RESULT_DENIED
                }
            }
            MavCmd::MAV_CMD_DO_FENCE_ENABLE => {
                self.sim.ap.fence_enabled_cmd = Some(p[0] > 0.5);
                MavResult::MAV_RESULT_ACCEPTED
            }
            MavCmd::MAV_CMD_CONDITION_YAW => {
                let mut yaw = f64::from(p[0]).to_radians();
                if p[3] > 0.5 {
                    yaw += self.sim.truth.euler().2;
                }
                let target = self.sim.est.local_ned();
                ok(self.sim.guided_local(target, Some(yaw)))
            }
            MavCmd::MAV_CMD_DO_SET_SERVO | MavCmd::MAV_CMD_DO_SET_RELAY => {
                MavResult::MAV_RESULT_ACCEPTED
            }
            MavCmd::MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN => {
                if self.sim.ap.armed {
                    MavResult::MAV_RESULT_DENIED
                } else {
                    self.send_statustext(6, "Rebooting (simulated)");
                    MavResult::MAV_RESULT_ACCEPTED
                }
            }
            _ => MavResult::MAV_RESULT_UNSUPPORTED,
        }
    }

    /// Run in real time on a background thread.
    pub fn spawn(self) -> ServerHandle {
        let stop = Arc::new(AtomicBool::new(false));
        let snapshot = Arc::new(RwLock::new(SimSnapshot::default()));
        let (tx, rx) = crossbeam_channel::unbounded();
        let (s2, snap2) = (stop.clone(), snapshot.clone());
        let thread = std::thread::Builder::new()
            .name("mp-sim".into())
            .spawn(move || run_realtime(self, s2, rx, snap2))
            .ok();
        ServerHandle {
            stop,
            thread,
            control: tx,
            snapshot,
        }
    }

    /// Current snapshot for UIs.
    pub fn snapshot(&self, paused: bool, speedup: f64) -> SimSnapshot {
        let s = &self.sim;
        SimSnapshot {
            t: s.t,
            truth_lla: s.config.home.offset(&s.truth.pos),
            truth_ned: [s.truth.pos.x, s.truth.pos.y, s.truth.pos.z],
            est_ned: [s.est.pos.x, s.est.pos.y, s.est.pos.z],
            estimate_error_m: s.estimate_error(),
            armed: s.ap.armed,
            mode: s.ap.mode.name_for(s.config.kind).to_string(),
            gps_fix: s.sensors.gps.map(|g| g.fix_type).unwrap_or(0),
            gps_sats: s.sensors.gps.map(|g| g.sats).unwrap_or(0),
            ekf: s.est.report(),
            active_source_set: s.est.active_set,
            battery_v: s.battery.voltage,
            gps_jam: s.env.gps_jam,
            spoofing: s.env.spoof.is_some(),
            vio_lost: s.env.vio_lost,
            paused,
            speedup,
        }
    }

    /// Apply a control message (used by the real-time thread and directly in tests).
    pub fn control(&mut self, c: SimControl) {
        match c {
            SimControl::LoadScenario(sc) => self.sim.load_scenario(sc),
            SimControl::Event(e) => {
                let t = self.sim.t;
                self.sim.env.apply(&e, t);
            }
            SimControl::SetSourceSet(n) => {
                self.sim.set_source_set(n);
            }
            SimControl::SetSpeedup(x) => {
                let _ = self.sim.params.set("SIM_SPEEDUP", x as f32);
            }
            SimControl::Pause(_) => {}
        }
    }
}

fn run_realtime(
    mut server: SimServer,
    stop: Arc<AtomicBool>,
    rx: Receiver<SimControl>,
    snap: Arc<RwLock<SimSnapshot>>,
) {
    let tick = 0.02;
    let mut paused = false;
    let start = Instant::now();
    let mut sim_wall = 0.0f64;
    while !stop.load(Ordering::Relaxed) {
        while let Ok(c) = rx.try_recv() {
            if let SimControl::Pause(p) = c {
                paused = p;
            }
            server.control(c);
        }
        let speedup = server.sim.params.f("SIM_SPEEDUP", 1.0).clamp(0.1, 100.0);
        if !paused {
            server.tick(tick);
        }
        *snap.write() = server.snapshot(paused, speedup);
        sim_wall += tick / speedup;
        let target = Duration::from_secs_f64(sim_wall.max(0.0));
        let elapsed = start.elapsed();
        if target > elapsed {
            std::thread::sleep(target - elapsed);
        } else if elapsed - target > Duration::from_secs(1) {
            sim_wall = elapsed.as_secs_f64(); // fell behind: don't try to catch up
        }
    }
}

/// Handle to a running real-time server.
pub struct ServerHandle {
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
    control: Sender<SimControl>,
    snapshot: Arc<RwLock<SimSnapshot>>,
}

impl ServerHandle {
    /// Send a control message (scenario, event, speed-up, pause).
    pub fn control(&self, c: SimControl) -> bool {
        self.control.send(c).is_ok()
    }
    /// Latest snapshot.
    pub fn snapshot(&self) -> SimSnapshot {
        self.snapshot.read().clone()
    }
    pub fn is_running(&self) -> bool {
        self.thread.as_ref().is_some_and(|t| !t.is_finished())
    }
    /// Stop and join the thread.
    pub fn stop(mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

impl Drop for ServerHandle {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
    }
}

/// Convert a MAVLink mission item location helper for callers (lat/lon degrees → e7).
pub fn location_e7(lat: f64, lon: f64) -> (i32, i32) {
    (deg_to_e7(lat), deg_to_e7(lon))
}
