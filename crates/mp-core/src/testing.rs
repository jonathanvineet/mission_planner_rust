//! Test support: a scripted `FakeAutopilot` speaking enough ArduPilot MAVLink (heartbeat, telemetry, params,
//! mission/fence/rally, commands, accel/compass calibration, FTP, logs) to exercise every mp-core protocol over
//! `mp_mavlink::memory_pair()`, with deterministic fault injection (drop / duplicate / reorder / silence).
//!
//! ```no_run
//! use mp_core::testing::{FakeAutopilot, FakeConfig};
//! let (gcs_link, fake) = FakeAutopilot::spawn_pair(FakeConfig::default());
//! let vehicle = mp_core::Vehicle::new(gcs_link, 255, 190);
//! # let _ = (vehicle, fake);
//! ```

use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use mavlink::dialects::ardupilotmega::*;
use mp_mavlink::{Frame, MavHeader, MavMsg, MavTransport, MemoryLink};
use parking_lot::Mutex;

use crate::ftp::{FTP_DATA_LEN, FtpPayload, err as ftperr, op as ftpop};
use crate::mission::{MissionItem, MissionType};
use crate::params::ParamValue;
use crate::params::ext::ParamExtValue;
use crate::params::pck::build_param_pck;
use crate::util::{XorShift, chars_to_string, crc32_ap, string_to_chars};

/// Link fault injection on messages sent by the fake vehicle.
#[derive(Debug, Clone, Copy, Default)]
pub struct Faults {
    /// Probability of dropping an outgoing message.
    pub drop: f32,
    /// Probability of sending an outgoing message twice.
    pub duplicate: f32,
    /// Probability of holding a message back and sending it after the next one.
    pub reorder: f32,
    /// Probability of ignoring an incoming message.
    pub drop_incoming: f32,
    pub seed: u64,
}

/// Fake vehicle configuration.
#[derive(Debug, Clone)]
pub struct FakeConfig {
    pub sysid: u8,
    pub compid: u8,
    pub mav_type: MavType,
    pub custom_mode: u32,
    pub heartbeat_interval: Duration,
    /// Also send ATTITUDE/GLOBAL_POSITION_INT/SYS_STATUS/RC_CHANNELS with every heartbeat.
    pub telemetry: bool,
    pub params: Vec<(String, ParamValue)>,
    /// Ignore MISSION_REQUEST_INT / only request legacy MISSION_ITEM on upload (old firmware).
    pub legacy_mission_only: bool,
    /// Report MAV_RESULT_IN_PROGRESS before ACCEPTED for these commands.
    pub in_progress_commands: Vec<MavCmd>,
    /// Fixed results per command (default ACCEPTED). Commands mapped to `None` are never acknowledged.
    pub command_results: HashMap<u16, Option<MavResult>>,
    /// Clamp PARAM_SET values into these ranges (simulates the vehicle rejecting a value).
    pub param_limits: HashMap<String, (f64, f64)>,
    /// Disable MAVLink FTP (NAK every request with UnknownCommand) to test fallbacks.
    pub ftp_enabled: bool,
    /// FTP: packets per burst.
    pub burst_len: usize,
    /// On-board logs (id = index + 1).
    pub logs: Vec<Vec<u8>>,
    /// Old firmware fence/rally: adds FENCE_TOTAL/FENCE_ACTION/RALLY_TOTAL params and reports ArduCopter 3.6
    /// without capabilities in AUTOPILOT_VERSION. (FENCE_POINT/RALLY_POINT are always answered.)
    pub legacy_geo: bool,
    /// Component id answering the PARAM_EXT protocol (a camera by default).
    pub ext_compid: u8,
    /// PARAM_EXT parameters of that component (`CAM_WBMODE` sets answer IN_PROGRESS first).
    pub ext_params: Vec<(String, ParamExtValue)>,
    pub faults: Faults,
}

impl Default for FakeConfig {
    fn default() -> Self {
        FakeConfig {
            sysid: 1,
            compid: 1,
            mav_type: MavType::MAV_TYPE_QUADROTOR,
            custom_mode: 0,
            heartbeat_interval: Duration::from_millis(100),
            telemetry: true,
            params: default_params(),
            legacy_mission_only: false,
            in_progress_commands: Vec::new(),
            command_results: HashMap::new(),
            param_limits: HashMap::new(),
            ftp_enabled: true,
            burst_len: 20,
            logs: Vec::new(),
            legacy_geo: false,
            ext_compid: crate::params::ext::MAV_COMP_ID_CAMERA,
            ext_params: vec![
                ("CAM_MODE".into(), ParamExtValue::U32(0)),
                ("CAM_EV".into(), ParamExtValue::F32(0.0)),
                ("CAM_WBMODE".into(), ParamExtValue::U32(0)),
                ("CAM_ISO".into(), ParamExtValue::U32(100)),
                ("CAM_SHUTTERSPD".into(), ParamExtValue::F32(0.004)),
                (
                    "CAM_NAME".into(),
                    ParamExtValue::Custom(b"FakeCam".to_vec()),
                ),
            ],
            faults: Faults::default(),
        }
    }
}

/// A plausible small ArduCopter parameter set.
pub fn default_params() -> Vec<(String, ParamValue)> {
    let mut v = vec![
        ("SYSID_THISMAV".to_string(), ParamValue::I16(1)),
        ("FRAME_CLASS".to_string(), ParamValue::I8(1)),
        ("ANGLE_MAX".to_string(), ParamValue::I16(3000)),
        ("WPNAV_SPEED".to_string(), ParamValue::F32(500.0)),
        ("ATC_RAT_RLL_P".to_string(), ParamValue::F32(0.135)),
        ("LOG_BITMASK".to_string(), ParamValue::I32(176_126)),
        ("ESC_CALIBRATION".to_string(), ParamValue::I8(0)),
        ("EK3_SRC1_POSXY".to_string(), ParamValue::I8(3)),
    ];
    for ch in 1..=8 {
        v.push((format!("RC{ch}_MIN"), ParamValue::I16(1100)));
        v.push((format!("RC{ch}_MAX"), ParamValue::I16(1900)));
        v.push((format!("RC{ch}_TRIM"), ParamValue::I16(1500)));
    }
    for i in 1..=6 {
        v.push((format!("FLTMODE{i}"), ParamValue::I8(0)));
    }
    v
}

/// Observable fake state (inspect from tests).
#[derive(Debug, Default, Clone)]
pub struct FakeState {
    pub armed: bool,
    pub custom_mode: u32,
    pub params: Vec<(String, ParamValue)>,
    pub ext_params: Vec<(String, ParamExtValue)>,
    /// Legacy fence points (FENCE_POINT) and rally points (RALLY_POINT).
    pub legacy_fence: Vec<(f32, f32)>,
    pub legacy_rally: Vec<RALLY_POINT_DATA>,
    /// TERRAIN_DATA blocks received from the GCS.
    pub terrain_data: Vec<TERRAIN_DATA_DATA>,
    pub missions: HashMap<MissionType, Vec<MissionItem>>,
    pub current_seq: u16,
    pub commands: Vec<COMMAND_LONG_DATA>,
    pub commands_int: Vec<COMMAND_INT_DATA>,
    pub files: BTreeMap<String, Vec<u8>>,
    pub dirs: BTreeSet<String>,
    pub gps_origin: Option<(i32, i32, i32)>,
    pub position_targets: usize,
    /// Last SET_POSITION_TARGET_GLOBAL_INT received.
    pub last_global_target: Option<SET_POSITION_TARGET_GLOBAL_INT_DATA>,
    pub streams_requested: Vec<(u8, u16)>,
    /// Count of each received message by name.
    pub received: HashMap<&'static str, usize>,
}

struct Upload {
    mt: MissionType,
    next: u16,
    end: u16,
    partial: bool,
    items: Vec<MissionItem>,
    last_req: Instant,
    retries: u32,
}

struct FtpSession {
    path: String,
    data: Vec<u8>,
    write: bool,
}

struct LogStream {
    id: u16,
    ofs: u32,
    end: u32,
}

/// Handle to a running fake vehicle. Dropping it stops the thread.
pub struct FakeAutopilot {
    state: Arc<Mutex<FakeState>>,
    silent: Arc<AtomicBool>,
    stop: Arc<AtomicBool>,
    faults: Arc<Mutex<Faults>>,
    link: Arc<dyn MavTransport>,
    cfg: FakeConfig,
}

impl FakeAutopilot {
    /// Create a connected memory pair; returns the GCS end and the running fake.
    pub fn spawn_pair(cfg: FakeConfig) -> (Arc<dyn MavTransport>, FakeAutopilot) {
        let (gcs, veh): (MemoryLink, MemoryLink) = mp_mavlink::memory_pair();
        let fake = Self::spawn(Arc::new(veh), cfg);
        (Arc::new(gcs), fake)
    }

    /// Run a fake vehicle on `link`.
    pub fn spawn(link: Arc<dyn MavTransport>, cfg: FakeConfig) -> FakeAutopilot {
        let mut st = FakeState {
            custom_mode: cfg.custom_mode,
            params: cfg.params.clone(),
            ext_params: cfg.ext_params.clone(),
            ..Default::default()
        };
        st.missions.insert(MissionType::Mission, vec![home_item()]);
        if cfg.legacy_geo {
            for (n, v) in [
                ("FENCE_TOTAL", ParamValue::I8(0)),
                ("FENCE_ACTION", ParamValue::I8(1)),
                ("RALLY_TOTAL", ParamValue::I8(0)),
            ] {
                st.params.push((n.to_string(), v));
            }
        }
        st.dirs.insert("/".into());
        st.dirs.insert("/APM".into());
        let state = Arc::new(Mutex::new(st));
        let silent = Arc::new(AtomicBool::new(false));
        let stop = Arc::new(AtomicBool::new(false));
        let faults = Arc::new(Mutex::new(cfg.faults));
        let rx = link.subscribe();
        let mut inner = Inner {
            link: link.clone(),
            cfg: cfg.clone(),
            state: state.clone(),
            silent: silent.clone(),
            faults: faults.clone(),
            rng: XorShift::new(cfg.faults.seed),
            held: None,
            upload: None,
            last_upload: None,
            ftp_sessions: HashMap::new(),
            ftp_last: None,
            log_stream: None,
            accel_pos: None,
            magcal: None,
            gcs: MavHeader {
                system_id: 255,
                component_id: 190,
                sequence: 0,
            },
        };
        let s2 = stop.clone();
        let spawned = std::thread::Builder::new()
            .name("mp-core:fake-autopilot".into())
            .spawn(move || {
                let mut last_hb: Option<Instant> = None;
                while !s2.load(Ordering::SeqCst) {
                    if let Ok(f) = rx.recv_timeout(Duration::from_millis(5)) {
                        inner.handle(&f);
                    }
                    let now = Instant::now();
                    if last_hb.is_none_or(|t| {
                        now.saturating_duration_since(t) >= inner.cfg.heartbeat_interval
                    }) {
                        last_hb = Some(now);
                        inner.periodic();
                    }
                    inner.pump();
                }
            });
        if let Err(e) = spawned {
            log::error!("fake autopilot thread: {e}");
        }
        FakeAutopilot {
            state,
            silent,
            stop,
            faults,
            link,
            cfg,
        }
    }

    /// Snapshot of the fake's state.
    pub fn state(&self) -> FakeState {
        self.state.lock().clone()
    }

    /// Mutate the fake's state.
    pub fn with_state<R>(&self, f: impl FnOnce(&mut FakeState) -> R) -> R {
        f(&mut self.state.lock())
    }

    /// Stop responding and sending anything (simulates link loss / timeouts).
    pub fn set_silent(&self, silent: bool) {
        self.silent.store(silent, Ordering::SeqCst);
    }

    /// Change fault injection at runtime.
    pub fn set_faults(&self, f: Faults) {
        *self.faults.lock() = f;
    }

    /// The fake's own link end (to inject arbitrary messages towards the GCS).
    pub fn link(&self) -> &Arc<dyn MavTransport> {
        &self.link
    }

    /// Send an arbitrary message from the fake vehicle.
    pub fn inject(&self, msg: &MavMsg) {
        let _ = self.link.send(
            MavHeader {
                system_id: self.cfg.sysid as u32,
                component_id: self.cfg.compid,
                sequence: 0,
            },
            msg,
        );
    }

    /// Configured system id.
    pub fn sysid(&self) -> u8 {
        self.cfg.sysid
    }
}

impl Drop for FakeAutopilot {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
    }
}

fn home_item() -> MissionItem {
    MissionItem {
        seq: 0,
        frame: MavFrame::MAV_FRAME_GLOBAL,
        x: -353_632_621,
        y: 1_491_652_374,
        z: 584.0,
        ..Default::default()
    }
}

struct Inner {
    link: Arc<dyn MavTransport>,
    cfg: FakeConfig,
    state: Arc<Mutex<FakeState>>,
    silent: Arc<AtomicBool>,
    faults: Arc<Mutex<Faults>>,
    rng: XorShift,
    held: Option<(u8, MavMsg)>,
    upload: Option<Upload>,
    last_upload: Option<(MissionType, u16)>,
    ftp_sessions: HashMap<u8, FtpSession>,
    ftp_last: Option<(u16, FtpPayload)>,
    log_stream: Option<LogStream>,
    accel_pos: Option<u8>,
    magcal: Option<(Instant, u8)>,
    gcs: MavHeader,
}

impl Inner {
    fn raw_send(&self, msg: &MavMsg) {
        self.raw_send_as(self.cfg.compid, msg);
    }

    fn raw_send_as(&self, compid: u8, msg: &MavMsg) {
        let h = MavHeader {
            system_id: self.cfg.sysid as u32,
            component_id: compid,
            sequence: 0,
        };
        let _ = self.link.send(h, msg);
    }

    /// Send with fault injection.
    fn send(&mut self, msg: MavMsg) {
        self.send_as(self.cfg.compid, msg);
    }

    /// Send from component `compid` with fault injection.
    fn send_as(&mut self, compid: u8, msg: MavMsg) {
        if self.silent.load(Ordering::SeqCst) {
            return;
        }
        let f = *self.faults.lock();
        if f.drop > 0.0 && self.rng.next_f32() < f.drop {
            return;
        }
        if f.reorder > 0.0 && self.held.is_none() && self.rng.next_f32() < f.reorder {
            self.held = Some((compid, msg));
            return;
        }
        self.raw_send_as(compid, &msg);
        if f.duplicate > 0.0 && self.rng.next_f32() < f.duplicate {
            self.raw_send_as(compid, &msg);
        }
        if let Some((c, h)) = self.held.take() {
            self.raw_send_as(c, &h);
        }
    }

    fn periodic(&mut self) {
        if self.silent.load(Ordering::SeqCst) {
            return;
        }
        if let Some((c, h)) = self.held.take() {
            self.raw_send_as(c, &h);
        }
        let (armed, mode) = {
            let s = self.state.lock();
            (s.armed, s.custom_mode)
        };
        let mut base = MavModeFlag::MAV_MODE_FLAG_CUSTOM_MODE_ENABLED;
        if armed {
            base |= MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED;
        }
        // heartbeats bypass fault injection so link-state tests are deterministic
        self.raw_send(&MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            custom_mode: mode,
            mavtype: self.cfg.mav_type,
            autopilot: MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA,
            base_mode: base,
            system_status: if armed {
                MavState::MAV_STATE_ACTIVE
            } else {
                MavState::MAV_STATE_STANDBY
            },
            mavlink_version: 3,
        }));
        if self.cfg.telemetry {
            self.raw_send(&MavMessage::ATTITUDE(ATTITUDE_DATA {
                roll: 0.01,
                pitch: -0.02,
                yaw: 1.0,
                ..Default::default()
            }));
            self.raw_send(&MavMessage::GLOBAL_POSITION_INT(GLOBAL_POSITION_INT_DATA {
                lat: -353_632_621,
                lon: 1_491_652_374,
                alt: 594_000,
                relative_alt: 10_000,
                hdg: 9000,
                ..Default::default()
            }));
            self.raw_send(&MavMessage::SYS_STATUS(SYS_STATUS_DATA {
                voltage_battery: 12_600,
                current_battery: 1_000,
                battery_remaining: 80,
                ..Default::default()
            }));
            self.raw_send(&MavMessage::RC_CHANNELS(RC_CHANNELS_DATA {
                chan1_raw: 1500,
                chan2_raw: 1500,
                chan3_raw: 1000,
                chan4_raw: 1500,
                chancount: 8,
                rssi: 200,
                ..Default::default()
            }));
        }
        // magnetometer calibration simulation
        if let Some((started, mask)) = self.magcal {
            let pct = (started.elapsed().as_millis() / 5).min(100) as u8;
            if pct < 100 {
                self.send(MavMessage::MAG_CAL_PROGRESS(MAG_CAL_PROGRESS_DATA {
                    compass_id: 0,
                    cal_mask: mask,
                    cal_status: MagCalStatus::MAG_CAL_RUNNING_STEP_TWO,
                    attempt: 1,
                    completion_pct: pct,
                    ..Default::default()
                }));
            } else {
                self.magcal = None;
                self.raw_send(&MavMessage::MAG_CAL_REPORT(MAG_CAL_REPORT_DATA {
                    compass_id: 0,
                    cal_mask: mask,
                    cal_status: MagCalStatus::MAG_CAL_SUCCESS,
                    fitness: 4.2,
                    ofs_x: 10.0,
                    ofs_y: -20.0,
                    ofs_z: 30.0,
                    ..Default::default()
                }));
            }
        }
        // mission upload: vehicle re-requests on timeout
        if let Some(u) = self.upload.as_mut() {
            if u.last_req.elapsed() > Duration::from_millis(150) {
                u.retries += 1;
                u.last_req = Instant::now();
                let (mt, next) = (u.mt, u.next);
                if u.retries > 20 {
                    self.upload = None;
                } else {
                    self.request_item(mt, next);
                }
            }
        }
    }

    /// Stream pending log data.
    fn pump(&mut self) {
        let Some(ls) = self.log_stream.as_mut() else {
            return;
        };
        let mut batch = Vec::new();
        for _ in 0..20 {
            if ls.ofs >= ls.end {
                break;
            }
            batch.push((ls.id, ls.ofs));
            ls.ofs += 90;
        }
        if ls.ofs >= ls.end {
            self.log_stream = None;
        }
        for (id, ofs) in batch {
            let data = self
                .cfg
                .logs
                .get((id as usize).wrapping_sub(1))
                .cloned()
                .unwrap_or_default();
            let chunk = data
                .get(ofs as usize..(ofs as usize + 90).min(data.len()))
                .unwrap_or(&[])
                .to_vec();
            let mut buf = [0u8; 90];
            buf[..chunk.len()].copy_from_slice(&chunk);
            self.send(MavMessage::LOG_DATA(LOG_DATA_DATA {
                ofs,
                id,
                count: chunk.len() as u8,
                data: buf,
            }));
        }
    }

    fn handle(&mut self, f: &Frame) {
        if self.silent.load(Ordering::SeqCst) {
            return;
        }
        let fi = self.faults.lock().drop_incoming;
        if fi > 0.0 && self.rng.next_f32() < fi {
            return;
        }
        if f.header.system_id != self.cfg.sysid as u32 {
            self.gcs = f.header;
        }
        *self
            .state
            .lock()
            .received
            .entry(mavlink::Message::message_name(&f.msg))
            .or_default() += 1;
        let me = (self.cfg.sysid, self.cfg.compid);
        let to_me = |s: u8, c: u8| s == me.0 && (c == me.1 || c == 0);
        match &f.msg {
            MavMessage::PARAM_REQUEST_LIST(d) if to_me(d.target_system, d.target_component) => {
                let params = self.state.lock().params.clone();
                let n = params.len() as u16;
                for (i, (name, v)) in params.iter().enumerate() {
                    self.send_param(name, *v, i as u16, n);
                }
            }
            MavMessage::PARAM_REQUEST_READ(d) if to_me(d.target_system, d.target_component) => {
                let params = self.state.lock().params.clone();
                let n = params.len() as u16;
                let found = if d.param_index >= 0 {
                    params
                        .get(d.param_index as usize)
                        .map(|p| (d.param_index as u16, p.clone()))
                } else {
                    let want = chars_to_string(&d.param_id);
                    params
                        .iter()
                        .enumerate()
                        .find(|(_, p)| p.0 == want)
                        .map(|(i, p)| (i as u16, p.clone()))
                };
                if let Some((i, (name, v))) = found {
                    self.send_param(&name, v, i, n);
                }
            }
            MavMessage::PARAM_SET(d) if to_me(d.target_system, d.target_component) => {
                let name = chars_to_string(&d.param_id);
                let mut val = d.param_value as f64;
                if let Some((lo, hi)) = self.cfg.param_limits.get(&name) {
                    val = val.clamp(*lo, *hi);
                }
                let updated = {
                    let mut s = self.state.lock();
                    let n = s.params.len() as u16;
                    s.params
                        .iter_mut()
                        .enumerate()
                        .find(|(_, p)| p.0 == name)
                        .map(|(i, p)| {
                            p.1 = p.1.with_value(val);
                            (i as u16, p.1, n)
                        })
                };
                if let Some((i, v, n)) = updated {
                    let _ = i;
                    // ArduPilot reports sets with index 65535
                    self.send_param(&name, v, u16::MAX, n);
                }
            }
            MavMessage::PARAM_EXT_REQUEST_LIST(d)
                if d.target_system == me.0 && d.target_component == self.cfg.ext_compid =>
            {
                let params = self.state.lock().ext_params.clone();
                let n = params.len() as u16;
                for (i, (name, v)) in params.iter().enumerate() {
                    self.send_ext_value(name, v, i as u16, n);
                }
            }
            MavMessage::PARAM_EXT_REQUEST_READ(d)
                if d.target_system == me.0 && d.target_component == self.cfg.ext_compid =>
            {
                let params = self.state.lock().ext_params.clone();
                let n = params.len() as u16;
                let want = chars_to_string(&d.param_id);
                let found = if d.param_index >= 0 {
                    params
                        .get(d.param_index as usize)
                        .map(|p| (d.param_index as u16, p))
                } else {
                    params
                        .iter()
                        .enumerate()
                        .find(|(_, p)| p.0 == want)
                        .map(|(i, p)| (i as u16, p))
                };
                if let Some((i, (name, v))) = found {
                    self.send_ext_value(name, v, i, n);
                }
            }
            MavMessage::PARAM_EXT_SET(d)
                if d.target_system == me.0 && d.target_component == self.cfg.ext_compid =>
            {
                let name = chars_to_string(&d.param_id);
                let v = ParamExtValue::from_wire(&d.param_value, d.param_type);
                let ok = {
                    let mut s = self.state.lock();
                    match s.ext_params.iter_mut().find(|p| p.0 == name) {
                        Some(p) if p.1.ext_type() == d.param_type => {
                            p.1 = v.clone();
                            true
                        }
                        _ => false,
                    }
                };
                let ack = |r: ParamAck| {
                    MavMessage::PARAM_EXT_ACK(PARAM_EXT_ACK_DATA {
                        param_id: d.param_id,
                        param_value: d.param_value,
                        param_type: d.param_type,
                        param_result: r,
                    })
                };
                let ext = self.cfg.ext_compid;
                if !ok {
                    self.send_as(ext, ack(ParamAck::PARAM_ACK_FAILED));
                } else {
                    if name == "CAM_WBMODE" {
                        self.send_as(ext, ack(ParamAck::PARAM_ACK_IN_PROGRESS));
                    }
                    self.send_as(ext, ack(ParamAck::PARAM_ACK_ACCEPTED));
                }
            }
            MavMessage::TERRAIN_DATA(d) => self.state.lock().terrain_data.push(d.clone()),
            MavMessage::TERRAIN_CHECK(d) => {
                self.send(MavMessage::TERRAIN_REPORT(TERRAIN_REPORT_DATA {
                    lat: d.lat,
                    lon: d.lon,
                    terrain_height: 584.0,
                    current_height: 0.0,
                    spacing: 100,
                    pending: 0,
                    loaded: 56,
                }));
            }
            MavMessage::FENCE_POINT(d) if to_me(d.target_system, d.target_component) => {
                let total = self.param_f64("FENCE_TOTAL") as usize;
                let mut st = self.state.lock();
                if (d.idx as usize) < total {
                    st.legacy_fence.resize(total, (0.0, 0.0));
                    st.legacy_fence[d.idx as usize] = (d.lat, d.lng);
                }
            }
            MavMessage::FENCE_FETCH_POINT(d) if to_me(d.target_system, d.target_component) => {
                let total = self.param_f64("FENCE_TOTAL") as usize;
                if (d.idx as usize) < total {
                    let (lat, lng) = self
                        .state
                        .lock()
                        .legacy_fence
                        .get(d.idx as usize)
                        .copied()
                        .unwrap_or((0.0, 0.0));
                    let (ts, tc) = (self.gcs.system_id as u8, self.gcs.component_id);
                    self.send(MavMessage::FENCE_POINT(FENCE_POINT_DATA {
                        lat,
                        lng,
                        target_system: ts,
                        target_component: tc,
                        idx: d.idx,
                        count: total as u8,
                    }));
                }
            }
            MavMessage::RALLY_POINT(d) if to_me(d.target_system, d.target_component) => {
                let total = self.param_f64("RALLY_TOTAL") as usize;
                let mut st = self.state.lock();
                if (d.idx as usize) < total {
                    st.legacy_rally.resize(total, RALLY_POINT_DATA::default());
                    st.legacy_rally[d.idx as usize] = d.clone();
                }
            }
            MavMessage::RALLY_FETCH_POINT(d) if to_me(d.target_system, d.target_component) => {
                let total = self.param_f64("RALLY_TOTAL") as usize;
                if (d.idx as usize) < total {
                    let mut p = self
                        .state
                        .lock()
                        .legacy_rally
                        .get(d.idx as usize)
                        .cloned()
                        .unwrap_or_default();
                    p.idx = d.idx;
                    p.count = total as u8;
                    p.target_system = self.gcs.system_id as u8;
                    p.target_component = self.gcs.component_id;
                    self.send(MavMessage::RALLY_POINT(p));
                }
            }
            MavMessage::MISSION_REQUEST_LIST(d) if to_me(d.target_system, d.target_component) => {
                let Some(mt) = MissionType::from_mav(d.mission_type) else {
                    return;
                };
                let count = self
                    .state
                    .lock()
                    .missions
                    .get(&mt)
                    .map(|m| m.len())
                    .unwrap_or(0) as u16;
                self.send(MavMessage::MISSION_COUNT(MISSION_COUNT_DATA {
                    count,
                    target_system: (self.gcs.system_id as u8),
                    target_component: self.gcs.component_id,
                    mission_type: d.mission_type,
                    opaque_id: 0,
                }));
            }
            MavMessage::MISSION_REQUEST_INT(d) if to_me(d.target_system, d.target_component) => {
                if self.cfg.legacy_mission_only {
                    return;
                }
                self.send_mission_item(d.mission_type, d.seq, true);
            }
            MavMessage::MISSION_REQUEST(d) if to_me(d.target_system, d.target_component) => {
                self.send_mission_item(d.mission_type, d.seq, false);
            }
            MavMessage::MISSION_COUNT(d) if to_me(d.target_system, d.target_component) => {
                let Some(mt) = MissionType::from_mav(d.mission_type) else {
                    return;
                };
                if d.count == 0 {
                    self.state.lock().missions.insert(mt, Vec::new());
                    self.mission_ack(mt, MavMissionResult::MAV_MISSION_ACCEPTED);
                    return;
                }
                if self.upload.as_ref().is_some_and(|u| {
                    u.mt == mt && !u.partial && u.items.len() == d.count as usize && u.next == 0
                }) {
                    // duplicate COUNT: just re-request
                } else {
                    self.upload = Some(Upload {
                        mt,
                        next: 0,
                        end: d.count - 1,
                        partial: false,
                        items: vec![MissionItem::default(); d.count as usize],
                        last_req: Instant::now(),
                        retries: 0,
                    });
                }
                self.request_item(mt, 0);
            }
            MavMessage::MISSION_WRITE_PARTIAL_LIST(d)
                if to_me(d.target_system, d.target_component) =>
            {
                let Some(mt) = MissionType::from_mav(d.mission_type) else {
                    return;
                };
                let len = self
                    .state
                    .lock()
                    .missions
                    .get(&mt)
                    .map(|m| m.len())
                    .unwrap_or(0);
                if d.start_index < 0 || d.end_index < d.start_index || d.end_index as usize >= len {
                    self.mission_ack(mt, MavMissionResult::MAV_MISSION_ERROR);
                    return;
                }
                let items = self
                    .state
                    .lock()
                    .missions
                    .get(&mt)
                    .cloned()
                    .unwrap_or_default();
                self.upload = Some(Upload {
                    mt,
                    next: d.start_index as u16,
                    end: d.end_index as u16,
                    partial: true,
                    items,
                    last_req: Instant::now(),
                    retries: 0,
                });
                self.request_item(mt, d.start_index as u16);
            }
            MavMessage::MISSION_ITEM_INT(d) if to_me(d.target_system, d.target_component) => {
                self.receive_item(MissionItem::from_item_int(d));
            }
            MavMessage::MISSION_ITEM(d) if to_me(d.target_system, d.target_component) => {
                self.receive_item(MissionItem::from_item_float(d));
            }
            MavMessage::MISSION_CLEAR_ALL(d) if to_me(d.target_system, d.target_component) => {
                if let Some(mt) = MissionType::from_mav(d.mission_type) {
                    let v = if mt == MissionType::Mission {
                        vec![home_item()]
                    } else {
                        Vec::new()
                    };
                    self.state.lock().missions.insert(mt, v);
                    self.mission_ack(mt, MavMissionResult::MAV_MISSION_ACCEPTED);
                }
            }
            MavMessage::MISSION_SET_CURRENT(d) if to_me(d.target_system, d.target_component) => {
                let total = self
                    .state
                    .lock()
                    .missions
                    .get(&MissionType::Mission)
                    .map(|m| m.len())
                    .unwrap_or(0) as u16;
                if d.seq < total {
                    self.state.lock().current_seq = d.seq;
                }
                let seq = self.state.lock().current_seq;
                self.send(MavMessage::MISSION_CURRENT(MISSION_CURRENT_DATA {
                    seq,
                    total,
                    ..Default::default()
                }));
            }
            MavMessage::COMMAND_LONG(d) if to_me(d.target_system, d.target_component) => {
                self.state.lock().commands.push(d.clone());
                let p = [
                    d.param1, d.param2, d.param3, d.param4, d.param5, d.param6, d.param7,
                ];
                self.command(d.command, p);
            }
            MavMessage::COMMAND_INT(d) if to_me(d.target_system, d.target_component) => {
                self.state.lock().commands_int.push(d.clone());
                self.command(
                    d.command,
                    [
                        d.param1, d.param2, d.param3, d.param4, d.x as f32, d.y as f32, d.z,
                    ],
                );
            }
            MavMessage::SET_MODE(d) if d.target_system == me.0 => {
                self.state.lock().custom_mode = d.custom_mode;
            }
            MavMessage::SET_POSITION_TARGET_GLOBAL_INT(d)
                if to_me(d.target_system, d.target_component) =>
            {
                let mut st = self.state.lock();
                st.position_targets += 1;
                st.last_global_target = Some(d.clone());
            }
            MavMessage::SET_POSITION_TARGET_LOCAL_NED(d)
                if to_me(d.target_system, d.target_component) =>
            {
                self.state.lock().position_targets += 1;
            }
            MavMessage::SET_GPS_GLOBAL_ORIGIN(d) if d.target_system == me.0 => {
                self.state.lock().gps_origin = Some((d.latitude, d.longitude, d.altitude));
                self.send(MavMessage::GPS_GLOBAL_ORIGIN(GPS_GLOBAL_ORIGIN_DATA {
                    latitude: d.latitude,
                    longitude: d.longitude,
                    altitude: d.altitude,
                    time_usec: 0,
                }));
            }
            MavMessage::REQUEST_DATA_STREAM(d) if to_me(d.target_system, d.target_component) => {
                self.state
                    .lock()
                    .streams_requested
                    .push((d.req_stream_id as u8, d.req_message_rate));
            }
            MavMessage::FILE_TRANSFER_PROTOCOL(d) if to_me(d.target_system, d.target_component) => {
                if let Some(p) = FtpPayload::decode(&d.payload) {
                    self.ftp(p);
                }
            }
            MavMessage::LOG_REQUEST_LIST(d) if to_me(d.target_system, d.target_component) => {
                let n = self.cfg.logs.len() as u16;
                if n == 0 {
                    self.send(MavMessage::LOG_ENTRY(LOG_ENTRY_DATA {
                        num_logs: 0,
                        ..Default::default()
                    }));
                    return;
                }
                let (start, end) = (d.start.max(1), d.end.min(n));
                for id in start..=end {
                    let size = self
                        .cfg
                        .logs
                        .get(id as usize - 1)
                        .map(|l| l.len())
                        .unwrap_or(0) as u32;
                    self.send(MavMessage::LOG_ENTRY(LOG_ENTRY_DATA {
                        time_utc: 1_704_164_645,
                        size,
                        id,
                        num_logs: n,
                        last_log_num: n,
                    }));
                }
            }
            MavMessage::LOG_REQUEST_DATA(d) if to_me(d.target_system, d.target_component) => {
                let size = self
                    .cfg
                    .logs
                    .get((d.id as usize).wrapping_sub(1))
                    .map(|l| l.len())
                    .unwrap_or(0) as u32;
                let end = d.ofs.saturating_add(d.count).min(size);
                self.log_stream = Some(LogStream {
                    id: d.id,
                    ofs: d.ofs,
                    end,
                });
            }
            MavMessage::LOG_REQUEST_END(_) => self.log_stream = None,
            MavMessage::LOG_ERASE(_) => self.cfg.logs.clear(),
            _ => {}
        }
    }

    fn send_param(&mut self, name: &str, v: ParamValue, index: u16, count: u16) {
        let (w, t) = v.to_wire(crate::params::ParamEncoding::Cast);
        self.send(MavMessage::PARAM_VALUE(PARAM_VALUE_DATA {
            param_value: w,
            param_count: count,
            param_index: index,
            param_id: string_to_chars(name),
            param_type: t,
        }));
    }

    fn param_f64(&self, name: &str) -> f64 {
        self.state
            .lock()
            .params
            .iter()
            .find(|p| p.0 == name)
            .map(|p| p.1.as_f64())
            .unwrap_or(0.0)
    }

    fn send_ext_value(&mut self, name: &str, v: &ParamExtValue, index: u16, count: u16) {
        let ext = self.cfg.ext_compid;
        self.send_as(
            ext,
            MavMessage::PARAM_EXT_VALUE(PARAM_EXT_VALUE_DATA {
                param_count: count,
                param_index: index,
                param_id: string_to_chars(name),
                param_value: mavlink::types::CharArray::new(v.to_wire()),
                param_type: v.ext_type(),
            }),
        );
    }

    fn mission_ack(&mut self, mt: MissionType, r: MavMissionResult) {
        self.send(MavMessage::MISSION_ACK(MISSION_ACK_DATA {
            target_system: (self.gcs.system_id as u8),
            target_component: self.gcs.component_id,
            mavtype: r,
            mission_type: mt.to_mav(),
            opaque_id: 0,
        }));
    }

    fn send_mission_item(&mut self, mt: MavMissionType, seq: u16, int: bool) {
        let Some(t) = MissionType::from_mav(mt) else {
            return;
        };
        let item = self
            .state
            .lock()
            .missions
            .get(&t)
            .and_then(|m| m.get(seq as usize).copied());
        let target = crate::conn::Target {
            sysid: (self.gcs.system_id as u8),
            compid: self.gcs.component_id,
        };
        match item {
            Some(mut it) => {
                it.seq = seq;
                it.mission_type = t;
                if int {
                    self.send(MavMessage::MISSION_ITEM_INT(it.to_item_int(target)));
                } else {
                    self.send(MavMessage::MISSION_ITEM(it.to_item_float(target)));
                }
            }
            None => self.mission_ack(t, MavMissionResult::MAV_MISSION_INVALID_SEQUENCE),
        }
    }

    fn request_item(&mut self, mt: MissionType, seq: u16) {
        let (s, c) = ((self.gcs.system_id as u8), self.gcs.component_id);
        if self.cfg.legacy_mission_only {
            self.send(MavMessage::MISSION_REQUEST(MISSION_REQUEST_DATA {
                seq,
                target_system: s,
                target_component: c,
                mission_type: mt.to_mav(),
            }));
        } else {
            self.send(MavMessage::MISSION_REQUEST_INT(MISSION_REQUEST_INT_DATA {
                seq,
                target_system: s,
                target_component: c,
                mission_type: mt.to_mav(),
            }));
        }
    }

    fn receive_item(&mut self, it: MissionItem) {
        if self.upload.is_none() && self.last_upload == Some((it.mission_type, it.seq)) {
            // our final ACK was lost and the GCS re-sent the last item: acknowledge again
            self.mission_ack(it.mission_type, MavMissionResult::MAV_MISSION_ACCEPTED);
            return;
        }
        let Some(u) = self.upload.as_mut() else {
            return;
        };
        if it.mission_type != u.mt || it.seq != u.next {
            return; // duplicate or out of order: ignore, our timer re-requests
        }
        if let Some(slot) = u.items.get_mut(it.seq as usize) {
            *slot = it;
        }
        u.retries = 0;
        u.last_req = Instant::now();
        if u.next >= u.end {
            let (mt, items, last) = (u.mt, std::mem::take(&mut u.items), u.end);
            self.upload = None;
            self.last_upload = Some((mt, last));
            self.state.lock().missions.insert(mt, items);
            self.mission_ack(mt, MavMissionResult::MAV_MISSION_ACCEPTED);
        } else {
            u.next += 1;
            let (mt, n) = (u.mt, u.next);
            self.request_item(mt, n);
        }
    }

    fn ack(&mut self, cmd: MavCmd, result: MavResult, progress: u8) {
        self.send(MavMessage::COMMAND_ACK(COMMAND_ACK_DATA {
            command: cmd,
            result,
            progress,
            result_param2: 0,
            target_system: (self.gcs.system_id as u8),
            target_component: self.gcs.component_id,
        }));
    }

    fn command(&mut self, cmd: MavCmd, p: [f32; 7]) {
        match self.cfg.command_results.get(&(cmd as u16)) {
            Some(None) => return,
            Some(Some(r)) if *r != MavResult::MAV_RESULT_ACCEPTED => {
                self.ack(cmd, *r, 0);
                return;
            }
            _ => {}
        }
        if self.cfg.in_progress_commands.contains(&cmd) {
            self.ack(cmd, MavResult::MAV_RESULT_IN_PROGRESS, 50);
        }
        match cmd {
            MavCmd::MAV_CMD_COMPONENT_ARM_DISARM => self.state.lock().armed = p[0] == 1.0,
            MavCmd::MAV_CMD_DO_SET_MODE => self.state.lock().custom_mode = p[1] as u32,
            MavCmd::MAV_CMD_REQUEST_MESSAGE if p[0] as u32 == 148 => {
                self.ack(cmd, MavResult::MAV_RESULT_ACCEPTED, 0);
                self.send(MavMessage::AUTOPILOT_VERSION(AUTOPILOT_VERSION_DATA {
                    flight_sw_version: if self.cfg.legacy_geo {
                        (3 << 24) | (6 << 16) | 255
                    } else {
                        (4 << 24) | (6 << 16) | 255
                    },
                    capabilities: if self.cfg.legacy_geo {
                        MavProtocolCapability::empty()
                    } else {
                        MavProtocolCapability::MAV_PROTOCOL_CAPABILITY_MISSION_FENCE
                            | MavProtocolCapability::MAV_PROTOCOL_CAPABILITY_MISSION_RALLY
                            | MavProtocolCapability::MAV_PROTOCOL_CAPABILITY_MISSION_INT
                            | MavProtocolCapability::MAV_PROTOCOL_CAPABILITY_COMMAND_INT
                            | MavProtocolCapability::MAV_PROTOCOL_CAPABILITY_FTP
                            | MavProtocolCapability::MAV_PROTOCOL_CAPABILITY_TERRAIN
                            | MavProtocolCapability::MAV_PROTOCOL_CAPABILITY_MAVLINK2
                    },
                    flight_custom_version: *b"deadbeef",
                    board_version: 0x0032_0000,
                    ..Default::default()
                }));
                return;
            }
            MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION if p[4] == 1.0 => {
                self.ack(cmd, MavResult::MAV_RESULT_ACCEPTED, 0);
                self.accel_pos = Some(1);
                self.vehicle_command(MavCmd::MAV_CMD_ACCELCAL_VEHICLE_POS, 1.0);
                return;
            }
            MavCmd::MAV_CMD_ACCELCAL_VEHICLE_POS => {
                self.ack(cmd, MavResult::MAV_RESULT_ACCEPTED, 0);
                if let Some(cur) = self.accel_pos {
                    if p[0] as u8 == cur {
                        if cur >= 6 {
                            self.accel_pos = None;
                            self.vehicle_command(cmd, crate::calibration::ACCELCAL_SUCCESS);
                        } else {
                            self.accel_pos = Some(cur + 1);
                            self.vehicle_command(cmd, (cur + 1) as f32);
                        }
                    }
                }
                return;
            }
            MavCmd::MAV_CMD_DO_START_MAG_CAL => self.magcal = Some((Instant::now(), p[0] as u8)),
            MavCmd::MAV_CMD_DO_CANCEL_MAG_CAL => self.magcal = None,
            _ => {}
        }
        self.ack(cmd, MavResult::MAV_RESULT_ACCEPTED, 0);
    }

    fn vehicle_command(&mut self, cmd: MavCmd, p1: f32) {
        self.send(MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
            param1: p1,
            command: cmd,
            target_system: (self.gcs.system_id as u8),
            target_component: self.gcs.component_id,
            ..Default::default()
        }));
        self.send(MavMessage::STATUSTEXT(STATUSTEXT_DATA {
            severity: MavSeverity::MAV_SEVERITY_INFO,
            text: string_to_chars("Place vehicle and press any key."),
            id: 0,
            chunk_seq: 0,
        }));
    }

    // ---------------- FTP ----------------

    fn ftp_reply(&mut self, req: &FtpPayload, mut r: FtpPayload) {
        r.seq = req.seq.wrapping_add(1);
        r.req_opcode = req.opcode;
        if r.session == 0 {
            r.session = req.session;
        }
        self.ftp_last = Some((req.seq, r.clone()));
        self.ftp_send(&r);
    }

    fn ftp_send(&mut self, p: &FtpPayload) {
        self.send(MavMessage::FILE_TRANSFER_PROTOCOL(
            FILE_TRANSFER_PROTOCOL_DATA {
                target_network: 0,
                target_system: (self.gcs.system_id as u8),
                target_component: self.gcs.component_id,
                payload: p.encode(),
            },
        ));
    }

    fn nak(&mut self, req: &FtpPayload, code: u8) {
        self.ftp_reply(
            req,
            FtpPayload {
                opcode: ftpop::NAK,
                data: vec![code],
                offset: req.offset,
                ..Default::default()
            },
        );
    }

    fn ack_data(&mut self, req: &FtpPayload, session: u8, offset: u32, data: Vec<u8>) {
        self.ftp_reply(
            req,
            FtpPayload {
                opcode: ftpop::ACK,
                session,
                offset,
                data,
                ..Default::default()
            },
        );
    }

    fn file_bytes(&self, path: &str) -> Option<Vec<u8>> {
        let s = self.state.lock();
        if path.starts_with("@PARAM/param.pck") {
            let with_defaults = path.contains("withdefaults=1");
            let list: Vec<(String, ParamValue, Option<ParamValue>)> = s
                .params
                .iter()
                .map(|(n, v)| {
                    let def = self
                        .cfg
                        .params
                        .iter()
                        .find(|(m, _)| m == n)
                        .map(|(_, d)| *d);
                    (n.clone(), *v, def)
                })
                .collect();
            return Some(build_param_pck(&list, with_defaults));
        }
        s.files.get(path).cloned()
    }

    fn ftp(&mut self, req: FtpPayload) {
        if let Some((seq, last)) = &self.ftp_last {
            if *seq == req.seq && req.opcode != ftpop::BURST_READ_FILE {
                let last = last.clone();
                self.ftp_send(&last);
                return;
            }
        }
        if !self.cfg.ftp_enabled {
            self.nak(&req, ftperr::UNKNOWN_COMMAND);
            return;
        }
        let path = String::from_utf8_lossy(&req.data)
            .trim_end_matches('\0')
            .to_string();
        match req.opcode {
            ftpop::NONE => self.ack_data(&req, 0, 0, Vec::new()),
            ftpop::RESET_SESSIONS => {
                self.ftp_sessions.clear();
                self.ack_data(&req, 0, 0, Vec::new());
            }
            ftpop::TERMINATE_SESSION => {
                if let Some(s) = self.ftp_sessions.remove(&req.session) {
                    if s.write {
                        self.state.lock().files.insert(s.path, s.data);
                    }
                }
                self.ack_data(&req, req.session, 0, Vec::new());
            }
            ftpop::LIST_DIRECTORY => {
                let dir = path.trim_end_matches('/').to_string();
                let prefix = if dir.is_empty() {
                    "/".to_string()
                } else {
                    format!("{dir}/")
                };
                let s = self.state.lock();
                if !s.dirs.contains(if dir.is_empty() { "/" } else { &dir }) {
                    drop(s);
                    self.nak(&req, ftperr::FILE_NOT_FOUND);
                    return;
                }
                let mut entries: Vec<String> = Vec::new();
                for d in s.dirs.iter().filter(|d| {
                    d.starts_with(&prefix)
                        && d.len() > prefix.len()
                        && !d[prefix.len()..].contains('/')
                }) {
                    entries.push(format!("D{}", &d[prefix.len()..]));
                }
                for (f, data) in s
                    .files
                    .iter()
                    .filter(|(f, _)| f.starts_with(&prefix) && !f[prefix.len()..].contains('/'))
                {
                    entries.push(format!("F{}\t{}", &f[prefix.len()..], data.len()));
                }
                drop(s);
                let skip = req.offset as usize;
                if skip >= entries.len() {
                    self.nak(&req, ftperr::EOF);
                    return;
                }
                let mut out = Vec::new();
                for e in entries.iter().skip(skip) {
                    if out.len() + e.len() + 1 > FTP_DATA_LEN {
                        break;
                    }
                    out.extend_from_slice(e.as_bytes());
                    out.push(0);
                }
                self.ack_data(&req, 0, req.offset, out);
            }
            ftpop::OPEN_FILE_RO => match self.file_bytes(&path) {
                Some(data) => {
                    let sid = (1..=255u8)
                        .find(|i| !self.ftp_sessions.contains_key(i))
                        .unwrap_or(1);
                    let size = data.len() as u32;
                    self.ftp_sessions.insert(
                        sid,
                        FtpSession {
                            path,
                            data,
                            write: false,
                        },
                    );
                    self.ack_data(&req, sid, 0, size.to_le_bytes().to_vec());
                }
                None => self.nak(&req, ftperr::FILE_NOT_FOUND),
            },
            ftpop::CREATE_FILE => {
                let sid = (1..=255u8)
                    .find(|i| !self.ftp_sessions.contains_key(i))
                    .unwrap_or(1);
                self.ftp_sessions.insert(
                    sid,
                    FtpSession {
                        path,
                        data: Vec::new(),
                        write: true,
                    },
                );
                self.ack_data(&req, sid, 0, Vec::new());
            }
            ftpop::OPEN_FILE_WO => match self.file_bytes(&path) {
                Some(data) => {
                    let sid = (1..=255u8)
                        .find(|i| !self.ftp_sessions.contains_key(i))
                        .unwrap_or(1);
                    self.ftp_sessions.insert(
                        sid,
                        FtpSession {
                            path,
                            data,
                            write: true,
                        },
                    );
                    self.ack_data(&req, sid, 0, Vec::new());
                }
                None => self.nak(&req, ftperr::FILE_NOT_FOUND),
            },
            ftpop::TRUNCATE_FILE => {
                let done = self
                    .state
                    .lock()
                    .files
                    .get_mut(&path)
                    .map(|d| d.resize(req.offset as usize, 0))
                    .is_some();
                if done {
                    self.ack_data(&req, 0, 0, Vec::new())
                } else {
                    self.nak(&req, ftperr::FILE_NOT_FOUND)
                }
            }
            ftpop::READ_FILE => {
                let Some(s) = self.ftp_sessions.get(&req.session) else {
                    return self.nak(&req, ftperr::INVALID_SESSION);
                };
                let want = req.data.first().copied().unwrap_or(FTP_DATA_LEN as u8) as usize;
                let off = req.offset as usize;
                if off >= s.data.len() {
                    return self.nak(&req, ftperr::EOF);
                }
                let chunk = s.data[off..(off + want.min(FTP_DATA_LEN)).min(s.data.len())].to_vec();
                self.ack_data(&req, req.session, req.offset, chunk);
            }
            ftpop::BURST_READ_FILE => {
                let Some(s) = self.ftp_sessions.get(&req.session) else {
                    return self.nak(&req, ftperr::INVALID_SESSION);
                };
                let data = s.data.clone();
                let mut off = req.offset as usize;
                let mut seq = req.seq;
                for i in 0..self.cfg.burst_len {
                    seq = seq.wrapping_add(1);
                    if off >= data.len() {
                        let p = FtpPayload {
                            seq,
                            session: req.session,
                            opcode: ftpop::NAK,
                            req_opcode: ftpop::BURST_READ_FILE,
                            offset: data.len() as u32,
                            data: vec![ftperr::EOF],
                            ..Default::default()
                        };
                        self.ftp_send(&p);
                        return;
                    }
                    let end = (off + FTP_DATA_LEN).min(data.len());
                    let last = i + 1 == self.cfg.burst_len || end >= data.len();
                    let p = FtpPayload {
                        seq,
                        session: req.session,
                        opcode: ftpop::ACK,
                        req_opcode: ftpop::BURST_READ_FILE,
                        burst_complete: last && end < data.len(),
                        offset: off as u32,
                        data: data[off..end].to_vec(),
                    };
                    self.ftp_send(&p);
                    off = end;
                    if last && end >= data.len() {
                        let p = FtpPayload {
                            seq: seq.wrapping_add(1),
                            session: req.session,
                            opcode: ftpop::NAK,
                            req_opcode: ftpop::BURST_READ_FILE,
                            offset: data.len() as u32,
                            data: vec![ftperr::EOF],
                            ..Default::default()
                        };
                        self.ftp_send(&p);
                        return;
                    }
                }
            }
            ftpop::WRITE_FILE => {
                let Some(s) = self.ftp_sessions.get_mut(&req.session) else {
                    return self.nak(&req, ftperr::INVALID_SESSION);
                };
                let off = req.offset as usize;
                if s.data.len() < off + req.data.len() {
                    s.data.resize(off + req.data.len(), 0);
                }
                s.data[off..off + req.data.len()].copy_from_slice(&req.data);
                self.ack_data(&req, req.session, req.offset, Vec::new());
            }
            ftpop::REMOVE_FILE => {
                if self.state.lock().files.remove(&path).is_some() {
                    self.ack_data(&req, 0, 0, Vec::new());
                } else {
                    self.nak(&req, ftperr::FILE_NOT_FOUND);
                }
            }
            ftpop::CREATE_DIRECTORY => {
                if self
                    .state
                    .lock()
                    .dirs
                    .insert(path.trim_end_matches('/').to_string())
                {
                    self.ack_data(&req, 0, 0, Vec::new());
                } else {
                    self.nak(&req, ftperr::FILE_EXISTS);
                }
            }
            ftpop::REMOVE_DIRECTORY => {
                if self.state.lock().dirs.remove(path.trim_end_matches('/')) {
                    self.ack_data(&req, 0, 0, Vec::new());
                } else {
                    self.nak(&req, ftperr::FILE_NOT_FOUND);
                }
            }
            ftpop::RENAME => {
                let parts: Vec<String> = req
                    .data
                    .split(|b| *b == 0)
                    .map(|p| String::from_utf8_lossy(p).to_string())
                    .collect();
                let (Some(a), Some(b)) = (parts.first(), parts.get(1)) else {
                    return self.nak(&req, ftperr::FAIL);
                };
                let moved = {
                    let mut s = self.state.lock();
                    s.files
                        .remove(a)
                        .map(|d| s.files.insert(b.clone(), d))
                        .is_some()
                };
                if moved {
                    self.ack_data(&req, 0, 0, Vec::new())
                } else {
                    self.nak(&req, ftperr::FILE_NOT_FOUND)
                }
            }
            ftpop::CALC_FILE_CRC32 => match self.file_bytes(&path) {
                Some(d) => self.ack_data(&req, 0, 0, crc32_ap(0, &d).to_le_bytes().to_vec()),
                None => self.nak(&req, ftperr::FILE_NOT_FOUND),
            },
            _ => self.nak(&req, ftperr::UNKNOWN_COMMAND),
        }
    }
}

/// Build a GCS-side `Conn` + fake pair, target already set (convenience for protocol tests).
pub fn conn_pair(cfg: FakeConfig) -> (crate::conn::Conn, FakeAutopilot) {
    let t = crate::conn::Target {
        sysid: cfg.sysid,
        compid: cfg.compid,
    };
    let (link, fake) = FakeAutopilot::spawn_pair(cfg);
    (crate::conn::Conn::new(link, 255, 190, Some(t)), fake)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fake_sends_heartbeats_and_goes_silent() {
        let (link, fake) = FakeAutopilot::spawn_pair(FakeConfig::default());
        let rx = link.subscribe();
        let f = rx.recv_timeout(Duration::from_secs(1)).unwrap();
        assert_eq!(f.header.system_id, 1);
        fake.set_silent(true);
        std::thread::sleep(Duration::from_millis(50));
        while rx.try_recv().is_ok() {}
        assert!(rx.recv_timeout(Duration::from_millis(300)).is_err());
        fake.set_silent(false);
        assert!(rx.recv_timeout(Duration::from_secs(1)).is_ok());
        assert_eq!(fake.sysid(), 1);
        fake.set_faults(Faults::default());
        fake.inject(&MavMessage::HEARTBEAT(HEARTBEAT_DATA::default()));
        fake.with_state(|s| s.armed = true);
        assert!(fake.state().armed);
        assert_eq!(fake.link().link_id(), 2);
        assert!(!default_params().is_empty());
        let (c, _f) = conn_pair(FakeConfig::default());
        assert!(c.target().is_some());
    }
}
