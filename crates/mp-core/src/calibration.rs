//! Calibration flows: 6-point accelerometer (ACCELCAL_VEHICLE_POS handshake), onboard compass
//! (MAG_CAL_PROGRESS / MAG_CAL_REPORT), radio min/max/trim capture from RC_CHANNELS and the ESC calibration helper.

use std::collections::BTreeMap;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Duration;

use crossbeam_channel::Receiver;
use mavlink::dialects::ardupilotmega::{MagCalStatus, MavCmd, MavMessage};
use parking_lot::Mutex;
use serde::{Deserialize, Serialize};

use crate::commands::{CommandConfig, CommandOutcome, PreflightCalibration, send_command_long};
use crate::conn::Conn;
use crate::error::{CoreError, Result};
use crate::params::{ParamManager, ParamValue, SetManyReport};
use crate::statustext::StatusTextAssembler;
use crate::task::{Task, TaskCtx};

/// Accelerometer calibration positions (ACCELCAL_VEHICLE_POS).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum AccelPos {
    Level = 1,
    Left = 2,
    Right = 3,
    NoseDown = 4,
    NoseUp = 5,
    Back = 6,
}

impl AccelPos {
    pub fn from_value(v: f32) -> Option<AccelPos> {
        Some(match v as i64 {
            1 => AccelPos::Level,
            2 => AccelPos::Left,
            3 => AccelPos::Right,
            4 => AccelPos::NoseDown,
            5 => AccelPos::NoseUp,
            6 => AccelPos::Back,
            _ => return None,
        })
    }

    /// Instruction for the user (Mission Planner wording).
    pub fn instruction(self) -> &'static str {
        match self {
            AccelPos::Level => "Place vehicle level and press continue",
            AccelPos::Left => "Place vehicle on its LEFT side and press continue",
            AccelPos::Right => "Place vehicle on its RIGHT side and press continue",
            AccelPos::NoseDown => "Place vehicle nose DOWN and press continue",
            AccelPos::NoseUp => "Place vehicle nose UP and press continue",
            AccelPos::Back => "Place vehicle on its BACK and press continue",
        }
    }
}

/// ACCELCAL_VEHICLE_POS_SUCCESS / _FAILED.
pub const ACCELCAL_SUCCESS: f32 = 16_777_215.0;
pub const ACCELCAL_FAILED: f32 = 16_777_216.0;

/// Events of the accel calibration flow.
#[derive(Debug, Clone, PartialEq)]
pub enum AccelCalEvent {
    /// The vehicle asks for this position; call [`AccelCalibration::confirm_position`] once placed.
    Place(AccelPos),
    StatusText(String),
    Success,
    Failed(String),
}

#[derive(Default)]
struct AccelShared {
    requested: Option<AccelPos>,
    finished: Option<bool>,
}

/// Running 6-point accel calibration. Drop or [`cancel`](Self::cancel) to stop listening.
pub struct AccelCalibration {
    conn: Conn,
    shared: Arc<Mutex<AccelShared>>,
    events: Receiver<AccelCalEvent>,
    stop: Arc<AtomicBool>,
}

impl AccelCalibration {
    /// Send MAV_CMD_PREFLIGHT_CALIBRATION(param5=1) and follow the vehicle's position requests.
    pub fn start(conn: Conn) -> AccelCalibration {
        let (tx, rx) = crossbeam_channel::unbounded();
        let shared: Arc<Mutex<AccelShared>> = Arc::default();
        let stop = Arc::new(AtomicBool::new(false));
        let frames = conn.subscribe();
        let (c2, s2, st2) = (conn.clone(), shared.clone(), stop.clone());
        let spawned = std::thread::Builder::new().name("mp-core:accelcal".into()).spawn(move || {
            let ctx = TaskCtx::detached();
            if let Err(e) = send_command_long(&c2, &ctx, &CommandConfig::default(), MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION, PreflightCalibration::AccelFull.params()) {
                s2.lock().finished = Some(false);
                let _ = tx.send(AccelCalEvent::Failed(e.to_string()));
                return;
            }
            let mut asm = StatusTextAssembler::new();
            while !st2.load(Ordering::SeqCst) {
                let f = match frames.recv_timeout(Duration::from_millis(100)) {
                    Ok(f) => f,
                    Err(crossbeam_channel::RecvTimeoutError::Timeout) => continue,
                    Err(_) => break,
                };
                if !c2.from_target_system(&f) {
                    continue;
                }
                match &f.msg {
                    MavMessage::COMMAND_LONG(c) if c.command == MavCmd::MAV_CMD_ACCELCAL_VEHICLE_POS => {
                        if c.param1 == ACCELCAL_SUCCESS {
                            s2.lock().finished = Some(true);
                            let _ = tx.send(AccelCalEvent::Success);
                            break;
                        } else if c.param1 == ACCELCAL_FAILED {
                            s2.lock().finished = Some(false);
                            let _ = tx.send(AccelCalEvent::Failed("calibration failed".into()));
                            break;
                        } else if let Some(p) = AccelPos::from_value(c.param1) {
                            let mut s = s2.lock();
                            if s.requested != Some(p) {
                                s.requested = Some(p);
                                let _ = tx.send(AccelCalEvent::Place(p));
                            }
                        }
                    }
                    MavMessage::STATUSTEXT(st) => {
                        for t in asm.push(f.header.system_id as u8, f.header.component_id, st, std::time::Instant::now()) {
                            let _ = tx.send(AccelCalEvent::StatusText(t.text));
                        }
                    }
                    _ => {}
                }
            }
        });
        if let Err(e) = spawned {
            log::error!("accel cal thread: {e}");
        }
        AccelCalibration { conn, shared, events: rx, stop }
    }

    /// Event stream.
    pub fn events(&self) -> &Receiver<AccelCalEvent> {
        &self.events
    }

    /// Position currently requested by the vehicle.
    pub fn requested(&self) -> Option<AccelPos> {
        self.shared.lock().requested
    }

    /// `Some(true)` success, `Some(false)` failure, `None` still running.
    pub fn finished(&self) -> Option<bool> {
        self.shared.lock().finished
    }

    /// Tell the vehicle the requested position has been reached.
    pub fn confirm_position(&self) -> Task<CommandOutcome> {
        let Some(p) = self.requested() else {
            return Task::ready(Err(CoreError::InvalidArgument("vehicle has not requested a position yet".into())));
        };
        let conn = self.conn.clone();
        Task::spawn("accelcal-pos", move |ctx| {
            send_command_long(&conn, ctx, &CommandConfig::default(), MavCmd::MAV_CMD_ACCELCAL_VEHICLE_POS, [p as u8 as f32, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        })
    }

    /// Stop listening (the vehicle times the calibration out by itself).
    pub fn cancel(&self) {
        self.stop.store(true, Ordering::SeqCst);
    }
}

impl Drop for AccelCalibration {
    fn drop(&mut self) {
        self.cancel();
    }
}

/// Per-compass calibration status.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct CompassCalStatus {
    pub compass_id: u8,
    /// %
    pub completion: u8,
    /// MAG_CAL_STATUS value
    pub status: u8,
    pub attempt: u8,
    /// Set once a MAG_CAL_REPORT arrived.
    pub fitness: Option<f32>,
    pub offsets: [f32; 3],
    pub autosaved: bool,
}

impl CompassCalStatus {
    /// Report received with success.
    pub fn succeeded(&self) -> bool {
        self.fitness.is_some() && self.status == MagCalStatus::MAG_CAL_SUCCESS as u8
    }
    /// Report received with a failure status.
    pub fn failed(&self) -> bool {
        self.fitness.is_some() && self.status >= MagCalStatus::MAG_CAL_FAILED as u8
    }
}

/// Running onboard compass calibration.
pub struct MagCalibration {
    conn: Conn,
    mask: u8,
    status: Arc<Mutex<BTreeMap<u8, CompassCalStatus>>>,
    start: Arc<Mutex<Option<Result<CommandOutcome>>>>,
    stop: Arc<AtomicBool>,
}

impl MagCalibration {
    /// Send MAV_CMD_DO_START_MAG_CAL (retry on failure, no autosave) and track progress/reports.
    pub fn start(conn: Conn, mask: u8) -> MagCalibration {
        let status: Arc<Mutex<BTreeMap<u8, CompassCalStatus>>> = Arc::default();
        let start: Arc<Mutex<Option<Result<CommandOutcome>>>> = Arc::default();
        let stop = Arc::new(AtomicBool::new(false));
        let frames = conn.subscribe();
        let (c2, s2, r2, st2) = (conn.clone(), status.clone(), start.clone(), stop.clone());
        let spawned = std::thread::Builder::new().name("mp-core:magcal".into()).spawn(move || {
            let ctx = TaskCtx::detached();
            let r = send_command_long(&c2, &ctx, &CommandConfig::default(), MavCmd::MAV_CMD_DO_START_MAG_CAL, [mask as f32, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
            let ok = r.is_ok();
            *r2.lock() = Some(r);
            if !ok {
                return;
            }
            while !st2.load(Ordering::SeqCst) {
                let f = match frames.recv_timeout(Duration::from_millis(100)) {
                    Ok(f) => f,
                    Err(crossbeam_channel::RecvTimeoutError::Timeout) => continue,
                    Err(_) => break,
                };
                if !c2.from_target_system(&f) {
                    continue;
                }
                match &f.msg {
                    MavMessage::MAG_CAL_PROGRESS(p) => {
                        let mut m = s2.lock();
                        let e = m.entry(p.compass_id).or_insert(CompassCalStatus { compass_id: p.compass_id, ..Default::default() });
                        e.completion = p.completion_pct;
                        e.status = p.cal_status as u8;
                        e.attempt = p.attempt;
                    }
                    MavMessage::MAG_CAL_REPORT(p) => {
                        let mut m = s2.lock();
                        let e = m.entry(p.compass_id).or_insert(CompassCalStatus { compass_id: p.compass_id, ..Default::default() });
                        e.status = p.cal_status as u8;
                        e.fitness = Some(p.fitness);
                        e.offsets = [p.ofs_x, p.ofs_y, p.ofs_z];
                        e.autosaved = p.autosaved != 0;
                        if p.cal_status == MagCalStatus::MAG_CAL_SUCCESS {
                            e.completion = 100;
                        }
                    }
                    _ => {}
                }
            }
        });
        if let Err(e) = spawned {
            log::error!("mag cal thread: {e}");
        }
        MagCalibration { conn, mask, status, start, stop }
    }

    /// Result of the start command, once known.
    pub fn start_result(&self) -> Option<std::result::Result<(), String>> {
        self.start.lock().as_ref().map(|r| r.as_ref().map(|_| ()).map_err(|e| e.to_string()))
    }

    /// Per-compass status snapshot.
    pub fn status(&self) -> Vec<CompassCalStatus> {
        self.status.lock().values().copied().collect()
    }

    /// Every compass seen has reported (success or failure).
    pub fn all_reported(&self) -> bool {
        let m = self.status.lock();
        !m.is_empty() && m.values().all(|c| c.fitness.is_some())
    }

    /// Accept the results (saves offsets).
    pub fn accept(&self) -> Task<CommandOutcome> {
        let (conn, mask) = (self.conn.clone(), self.mask);
        self.stop.store(true, Ordering::SeqCst);
        Task::spawn("magcal-accept", move |ctx| send_command_long(&conn, ctx, &CommandConfig::default(), MavCmd::MAV_CMD_DO_ACCEPT_MAG_CAL, [mask as f32, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]))
    }

    /// Cancel the calibration.
    pub fn cancel(&self) -> Task<CommandOutcome> {
        let (conn, mask) = (self.conn.clone(), self.mask);
        self.stop.store(true, Ordering::SeqCst);
        Task::spawn("magcal-cancel", move |ctx| send_command_long(&conn, ctx, &CommandConfig::default(), MavCmd::MAV_CMD_DO_CANCEL_MAG_CAL, [mask as f32, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]))
    }
}

impl Drop for MagCalibration {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
    }
}

/// Captured range of one RC channel.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct RcChannelCal {
    /// 1-based channel number
    pub channel: u8,
    pub min: u16,
    pub max: u16,
    pub trim: u16,
}

/// Collects RC min/max while the user moves the sticks (Mission Planner "Calibrate Radio").
pub struct RadioCalibration {
    data: Arc<Mutex<BTreeMap<u8, RcChannelCal>>>,
    stop: Arc<AtomicBool>,
}

impl RadioCalibration {
    /// Start capturing RC_CHANNELS from the target.
    pub fn start(conn: Conn) -> RadioCalibration {
        let data: Arc<Mutex<BTreeMap<u8, RcChannelCal>>> = Arc::default();
        let stop = Arc::new(AtomicBool::new(false));
        let frames = conn.subscribe();
        let (d2, s2) = (data.clone(), stop.clone());
        let spawned = std::thread::Builder::new().name("mp-core:radiocal".into()).spawn(move || {
            while !s2.load(Ordering::SeqCst) {
                let f = match frames.recv_timeout(Duration::from_millis(100)) {
                    Ok(f) => f,
                    Err(crossbeam_channel::RecvTimeoutError::Timeout) => continue,
                    Err(_) => break,
                };
                if !conn.from_target_system(&f) {
                    continue;
                }
                if let MavMessage::RC_CHANNELS(r) = &f.msg {
                    let vals = [
                        r.chan1_raw, r.chan2_raw, r.chan3_raw, r.chan4_raw, r.chan5_raw, r.chan6_raw, r.chan7_raw, r.chan8_raw, r.chan9_raw,
                        r.chan10_raw, r.chan11_raw, r.chan12_raw, r.chan13_raw, r.chan14_raw, r.chan15_raw, r.chan16_raw, r.chan17_raw, r.chan18_raw,
                    ];
                    RadioCalibration::feed(&d2, &vals);
                }
            }
        });
        if let Err(e) = spawned {
            log::error!("radio cal thread: {e}");
        }
        RadioCalibration { data, stop }
    }

    fn feed(data: &Mutex<BTreeMap<u8, RcChannelCal>>, vals: &[u16]) {
        let mut d = data.lock();
        for (i, &v) in vals.iter().enumerate() {
            // 0 / 65535 = channel not present; ignore implausible values
            if !(800..=2200).contains(&v) {
                continue;
            }
            let ch = i as u8 + 1;
            let e = d.entry(ch).or_insert(RcChannelCal { channel: ch, min: v, max: v, trim: v });
            e.min = e.min.min(v);
            e.max = e.max.max(v);
            e.trim = v;
        }
    }

    /// Current capture (trim = latest value).
    pub fn snapshot(&self) -> Vec<RcChannelCal> {
        self.data.lock().values().copied().collect()
    }

    /// Stop capturing and return the result; trim is the stick position at this moment (centre sticks first,
    /// throttle low). Channels that never moved more than 100 µs keep min=max (callers may skip them).
    pub fn finish(&self) -> Vec<RcChannelCal> {
        self.stop.store(true, Ordering::SeqCst);
        self.snapshot()
    }

    /// Parameter assignments `RCn_MIN/MAX/TRIM` for channels with a usable range (> 100 µs).
    pub fn to_params(cals: &[RcChannelCal]) -> Vec<(String, f64)> {
        let mut out = Vec::new();
        for c in cals.iter().filter(|c| c.max.saturating_sub(c.min) > 100) {
            out.push((format!("RC{}_MIN", c.channel), c.min as f64));
            out.push((format!("RC{}_MAX", c.channel), c.max as f64));
            out.push((format!("RC{}_TRIM", c.channel), c.trim.clamp(c.min, c.max) as f64));
        }
        out
    }

    /// Write the captured calibration to the vehicle.
    pub fn write(cals: &[RcChannelCal], params: &ParamManager) -> Task<SetManyReport> {
        params.set_many(Self::to_params(cals))
    }
}

impl Drop for RadioCalibration {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
    }
}

/// ArduCopter ESC calibration: sets `ESC_CALIBRATION=3` so all ESCs are calibrated on the next power-up.
/// The user must then remove props, power-cycle with throttle handled by the autopilot, and wait for the tones.
pub fn start_esc_calibration(params: &ParamManager) -> Task<ParamValue> {
    params.set_typed("ESC_CALIBRATION", ParamValue::I8(3))
}

/// Instructions shown with [`start_esc_calibration`].
pub const ESC_CALIBRATION_INSTRUCTIONS: &str = "Remove propellers. Disconnect USB and battery, then reconnect the battery: \
the autopilot will calibrate all ESCs (listen for the tones). Disconnect the battery when finished.";

/// Plain preflight calibrations that need no interaction (gyro, baro, level, airspeed, simple accel).
pub fn run_simple_calibration(conn: &Conn, which: PreflightCalibration) -> Task<CommandOutcome> {
    let conn = conn.clone();
    Task::spawn("calibration", move |ctx| {
        let cfg = CommandConfig { in_progress_timeout: Duration::from_secs(60), ..Default::default() };
        send_command_long(&conn, ctx, &cfg, MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION, which.params())
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn accel_pos_values() {
        for p in [AccelPos::Level, AccelPos::Left, AccelPos::Right, AccelPos::NoseDown, AccelPos::NoseUp, AccelPos::Back] {
            assert_eq!(AccelPos::from_value(p as u8 as f32), Some(p));
            assert!(!p.instruction().is_empty());
        }
        assert_eq!(AccelPos::from_value(ACCELCAL_SUCCESS), None);
    }

    #[test]
    fn radio_feed_and_params() {
        let d = Mutex::new(BTreeMap::new());
        RadioCalibration::feed(&d, &[1500, 1500, 1000, 0]);
        RadioCalibration::feed(&d, &[1100, 1900, 1000, 65535]);
        RadioCalibration::feed(&d, &[1900, 1100, 1010, 0]);
        RadioCalibration::feed(&d, &[1500, 1500, 1000, 0]);
        let cals: Vec<_> = d.lock().values().copied().collect();
        assert_eq!(cals.len(), 3);
        assert_eq!(cals[0], RcChannelCal { channel: 1, min: 1100, max: 1900, trim: 1500 });
        let p = RadioCalibration::to_params(&cals);
        assert_eq!(p.len(), 6, "{p:?}"); // channel 3 barely moved
        assert!(p.contains(&("RC2_MAX".to_string(), 1900.0)));
    }

    #[test]
    fn compass_status_flags() {
        let mut c = CompassCalStatus::default();
        assert!(!c.succeeded() && !c.failed());
        c.fitness = Some(3.0);
        c.status = MagCalStatus::MAG_CAL_SUCCESS as u8;
        assert!(c.succeeded());
        c.status = MagCalStatus::MAG_CAL_FAILED as u8;
        assert!(c.failed());
        assert!(!ESC_CALIBRATION_INSTRUCTIONS.is_empty());
    }
}
