//! `Vehicle`: one vehicle session (background thread aggregating `VehicleState`, link-lost detection,
//! change notifications) owning the parameter, mission, command, FTP and log managers.
//! `VehicleManager`: discovers vehicles on a link by HEARTBEAT and keeps one `Vehicle` per system id.

use std::collections::BTreeMap;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use crossbeam_channel::{Receiver, Sender};
use mavlink::dialects::ardupilotmega::{
    HEARTBEAT_DATA, MavAutopilot, MavMessage, MavModeFlag, MavState, MavType,
};
use mp_mavlink::{Frame, MavTransport};
use parking_lot::{Mutex, RwLock};

use crate::calibration::{AccelCalibration, MagCalibration, RadioCalibration};
use crate::commands::{Commands, StreamRates};
use crate::conn::{Conn, Target};
use crate::ftp::FtpClient;
use crate::logs::LogManager;
use crate::mission::MissionManager;
use crate::modes::{self, FlightMode};
use crate::params::ParamManager;
use crate::state::VehicleState;
use crate::statustext::{StatusText, StatusTextAssembler};

/// Session behaviour.
#[derive(Debug, Clone)]
pub struct VehicleConfig {
    /// No HEARTBEAT for this long → link lost.
    pub link_timeout: Duration,
    /// Emit a 1 Hz GCS HEARTBEAT from this session (normally mp-mavlink's emitter does this).
    pub gcs_heartbeat: bool,
    /// On first heartbeat, request these stream rates (REQUEST_DATA_STREAM).
    pub request_streams: Option<StreamRates>,
    /// On first heartbeat, request AUTOPILOT_VERSION.
    pub request_version: bool,
}

impl Default for VehicleConfig {
    fn default() -> Self {
        VehicleConfig {
            link_timeout: Duration::from_secs(5),
            gcs_heartbeat: false,
            request_streams: Some(StreamRates::default()),
            request_version: true,
        }
    }
}

/// Change notifications from a vehicle session.
#[derive(Debug, Clone, PartialEq)]
pub enum VehicleEvent {
    /// First heartbeat seen (target bound).
    Connected {
        sysid: u8,
        compid: u8,
    },
    ArmedChanged(bool),
    ModeChanged(FlightMode),
    StatusText(StatusText),
    LinkLost,
    LinkRegained,
    HomeChanged,
    /// A telemetry message updated the state (message id).
    Telemetry(u32),
}

type Subs<T> = Arc<Mutex<Vec<Sender<T>>>>;

fn publish<T: Clone>(subs: &Subs<T>, ev: T) {
    subs.lock().retain(|s| {
        !matches!(
            s.try_send(ev.clone()),
            Err(crossbeam_channel::TrySendError::Disconnected(_))
        )
    });
}

/// One vehicle session.
pub struct Vehicle {
    conn: Conn,
    state: Arc<RwLock<VehicleState>>,
    params: ParamManager,
    mission: MissionManager,
    commands: Commands,
    ftp: FtpClient,
    logs: LogManager,
    events: Subs<VehicleEvent>,
    stop: Arc<AtomicBool>,
}

impl Vehicle {
    /// Session that binds to the first vehicle heartbeat seen on `link` (contract signature).
    pub fn new(link: Arc<dyn MavTransport>, gcs_sysid: u8, gcs_compid: u8) -> Vehicle {
        Self::with_target(link, gcs_sysid, gcs_compid, None, VehicleConfig::default())
    }

    /// Session for a known (or auto-detected when `None`) target.
    pub fn with_target(
        link: Arc<dyn MavTransport>,
        gcs_sysid: u8,
        gcs_compid: u8,
        target: Option<Target>,
        cfg: VehicleConfig,
    ) -> Vehicle {
        let conn = Conn::new(link, gcs_sysid, gcs_compid, target);
        let state = Arc::new(RwLock::new(VehicleState::new(
            target.map(|t| t.sysid).unwrap_or(0),
            target.map(|t| t.compid).unwrap_or(0),
        )));
        let v = Vehicle {
            params: ParamManager::new(conn.clone()),
            mission: MissionManager::new(conn.clone()),
            commands: Commands::new(conn.clone(), Some(state.clone())),
            ftp: FtpClient::new(conn.clone()),
            logs: LogManager::new(conn.clone()),
            conn,
            state,
            events: Arc::default(),
            stop: Arc::new(AtomicBool::new(false)),
        };
        v.spawn_worker(cfg);
        v
    }

    fn spawn_worker(&self, cfg: VehicleConfig) {
        let rx = self.conn.subscribe();
        let w = Worker {
            conn: self.conn.clone(),
            state: self.state.clone(),
            params: self.params.clone(),
            commands: self.commands.clone(),
            events: self.events.clone(),
            stop: self.stop.clone(),
            cfg,
        };
        if let Err(e) = std::thread::Builder::new()
            .name("mp-core:vehicle".into())
            .spawn(move || w.run(rx))
        {
            log::error!("could not spawn vehicle thread: {e}");
        }
    }

    /// Clone of the current state (cheap enough to call every UI frame).
    pub fn state(&self) -> VehicleState {
        self.state.read().clone()
    }

    /// Shared handle to the live state (read-lock briefly).
    pub fn state_handle(&self) -> Arc<RwLock<VehicleState>> {
        self.state.clone()
    }

    /// New change-notification receiver (bounded; events are dropped for slow readers).
    pub fn subscribe_events(&self) -> Receiver<VehicleEvent> {
        let (tx, rx) = crossbeam_channel::bounded(4096);
        self.events.lock().push(tx);
        rx
    }

    /// Target ids, once known.
    pub fn target(&self) -> Option<Target> {
        self.conn.target()
    }

    /// The connection handle (transport + ids).
    pub fn conn(&self) -> &Conn {
        &self.conn
    }

    pub fn params(&self) -> &ParamManager {
        &self.params
    }

    pub fn mission(&self) -> &MissionManager {
        &self.mission
    }

    pub fn commands(&self) -> &Commands {
        &self.commands
    }

    pub fn ftp(&self) -> &FtpClient {
        &self.ftp
    }

    pub fn logs(&self) -> &LogManager {
        &self.logs
    }

    /// Is the link currently considered lost?
    pub fn is_link_lost(&self) -> bool {
        self.state.read().link_lost
    }

    /// Start the 6-point accelerometer calibration flow.
    pub fn accel_calibration(&self) -> AccelCalibration {
        AccelCalibration::start(self.conn.clone())
    }

    /// Start onboard compass calibration (`mask` 0 = all compasses).
    pub fn mag_calibration(&self, mask: u8) -> MagCalibration {
        MagCalibration::start(self.conn.clone(), mask)
    }

    /// Start capturing RC min/max for radio calibration.
    pub fn radio_calibration(&self) -> RadioCalibration {
        RadioCalibration::start(self.conn.clone())
    }

    /// Stop the background thread (also happens on drop).
    pub fn close(&self) {
        self.stop.store(true, Ordering::SeqCst);
    }
}

impl Drop for Vehicle {
    fn drop(&mut self) {
        self.close();
    }
}

struct Worker {
    conn: Conn,
    state: Arc<RwLock<VehicleState>>,
    params: ParamManager,
    commands: Commands,
    events: Subs<VehicleEvent>,
    stop: Arc<AtomicBool>,
    cfg: VehicleConfig,
}

impl Worker {
    fn run(self, rx: Receiver<Frame>) {
        let mut assembler = StatusTextAssembler::new();
        let mut last_gcs_hb: Option<Instant> = None;
        let mut connected = false;
        while !self.stop.load(Ordering::SeqCst) {
            match rx.recv_timeout(Duration::from_millis(100)) {
                Ok(f) => self.handle(&f, &mut assembler, &mut connected),
                Err(crossbeam_channel::RecvTimeoutError::Timeout) => {}
                Err(crossbeam_channel::RecvTimeoutError::Disconnected) => break,
            }
            let now = Instant::now();
            for t in assembler.flush_stale(now) {
                self.state.write().push_status_text(t.clone());
                publish(&self.events, VehicleEvent::StatusText(t));
            }
            // link-lost detection
            let lost = {
                let mut s = self.state.write();
                match s.last_heartbeat {
                    Some(hb)
                        if !s.link_lost
                            && now.saturating_duration_since(hb) > self.cfg.link_timeout =>
                    {
                        s.link_lost = true;
                        true
                    }
                    _ => false,
                }
            };
            if lost {
                publish(&self.events, VehicleEvent::LinkLost);
            }
            if self.cfg.gcs_heartbeat
                && last_gcs_hb
                    .is_none_or(|t| now.saturating_duration_since(t) >= Duration::from_secs(1))
            {
                last_gcs_hb = Some(now);
                let _ = self.conn.send(&MavMessage::HEARTBEAT(HEARTBEAT_DATA {
                    custom_mode: 0,
                    mavtype: MavType::MAV_TYPE_GCS,
                    autopilot: MavAutopilot::MAV_AUTOPILOT_INVALID,
                    base_mode: MavModeFlag::empty(),
                    system_status: MavState::MAV_STATE_ACTIVE,
                    mavlink_version: 3,
                }));
            }
        }
    }

    fn handle(&self, f: &Frame, assembler: &mut StatusTextAssembler, connected: &mut bool) {
        if self.conn.target().is_none() {
            if let MavMessage::HEARTBEAT(h) = &f.msg {
                let sysid = u8::try_from(f.header.system_id)
                    .ok()
                    .filter(|s| *s != self.conn.gcs_sysid());
                if let (true, Some(sysid)) = (modes::is_vehicle_type(h.mavtype), sysid) {
                    self.conn.set_target(Target {
                        sysid,
                        compid: f.header.component_id,
                    });
                    let mut s = self.state.write();
                    s.sysid = sysid;
                    s.compid = f.header.component_id;
                }
            }
        }
        let Some(t) = self.conn.target() else { return };
        if f.header.system_id != t.sysid as u32 {
            return;
        }
        self.params.observe(f);
        let now = Instant::now();
        if let MavMessage::STATUSTEXT(st) = &f.msg {
            for txt in assembler.push(t.sysid, f.header.component_id, st, now) {
                self.state.write().push_status_text(txt.clone());
                publish(&self.events, VehicleEvent::StatusText(txt));
            }
            return;
        }
        // only the autopilot component's heartbeat drives identity/mode
        if let MavMessage::HEARTBEAT(_) = &f.msg {
            if f.header.component_id != t.compid {
                return;
            }
        }
        let (prev_armed, prev_mode, prev_lost, prev_home) = {
            let s = self.state.read();
            (s.armed, s.mode.clone(), s.link_lost, s.home)
        };
        let used = self.state.write().apply(f.header.component_id, &f.msg, now);
        if !used {
            return;
        }
        let msg_id = mavlink::Message::message_id(&f.msg);
        if let MavMessage::HEARTBEAT(_) = &f.msg {
            let s = self.state.read().clone();
            if !*connected {
                *connected = true;
                publish(
                    &self.events,
                    VehicleEvent::Connected {
                        sysid: t.sysid,
                        compid: t.compid,
                    },
                );
                if let Some(r) = self.cfg.request_streams {
                    let _ = self.commands.request_default_streams(&r);
                }
                if self.cfg.request_version {
                    drop(self.commands.request_autopilot_version());
                }
            } else {
                if s.armed != prev_armed {
                    publish(&self.events, VehicleEvent::ArmedChanged(s.armed));
                }
                if s.mode != prev_mode {
                    publish(&self.events, VehicleEvent::ModeChanged(s.mode.clone()));
                }
            }
            if prev_lost {
                publish(&self.events, VehicleEvent::LinkRegained);
            }
        }
        if let MavMessage::HOME_POSITION(_) = &f.msg {
            if self.state.read().home != prev_home {
                publish(&self.events, VehicleEvent::HomeChanged);
            }
        }
        publish(&self.events, VehicleEvent::Telemetry(msg_id));
    }
}

/// Events from a [`VehicleManager`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ManagerEvent {
    VehicleAdded(u8),
    VehicleRemoved(u8),
}

/// Multi-vehicle registry for one link: a `Vehicle` per system id that sends an autopilot HEARTBEAT.
pub struct VehicleManager {
    vehicles: Arc<RwLock<BTreeMap<u8, Arc<Vehicle>>>>,
    events: Subs<ManagerEvent>,
    stop: Arc<AtomicBool>,
}

impl VehicleManager {
    pub fn new(
        link: Arc<dyn MavTransport>,
        gcs_sysid: u8,
        gcs_compid: u8,
        cfg: VehicleConfig,
    ) -> VehicleManager {
        let vehicles: Arc<RwLock<BTreeMap<u8, Arc<Vehicle>>>> = Arc::default();
        let events: Subs<ManagerEvent> = Arc::default();
        let stop = Arc::new(AtomicBool::new(false));
        let rx = link.subscribe();
        let (v2, e2, s2) = (vehicles.clone(), events.clone(), stop.clone());
        let spawned = std::thread::Builder::new()
            .name("mp-core:vehicle-manager".into())
            .spawn(move || {
                while !s2.load(Ordering::SeqCst) {
                    let f = match rx.recv_timeout(Duration::from_millis(100)) {
                        Ok(f) => f,
                        Err(crossbeam_channel::RecvTimeoutError::Timeout) => continue,
                        Err(crossbeam_channel::RecvTimeoutError::Disconnected) => break,
                    };
                    let MavMessage::HEARTBEAT(h) = &f.msg else {
                        continue;
                    };
                    let Ok(sysid) = u8::try_from(f.header.system_id) else {
                        continue;
                    };
                    if !modes::is_vehicle_type(h.mavtype) || sysid == gcs_sysid {
                        continue;
                    }
                    if v2.read().contains_key(&sysid) {
                        continue;
                    }
                    let target = Target {
                        sysid,
                        compid: f.header.component_id,
                    };
                    let v = Vehicle::with_target(
                        link.clone(),
                        gcs_sysid,
                        gcs_compid,
                        Some(target),
                        cfg.clone(),
                    );
                    // feed this first heartbeat so the state is populated immediately
                    v.state
                        .write()
                        .apply(f.header.component_id, &f.msg, Instant::now());
                    v2.write().insert(sysid, Arc::new(v));
                    publish(&e2, ManagerEvent::VehicleAdded(sysid));
                }
            });
        if let Err(e) = spawned {
            log::error!("could not spawn vehicle manager thread: {e}");
        }
        VehicleManager {
            vehicles,
            events,
            stop,
        }
    }

    /// All known vehicles, by system id.
    pub fn vehicles(&self) -> Vec<Arc<Vehicle>> {
        self.vehicles.read().values().cloned().collect()
    }

    /// Known system ids.
    pub fn sysids(&self) -> Vec<u8> {
        self.vehicles.read().keys().copied().collect()
    }

    /// Vehicle by system id.
    pub fn get(&self, sysid: u8) -> Option<Arc<Vehicle>> {
        self.vehicles.read().get(&sysid).cloned()
    }

    /// Forget a vehicle (e.g. after link loss); it is re-added on its next heartbeat.
    pub fn remove(&self, sysid: u8) -> bool {
        let removed = self.vehicles.write().remove(&sysid);
        if let Some(v) = &removed {
            v.close();
            publish(&self.events, ManagerEvent::VehicleRemoved(sysid));
        }
        removed.is_some()
    }

    /// Manager event receiver.
    pub fn subscribe(&self) -> Receiver<ManagerEvent> {
        let (tx, rx) = crossbeam_channel::bounded(256);
        self.events.lock().push(tx);
        rx
    }

    /// Stop discovery and all sessions.
    pub fn close(&self) {
        self.stop.store(true, Ordering::SeqCst);
        for v in self.vehicles.read().values() {
            v.close();
        }
    }
}

impl Drop for VehicleManager {
    fn drop(&mut self) {
        self.close();
    }
}

#[cfg(test)]
mod tests;
