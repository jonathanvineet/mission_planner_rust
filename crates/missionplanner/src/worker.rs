//! The backend worker thread: owns the link, the vehicle sessions and every running task.
//!
//! Loop (≈100 Hz): take GUI commands → start mp-core tasks; poll finished tasks → events;
//! tick calibration flows and hooks; every ~66 ms publish a fresh `BackendSnapshot`; every
//! ~200 ms rebuild the `ParamSet` if it changed; every 2 s refresh the serial port list.

use std::collections::BTreeSet;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::{Duration, Instant};

use crossbeam_channel::{Receiver, RecvTimeoutError, TryRecvError};
use mavlink::MavHeader;
use mp_app::backend::{
    self as app, AccelCal, BackendEvent, BackendSnapshot, CalibrationProgress, Command, LinkState,
    LinkStatus, MissionKind, ParamSet, TelemetryLogStatus, TlogPlayback, ToastLevel,
};
use mp_core::calibration::{
    AccelCalEvent, AccelCalibration, MagCalibration, RadioCalibration, run_simple_calibration,
    start_esc_calibration,
};
use mp_core::commands::{MotorTestThrottle, PreflightCalibration, SpeedKind};
use mp_core::logs::LogEntry;
use mp_core::params::{ParamMetadata, SetManyReport};
use mp_core::{
    CommandOutcome, MavTransport, MissionItem, ParamValue, Task, Vehicle, VehicleManager,
};
use mp_mavlink::{ConnectionSpec, HeartbeatEmitter, Link, LinkManager, LinkRole};

use crate::convert::{self, SessionExtras};
use crate::hooks::{HookContext, owner_of};
use crate::live::{LiveConfig, Msg, Shared};

/// Background work whose result becomes an event.
enum Job {
    Cmd {
        what: String,
        task: Task<CommandOutcome>,
    },
    Unit {
        what: String,
        task: Task<()>,
    },
    ParamFetch(Task<usize>),
    ParamSet {
        name: String,
        task: Task<ParamValue>,
    },
    SetMany {
        what: String,
        task: Task<SetManyReport>,
    },
    MissionDown {
        kind: MissionKind,
        task: Task<Vec<MissionItem>>,
    },
    MissionUp {
        kind: MissionKind,
        count: usize,
        task: Task<()>,
    },
    LogList(Task<Vec<LogEntry>>),
    LogDownload {
        id: u16,
        path: PathBuf,
        task: Task<u64>,
    },
    OpenLog {
        path: String,
        rx: Receiver<Result<app::LogData, String>>,
    },
    Scripts(Task<Vec<app::ScriptInfo>>),
}

impl Job {
    fn cancel(&self) {
        match self {
            Job::Cmd { task, .. } => task.cancel(),
            Job::Unit { task, .. } => task.cancel(),
            Job::ParamFetch(t) => t.cancel(),
            Job::ParamSet { task, .. } => task.cancel(),
            Job::SetMany { task, .. } => task.cancel(),
            Job::MissionDown { task, .. } => task.cancel(),
            Job::MissionUp { task, .. } => task.cancel(),
            Job::LogList(t) => t.cancel(),
            Job::LogDownload { task, .. } => task.cancel(),
            Job::OpenLog { .. } => {}
            Job::Scripts(t) => t.cancel(),
        }
    }
    /// Tied to the vehicle link (cancelled on disconnect)?
    fn needs_link(&self) -> bool {
        !matches!(self, Job::OpenLog { .. })
    }
}

/// A connection being opened on a helper thread (TCP connect / DNS / autobaud can block).
struct Connecting {
    rx: Receiver<Result<Link, String>>,
    desc: String,
    target: Option<u8>,
    playback: bool,
}

struct Session {
    manager: Arc<LinkManager>,
    transport: Arc<dyn MavTransport>,
    link: Option<Arc<Link>>,
    link_id: u32,
    vehicles: VehicleManager,
    heartbeat: Option<HeartbeatEmitter>,
    target: Option<u8>,
    selected: Option<u8>,
    started: Instant,
    desc: String,
    playback: bool,
    announced: BTreeSet<u8>,
    frames: Receiver<mp_core::Frame>,
    terrain: Option<mp_core::terrain::TerrainServer>,
}

impl Session {
    fn vehicle(&self) -> Option<Arc<Vehicle>> {
        if let Some(s) = self.selected.or(self.target) {
            return self.vehicles.get(s);
        }
        self.vehicles.vehicles().into_iter().next()
    }

    fn close(mut self) {
        if let Some(l) = &self.link {
            l.stop_tlog();
        }
        if let Some(mut t) = self.terrain.take() {
            t.stop();
        }
        if let Some(hb) = self.heartbeat.take() {
            hb.stop();
        }
        self.vehicles.close();
        self.manager.close_all();
    }
}

#[derive(Default)]
struct CalState {
    accel: Option<AccelCalibration>,
    accel_waiting: Option<app::AccelPosition>,
    accel_completed: Vec<app::AccelPosition>,
    accel_message: String,
    accel_active: bool,
    mag: Option<MagCalibration>,
    radio: Option<RadioCalibration>,
    esc_message: String,
    level_message: String,
    motor_test_message: String,
}

pub(crate) struct Worker {
    cfg: LiveConfig,
    rx: Receiver<Msg>,
    shared: Arc<Shared>,
    epoch: Instant,
    session: Option<Session>,
    connecting: Option<Connecting>,
    gazebo: Option<crate::gazebo::GazeboProcess>,
    gazebo_headless: Option<bool>,
    gazebo_status: app::GazeboStatus,
    link_error: Option<String>,
    serial_ports: Vec<app::SerialPortInfo>,
    last_ports: Option<Instant>,
    jobs: Vec<Job>,
    events: Vec<BackendEvent>,
    metadata: Option<Arc<ParamMetadata>>,
    metadata_rx: Option<Receiver<Option<ParamMetadata>>>,
    params: Arc<ParamSet>,
    last_params: Instant,
    log_list: Vec<app::LogFile>,
    log_entries: Vec<LogEntry>,
    log_download: Option<(u16, f32)>,
    cal: CalState,
    tlog_recording: Option<PathBuf>,
    last_snapshot: Instant,
    mission_count: u16,
    adsb: crate::adsb::AdsbTracker,
    srtm: Arc<mp_geo::srtm::SrtmCache>,
    quick: mp_core::quick::QuickTracker,
    scripts: Vec<app::ScriptInfo>,
    inspector_paused: bool,
    terrain_enabled: bool,
    terrain_tiles: Box<dyn Fn() -> usize + Send + Sync>,
    terrain_source: String,
}

const TICK: Duration = Duration::from_millis(10);
const MAX_PENDING_EVENTS: usize = 2000;

impl Worker {
    pub(crate) fn new(
        cfg: LiveConfig,
        rx: Receiver<Msg>,
        shared: Arc<Shared>,
        terrain: &crate::terrain::TerrainService,
    ) -> Worker {
        let now = Instant::now();
        let srtm = terrain.cache();
        let paths = cfg.metadata_paths.clone();
        let (mtx, mrx) = crossbeam_channel::bounded(1);
        let spawned = std::thread::Builder::new()
            .name("mp:param-metadata".into())
            .spawn(move || {
                let _ = mtx.send(crate::files::load_metadata(&paths).map(|(_, m)| m));
            });
        let metadata_rx = spawned.ok().map(|_| mrx);
        Worker {
            cfg,
            rx,
            shared,
            epoch: now,
            session: None,
            connecting: None,
            gazebo: None,
            gazebo_headless: None,
            gazebo_status: Default::default(),
            link_error: None,
            serial_ports: Vec::new(),
            last_ports: None,
            jobs: Vec::new(),
            events: Vec::new(),
            metadata: None,
            metadata_rx,
            params: Arc::new(ParamSet::default()),
            last_params: now,
            log_list: Vec::new(),
            log_entries: Vec::new(),
            log_download: None,
            cal: CalState::default(),
            tlog_recording: None,
            last_snapshot: now.checked_sub(Duration::from_secs(1)).unwrap_or(now),
            mission_count: 0,
            adsb: crate::adsb::AdsbTracker::default(),
            srtm,
            quick: mp_core::quick::QuickTracker::new(),
            scripts: Vec::new(),
            inspector_paused: false,
            terrain_enabled: true,
            terrain_tiles: Box::new(terrain.tile_counter()),
            terrain_source: terrain.source(),
        }
    }

    pub(crate) fn run(mut self) {
        loop {
            match self.rx.recv_timeout(TICK) {
                Ok(Msg::Shutdown) | Err(RecvTimeoutError::Disconnected) => break,
                Ok(m) => self.handle_msg(m),
                Err(RecvTimeoutError::Timeout) => {}
            }
            // drain whatever else is queued without waiting
            loop {
                match self.rx.try_recv() {
                    Ok(Msg::Shutdown) | Err(TryRecvError::Disconnected) => {
                        self.shutdown();
                        return;
                    }
                    Ok(m) => self.handle_msg(m),
                    Err(TryRecvError::Empty) => break,
                }
            }
            self.tick();
        }
        self.shutdown();
    }

    fn shutdown(&mut self) {
        self.disconnect(false);
        if let Some(mut gazebo) = self.gazebo.take() {
            gazebo.stop();
            let deadline = Instant::now() + Duration::from_secs(8);
            while Instant::now() < deadline && matches!(gazebo.poll(), Ok(None)) {
                std::thread::sleep(Duration::from_millis(25));
            }
        }
        for h in self.cfg.hooks.iter_mut() {
            h.shutdown();
        }
        self.flush_events();
    }

    fn handle_msg(&mut self, m: Msg) {
        match m {
            Msg::Cmd(c) => self.command(c),
            Msg::Attach { transport, desc } => {
                self.disconnect(false);
                self.attach(transport, None, desc, None, false);
            }
            Msg::Shutdown => {}
        }
    }

    fn cancel_pending_gazebo(&mut self) {
        if self.gazebo_headless.take().is_some() {
            self.gazebo_status.phase = app::GazeboPhase::Stopped;
        }
    }

    fn start_gazebo(&mut self, headless: bool) {
        if self.gazebo.is_some() || self.session.is_some() || self.connecting.is_some() {
            self.result(
                "Start Gazebo",
                false,
                "Disconnect the current session first",
            );
            return;
        }
        self.gazebo_status = app::GazeboStatus::default();
        // Bind the same loopback endpoint used by external Gazebo, before spawning it.
        let kind = app::ConnectionKind::GazeboIris;
        let desc = kind.describe();
        let cfg = self.cfg.link.clone();
        self.open_async(desc, Some(1), false, move || {
            let spec = convert::connection_spec(&kind)?;
            Link::open(spec, cfg).map_err(|e| e.to_string())
        });
        self.gazebo_status.phase = app::GazeboPhase::Starting;
        // A pending launch can be cancelled even before the UDP worker has opened the port.
        self.gazebo_headless = Some(headless);
    }

    fn tick_gazebo(&mut self) {
        use app::GazeboPhase::{Failed, Running, Starting, Stopped};

        if let Some(headless) = self.gazebo_headless {
            if self.connecting.is_some() {
                return;
            }
            self.gazebo_headless = None;
            if !self.gazebo_link() {
                let error = self
                    .link_error
                    .clone()
                    .unwrap_or_else(|| "Gazebo link closed".into());
                self.gazebo_status.phase = Failed;
                self.gazebo_status.error = Some(error);
                return;
            }
            match crate::gazebo::GazeboProcess::start(headless) {
                Ok(process) => {
                    self.gazebo_status.log = Some(process.log.clone());
                    self.gazebo = Some(process);
                }
                Err(error) => {
                    self.disconnect(false);
                    self.gazebo_status.phase = Failed;
                    self.gazebo_status.error = Some(error);
                }
            }
            return;
        }

        let ready = self.gazebo_link() && self.vehicle().is_some();
        let Some(process) = self.gazebo.as_mut() else {
            return;
        };
        let failure = match process.poll() {
            Ok(Some(_)) if process.stopping.is_some() => None,
            Ok(Some(exit)) => Some(format!("Gazebo launch exited ({exit})")),
            Err(error) => Some(error.to_string()),
            Ok(None) => {
                if self.gazebo_status.phase == Starting {
                    if ready {
                        self.gazebo_status.phase = Running;
                    } else if process.started.elapsed() > Duration::from_secs(60) {
                        process.stop();
                        self.gazebo_status.phase = app::GazeboPhase::Stopping;
                        self.gazebo_status.error =
                            Some("Timed out waiting for the Gazebo heartbeat".into());
                    }
                }
                return;
            }
        };
        self.gazebo = None;
        if self.gazebo_link() {
            self.disconnect(false);
        }
        if let Some(error) = failure {
            self.gazebo_status.phase = Failed;
            self.gazebo_status.error = Some(error);
        } else if self.gazebo_status.error.is_some() {
            self.gazebo_status.phase = Failed;
        } else {
            self.gazebo_status.phase = Stopped;
        }
    }

    fn gazebo_link(&self) -> bool {
        self.session
            .as_ref()
            .is_some_and(|session| session.desc == app::ConnectionKind::GazeboIris.describe())
    }

    fn time_s(&self) -> f64 {
        self.epoch.elapsed().as_secs_f64()
    }

    // ------------------------------------------------------------------------------------------
    // events

    fn toast(&mut self, level: ToastLevel, text: impl Into<String>) {
        self.events.push(BackendEvent::Toast {
            level,
            text: text.into(),
        });
    }

    fn result(&mut self, what: impl Into<String>, ok: bool, text: impl Into<String>) {
        self.events.push(BackendEvent::CommandResult {
            what: what.into(),
            ok,
            text: text.into(),
        });
    }

    fn flush_events(&mut self) {
        if self.events.is_empty() {
            return;
        }
        let mut q = self.shared.events.lock();
        q.append(&mut self.events);
        if q.len() > MAX_PENDING_EVENTS {
            let excess = q.len() - MAX_PENDING_EVENTS;
            q.drain(..excess);
        }
    }

    // ------------------------------------------------------------------------------------------
    // link lifecycle

    fn connect(&mut self, req: app::ConnectionRequest) {
        self.disconnect(false);
        let desc = req.kind.describe();
        let kind = req.kind.clone();
        let cfg = self.cfg.link.clone();
        self.open_async(desc, req.target_sysid, false, move || {
            let spec = convert::connection_spec(&kind)?;
            Link::open(spec, cfg).map_err(|e| e.to_string())
        });
    }

    fn open_async(
        &mut self,
        desc: String,
        target: Option<u8>,
        playback: bool,
        f: impl FnOnce() -> Result<Link, String> + Send + 'static,
    ) {
        let (tx, rx) = crossbeam_channel::bounded(1);
        let spawned = std::thread::Builder::new()
            .name("mp:connect".into())
            .spawn(move || {
                let _ = tx.send(f());
            });
        match spawned {
            Ok(_) => {
                self.link_error = None;
                self.connecting = Some(Connecting {
                    rx,
                    desc,
                    target,
                    playback,
                });
            }
            Err(e) => self.link_error = Some(format!("cannot start connection thread: {e}")),
        }
    }

    fn poll_connecting(&mut self) {
        let Some(c) = &self.connecting else { return };
        let r = match c.rx.try_recv() {
            Ok(r) => r,
            Err(TryRecvError::Empty) => return,
            Err(TryRecvError::Disconnected) => Err("connection thread ended".to_string()),
        };
        let Some(c) = self.connecting.take() else {
            return;
        };
        match r {
            Ok(link) => {
                let link = Arc::new(link);
                let t: Arc<dyn MavTransport> = link.clone();
                self.attach(t, Some(link), c.desc, c.target, c.playback);
            }
            Err(e) => {
                self.toast(ToastLevel::Error, format!("Connect failed: {e}"));
                self.result("Connect", false, e.clone());
                self.link_error = Some(e);
            }
        }
    }

    fn attach(
        &mut self,
        transport: Arc<dyn MavTransport>,
        link: Option<Arc<Link>>,
        desc: String,
        target: Option<u8>,
        playback: bool,
    ) {
        let manager = Arc::new(LinkManager::new());
        let added = match &link {
            Some(l) => manager.add_link(l.clone(), LinkRole::Vehicle),
            None => manager.add_transport(transport, LinkRole::Vehicle),
        };
        let link_id = match added {
            Ok(id) => id,
            Err(e) => {
                self.toast(ToastLevel::Error, format!("Connect failed: {e}"));
                self.link_error = Some(e.to_string());
                return;
            }
        };
        let transport: Arc<dyn MavTransport> = manager.clone();
        let frames = transport.subscribe();
        let vehicles = VehicleManager::new(
            transport.clone(),
            self.cfg.gcs_sysid,
            self.cfg.gcs_compid,
            self.cfg.vehicle.clone(),
        );
        let heartbeat = if self.cfg.gcs_heartbeat && !playback {
            let header = MavHeader {
                system_id: u32::from(self.cfg.gcs_sysid),
                component_id: self.cfg.gcs_compid,
                sequence: 0,
            };
            HeartbeatEmitter::start(manager.clone(), header, Duration::from_secs(1))
                .map_err(|e| log::warn!("gcs heartbeat: {e}"))
                .ok()
        } else {
            None
        };
        log::info!("link up: {desc}");
        self.link_error = None;
        self.mission_count = 0;
        self.session = Some(Session {
            manager,
            transport,
            link,
            link_id,
            vehicles,
            heartbeat,
            target,
            selected: target,
            started: Instant::now(),
            desc,
            playback,
            announced: BTreeSet::new(),
            frames,
            terrain: None,
        });
        self.quick.reset();
        self.scripts.clear();
        self.adsb.clear();
        for h in self.cfg.hooks.iter_mut() {
            h.on_link_changed(true);
        }
    }

    fn disconnect(&mut self, announce: bool) {
        self.connecting = None;
        let jobs = std::mem::take(&mut self.jobs);
        for j in jobs {
            if j.needs_link() {
                j.cancel();
            } else {
                self.jobs.push(j);
            }
        }
        if let Some(c) = self.cal.accel.take() {
            c.cancel();
        }
        self.cal = CalState::default();
        self.log_download = None;
        self.tlog_recording = None;
        if let Some(s) = self.session.take() {
            let desc = s.desc.clone();
            s.close();
            for h in self.cfg.hooks.iter_mut() {
                h.on_link_changed(false);
            }
            if announce {
                self.toast(ToastLevel::Info, format!("Disconnected from {desc}"));
            }
        }
    }

    fn vehicle(&self) -> Option<Arc<Vehicle>> {
        self.session.as_ref().and_then(Session::vehicle)
    }

    /// The selected vehicle, or a failed `CommandResult` for `what`.
    fn need_vehicle(&mut self, what: &str) -> Option<Arc<Vehicle>> {
        let v = self.vehicle();
        if v.is_none() {
            self.result(what, false, "not connected to a vehicle");
        }
        v
    }

    fn app_vt(&self) -> app::VehicleType {
        self.vehicle()
            .map(|v| convert::app_vehicle_type(v.state().vehicle_type))
            .unwrap_or_default()
    }

    // ------------------------------------------------------------------------------------------
    // commands

    fn command(&mut self, cmd: Command) {
        for h in self.cfg.hooks.iter_mut() {
            h.observe(&cmd);
        }
        // hooks get first refusal on every command
        let claimed = self.cfg.hooks.iter().position(|h| h.handles(&cmd));
        if let Some(i) = claimed {
            self.run_hook(i, cmd);
            return;
        }
        use Command as C;
        match cmd {
            C::GazeboStart { headless } => self.start_gazebo(headless),
            C::GazeboStop => {
                if self.gazebo_headless.take().is_some() {
                    self.disconnect(false);
                    self.gazebo_status.phase = app::GazeboPhase::Stopped;
                }
                if let Some(gazebo) = self.gazebo.as_mut() {
                    gazebo.stop();
                    self.gazebo_status.phase = app::GazeboPhase::Stopping;
                }
            }
            C::Connect(req) => {
                self.cancel_pending_gazebo();
                self.connect(req);
            }
            C::Disconnect => {
                self.cancel_pending_gazebo();
                self.disconnect(true);
            }
            C::RefreshPorts => self.last_ports = None,
            C::SelectSysid(s) => {
                if let Some(sess) = &mut self.session {
                    sess.selected = Some(s);
                }
            }
            C::SetMode(name) => {
                let what = format!("Mode {name}");
                let Some(v) = self.need_vehicle(&what) else {
                    return;
                };
                match convert::mode_number(self.app_vt(), &name) {
                    Some(n) => self.cmd_job(what, v.commands().set_mode_number(n)),
                    None => self.result(what, false, format!("unknown mode '{name}'")),
                }
            }
            C::Arm { arm, force } => {
                let what = if arm { "Arm" } else { "Disarm" };
                let Some(v) = self.need_vehicle(what) else {
                    return;
                };
                let t = if arm {
                    v.commands().arm(force)
                } else {
                    v.commands().disarm(force)
                };
                self.cmd_job(what, t);
            }
            C::Takeoff { alt } => self.vehicle_cmd("Takeoff", |v| v.commands().takeoff(alt)),
            C::ReturnToLaunch => self.vehicle_cmd("RTL", |v| v.commands().rtl()),
            C::Land => self.vehicle_cmd("Land", |v| v.commands().land()),
            C::FlyTo { lat, lon, alt } => {
                let Some(v) = self.need_vehicle("Fly to here") else {
                    return;
                };
                let guided = convert::mode_number(self.app_vt(), "Guided");
                let in_guided = guided.is_some_and(|g| v.state().mode.number == g);
                let cmds = v.commands().clone();
                let task = Task::spawn("fly-to", move |_ctx| {
                    let mut outcome = CommandOutcome {
                        result: mp_core::dialect::MavResult::MAV_RESULT_ACCEPTED,
                        result_param2: 0,
                        progress: None,
                    };
                    if let (Some(g), false) = (guided, in_guided) {
                        outcome = cmds.set_mode_number(g).wait()?;
                    }
                    cmds.guided_goto(lat, lon, alt)?;
                    Ok(outcome)
                });
                self.cmd_job("Fly to here", task);
            }
            C::SetHome { lat, lon, alt } => {
                self.vehicle_cmd("Set home", |v| v.commands().set_home(lat, lon, alt as f32))
            }
            C::SetHomeHere => self.vehicle_cmd("Set home", |v| v.commands().set_home_current()),
            C::SetCurrentWaypoint(seq) => {
                let Some(v) = self.need_vehicle("Set waypoint") else {
                    return;
                };
                self.jobs.push(Job::Unit {
                    what: format!("Set waypoint {seq}"),
                    task: v.mission().set_current(seq),
                });
            }
            C::RestartMission => {
                let Some(v) = self.need_vehicle("Restart mission") else {
                    return;
                };
                self.jobs.push(Job::Unit {
                    what: "Restart mission".into(),
                    task: v.mission().set_current(1),
                });
            }
            C::ChangeAltitude(a) => {
                self.vehicle_cmd("Change altitude", |v| v.commands().change_altitude(a))
            }
            C::ChangeSpeed(s) => {
                let kind = match self.app_vt() {
                    app::VehicleType::Plane | app::VehicleType::QuadPlane => SpeedKind::Airspeed,
                    _ => SpeedKind::Groundspeed,
                };
                self.vehicle_cmd("Change speed", |v| v.commands().change_speed(kind, s));
            }
            C::SetServo { channel, pwm } => self.vehicle_cmd(&format!("Servo {channel}"), |v| {
                v.commands().set_servo(channel, pwm)
            }),
            C::SetRelay { relay, on } => self.vehicle_cmd(&format!("Relay {relay}"), |v| {
                v.commands().set_relay(relay, on)
            }),
            C::Reboot => self.vehicle_cmd("Reboot", |v| v.commands().reboot()),
            C::ReadMission(kind) => {
                let Some(v) = self.need_vehicle("Read mission") else {
                    return;
                };
                self.jobs.push(Job::MissionDown {
                    kind,
                    task: v.mission().download(convert::mission_type(kind)),
                });
            }
            C::WriteMission { kind, rows } => {
                let what = format!("Write {}", kind.label());
                let Some(v) = self.need_vehicle(&what) else {
                    return;
                };
                let home = v.state().home.map(|h| app::GeoPoint {
                    lat: h.lat,
                    lon: h.lon,
                    alt: f64::from(h.alt_msl),
                });
                match convert::items_for_upload(kind, &rows, home) {
                    Ok(items) => self.jobs.push(Job::MissionUp {
                        kind,
                        count: rows.len(),
                        task: v.mission().upload(convert::mission_type(kind), items),
                    }),
                    Err(e) => self.result(what, false, e),
                }
            }
            C::RefreshParams => {
                let Some(v) = self.need_vehicle("Refresh parameters") else {
                    return;
                };
                self.start_param_fetch(&v);
            }
            C::SetParam { name, value } => {
                let Some(v) = self.need_vehicle(&format!("Set {name}")) else {
                    return;
                };
                let task = v.params().set(&name, value);
                self.jobs.push(Job::ParamSet { name, task });
            }
            C::ResetParamsToDefault => {
                self.vehicle_cmd("Reset parameters", |v| v.params().reset_to_defaults())
            }
            C::AccelCalStart => {
                let Some(v) = self.need_vehicle("Accel calibration") else {
                    return;
                };
                if let Some(c) = self.cal.accel.take() {
                    c.cancel();
                }
                self.cal.accel = Some(v.accel_calibration());
                self.cal.accel_waiting = None;
                self.cal.accel_completed.clear();
                self.cal.accel_message = "Starting accelerometer calibration…".into();
                self.cal.accel_active = true;
            }
            C::AccelCalNext => {
                let Some(c) = &self.cal.accel else {
                    self.result("Accel calibration", false, "calibration not running");
                    return;
                };
                let t = c.confirm_position();
                if let Some(p) = self.cal.accel_waiting.take() {
                    self.cal.accel_completed.push(p);
                }
                self.cmd_job("Accel position", t);
            }
            C::AccelCalLevelOnly => {
                let Some(v) = self.need_vehicle("Level calibration") else {
                    return;
                };
                self.cal.level_message = "Calibrating level…".into();
                self.cmd_job(
                    "Level calibration",
                    run_simple_calibration(v.conn(), PreflightCalibration::Level),
                );
            }
            C::CompassCalStart => {
                let Some(v) = self.need_vehicle("Compass calibration") else {
                    return;
                };
                if let Some(m) = self.cal.mag.take() {
                    let _ = m.cancel();
                }
                self.cal.mag = Some(v.mag_calibration(0));
            }
            C::CompassCalAccept => match &self.cal.mag {
                Some(m) => {
                    let t = m.accept();
                    self.cmd_job("Compass calibration accept", t);
                }
                None => self.result("Compass calibration", false, "calibration not running"),
            },
            C::CompassCalCancel => {
                if let Some(m) = self.cal.mag.take() {
                    let t = m.cancel();
                    self.cmd_job("Compass calibration cancel", t);
                }
            }
            C::RadioCalStart => {
                let Some(v) = self.need_vehicle("Radio calibration") else {
                    return;
                };
                self.cal.radio = Some(v.radio_calibration());
            }
            C::RadioCalFinish => {
                let Some(r) = self.cal.radio.take() else {
                    self.result("Radio calibration", false, "calibration not running");
                    return;
                };
                let cals = r.finish();
                let Some(v) = self.need_vehicle("Radio calibration") else {
                    return;
                };
                if cals.is_empty() {
                    self.result("Radio calibration", false, "no RC input seen");
                    return;
                }
                self.jobs.push(Job::SetMany {
                    what: "Radio calibration".into(),
                    task: RadioCalibration::write(&cals, v.params()),
                });
            }
            C::EscCalStart => {
                let Some(v) = self.need_vehicle("ESC calibration") else {
                    return;
                };
                self.cal.esc_message =
                    mp_core::calibration::ESC_CALIBRATION_INSTRUCTIONS.to_string();
                self.jobs.push(Job::ParamSet {
                    name: "ESC_CALIBRATION".into(),
                    task: start_esc_calibration(v.params()),
                });
            }
            C::MotorTest {
                motor,
                throttle_pct,
                duration_s,
                count,
            } => {
                self.cal.motor_test_message =
                    format!("Motor {motor} at {throttle_pct:.0}% for {duration_s:.1} s");
                self.vehicle_cmd(&format!("Motor test {motor}"), |v| {
                    v.commands().motor_test(
                        motor,
                        MotorTestThrottle::Percent,
                        throttle_pct,
                        duration_s,
                        count,
                    )
                });
            }
            C::MotorTestStopAll => {
                let Some(v) = self.need_vehicle("Stop motors") else {
                    return;
                };
                let cmds = v.commands().clone();
                self.cal.motor_test_message = "All motors stopped".into();
                let task = Task::spawn("motor-stop", move |_ctx| {
                    let mut last = Err(mp_core::CoreError::TaskLost);
                    for m in 1..=8u8 {
                        last = cmds
                            .motor_test(m, MotorTestThrottle::Percent, 0.0, 0.0, 0)
                            .wait();
                    }
                    last
                });
                self.cmd_job("Stop motors", task);
            }
            C::SetSourceSet(set) => self.vehicle_cmd(&format!("EKF source set {set}"), |v| {
                v.commands().set_ekf_source_set(set)
            }),
            C::GuidedLocalTargets(targets) => {
                let Some(v) = self.need_vehicle("Guided target") else {
                    return;
                };
                match targets.first() {
                    Some([n, e, d]) => {
                        let r = v.commands().guided_goto_local_ned(*n, *e, *d, None);
                        self.result(
                            "Guided target",
                            r.is_ok(),
                            r.err()
                                .map(|e| e.to_string())
                                .unwrap_or_else(|| "sent".into()),
                        );
                    }
                    None => self.result("Guided target", false, "no targets"),
                }
            }
            C::ListLogs => {
                let Some(v) = self.need_vehicle("List logs") else {
                    return;
                };
                self.jobs.push(Job::LogList(v.logs().list()));
            }
            C::DownloadLog { id, dest } => self.download_log(id, &dest),
            C::OpenLog(path) => self.open_log(path),
            C::StartTlogRecording => self.start_tlog(),
            C::StopTlogRecording => {
                let link = self.session.as_ref().and_then(|s| s.link.clone());
                if let (Some(l), Some(p)) = (link, self.tlog_recording.take()) {
                    let n = l.stop_tlog().unwrap_or(0);
                    self.toast(
                        ToastLevel::Success,
                        format!("Telemetry log saved: {} ({n} packets)", p.display()),
                    );
                }
            }
            C::PlayTlog { path, speed } => {
                self.disconnect(false);
                let desc = format!("Playback {path}");
                let cfg = self.cfg.link.clone();
                let spec = ConnectionSpec::TlogPlayback {
                    path: PathBuf::from(&path),
                    speed: if speed > 0.0 { speed } else { 1.0 },
                };
                self.open_async(desc, None, true, move || {
                    Link::open(spec, cfg).map_err(|e| e.to_string())
                });
            }
            C::PauseTlog(pause) => {
                if let Some(pb) = self
                    .session
                    .as_ref()
                    .and_then(|s| s.link.as_ref())
                    .and_then(|l| l.playback())
                {
                    if pause { pb.pause() } else { pb.resume() }
                }
            }
            C::StopTlog => {
                if self.session.as_ref().is_some_and(|s| s.playback)
                    || self.connecting.as_ref().is_some_and(|c| c.playback)
                {
                    self.disconnect(true);
                }
            }
            C::RefreshScripts => {
                let Some(v) = self.need_vehicle("Scripts") else {
                    return;
                };
                let enabled = v
                    .params()
                    .get("SCR_ENABLE")
                    .map(|p| p.as_f64() > 0.0)
                    .unwrap_or(false);
                let mgr = mp_core::scripts::ScriptManager::new(v.ftp().clone());
                let task = Task::spawn("scripts-list", move |ctx| {
                    let list = mgr.list_blocking(ctx)?;
                    Ok(list
                        .into_iter()
                        .filter(|e| matches!(e.kind, mp_core::ftp::EntryKind::File))
                        .map(|e| app::ScriptInfo {
                            description: format!("{} bytes in {}", e.size, mgr.dir()),
                            name: e.name,
                            running: enabled,
                        })
                        .collect())
                });
                self.jobs.push(Job::Scripts(task));
            }
            C::RunScript(name) => {
                let what = format!("Run script {name}");
                let Some(v) = self.need_vehicle(&what) else {
                    return;
                };
                let backup = self.cfg.script_backup_dir.clone();
                let mgr = mp_core::scripts::ScriptManager::new(v.ftp().clone());
                let cmds = v.commands().clone();
                let task = Task::spawn("script-run", move |ctx| {
                    let local = PathBuf::from(&name);
                    let base = local
                        .file_name()
                        .map(|f| f.to_string_lossy().to_string())
                        .unwrap_or_else(|| name.clone());
                    let source = if local.is_file() {
                        Some(local)
                    } else {
                        backup.map(|d| d.join(&base)).filter(|p| p.is_file())
                    };
                    if let Some(src) = source {
                        let bytes = std::fs::read(&src)?;
                        mgr.upload_blocking(ctx, &base, &bytes)?;
                    }
                    mp_core::scripts::restart_scripting(&cmds).wait()?;
                    Ok(())
                });
                self.jobs.push(Job::Unit { what, task });
            }
            C::StopScript(name) => {
                let what = format!("Stop script {name}");
                let Some(v) = self.need_vehicle(&what) else {
                    return;
                };
                let Some(backup) = self.cfg.script_backup_dir.clone() else {
                    self.result(what, false, "no backup directory for removed scripts");
                    return;
                };
                let mgr = mp_core::scripts::ScriptManager::new(v.ftp().clone());
                let cmds = v.commands().clone();
                // ArduPilot runs every script in /APM/scripts: stopping one means moving it out
                // (kept locally so Run puts it back) and restarting the scripting engine.
                let task = Task::spawn("script-stop", move |ctx| {
                    let bytes = mgr.download_blocking(ctx, &name)?;
                    std::fs::create_dir_all(&backup)?;
                    std::fs::write(backup.join(&name), bytes)?;
                    mgr.delete_blocking(ctx, &name)?;
                    mp_core::scripts::restart_scripting(&cmds).wait()?;
                    Ok(())
                });
                self.jobs.push(Job::Unit { what, task });
            }
            C::InspectorPause(p) => self.inspector_paused = p,
            C::InspectorClear => self.shared.inspector.lock().clear(),
            C::TerrainServerEnable(on) => {
                self.terrain_enabled = on;
                if on {
                    if let Some(v) = self.vehicle() {
                        self.start_terrain_server(&v);
                    }
                } else if let Some(mut t) = self.session.as_mut().and_then(|s| s.terrain.take()) {
                    t.stop();
                }
            }
            C::UploadScript(path) => {
                let what = format!("Upload script {path}");
                let Some(v) = self.need_vehicle(&what) else {
                    return;
                };
                let mgr = mp_core::scripts::ScriptManager::new(v.ftp().clone());
                let task = Task::spawn("script-upload", move |ctx| {
                    let local = PathBuf::from(&path);
                    let base = local
                        .file_name()
                        .map(|f| f.to_string_lossy().to_string())
                        .unwrap_or_else(|| path.clone());
                    let bytes = std::fs::read(&local)?;
                    mgr.upload_blocking(ctx, &base, &bytes)?;
                    Ok(())
                });
                self.jobs.push(Job::Unit { what, task });
            }
            C::DeleteScript(name) => {
                let what = format!("Delete script {name}");
                let Some(v) = self.need_vehicle(&what) else {
                    return;
                };
                let mgr = mp_core::scripts::ScriptManager::new(v.ftp().clone());
                let task = Task::spawn("script-delete", move |ctx| mgr.delete_blocking(ctx, &name));
                self.jobs.push(Job::Unit { what, task });
            }
            C::RestartScripting => {
                let Some(v) = self.need_vehicle("Restart scripting") else {
                    return;
                };
                let cmds = v.commands().clone();
                let task = Task::spawn("script-restart", move |_ctx| {
                    mp_core::scripts::restart_scripting(&cmds)
                        .wait()
                        .map(|_| ())
                });
                self.jobs.push(Job::Unit {
                    what: "Restart scripting".into(),
                    task,
                });
            }
            other => {
                let what = owner_of(&other).unwrap_or("this feature");
                let text = format!("The {what} is not available in this build");
                self.toast(ToastLevel::Warning, text.clone());
                let name = format!("{other:?}");
                let name = name
                    .split([' ', '(', '{'])
                    .next()
                    .unwrap_or("Command")
                    .to_string();
                self.result(name, false, text);
            }
        }
    }

    #[allow(clippy::type_complexity)]
    fn hook_ctx_parts(
        &self,
    ) -> (
        Option<Arc<Vehicle>>,
        Vec<Arc<Vehicle>>,
        Option<Arc<dyn MavTransport>>,
        f64,
    ) {
        let all = self
            .session
            .as_ref()
            .map(|s| s.vehicles.vehicles())
            .unwrap_or_default();
        (
            self.vehicle(),
            all,
            self.session.as_ref().map(|s| s.transport.clone()),
            self.time_s(),
        )
    }

    fn run_hook(&mut self, i: usize, cmd: Command) {
        let (vehicle, vehicles, transport, time_s) = self.hook_ctx_parts();
        let (mut attach, mut disconnect) = (None, false);
        if let Some(h) = self.cfg.hooks.iter_mut().nth(i) {
            let mut ctx = HookContext {
                vehicle,
                vehicles,
                transport,
                time_s,
                events: &mut self.events,
                attach: &mut attach,
                disconnect: &mut disconnect,
            };
            h.handle(cmd, &mut ctx);
        }
        self.apply_hook_requests(attach, disconnect);
    }

    fn apply_hook_requests(
        &mut self,
        attach: Option<(Arc<dyn MavTransport>, String)>,
        disconnect: bool,
    ) {
        if disconnect {
            self.disconnect(true);
        }
        if let Some((t, desc)) = attach {
            self.disconnect(false);
            self.attach(t, None, desc, None, false);
        }
    }

    fn vehicle_cmd(&mut self, what: &str, f: impl FnOnce(&Vehicle) -> Task<CommandOutcome>) {
        let Some(v) = self.need_vehicle(what) else {
            return;
        };
        let t = f(&v);
        self.cmd_job(what, t);
    }

    fn cmd_job(&mut self, what: impl Into<String>, task: Task<CommandOutcome>) {
        self.jobs.push(Job::Cmd {
            what: what.into(),
            task,
        });
    }

    fn start_param_fetch(&mut self, v: &Vehicle) {
        if self.jobs.iter().any(|j| matches!(j, Job::ParamFetch(_))) {
            return;
        }
        self.jobs.push(Job::ParamFetch(v.params().fetch_all()));
    }

    fn download_log(&mut self, id: u16, dest: &str) {
        let what = format!("Download log {id}");
        let Some(v) = self.need_vehicle(&what) else {
            return;
        };
        let entry = self
            .log_entries
            .iter()
            .find(|e| e.id == id)
            .cloned()
            .unwrap_or(LogEntry {
                id,
                size: 0,
                time_utc: 0,
            });
        let path = resolve_log_dest(dest, &entry, self.cfg.log_dir.as_deref());
        if let Some(parent) = path.parent().filter(|p| !p.as_os_str().is_empty()) {
            if let Err(e) = std::fs::create_dir_all(parent) {
                self.result(what, false, format!("{}: {e}", parent.display()));
                return;
            }
        }
        self.log_download = Some((id, 0.0));
        let task = v.logs().download(entry, path.clone(), false);
        self.jobs.push(Job::LogDownload { id, path, task });
    }

    fn open_log(&mut self, path: String) {
        let (tx, rx) = crossbeam_channel::bounded(1);
        let p2 = path.clone();
        let spawned = std::thread::Builder::new()
            .name("mp:open-log".into())
            .spawn(move || {
                let r = mp_logs::load(&p2)
                    .map(|d| convert::log_data(&p2, &d))
                    .map_err(|e| e.to_string());
                let _ = tx.send(r);
            });
        match spawned {
            Ok(_) => self.jobs.push(Job::OpenLog { path, rx }),
            Err(e) => self.result("Open log", false, e.to_string()),
        }
    }

    fn start_tlog(&mut self) {
        let Some(link) = self.session.as_ref().and_then(|s| s.link.clone()) else {
            self.result("Record tlog", false, "no recordable link (connect first)");
            return;
        };
        let Some(dir) = self.cfg.tlog_dir.clone() else {
            self.result("Record tlog", false, "no log directory");
            return;
        };
        if let Err(e) = std::fs::create_dir_all(&dir) {
            self.result("Record tlog", false, format!("{}: {e}", dir.display()));
            return;
        }
        let path = dir.join(format!("{}.tlog", convert::file_timestamp_now()));
        match link.start_tlog(&path) {
            Ok(()) => {
                self.toast(ToastLevel::Info, format!("Recording {}", path.display()));
                self.tlog_recording = Some(path);
            }
            Err(e) => self.result("Record tlog", false, e.to_string()),
        }
    }

    // ------------------------------------------------------------------------------------------
    // periodic work

    fn tick(&mut self) {
        self.poll_connecting();
        self.drain_frames();
        self.poll_metadata();
        self.announce_vehicles();
        self.poll_jobs();
        self.poll_calibration();
        self.tick_gazebo();
        self.tick_hooks();
        let now = Instant::now();
        if self.cfg.list_serial_ports
            && self
                .last_ports
                .is_none_or(|t| now.saturating_duration_since(t) >= self.cfg.port_refresh)
        {
            self.last_ports = Some(now);
            self.serial_ports = mp_mavlink::list_serial_ports()
                .iter()
                .map(convert::serial_port)
                .collect();
        }
        if now.saturating_duration_since(self.last_params) >= Duration::from_millis(200) {
            self.last_params = now;
            self.rebuild_params();
        }
        let period = Duration::from_secs_f32(1.0 / self.cfg.snapshot_hz.clamp(1.0, 100.0));
        if now.saturating_duration_since(self.last_snapshot) >= period {
            self.last_snapshot = now;
            self.publish_snapshot();
        }
        self.flush_events();
    }

    fn drain_frames(&mut self) {
        let Some(s) = &self.session else { return };
        let now = Instant::now();
        for _ in 0..1000 {
            match s.frames.try_recv() {
                Ok(f) => {
                    self.adsb.handle(&f.msg, now);
                    if !self.inspector_paused {
                        self.shared.inspector.lock().observe(&f);
                    }
                }
                Err(_) => break,
            }
        }
    }

    fn poll_metadata(&mut self) {
        let Some(rx) = &self.metadata_rx else { return };
        match rx.try_recv() {
            Ok(md) => {
                self.metadata = md.map(Arc::new);
                self.metadata_rx = None;
                // force a rebuild so the new docs show up
                self.params = Arc::new(ParamSet {
                    generation: self.params.generation,
                    expected: self.params.expected,
                    fetching: self.params.fetching,
                    entries: Vec::new(),
                });
            }
            Err(TryRecvError::Disconnected) => self.metadata_rx = None,
            Err(TryRecvError::Empty) => {}
        }
    }

    fn announce_vehicles(&mut self) {
        let Some(s) = &mut self.session else { return };
        let mut new = Vec::new();
        for id in s.vehicles.sysids() {
            if s.target.is_some_and(|t| t != id) {
                continue;
            }
            if s.announced.insert(id) {
                new.push(id);
            }
        }
        let first = !new.is_empty() && s.announced.len() == new.len();
        let playback = s.playback;
        for id in &new {
            self.toast(ToastLevel::Success, format!("Connected to vehicle {id}"));
        }
        if first && !playback {
            if let Some(v) = self.vehicle() {
                if self.cfg.auto_fetch_params {
                    self.start_param_fetch(&v);
                }
                if self.terrain_enabled {
                    self.start_terrain_server(&v);
                }
            }
        }
    }

    fn start_terrain_server(&mut self, v: &Arc<Vehicle>) {
        let terrain: Arc<dyn mp_geo::srtm::Terrain + Send + Sync> = self.srtm.clone();
        let server = mp_core::terrain::TerrainServer::start(
            v.conn().clone(),
            terrain,
            mp_core::terrain::TerrainConfig::default(),
        );
        if let Some(s) = &mut self.session {
            if let Some(mut old) = s.terrain.replace(server) {
                old.stop();
            }
        }
    }

    fn terrain_status(&self) -> app::TerrainServerStatus {
        let mut t = app::TerrainServerStatus {
            enabled: self.terrain_enabled,
            source: self.terrain_source.clone(),
            tiles_cached: (self.terrain_tiles)(),
            ..Default::default()
        };
        if let Some(srv) = self.session.as_ref().and_then(|s| s.terrain.as_ref()) {
            let st = srv.stats();
            t.requests_served = st.requests;
            t.blocks_sent = st.blocks_sent;
            t.requests_dropped = st.ignored_busy + st.blocks_missing;
            if let Some(r) = srv.last_report() {
                t.checks = 1;
                t.last_request = Some(app::GeoPoint {
                    lat: r.lat,
                    lon: r.lon,
                    alt: f64::from(r.terrain_height),
                });
            }
        }
        t
    }

    fn poll_jobs(&mut self) {
        let jobs = std::mem::take(&mut self.jobs);
        let mut keep = Vec::with_capacity(jobs.len());
        for job in jobs {
            if let Some(job) = self.poll_job(job) {
                keep.push(job);
            }
        }
        keep.append(&mut self.jobs); // jobs started while polling
        self.jobs = keep;
    }

    /// Returns the job back if it is still running.
    fn poll_job(&mut self, job: Job) -> Option<Job> {
        match job {
            Job::Cmd { what, task } => match task.poll() {
                None => return Some(Job::Cmd { what, task }),
                Some(Ok(o)) => {
                    let ok = o.result == mp_core::dialect::MavResult::MAV_RESULT_ACCEPTED;
                    self.after_cmd(&what, ok);
                    self.result(what, ok, convert::mav_result_text(o.result));
                }
                Some(Err(e)) => {
                    self.after_cmd(&what, false);
                    self.result(what, false, convert::err_text(&e));
                }
            },
            Job::Unit { what, task } => match task.poll() {
                None => return Some(Job::Unit { what, task }),
                Some(r) => {
                    let text = r
                        .as_ref()
                        .err()
                        .map(convert::err_text)
                        .unwrap_or_else(|| "done".into());
                    let refresh = [
                        "Run script",
                        "Stop script",
                        "Upload script",
                        "Delete script",
                        "Restart scripting",
                    ]
                    .iter()
                    .any(|p| what.starts_with(p));
                    self.result(what, r.is_ok(), text);
                    if refresh {
                        self.command(Command::RefreshScripts);
                    }
                }
            },
            Job::ParamFetch(task) => match task.poll() {
                None => return Some(Job::ParamFetch(task)),
                Some(Ok(n)) => {
                    self.toast(ToastLevel::Success, format!("Downloaded {n} parameters"));
                    self.result("Refresh parameters", true, format!("{n} parameters"));
                    self.rebuild_params();
                }
                Some(Err(e)) => {
                    self.toast(ToastLevel::Error, format!("Parameter download failed: {e}"));
                    self.result("Refresh parameters", false, convert::err_text(&e));
                    self.rebuild_params();
                }
            },
            Job::ParamSet { name, task } => match task.poll() {
                None => return Some(Job::ParamSet { name, task }),
                Some(r) => {
                    let ok = r.is_ok();
                    let text = match &r {
                        Ok(v) => format!("{name} = {}", v.as_f64()),
                        Err(e) => convert::err_text(e),
                    };
                    if !ok {
                        self.toast(ToastLevel::Error, format!("Failed to set {name}: {text}"));
                    }
                    self.events.push(BackendEvent::ParamWritten {
                        name: name.clone(),
                        ok,
                    });
                    self.result(format!("Set {name}"), ok, text);
                    self.rebuild_params();
                }
            },
            Job::SetMany { what, task } => match task.poll() {
                None => return Some(Job::SetMany { what, task }),
                Some(Ok(rep)) => {
                    let ok = rep.failed.is_empty();
                    for (n, _) in &rep.ok {
                        self.events.push(BackendEvent::ParamWritten {
                            name: n.clone(),
                            ok: true,
                        });
                    }
                    let text = if ok {
                        format!("{} parameters written", rep.ok.len())
                    } else {
                        format!(
                            "failed: {}",
                            rep.failed
                                .iter()
                                .map(|(n, e)| format!("{n} ({e})"))
                                .collect::<Vec<_>>()
                                .join(", ")
                        )
                    };
                    self.result(what, ok, text);
                }
                Some(Err(e)) => self.result(what, false, convert::err_text(&e)),
            },
            Job::MissionDown { kind, task } => match task.poll() {
                None => return Some(Job::MissionDown { kind, task }),
                Some(Ok(items)) => {
                    let (rows, home) = convert::rows_from_download(kind, &items);
                    if kind == MissionKind::Mission {
                        self.mission_count = u16::try_from(rows.len()).unwrap_or(u16::MAX);
                    }
                    self.toast(
                        ToastLevel::Success,
                        format!("Read {} {} items", rows.len(), kind.label().to_lowercase()),
                    );
                    self.result(
                        format!("Read {}", kind.label()),
                        true,
                        format!("{} items", rows.len()),
                    );
                    self.events
                        .push(BackendEvent::MissionDownloaded { kind, rows, home });
                }
                Some(Err(e)) => {
                    self.toast(
                        ToastLevel::Error,
                        format!("Read {} failed: {e}", kind.label().to_lowercase()),
                    );
                    self.result(
                        format!("Read {}", kind.label()),
                        false,
                        convert::err_text(&e),
                    );
                }
            },
            Job::MissionUp { kind, count, task } => match task.poll() {
                None => return Some(Job::MissionUp { kind, count, task }),
                Some(Ok(())) => {
                    if kind == MissionKind::Mission {
                        self.mission_count = u16::try_from(count).unwrap_or(u16::MAX);
                    }
                    self.toast(
                        ToastLevel::Success,
                        format!("Wrote {count} {} items", kind.label().to_lowercase()),
                    );
                    self.result(
                        format!("Write {}", kind.label()),
                        true,
                        format!("{count} items"),
                    );
                    self.events
                        .push(BackendEvent::MissionUploaded { kind, count });
                }
                Some(Err(e)) => {
                    self.toast(
                        ToastLevel::Error,
                        format!("Write {} failed: {e}", kind.label().to_lowercase()),
                    );
                    self.result(
                        format!("Write {}", kind.label()),
                        false,
                        convert::err_text(&e),
                    );
                }
            },
            Job::LogList(task) => match task.poll() {
                None => return Some(Job::LogList(task)),
                Some(Ok(list)) => {
                    self.log_list = list.iter().map(convert::log_file).collect();
                    self.result("List logs", true, format!("{} logs", list.len()));
                    self.log_entries = list;
                }
                Some(Err(e)) => self.result("List logs", false, convert::err_text(&e)),
            },
            Job::LogDownload { id, path, task } => match task.poll() {
                None => {
                    if let Some(p) = task.latest_progress() {
                        self.log_download = Some((id, p.fraction()));
                    }
                    return Some(Job::LogDownload { id, path, task });
                }
                Some(r) => {
                    self.log_download = None;
                    match r {
                        Ok(n) => {
                            let p = path.display().to_string();
                            self.toast(ToastLevel::Success, format!("Log {id} saved ({n} bytes)"));
                            self.result(format!("Download log {id}"), true, p.clone());
                            self.events
                                .push(BackendEvent::LogDownloaded { id, path: p });
                        }
                        Err(e) => {
                            self.result(format!("Download log {id}"), false, convert::err_text(&e))
                        }
                    }
                }
            },
            Job::Scripts(task) => match task.poll() {
                None => return Some(Job::Scripts(task)),
                Some(Ok(list)) => {
                    self.result("Scripts", true, format!("{} scripts", list.len()));
                    self.scripts = list;
                }
                Some(Err(e)) => self.result("Scripts", false, convert::err_text(&e)),
            },
            Job::OpenLog { path, rx } => match rx.try_recv() {
                Err(TryRecvError::Empty) => return Some(Job::OpenLog { path, rx }),
                Err(TryRecvError::Disconnected) => {
                    self.result("Open log", false, "log loader crashed")
                }
                Ok(Ok(d)) => {
                    self.result("Open log", true, path);
                    self.events.push(BackendEvent::LogOpened(Arc::new(d)));
                }
                Ok(Err(e)) => {
                    self.toast(ToastLevel::Error, format!("Cannot open {path}: {e}"));
                    self.result("Open log", false, e);
                }
            },
        }
        None
    }

    fn after_cmd(&mut self, what: &str, ok: bool) {
        match what {
            "Level calibration" => {
                self.cal.level_message = if ok {
                    "Level calibration complete".into()
                } else {
                    "Level calibration failed".into()
                }
            }
            "Compass calibration accept" if ok => self.cal.mag = None,
            _ => {}
        }
    }

    fn poll_calibration(&mut self) {
        let mut finished = None;
        if let Some(c) = &self.cal.accel {
            while let Ok(ev) = c.events().try_recv() {
                match ev {
                    AccelCalEvent::Place(p) => {
                        let p = convert::accel_position(p);
                        self.cal.accel_message = p.instruction().to_string();
                        self.cal.accel_waiting = Some(p);
                    }
                    AccelCalEvent::StatusText(t) => self.cal.accel_message = t,
                    AccelCalEvent::Success => {
                        self.cal.accel_message = "Calibration successful".into();
                        finished = Some(true);
                    }
                    AccelCalEvent::Failed(e) => {
                        self.cal.accel_message = format!("Calibration FAILED: {e}");
                        finished = Some(false);
                    }
                }
            }
        }
        if let Some(ok) = finished {
            self.cal.accel_active = false;
            self.cal.accel_waiting = None;
            if let Some(c) = self.cal.accel.take() {
                c.cancel();
            }
            let msg = self.cal.accel_message.clone();
            self.result("Accel calibration", ok, msg);
        }
        let failed = self
            .cal
            .mag
            .as_ref()
            .and_then(|m| m.start_result())
            .and_then(|r| r.err());
        if let Some(e) = failed {
            self.cal.mag = None;
            self.result("Compass calibration", false, e);
        }
    }

    fn tick_hooks(&mut self) {
        if self.cfg.hooks.is_empty() {
            return;
        }
        let (vehicle, vehicles, transport, time_s) = self.hook_ctx_parts();
        let (mut attach, mut disconnect) = (None, false);
        for h in self.cfg.hooks.iter_mut() {
            let mut ctx = HookContext {
                vehicle: vehicle.clone(),
                vehicles: vehicles.clone(),
                transport: transport.clone(),
                time_s,
                events: &mut self.events,
                attach: &mut attach,
                disconnect: &mut disconnect,
            };
            h.tick(&mut ctx);
        }
        self.apply_hook_requests(attach, disconnect);
    }

    fn rebuild_params(&mut self) {
        let fetching = self.jobs.iter().any(|j| matches!(j, Job::ParamFetch(_)));
        let Some(v) = self.vehicle() else {
            if self.params.fetching {
                self.publish_params(self.params.entries.clone(), self.params.expected, false);
            }
            return;
        };
        let table = v.params().table();
        let fw = v.state().firmware;
        let entries = convert::param_entries(&table, self.metadata.as_deref(), fw);
        let expected = usize::from(table.total).max(entries.len());
        if !convert::same_values(&entries, &self.params.entries)
            || fetching != self.params.fetching
            || expected != self.params.expected
        {
            self.publish_params(entries, expected, fetching);
        }
    }

    fn publish_params(&mut self, entries: Vec<app::ParamEntry>, expected: usize, fetching: bool) {
        let p = Arc::new(ParamSet {
            generation: self.params.generation.wrapping_add(1),
            entries,
            expected,
            fetching,
        });
        self.params = p.clone();
        *self.shared.params.write() = p;
    }

    fn link_status(&self, now: Instant, vehicle: Option<&mp_core::VehicleState>) -> LinkStatus {
        let Some(s) = &self.session else {
            if let Some(c) = &self.connecting {
                return LinkStatus {
                    state: LinkState::Connecting,
                    description: c.desc.clone(),
                    ..Default::default()
                };
            }
            let state = match &self.link_error {
                Some(e) => LinkState::Error(e.clone()),
                None => LinkState::Disconnected,
            };
            return LinkStatus {
                state,
                ..Default::default()
            };
        };
        let mut l = match s.manager.stats(s.link_id) {
            Some(st) => convert::link_status(&st, now),
            None => LinkStatus::default(),
        };
        if l.sysids_seen.is_empty() {
            l.sysids_seen = s.vehicles.sysids();
        }
        if let Some(st) = vehicle {
            if l.since_heartbeat_s.is_none() {
                l.since_heartbeat_s = st
                    .last_heartbeat
                    .map(|t| now.saturating_duration_since(t).as_secs_f32());
            }
            if l.packets_rx == 0 {
                l.packets_rx = st.messages_received;
            }
        }
        l.description = s.desc.clone();
        l.state = if vehicle.is_some() {
            LinkState::Connected
        } else {
            LinkState::Connecting
        };
        l
    }

    fn publish_snapshot(&mut self) {
        let now = Instant::now();
        let vehicle = self.vehicle();
        let state = vehicle.as_ref().map(|v| v.state());
        let mut snap = BackendSnapshot {
            time_s: self.time_s(),
            serial_ports: self.serial_ports.clone(),
            gazebo: self.gazebo_status.clone(),
            ..Default::default()
        };
        snap.link = self.link_status(now, state.as_ref());
        if let (Some(st), Some(sess)) = (&state, &self.session) {
            let q = self.quick.update(st, now);
            *self.shared.quick.lock() = q;
            let extras = SessionExtras {
                time_in_air_s: q.time_in_air_s as f32,
                uptime_s: sess.started.elapsed().as_secs_f64(),
                mission_count: self.mission_count,
            };
            snap.vehicle = convert::vehicle_snapshot(st, extras, self.epoch);
            if let Some(d) = q.dist_to_home_m {
                snap.vehicle.dist_to_home = d as f32;
            }
            snap.messages = st
                .status_text
                .iter()
                .map(|t| convert::status_message(t, self.epoch))
                .collect();
        }
        snap.calibration = self.calibration_progress();
        snap.tlog = self.tlog_status();
        snap.log_list = self.log_list.clone();
        snap.scripts = self.scripts.clone();
        snap.log_download = self.log_download;
        let own = state
            .as_ref()
            .and_then(|s| s.position.as_ref())
            .map(|p| (p.lat, p.lon, f64::from(p.alt_msl)));
        snap.adsb = self.adsb.list(now, own);
        snap.terrain = self.terrain_status();
        snap.inspector = app::InspectorStatus {
            entries: self
                .shared
                .inspector
                .lock()
                .rows(now)
                .into_iter()
                .map(convert::inspector_entry)
                .collect(),
            paused: self.inspector_paused,
        };
        if state.is_some() {
            snap.quick = convert::quick_derived(&self.shared.quick.lock());
        }
        for h in self.cfg.hooks.iter() {
            h.fill_snapshot(&mut snap);
        }
        *self.shared.snapshot.write() = Arc::new(snap);
    }

    fn calibration_progress(&self) -> CalibrationProgress {
        let c = &self.cal;
        let mut p = CalibrationProgress {
            accel: AccelCal {
                active: c.accel_active,
                waiting_for: c.accel_waiting,
                completed: c.accel_completed.clone(),
                message: c.accel_message.clone(),
            },
            esc_message: c.esc_message.clone(),
            level_message: c.level_message.clone(),
            motor_test_message: c.motor_test_message.clone(),
            ..Default::default()
        };
        if let Some(m) = &c.mag {
            p.compass = m.status().iter().map(convert::compass_status).collect();
            p.compass_active = !m.all_reported();
        }
        if let Some(r) = &c.radio {
            p.radio = convert::radio_cal(&r.snapshot());
        }
        p
    }

    fn tlog_status(&self) -> TelemetryLogStatus {
        let playback = self
            .session
            .as_ref()
            .and_then(|s| s.link.as_ref())
            .and_then(|l| l.playback())
            .map(|pb| {
                let (start, end) = pb.time_range();
                TlogPlayback {
                    path: self
                        .session
                        .as_ref()
                        .map(|s| s.desc.trim_start_matches("Playback ").to_string())
                        .unwrap_or_default(),
                    position_s: pb.position_time_us().saturating_sub(start) as f64 / 1e6,
                    length_s: end.saturating_sub(start) as f64 / 1e6,
                    speed: pb.speed(),
                    paused: pb.is_paused(),
                }
            });
        TelemetryLogStatus {
            recording: self
                .tlog_recording
                .as_ref()
                .map(|p| p.display().to_string()),
            playback,
        }
    }
}

/// Where a downloaded log goes: `dest` if it names a file, `dest/<default name>` if it is a
/// directory (or ends with a separator), the default log dir when empty.
pub fn resolve_log_dest(dest: &str, entry: &LogEntry, default_dir: Option<&Path>) -> PathBuf {
    let name = entry.default_file_name();
    let dest = dest.trim();
    if dest.is_empty() {
        return default_dir
            .map(|d| d.join(&name))
            .unwrap_or_else(|| PathBuf::from(&name));
    }
    let p = PathBuf::from(dest);
    if p.is_dir() || dest.ends_with('/') || dest.ends_with('\\') {
        p.join(name)
    } else {
        p
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn log_destination() {
        let e = LogEntry {
            id: 7,
            size: 10,
            time_utc: 0,
        };
        let name = e.default_file_name();
        assert_eq!(
            resolve_log_dest("", &e, Some(Path::new("/logs"))),
            Path::new("/logs").join(&name)
        );
        assert_eq!(resolve_log_dest("", &e, None), PathBuf::from(&name));
        assert_eq!(
            resolve_log_dest("/tmp/x.bin", &e, None),
            PathBuf::from("/tmp/x.bin")
        );
        let dir = std::env::temp_dir();
        assert_eq!(
            resolve_log_dest(dir.to_str().unwrap(), &e, None),
            dir.join(&name)
        );
        assert_eq!(
            resolve_log_dest("some/dir/", &e, None),
            PathBuf::from("some/dir/").join(&name)
        );
    }
}
