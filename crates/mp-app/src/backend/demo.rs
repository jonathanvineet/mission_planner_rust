//! A self-contained backend that fakes a connected ArduCopter so the whole UI can be used and
//! tested without hardware: it flies a mission around ArduPilot's CMAC SITL field, has a full
//! parameter table, runs calibration flows, and periodically loses GPS so the GNSS-denied
//! tooling has something to show.

use super::demo_hw::DemoHw;
use super::demo_params::{demo_params, demo_params_for};
use super::demo_tools::{DemoTools, ToolsCtx};
use super::*;
use crate::gnss_logic::{EstimatorInputs, grade_estimator, grade_gnss};
use crate::{geo, mission};
use crossbeam_channel::{Receiver, Sender, unbounded};
use parking_lot::{Mutex, RwLock};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

pub const HOME_LAT: f64 = -35.363_261_6;
pub const HOME_LON: f64 = 149.165_230_1;
pub const HOME_ALT: f64 = 584.0;
const SERIES_WINDOW_S: f64 = 120.0;
const GPS_LOSS_CYCLE_S: f64 = 150.0;
const GPS_LOSS_START_S: f64 = 70.0;
const GPS_LOSS_LEN_S: f64 = 25.0;

/// Shared state between the UI handle and the worker thread.
struct Shared {
    core: Mutex<DemoCore>,
    snapshot: RwLock<Arc<BackendSnapshot>>,
    params: RwLock<Arc<ParamSet>>,
    events: Mutex<Vec<BackendEvent>>,
    tx: Sender<Command>,
    rx: Receiver<Command>,
    stop: AtomicBool,
}

/// Cloneable handle. Threaded instances step themselves at 20 Hz; manual instances (tests) step
/// when [`DemoBackend::pump`] is called.
#[derive(Clone)]
pub struct DemoBackend {
    shared: Arc<Shared>,
    thread: Option<Arc<Mutex<Option<JoinHandle<()>>>>>,
}

impl DemoBackend {
    fn build() -> Arc<Shared> {
        let (tx, rx) = unbounded();
        let core = DemoCore::new();
        let snap = Arc::new(core.snapshot());
        let params = Arc::new(core.param_set());
        Arc::new(Shared {
            core: Mutex::new(core),
            snapshot: RwLock::new(snap),
            params: RwLock::new(params),
            events: Mutex::new(Vec::new()),
            tx,
            rx,
            stop: AtomicBool::new(false),
        })
    }

    /// Start with a worker thread (normal app use).
    pub fn spawn() -> Self {
        let shared = Self::build();
        let s2 = shared.clone();
        let handle = std::thread::Builder::new()
            .name("demo-backend".into())
            .spawn(move || {
                let mut last = Instant::now();
                while !s2.stop.load(Ordering::Relaxed) {
                    std::thread::sleep(Duration::from_millis(50));
                    let now = Instant::now();
                    let dt = now.duration_since(last).as_secs_f64().min(0.5);
                    last = now;
                    pump_shared(&s2, dt);
                }
            })
            .ok();
        DemoBackend {
            shared,
            thread: Some(Arc::new(Mutex::new(handle))),
        }
    }

    /// No worker thread: call [`Self::pump`] to advance (deterministic tests).
    pub fn manual() -> Self {
        DemoBackend {
            shared: Self::build(),
            thread: None,
        }
    }

    /// Process queued commands and advance the simulation by `dt` seconds.
    pub fn pump(&self, dt: f64) {
        pump_shared(&self.shared, dt);
    }
}

impl Drop for DemoBackend {
    fn drop(&mut self) {
        if let Some(t) = &self.thread {
            if Arc::strong_count(t) == 1 {
                self.shared.stop.store(true, Ordering::Relaxed);
                if let Some(h) = t.lock().take() {
                    let _ = h.join();
                }
            }
        }
    }
}

fn pump_shared(s: &Shared, dt: f64) {
    let mut core = s.core.lock();
    while let Ok(cmd) = s.rx.try_recv() {
        core.handle(cmd);
    }
    core.step(dt);
    *s.snapshot.write() = Arc::new(core.snapshot());
    if core.params_dirty {
        core.params_dirty = false;
        *s.params.write() = Arc::new(core.param_set());
    }
    if !core.events.is_empty() {
        s.events.lock().append(&mut core.events);
    }
}

impl Backend for DemoBackend {
    fn name(&self) -> &str {
        "Demo"
    }
    fn send(&self, cmd: Command) {
        let _ = self.shared.tx.send(cmd);
    }
    fn snapshot(&self) -> Arc<BackendSnapshot> {
        self.shared.snapshot.read().clone()
    }
    fn params(&self) -> Arc<ParamSet> {
        self.shared.params.read().clone()
    }
    fn drain_events(&self) -> Vec<BackendEvent> {
        std::mem::take(&mut *self.shared.events.lock())
    }
    fn terrain_height(&self, lat: f64, lon: f64) -> Option<f64> {
        Some(demo_terrain(lat, lon))
    }
}

/// Synthetic rolling hills around the field (m AMSL).
pub fn demo_terrain(lat: f64, lon: f64) -> f64 {
    let (n, e) = geo::offset_ne(HOME_LAT, HOME_LON, lat, lon);
    HOME_ALT
        + 12.0 * (n / 180.0).sin() * (e / 140.0).cos()
        + 6.0 * (e / 60.0 + 1.0).sin()
        + n.max(0.0) * 0.01
}

/// Built-in demo mission (square with a survey-ish zigzag) around CMAC.
pub fn demo_mission() -> Vec<MissionRow> {
    let pts_ne = [
        (0.0, 0.0, 30.0),
        (120.0, 40.0, 40.0),
        (180.0, 160.0, 50.0),
        (60.0, 250.0, 50.0),
        (-80.0, 200.0, 45.0),
        (-120.0, 60.0, 40.0),
        (-40.0, -60.0, 35.0),
    ];
    let mut rows = Vec::new();
    let mut to = MissionRow::waypoint(0.0, 0.0, 30.0);
    to.command = 22;
    rows.push(to);
    for (n, e, a) in pts_ne.iter().skip(1) {
        let (lat, lon) = geo::from_offset_ne(HOME_LAT, HOME_LON, *n, *e);
        rows.push(MissionRow::waypoint(lat, lon, *a));
    }
    let mut speed = MissionRow::waypoint(0.0, 0.0, 0.0);
    speed.command = 178;
    speed.p1 = 1.0;
    speed.p2 = 8.0;
    speed.p3 = -1.0;
    rows.insert(2, speed);
    let mut rtl = MissionRow::waypoint(0.0, 0.0, 0.0);
    rtl.command = 20;
    rows.push(rtl);
    rows
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum FirmwareJob {
    None,
    Running { started: f64, total: f64 },
}

struct DemoCore {
    t: f64,
    connected: bool,
    connecting_until: Option<f64>,
    link_desc: String,
    sysid: u8,
    packets: u64,
    lost: u64,
    params: Vec<ParamEntry>,
    params_original: Vec<f64>,
    params_gen: u64,
    params_dirty: bool,
    fetching_until: Option<f64>,
    events: Vec<BackendEvent>,
    // vehicle
    vtype: VehicleType,
    armed: bool,
    mode: String,
    pos_ne: (f64, f64),
    alt: f64,
    vel_ne: (f64, f64),
    climb: f64,
    heading: f64,
    roll: f64,
    pitch: f64,
    yaw_rate: f64,
    target: Option<(f64, f64, f64)>,
    local_targets: Vec<[f32; 3]>,
    speed_target: f64,
    mission: [Vec<MissionRow>; 3],
    wp_index: usize,
    home: GeoPoint,
    battery_mah: f64,
    time_in_air: f64,
    servo_override: [Option<u16>; 16],
    relays: [bool; 6],
    messages: Vec<StatusMessage>,
    // gnss-denied
    active_set: u8,
    fallback: FallbackPolicy,
    arm_policy: ArmPolicy,
    fallback_state: String,
    gps_jam_manual: bool,
    spoof_offset: (f64, f64),
    spoof_active: bool,
    vio_loss: bool,
    wind: (f64, f64),
    gust_until: f64,
    vio_drift: (f64, f64),
    gps_lost_prev: bool,
    gps_lost_since: Option<f64>,
    series: EstimatorSeries,
    series_next: f64,
    alerts: Vec<Alert>,
    alert_seq: u64,
    disagreement_alerted: bool,
    hand_test: HandMoveTest,
    hand_test_t0: f64,
    checklist_rerun_until: f64,
    origin_set: bool,
    // calibration
    calib: CalibrationProgress,
    compass_t0: f64,
    esc_t0: Option<f64>,
    motor_test_until: f64,
    firmware: FirmwareJob,
    // sim
    sim: SimStatus,
    scenario_t0: f64,
    // logs / tlog / scripts
    log_download: Option<(u16, f64, String)>,
    tlog: TelemetryLogStatus,
    scripts: Vec<ScriptInfo>,
    rng: u64,
    hw: DemoHw,
    tools: DemoTools,
}

/// Firmware banner and frame string the demo reports for a vehicle type.
fn firmware_for(vt: VehicleType) -> (&'static str, &'static str) {
    match vt {
        VehicleType::Copter => ("ArduCopter V4.6.2 (a1b2c3d4)", "QUAD/X"),
        VehicleType::Heli => ("ArduCopter V4.6.2 heli (a1b2c3d4)", "HELI"),
        VehicleType::Plane => ("ArduPlane V4.6.1 (5e6f7a8b)", "PLANE"),
        VehicleType::QuadPlane => ("ArduPlane V4.6.1 (5e6f7a8b)", "QUADPLANE QUAD/X"),
        VehicleType::Rover => ("ArduRover V4.6.0 (9c0d1e2f)", "ROVER"),
        VehicleType::Sub => ("ArduSub V4.5.3 (3a4b5c6d)", "VECTORED"),
    }
}

impl DemoCore {
    fn new() -> Self {
        let params = demo_params();
        let originals = params.iter().map(|p| p.value).collect();
        let mut c = DemoCore {
            t: 0.0,
            connected: false,
            connecting_until: None,
            link_desc: String::new(),
            sysid: 1,
            packets: 0,
            lost: 0,
            params,
            params_original: originals,
            params_gen: 1,
            params_dirty: true,
            fetching_until: None,
            events: Vec::new(),
            vtype: VehicleType::Copter,
            armed: false,
            mode: "Stabilize".into(),
            pos_ne: (0.0, 0.0),
            alt: 0.0,
            vel_ne: (0.0, 0.0),
            climb: 0.0,
            heading: 0.0,
            roll: 0.0,
            pitch: 0.0,
            yaw_rate: 0.0,
            target: None,
            local_targets: Vec::new(),
            speed_target: 8.0,
            mission: [
                demo_mission(),
                mission::polygon_to_fence(&demo_fence(), true),
                demo_rally(),
            ],
            wp_index: 0,
            home: GeoPoint {
                lat: HOME_LAT,
                lon: HOME_LON,
                alt: HOME_ALT,
            },
            battery_mah: 0.0,
            time_in_air: 0.0,
            servo_override: [None; 16],
            relays: [false; 6],
            messages: Vec::new(),
            active_set: 1,
            fallback: FallbackPolicy::SwitchSource,
            arm_policy: ArmPolicy::RequireGnss,
            fallback_state: "Monitoring".into(),
            gps_jam_manual: false,
            spoof_offset: (0.0, 0.0),
            spoof_active: false,
            vio_loss: false,
            wind: (3.0, 250.0),
            gust_until: 0.0,
            vio_drift: (0.0, 0.0),
            gps_lost_prev: false,
            gps_lost_since: None,
            series: EstimatorSeries::default(),
            series_next: 0.0,
            alerts: Vec::new(),
            alert_seq: 0,
            disagreement_alerted: false,
            hand_test: HandMoveTest::default(),
            hand_test_t0: 0.0,
            checklist_rerun_until: 0.0,
            origin_set: true,
            calib: CalibrationProgress::default(),
            compass_t0: 0.0,
            esc_t0: None,
            motor_test_until: 0.0,
            firmware: FirmwareJob::None,
            sim: SimStatus {
                speed: 1.0,
                ..Default::default()
            },
            scenario_t0: 0.0,
            log_download: None,
            tlog: TelemetryLogStatus::default(),
            scripts: vec![
                ScriptInfo {
                    name: "hello_world.lua".into(),
                    description: "Prints a message every 5 s".into(),
                    running: true,
                },
                ScriptInfo {
                    name: "ekf_source_switch.lua".into(),
                    description: "Switches EKF source set on RC7 / GPS health".into(),
                    running: true,
                },
                ScriptInfo {
                    name: "follow_me.py".into(),
                    description: "GCS-side follow-me using the laptop GPS".into(),
                    running: false,
                },
                ScriptInfo {
                    name: "battery_report.py".into(),
                    description: "Speaks battery voltage every minute".into(),
                    running: false,
                },
            ],
            rng: 0x9E37_79B9_7F4A_7C15,
            hw: DemoHw::new(),
            tools: DemoTools::new(),
        };
        c.calib.compass = (0..3)
            .map(|i| CompassCal {
                id: i,
                name: [
                    "External HMC5883 (I2C)",
                    "Internal ICM20948",
                    "Internal LIS3MDL",
                ][i as usize]
                    .into(),
                progress_pct: 0.0,
                status: CompassCalStatus::NotStarted,
                fitness: 0.0,
                offsets: [0.0; 3],
            })
            .collect();
        c.calib.radio.min = [1500; 16];
        c.calib.radio.max = [1500; 16];
        c
    }

    fn noise(&mut self) -> f64 {
        // xorshift64*
        self.rng ^= self.rng >> 12;
        self.rng ^= self.rng << 25;
        self.rng ^= self.rng >> 27;
        let v = self.rng.wrapping_mul(0x2545_F491_4F6C_DD1D);
        (v >> 11) as f64 / (1u64 << 53) as f64 * 2.0 - 1.0
    }

    fn msg(&mut self, severity: u8, text: impl Into<String>) {
        let m = StatusMessage {
            time_s: self.t,
            severity,
            text: text.into(),
        };
        self.messages.push(m);
        if self.messages.len() > 300 {
            self.messages.remove(0);
        }
    }

    fn toast(&mut self, level: ToastLevel, text: impl Into<String>) {
        self.events.push(BackendEvent::Toast {
            level,
            text: text.into(),
        });
    }

    fn alert(&mut self, level: AlertLevel, source: &str, text: impl Into<String>) {
        self.alert_seq += 1;
        let text = text.into();
        self.alerts.push(Alert {
            id: self.alert_seq,
            time_s: self.t,
            level,
            source: source.into(),
            text: text.clone(),
            acknowledged: false,
        });
        if self.alerts.len() > 500 {
            self.alerts.remove(0);
        }
        let sev = match level {
            AlertLevel::Critical => 2,
            AlertLevel::Warning => 4,
            AlertLevel::Info => 6,
        };
        self.msg(sev, text);
    }

    fn param(&self, name: &str) -> Option<f64> {
        self.params
            .binary_search_by(|e| e.name.as_str().cmp(name))
            .ok()
            .and_then(|i| self.params.get(i))
            .map(|e| e.value)
    }

    fn set_param(&mut self, name: &str, value: f64) -> bool {
        match self.params.binary_search_by(|e| e.name.as_str().cmp(name)) {
            Ok(i) => {
                if let Some(e) = self.params.get_mut(i) {
                    e.value = value;
                }
                self.params_gen += 1;
                self.params_dirty = true;
                true
            }
            Err(_) => false,
        }
    }

    fn param_set(&self) -> ParamSet {
        let fetching = self.fetching_until.is_some();
        let entries = if !self.connected {
            Vec::new()
        } else if let Some(until) = self.fetching_until {
            // show progressive fetch
            let frac = (1.0 - (until - self.t) / 2.0).clamp(0.0, 1.0);
            let n = (self.params.len() as f64 * frac) as usize;
            self.params.iter().take(n).cloned().collect()
        } else {
            self.params.clone()
        };
        ParamSet {
            generation: self.params_gen,
            entries,
            expected: self.params.len(),
            fetching,
        }
    }

    fn source_set(&self, n: u8) -> SourceSet {
        let get = |f: &str| self.param(&format!("EK3_SRC{n}_{f}")).unwrap_or(0.0) as u8;
        let horiz = |v: u8| match v {
            3 => SourceKind::Gps,
            4 => SourceKind::Beacon,
            5 => SourceKind::OpticalFlow,
            6 => SourceKind::ExternalNav,
            7 => SourceKind::WheelEncoder,
            _ => SourceKind::None,
        };
        let vert = |v: u8| match v {
            1 => SourceKind::Baro,
            2 => SourceKind::RangeFinder,
            3 => SourceKind::Gps,
            4 => SourceKind::Beacon,
            6 => SourceKind::ExternalNav,
            _ => SourceKind::None,
        };
        let yaw = match get("YAW") {
            1 => SourceKind::Compass,
            2 => SourceKind::Gps,
            3 => SourceKind::GpsWithCompassFallback,
            6 => SourceKind::ExternalNav,
            8 => SourceKind::Gsf,
            _ => SourceKind::None,
        };
        SourceSet {
            index: n,
            pos_xy: horiz(get("POSXY")),
            vel_xy: horiz(get("VELXY")),
            pos_z: vert(get("POSZ")),
            vel_z: vert(get("VELZ")),
            yaw,
        }
    }

    fn gps_jammed(&self) -> bool {
        if self.gps_jam_manual {
            return true;
        }
        if let Some(sc) = &self.sim.scenario {
            let st = self.t - self.scenario_t0;
            return match sc.as_str() {
                "gps-jam-mid-mission" => (20.0..60.0).contains(&st),
                "indoor-vio-only" => true,
                _ => false,
            };
        }
        // periodic built-in event so the GNSS-denied screen always has something to show
        let c = self.t % GPS_LOSS_CYCLE_S;
        self.armed && (GPS_LOSS_START_S..GPS_LOSS_START_S + GPS_LOSS_LEN_S).contains(&c)
    }

    fn sats(&self) -> u8 {
        if self.gps_jammed() {
            return 0;
        }
        if self.sim.scenario.as_deref() == Some("urban-canyon") {
            return (9.0 + 5.0 * (self.t * 0.21).sin()) as u8;
        }
        (14.0 + 2.0 * (self.t * 0.05).sin()) as u8
    }

    fn vio_tracking(&self) -> bool {
        !self.vio_loss
    }

    fn vio_quality(&self) -> f64 {
        if !self.vio_tracking() {
            return 0.0;
        }
        (82.0 + 10.0 * (self.t * 0.13).sin() - self.groundspeed() * 1.5).clamp(5.0, 100.0)
    }

    fn groundspeed(&self) -> f64 {
        (self.vel_ne.0.powi(2) + self.vel_ne.1.powi(2)).sqrt()
    }

    fn latlon(&self) -> (f64, f64) {
        geo::from_offset_ne(self.home.lat, self.home.lon, self.pos_ne.0, self.pos_ne.1)
    }

    /// Switch the simulated vehicle to another type: new parameter table, mode list, firmware.
    fn set_vehicle_type(&mut self, v: VehicleType) {
        if v == self.vtype {
            return;
        }
        self.vtype = v;
        self.params = demo_params_for(v);
        self.params_original = self.params.iter().map(|p| p.value).collect();
        self.params_gen += 1;
        self.params_dirty = true;
        if self.connected {
            self.fetching_until = Some(self.t + 2.0);
        }
        if !v.modes().iter().any(|m| m.eq_ignore_ascii_case(&self.mode)) {
            self.mode = if v.modes().contains(&"Auto") {
                "Auto".into()
            } else {
                v.modes()
                    .first()
                    .map(|m| (*m).to_owned())
                    .unwrap_or_default()
            };
        }
        self.msg(6, firmware_for(v).0);
    }

    fn handle(&mut self, cmd: Command) {
        if let Some(ev) = self.hw.handle(&cmd, self.t, self.home) {
            self.events.extend(ev);
            return;
        }
        if let Some(ev) = self.tools.handle(&cmd, self.t, self.connected) {
            self.events.extend(ev);
            return;
        }
        match cmd {
            Command::Connect(req) => {
                self.link_desc = req.kind.describe();
                self.connecting_until = Some(self.t + 1.0);
                if let Some(s) = req.target_sysid {
                    self.sysid = s;
                }
                self.msg(6, format!("Connecting {}", self.link_desc));
            }
            Command::Disconnect => {
                self.connected = false;
                self.connecting_until = None;
                self.params_dirty = true;
                self.toast(ToastLevel::Info, "Disconnected");
            }
            Command::RefreshPorts => self.toast(ToastLevel::Info, "Serial ports refreshed"),
            Command::SelectSysid(s) => self.sysid = s,
            Command::SetMode(m) => {
                if !self.connected {
                    return self.not_connected();
                }
                self.set_mode(&m);
            }
            Command::Arm { arm, force } => {
                if !self.connected {
                    return self.not_connected();
                }
                if arm {
                    let gps_ok = self.sats() >= 6;
                    let set = self.source_set(self.active_set);
                    let gnss_free = set.gnss_free();
                    let allowed = force
                        || gps_ok
                        || match self.arm_policy {
                            ArmPolicy::RequireGnss => false,
                            ArmPolicy::AllowGnssFree => gnss_free && self.vio_tracking(),
                            ArmPolicy::WarnOnly => true,
                        };
                    if !allowed {
                        self.msg(3, "PreArm: GPS 1: Bad fix / Need 3D Fix");
                        self.events.push(BackendEvent::CommandResult {
                            what: "Arm".into(),
                            ok: false,
                            text: "PreArm: GPS 1: Bad fix (arm policy requires GNSS)".into(),
                        });
                        return;
                    }
                    self.armed = true;
                    self.msg(6, "Arming motors");
                    self.events.push(BackendEvent::CommandResult {
                        what: "Arm".into(),
                        ok: true,
                        text: "Armed".into(),
                    });
                } else {
                    if self.alt > 1.0 && !force {
                        self.events.push(BackendEvent::CommandResult {
                            what: "Disarm".into(),
                            ok: false,
                            text: "Vehicle is flying; use force disarm".into(),
                        });
                        return;
                    }
                    self.armed = false;
                    self.alt = 0.0;
                    self.msg(6, "Disarming motors");
                    self.events.push(BackendEvent::CommandResult {
                        what: "Disarm".into(),
                        ok: true,
                        text: "Disarmed".into(),
                    });
                }
            }
            Command::Takeoff { alt } => {
                if !self.armed {
                    self.events.push(BackendEvent::CommandResult {
                        what: "Takeoff".into(),
                        ok: false,
                        text: "Arm first".into(),
                    });
                    return;
                }
                self.mode = "Guided".into();
                self.target = Some((self.pos_ne.0, self.pos_ne.1, alt as f64));
                self.msg(6, format!("Takeoff to {alt:.0} m"));
            }
            Command::ReturnToLaunch => self.set_mode("RTL"),
            Command::Land => self.set_mode("Land"),
            Command::FlyTo { lat, lon, alt } => {
                if !self.connected {
                    return self.not_connected();
                }
                let (n, e) = geo::offset_ne(self.home.lat, self.home.lon, lat, lon);
                self.mode = "Guided".into();
                self.target = Some((n, e, alt as f64));
                self.local_targets.clear();
                self.msg(6, format!("Guided to {lat:.6}, {lon:.6} @ {alt:.0} m"));
            }
            Command::SetHome { lat, lon, alt } => {
                // keep the vehicle where it is in the world
                let (vlat, vlon) = self.latlon();
                self.home = GeoPoint { lat, lon, alt };
                self.pos_ne = geo::offset_ne(lat, lon, vlat, vlon);
                self.msg(6, "Home position set");
                self.toast(ToastLevel::Success, "Home set");
            }
            Command::SetHomeHere => {
                let (lat, lon) = self.latlon();
                self.handle(Command::SetHome {
                    lat,
                    lon,
                    alt: self.home.alt + self.alt,
                });
            }
            Command::SetCurrentWaypoint(i) => {
                self.wp_index = i as usize;
                self.msg(6, format!("Mission: {i} WP"));
            }
            Command::RestartMission => {
                self.wp_index = 1;
                self.set_mode("Auto");
            }
            Command::ChangeAltitude(a) => {
                if let Some(t) = self.target.as_mut() {
                    t.2 = a as f64;
                } else {
                    self.target = Some((self.pos_ne.0, self.pos_ne.1, a as f64));
                }
                self.msg(6, format!("Changing altitude to {a:.0} m"));
            }
            Command::ChangeSpeed(s) => {
                self.speed_target = s.clamp(0.5, 25.0) as f64;
                self.msg(6, format!("Changing speed to {s:.1} m/s"));
            }
            Command::SetServo { channel, pwm } => {
                if let Some(s) = self
                    .servo_override
                    .get_mut(channel.saturating_sub(1) as usize)
                {
                    *s = Some(pwm);
                }
            }
            Command::SetRelay { relay, on } => {
                if let Some(r) = self.relays.get_mut(relay as usize) {
                    *r = on;
                }
            }
            Command::Reboot => {
                self.armed = false;
                self.alt = 0.0;
                self.msg(5, "Rebooting autopilot");
                self.toast(ToastLevel::Info, "Reboot requested");
            }
            Command::ReadMission(kind) => {
                if !self.connected {
                    return self.not_connected();
                }
                let rows = self.mission[kind_idx(kind)].clone();
                self.events.push(BackendEvent::MissionDownloaded {
                    kind,
                    rows,
                    home: Some(self.home),
                });
            }
            Command::WriteMission { kind, rows } => {
                if !self.connected {
                    return self.not_connected();
                }
                let count = rows.len();
                self.mission[kind_idx(kind)] = rows;
                if kind == MissionKind::Fence {
                    self.set_param("FENCE_TOTAL", count as f64);
                }
                self.events
                    .push(BackendEvent::MissionUploaded { kind, count });
                self.msg(
                    6,
                    format!("{} upload complete ({count} items)", kind.label()),
                );
            }
            Command::RefreshParams => {
                if !self.connected {
                    return self.not_connected();
                }
                self.fetching_until = Some(self.t + 2.0);
                self.params_dirty = true;
            }
            Command::SetParam { name, value } => {
                let ok = self.set_param(&name, value);
                if ok && name.starts_with("EK3_SRC") {
                    self.msg(6, format!("{name} set to {value}"));
                }
                self.events.push(BackendEvent::ParamWritten { name, ok });
            }
            Command::ResetParamsToDefault => {
                // parameters without metadata defaults go back to the values the vehicle booted with
                let defaults: Vec<(String, f64)> = self
                    .params
                    .iter()
                    .zip(&self.params_original)
                    .map(|(p, o)| (p.name.clone(), p.meta.default.unwrap_or(*o)))
                    .collect();
                for (n, v) in defaults {
                    self.set_param(&n, v);
                }
                self.toast(
                    ToastLevel::Warning,
                    "Parameters reset to defaults; reboot required",
                );
            }
            Command::InstallFirmware(opt) => {
                self.firmware = FirmwareJob::Running {
                    started: self.t,
                    total: 8.0,
                };
                self.msg(
                    6,
                    format!("Installing {} {} ({})", opt.vehicle, opt.version, opt.frame),
                );
            }
            Command::AccelCalStart => {
                self.calib.accel = AccelCal {
                    active: true,
                    waiting_for: Some(AccelPosition::Level),
                    completed: vec![],
                    message: AccelPosition::Level.instruction().into(),
                };
            }
            Command::AccelCalNext => {
                if let Some(cur) = self.calib.accel.waiting_for {
                    self.calib.accel.completed.push(cur);
                    let idx = AccelPosition::ALL
                        .iter()
                        .position(|p| *p == cur)
                        .unwrap_or(0);
                    match AccelPosition::ALL.get(idx + 1) {
                        Some(next) => {
                            self.calib.accel.waiting_for = Some(*next);
                            self.calib.accel.message = next.instruction().into();
                        }
                        None => {
                            self.calib.accel.waiting_for = None;
                            self.calib.accel.active = false;
                            self.calib.accel.message = "Calibration successful".into();
                            self.msg(6, "Accelerometer calibration successful");
                            self.toast(ToastLevel::Success, "Accel calibration successful");
                        }
                    }
                }
            }
            Command::AccelCalLevelOnly => {
                self.calib.level_message = "Level calibration complete (trims updated)".into();
                self.set_param("INS_ACCOFFS_X", 0.0);
                self.toast(ToastLevel::Success, "Level calibration done");
            }
            Command::CompassCalStart => {
                self.calib.compass_active = true;
                self.compass_t0 = self.t;
                for c in &mut self.calib.compass {
                    c.status = CompassCalStatus::Running;
                    c.progress_pct = 0.0;
                }
            }
            Command::CompassCalAccept => {
                let offs: Vec<(u8, [f32; 3])> = self
                    .calib
                    .compass
                    .iter()
                    .filter(|c| c.status == CompassCalStatus::Success)
                    .map(|c| (c.id, c.offsets))
                    .collect();
                for (id, o) in offs {
                    let suffix = if id == 0 {
                        String::new()
                    } else {
                        (id + 1).to_string()
                    };
                    for (ax, v) in ["X", "Y", "Z"].iter().zip(o) {
                        self.set_param(&format!("COMPASS_OFS{suffix}_{ax}"), v as f64);
                    }
                }
                self.calib.compass_active = false;
                self.toast(
                    ToastLevel::Success,
                    "Compass offsets saved. Reboot the autopilot.",
                );
            }
            Command::CompassCalCancel => {
                self.calib.compass_active = false;
                for c in &mut self.calib.compass {
                    c.status = CompassCalStatus::NotStarted;
                    c.progress_pct = 0.0;
                }
            }
            Command::RadioCalStart => {
                self.calib.radio.active = true;
                self.calib.radio.min = [2200; 16];
                self.calib.radio.max = [800; 16];
            }
            Command::RadioCalFinish => {
                self.calib.radio.active = false;
                let (mins, maxs) = (self.calib.radio.min, self.calib.radio.max);
                for i in 0..8 {
                    if maxs[i] > mins[i] {
                        self.set_param(&format!("RC{}_MIN", i + 1), mins[i] as f64);
                        self.set_param(&format!("RC{}_MAX", i + 1), maxs[i] as f64);
                    }
                }
                self.toast(ToastLevel::Success, "Radio calibration saved");
            }
            Command::EscCalStart => {
                self.esc_t0 = Some(self.t);
            }
            Command::MotorTest {
                motor,
                throttle_pct,
                duration_s,
                count,
            } => {
                if self.armed {
                    return self.toast(ToastLevel::Error, "Motor test refused: vehicle is armed");
                }
                let n = count.max(1);
                self.motor_test_until = self.t + duration_s as f64 * n as f64;
                let first = crate::frames::test_letter(motor);
                self.calib.motor_test_message = if n > 1 {
                    format!(
                        "Motors {first}..{} in sequence at {throttle_pct:.0}%, {duration_s:.1}s each",
                        crate::frames::test_letter(motor + n - 1)
                    )
                } else {
                    format!("Motor {first} spinning at {throttle_pct:.0}% for {duration_s:.1}s")
                };
            }
            Command::MotorTestStopAll => {
                self.motor_test_until = self.t;
                self.calib.motor_test_message = "All motors stopped".into();
            }
            Command::GazeboStart { .. } | Command::GazeboStop => {
                self.toast(ToastLevel::Info, "Gazebo requires the live backend");
            }
            Command::RosStart { .. } | Command::RosStop => {
                self.toast(ToastLevel::Info, "ROS 2 requires the live backend");
            }
            Command::SimStart(v) => {
                self.sim.running = true;
                self.sim.vehicle_type = v;
                self.set_vehicle_type(v);
                self.sim.sim_time_s = 0.0;
                if !self.connected {
                    self.link_desc = "SIM (built-in)".into();
                    self.connecting_until = Some(self.t + 0.5);
                }
                self.msg(6, format!("Simulator started: {}", v.label()));
            }
            Command::SimStop => {
                self.sim.running = false;
                self.sim.scenario = None;
                self.msg(6, "Simulator stopped");
            }
            Command::SimScenario(name) => {
                self.scenario_t0 = self.t;
                self.spoof_active = name == "slow-spoof-drift";
                self.spoof_offset = (0.0, 0.0);
                if name == "indoor-vio-only" {
                    self.active_set = 2;
                    self.arm_policy = ArmPolicy::AllowGnssFree;
                }
                if name == "gps-jam-mid-mission" {
                    self.armed = true;
                    self.set_mode("Auto");
                }
                self.msg(6, format!("Scenario: {name}"));
                self.sim.scenario = Some(name);
            }
            Command::SimInject(inj) => {
                match inj {
                    Injection::JamGps => self.gps_jam_manual = !self.gps_jam_manual,
                    Injection::SpoofGps => {
                        self.spoof_active = !self.spoof_active;
                        self.spoof_offset = (0.0, 0.0);
                    }
                    Injection::VioLoss => self.vio_loss = !self.vio_loss,
                    Injection::Wind => self.gust_until = self.t + 15.0,
                    Injection::ClearAll => {
                        self.gps_jam_manual = false;
                        self.spoof_active = false;
                        self.vio_loss = false;
                        self.gust_until = 0.0;
                        self.sim.scenario = None;
                    }
                }
                self.msg(6, format!("Injection: {}", inj.label()));
            }
            Command::SimSpeed(s) => self.sim.speed = s.clamp(0.1, 10.0),
            Command::SetSourceSet(n) => {
                let n = n.clamp(1, 3);
                self.active_set = n;
                self.msg(6, format!("EKF3 IMU0 using source set {n}"));
                self.events.push(BackendEvent::CommandResult {
                    what: "Source set".into(),
                    ok: true,
                    text: format!("MAV_CMD_SET_EKF_SOURCE_SET {n} accepted"),
                });
            }
            Command::ApplyFix(fix) => {
                for (n, v) in &fix.params {
                    self.set_param(n, *v);
                }
                if fix.id == "origin" {
                    self.origin_set = true;
                }
                self.toast(ToastLevel::Success, format!("Applied: {}", fix.description));
            }
            Command::RerunChecklist => self.checklist_rerun_until = self.t + 1.5,
            Command::HandTestStart => {
                self.hand_test = HandMoveTest {
                    state: HandTestState::WaitingMove { step: 0 },
                    instruction: hand_instruction(0).into(),
                    measured: [0.0; 3],
                    log: vec![],
                };
                self.hand_test_t0 = self.t;
            }
            Command::HandTestNext => {
                if let HandTestState::WaitingMove { step } = self.hand_test.state {
                    let m = self.hand_test.measured;
                    let (axis, expect) = hand_expect(step);
                    let along = m[axis] * expect;
                    let ortho: f32 = (0..3).filter(|i| *i != axis).map(|i| m[i].abs()).sum();
                    let ok = along > 0.6 && ortho < 0.4;
                    self.hand_test.log.push(format!(
                        "Step {}: measured N {:+.2} E {:+.2} D {:+.2} → {}",
                        step + 1,
                        m[0],
                        m[1],
                        m[2],
                        if ok {
                            "OK"
                        } else {
                            "WRONG AXIS / SIGN (check VISO_ORIENT and NED/ENU conversion)"
                        }
                    ));
                    if !ok {
                        self.hand_test.state = HandTestState::Failed;
                        self.hand_test.instruction = "Test failed — see log".into();
                    } else if step >= 2 {
                        self.hand_test.state = HandTestState::Passed;
                        self.hand_test.instruction =
                            "All axes agree with the expected NED directions".into();
                    } else {
                        self.hand_test.state = HandTestState::WaitingMove { step: step + 1 };
                        self.hand_test.instruction = hand_instruction(step + 1).into();
                        self.hand_test.measured = [0.0; 3];
                        self.hand_test_t0 = self.t;
                    }
                }
            }
            Command::GuidedLocalTargets(t) => {
                if !self.connected {
                    return self.not_connected();
                }
                self.mode = "Guided".into();
                self.msg(6, format!("Guided local path with {} targets", t.len()));
                self.local_targets = t;
                self.target = None;
            }
            Command::SetFallbackPolicy(p) => self.fallback = p,
            Command::SetArmPolicy(p) => self.arm_policy = p,
            Command::AcknowledgeAlert(id) => {
                if let Some(a) = self.alerts.iter_mut().find(|a| a.id == id) {
                    a.acknowledged = true;
                }
            }
            Command::ClearAlerts => self.alerts.clear(),
            Command::ListLogs => self.toast(ToastLevel::Info, "Log list received (5 logs)"),
            Command::DownloadLog { id, dest } => self.log_download = Some((id, self.t, dest)),
            Command::OpenLog(path) => {
                let data = load_log(&path);
                self.events.push(BackendEvent::LogOpened(Arc::new(data)));
            }
            Command::StartTlogRecording => {
                let name = format!("{}.tlog", 20_261_224_000_000u64 + self.t as u64);
                self.tlog.recording = Some(name.clone());
                self.toast(ToastLevel::Info, format!("Recording telemetry to {name}"));
            }
            Command::StopTlogRecording => self.tlog.recording = None,
            Command::PlayTlog { path, speed } => {
                self.tlog.playback = Some(TlogPlayback {
                    path,
                    position_s: 0.0,
                    length_s: 600.0,
                    speed,
                    paused: false,
                });
            }
            Command::PauseTlog(p) => {
                if let Some(pb) = self.tlog.playback.as_mut() {
                    pb.paused = p;
                }
            }
            Command::StopTlog => self.tlog.playback = None,
            Command::RefreshScripts => self.toast(ToastLevel::Info, "Script list refreshed"),
            Command::RunScript(n) => {
                if let Some(s) = self.scripts.iter_mut().find(|s| s.name == n) {
                    s.running = true;
                }
                self.msg(6, format!("Script started: {n}"));
            }
            Command::StopScript(n) => {
                if let Some(s) = self.scripts.iter_mut().find(|s| s.name == n) {
                    s.running = false;
                }
            }
            Command::UploadScript(path) => {
                if !self.connected {
                    return self.not_connected();
                }
                let name = std::path::Path::new(&path)
                    .file_name()
                    .map(|n| n.to_string_lossy().into_owned())
                    .unwrap_or_default();
                if !name.to_ascii_lowercase().ends_with(".lua") {
                    self.events.push(BackendEvent::CommandResult {
                        what: "Upload script".into(),
                        ok: false,
                        text: format!("{name}: not a .lua file"),
                    });
                    return;
                }
                self.scripts.retain(|s| s.name != name);
                self.scripts.push(ScriptInfo {
                    name: name.clone(),
                    description: "Uploaded to /APM/scripts (CRC verified)".into(),
                    running: false,
                });
                self.events.push(BackendEvent::CommandResult {
                    what: "Upload script".into(),
                    ok: true,
                    text: format!("{name} → /APM/scripts; restart scripting to run it"),
                });
            }
            Command::DeleteScript(n) => {
                let before = self.scripts.len();
                self.scripts.retain(|s| s.name != n);
                let ok = self.scripts.len() < before;
                self.events.push(BackendEvent::CommandResult {
                    what: "Delete script".into(),
                    ok,
                    text: if ok {
                        format!("Deleted /APM/scripts/{n}")
                    } else {
                        format!("{n} not found")
                    },
                });
            }
            Command::RestartScripting => {
                if !self.connected {
                    return self.not_connected();
                }
                for s in self.scripts.iter_mut().filter(|s| s.name.ends_with(".lua")) {
                    s.running = true;
                }
                self.msg(6, "Scripting: restarted");
                self.events.push(BackendEvent::CommandResult {
                    what: "Restart scripting".into(),
                    ok: true,
                    text: "MAV_CMD_SCRIPTING restart accepted".into(),
                });
            }
            // peripheral commands are consumed by DemoHw::handle above
            other => log::debug!("demo: unhandled {other:?}"),
        }
    }

    fn not_connected(&mut self) {
        self.toast(ToastLevel::Warning, "Not connected");
    }

    fn set_mode(&mut self, m: &str) {
        if !self.vtype.modes().iter().any(|x| x.eq_ignore_ascii_case(m)) {
            self.events.push(BackendEvent::CommandResult {
                what: "Mode".into(),
                ok: false,
                text: format!("Unknown mode {m}"),
            });
            return;
        }
        self.mode = m.to_owned();
        if m == "Auto" && self.wp_index == 0 {
            self.wp_index = 1;
        }
        if m == "Loiter" || m == "Brake" || m == "PosHold" {
            self.target = Some((self.pos_ne.0, self.pos_ne.1, self.alt));
        }
        self.msg(6, format!("Mode {m}"));
    }

    fn step(&mut self, dt_real: f64) {
        let dt = dt_real
            * if self.sim.running {
                self.sim.speed as f64
            } else {
                1.0
            };
        self.t += dt;
        if self.sim.running {
            self.sim.sim_time_s += dt;
        }
        {
            let (lat, lon) = self.latlon();
            let pos = (lat, lon, self.home.alt + self.alt);
            let mut ev = Vec::new();
            self.hw.tick(self.t, dt, pos, self.home, &mut ev);
            let ctx = self.tools_ctx();
            self.tools.tick(self.t, dt, &ctx, &mut ev);
            self.events.extend(ev);
        }
        if let Some(u) = self.connecting_until {
            if self.t >= u {
                self.connecting_until = None;
                self.connected = true;
                self.fetching_until = Some(self.t + 2.0);
                self.params_dirty = true;
                self.msg(6, firmware_for(self.vtype).0);
                self.msg(6, "ChibiOS: 1c3ba8d2");
                self.msg(6, "CubeOrange 003A0028 3138510E 37363839");
                self.msg(6, format!("Frame: {}", firmware_for(self.vtype).1));
                self.msg(6, "EKF3 IMU0 is using GPS");
                self.toast(
                    ToastLevel::Success,
                    format!("Connected: {}", self.link_desc),
                );
                // start flying the demo mission like a vehicle someone else launched
                self.armed = true;
                self.mode = "Auto".into();
                self.wp_index = 1;
            }
        }
        if let Some(u) = self.fetching_until {
            self.params_dirty = true;
            if self.t >= u {
                self.fetching_until = None;
                self.toast(
                    ToastLevel::Success,
                    format!("Received {} parameters", self.params.len()),
                );
            }
        }
        if !self.connected {
            return;
        }
        self.packets += (dt * 120.0) as u64 + 1;
        if self.noise() > 0.97 {
            self.lost += 1;
        }
        self.fly(dt);
        self.gnss_step(dt);
        self.calib_step();
        if let Some((id, t0, dest)) = self.log_download.clone() {
            if self.t - t0 > 3.0 {
                self.log_download = None;
                let text = synth_text_log(id);
                let ok = std::fs::write(&dest, text).is_ok();
                if ok {
                    self.events
                        .push(BackendEvent::LogDownloaded { id, path: dest });
                } else {
                    self.toast(ToastLevel::Error, format!("Could not write {dest}"));
                }
            }
        }
        if let FirmwareJob::Running { started, total } = self.firmware {
            if self.t - started >= total {
                self.firmware = FirmwareJob::None;
                self.toast(
                    ToastLevel::Success,
                    "Firmware upload complete; vehicle rebooting",
                );
            }
        }
        if let Some(pb) = self.tlog.playback.as_mut() {
            if !pb.paused {
                pb.position_s = (pb.position_s + dt * pb.speed as f64).min(pb.length_s);
            }
        }
        if (self.t % 20.0) < dt && self.scripts.first().is_some_and(|s| s.running) {
            self.msg(6, "hello_world.lua: Hello from Lua");
        }
    }

    fn fly(&mut self, dt: f64) {
        let gust = if self.t < self.gust_until { 12.0 } else { 0.0 };
        let wind_speed = self.wind.0 + gust + 0.5 * (self.t * 0.3).sin();
        self.wind.1 = 250.0 + 15.0 * (self.t * 0.02).sin();
        let _ = wind_speed;
        let mut desired_vel = (0.0, 0.0);
        let mut desired_alt = self.alt;
        if self.armed {
            match self.mode.as_str() {
                "Auto" => {
                    let rows = self.mission[0].clone();
                    // skip non-nav items
                    while let Some(r) = rows.get(self.wp_index) {
                        if crate::mavcmd::is_nav_with_location(r.command) || r.command == 20 {
                            break;
                        }
                        if r.command == 178 && r.p2 > 0.0 {
                            self.speed_target = r.p2 as f64;
                        }
                        self.wp_index += 1;
                    }
                    match rows.get(self.wp_index) {
                        Some(r) if r.command == 20 => self.mode = "RTL".into(),
                        Some(r) => {
                            let (tn, te) = if r.command == 22 || (r.lat == 0.0 && r.lon == 0.0) {
                                self.pos_ne
                            } else {
                                geo::offset_ne(self.home.lat, self.home.lon, r.lat, r.lon)
                            };
                            desired_alt = r.alt as f64;
                            let (vn, ve, dist) = toward(self.pos_ne, (tn, te), self.speed_target);
                            desired_vel = (vn, ve);
                            if dist < 2.0 && (self.alt - desired_alt).abs() < 1.5 {
                                self.wp_index += 1;
                                self.msg(6, format!("Reached command #{}", self.wp_index - 1));
                            }
                        }
                        None => {
                            self.wp_index = 1; // loop forever for the demo
                        }
                    }
                }
                "Guided" => {
                    if let Some((tn, te, ta)) = self.target {
                        let (vn, ve, _) = toward(self.pos_ne, (tn, te), self.speed_target);
                        desired_vel = (vn, ve);
                        desired_alt = ta;
                    } else if let Some(first) = self.local_targets.first().copied() {
                        let (vn, ve, dist) =
                            toward(self.pos_ne, (first[0] as f64, first[1] as f64), 2.0);
                        desired_vel = (vn, ve);
                        desired_alt = -first[2] as f64;
                        if dist < 0.5 {
                            self.local_targets.remove(0);
                        }
                    }
                }
                "RTL" | "Smart_RTL" => {
                    let rtl_alt = self.param("RTL_ALT").unwrap_or(1500.0) / 100.0;
                    let (vn, ve, dist) = toward(self.pos_ne, (0.0, 0.0), self.speed_target);
                    if self.alt < rtl_alt - 1.0 && dist > 3.0 {
                        desired_alt = rtl_alt;
                    } else {
                        desired_vel = (vn, ve);
                        desired_alt = if dist < 2.0 {
                            0.0
                        } else {
                            self.alt.max(rtl_alt)
                        };
                    }
                }
                "Land" => desired_alt = 0.0,
                "Loiter" | "PosHold" | "Brake" | "AltHold" => {
                    if let Some((tn, te, ta)) = self.target {
                        let (vn, ve, _) = toward(self.pos_ne, (tn, te), 3.0);
                        desired_vel = (vn, ve);
                        desired_alt = ta;
                    }
                }
                "Circle" => {
                    let r = self.param("CIRCLE_RADIUS").unwrap_or(1000.0) / 100.0;
                    let ang = self.t * 0.2;
                    let (tn, te) = (r * ang.cos(), r * ang.sin());
                    let (vn, ve, _) = toward(self.pos_ne, (tn, te), 5.0);
                    desired_vel = (vn, ve);
                }
                _ => {}
            }
        }
        // first-order response
        let k = (dt * 1.5).min(1.0);
        let prev = self.vel_ne;
        self.vel_ne.0 += (desired_vel.0 - self.vel_ne.0) * k;
        self.vel_ne.1 += (desired_vel.1 - self.vel_ne.1) * k;
        let climb_target = ((desired_alt - self.alt) * 0.8).clamp(-1.5, 2.5);
        self.climb += (climb_target - self.climb) * k;
        if !self.armed {
            self.climb = 0.0;
            self.vel_ne = (0.0, 0.0);
        }
        self.pos_ne.0 += self.vel_ne.0 * dt;
        self.pos_ne.1 += self.vel_ne.1 * dt;
        self.alt = (self.alt + self.climb * dt).max(0.0);
        if self.armed
            && self.alt <= 0.05
            && matches!(self.mode.as_str(), "Land" | "RTL")
            && self.groundspeed() < 0.5
            && desired_alt <= 0.0
        {
            self.armed = false;
            self.msg(6, "Land complete, disarming");
            self.mode = "Loiter".into();
            // re-launch after a while so the demo keeps moving
            self.events.push(BackendEvent::Toast {
                level: ToastLevel::Info,
                text: "Demo vehicle landed".into(),
            });
        }
        if !self.armed && self.connected && self.mode == "Loiter" && self.noise() > 0.995 {
            self.armed = true;
            self.mode = "Auto".into();
            self.wp_index = 1;
        }
        let gs = self.groundspeed();
        if gs > 0.3 {
            let h = self.vel_ne.1.atan2(self.vel_ne.0).to_degrees();
            let dh = crate::units::wrap_180(h - self.heading);
            self.yaw_rate = dh.clamp(-90.0, 90.0);
            self.heading = crate::units::wrap_360(self.heading + dh * (dt * 2.0).min(1.0));
        }
        let acc_n = (self.vel_ne.0 - prev.0) / dt.max(1e-3);
        let acc_e = (self.vel_ne.1 - prev.1) / dt.max(1e-3);
        let hr = self.heading.to_radians();
        let fwd = acc_n * hr.cos() + acc_e * hr.sin();
        let right = -acc_n * hr.sin() + acc_e * hr.cos();
        let n1 = self.noise();
        let n2 = self.noise();
        self.pitch += ((-fwd / 9.81).atan() - self.pitch) * k + n1 * 0.004;
        self.roll += ((right / 9.81).atan() + gs * self.yaw_rate.to_radians() / 9.81 - self.roll)
            * k
            + n2 * 0.004;
        if self.armed && self.alt > 0.2 {
            self.time_in_air += dt;
        }
        let current = if self.armed {
            14.0 + gs * 1.2 + self.climb.max(0.0) * 3.0
        } else {
            0.4
        };
        self.battery_mah += current * dt / 3.6;
        // radio sticks animate while radio cal runs
        if self.calib.radio.active {
            let rc = self.rc_in();
            for i in 0..16 {
                self.calib.radio.min[i] = self.calib.radio.min[i].min(rc[i]);
                self.calib.radio.max[i] = self.calib.radio.max[i].max(rc[i]);
            }
        }
    }

    fn rc_in(&self) -> [u16; 16] {
        let mut rc = [1500u16; 16];
        let amp = if self.calib.radio.active { 420.0 } else { 40.0 };
        for (i, v) in rc.iter_mut().enumerate().take(8) {
            *v = (1500.0 + amp * (self.t * (0.7 + i as f64 * 0.23)).sin()) as u16;
        }
        rc[2] = if self.calib.radio.active {
            rc[2]
        } else if self.armed {
            1550
        } else {
            1000
        };
        // flight mode switch on ch5 cycles slowly through positions
        let slot = ((self.t / 15.0) as usize) % 6;
        rc[4] = [1165, 1295, 1425, 1555, 1685, 1815][slot];
        rc
    }

    fn servo_out(&self) -> [u16; 16] {
        let mut s = [0u16; 16];
        let base = if self.armed {
            1450.0 + self.climb * 40.0
        } else {
            1000.0
        };
        for (i, v) in s.iter_mut().enumerate().take(4) {
            let mix = match i {
                0 => -self.roll + self.pitch,
                1 => self.roll - self.pitch,
                2 => self.roll + self.pitch,
                _ => -self.roll - self.pitch,
            };
            *v = (base + mix * 300.0).clamp(1000.0, 2000.0) as u16;
        }
        if self.t < self.motor_test_until {
            s[0] = 1300;
        }
        for (i, o) in self.servo_override.iter().enumerate() {
            if let Some(pwm) = o {
                s[i] = *pwm;
            }
        }
        s
    }

    fn gnss_step(&mut self, dt: f64) {
        let jammed = self.gps_jammed();
        if self.spoof_active || self.sim.scenario.as_deref() == Some("slow-spoof-drift") {
            self.spoof_offset.1 += 0.5 * dt;
        } else {
            self.spoof_offset = (self.spoof_offset.0 * 0.95, self.spoof_offset.1 * 0.95);
        }
        // VIO drift grows slowly, faster with low quality; reset when GPS is good and in use
        let q = self.vio_quality();
        let drift_rate = 0.01 + (100.0 - q) * 0.0006;
        let n1 = self.noise();
        let n2 = self.noise();
        self.vio_drift.0 += n1 * drift_rate * dt * 5.0;
        self.vio_drift.1 += (n2 * 0.5 + 0.2) * drift_rate * dt * 2.0;
        // degradation detector
        if jammed && !self.gps_lost_prev {
            self.gps_lost_since = Some(self.t);
            self.alert(
                AlertLevel::Critical,
                "GPS",
                "GPS lost: satellites 0, no fix (jamming suspected)",
            );
        }
        if !jammed && self.gps_lost_prev {
            self.gps_lost_since = None;
            self.alert(AlertLevel::Info, "GPS", "GPS recovered: 3D fix");
            self.fallback_state = "Monitoring".into();
            if self.fallback == FallbackPolicy::SwitchSource
                && self.active_set != 1
                && self.sim.scenario.as_deref() != Some("indoor-vio-only")
            {
                self.active_set = 1;
                self.alert(
                    AlertLevel::Info,
                    "Fallback",
                    "Switched back to source set 1 (GPS)",
                );
            }
        }
        self.gps_lost_prev = jammed;
        if let Some(since) = self.gps_lost_since {
            if self.t - since > 2.0 && self.fallback_state == "Monitoring" {
                match self.fallback {
                    FallbackPolicy::Hold => {
                        self.fallback_state = "Holding position".into();
                        if self.armed {
                            self.target = Some((self.pos_ne.0, self.pos_ne.1, self.alt));
                            self.mode = "Loiter".into();
                        }
                    }
                    FallbackPolicy::Land => {
                        self.fallback_state = "Landing".into();
                        if self.armed {
                            self.mode = "Land".into();
                        }
                    }
                    FallbackPolicy::Retrace => {
                        self.fallback_state = "Retracing path home".into();
                        if self.armed {
                            self.mode = "Smart_RTL".into();
                        }
                    }
                    FallbackPolicy::SwitchSource => {
                        self.fallback_state = "Switched to source set 2 (VIO)".into();
                        self.active_set = 2;
                    }
                }
                let st = self.fallback_state.clone();
                self.alert(
                    AlertLevel::Warning,
                    "Fallback",
                    format!("Fallback executed: {st}"),
                );
            }
        }
        let dis = (self.spoof_offset.0.powi(2) + self.spoof_offset.1.powi(2)).sqrt()
            + (self.vio_drift.0.powi(2) + self.vio_drift.1.powi(2)).sqrt() * 0.2;
        if dis > 5.0 && !self.disagreement_alerted {
            self.disagreement_alerted = true;
            self.alert(
                AlertLevel::Warning,
                "Spoof detector",
                format!("GPS and VIO disagree by {dis:.1} m (possible spoofing)"),
            );
        }
        if dis < 2.0 {
            self.disagreement_alerted = false;
        }
        if self.vio_loss && self.active_set == 2 && (self.t % 10.0) < dt {
            self.alert(
                AlertLevel::Critical,
                "VIO",
                "VIO tracking lost while external nav is the active source",
            );
        }
        // hand test: simulate the operator moving the vehicle by hand along the requested axis
        if let HandTestState::WaitingMove { step } = self.hand_test.state {
            let (axis, sign) = hand_expect(step);
            let prog = ((self.t - self.hand_test_t0) / 3.0).clamp(0.0, 1.0) as f32;
            let mut m = [0.0f32; 3];
            m[axis] = sign * prog;
            let n = self.noise() as f32 * 0.03;
            m[(axis + 1) % 3] = n;
            self.hand_test.measured = m;
        }
        // series at 5 Hz
        if self.t >= self.series_next {
            self.series_next = self.t + 0.2;
            let snap_ekf = self.ekf();
            let vio = self.vio();
            let tt = self.t;
            let gps_innov = if jammed {
                0.0
            } else {
                0.3 + 0.2 * self.noise().abs() + (self.spoof_offset.1 * 0.3)
            };
            let vio_innov = if vio.tracking {
                0.15 + 0.1 * self.noise().abs() + vio.drift_m as f64 * 0.05
            } else {
                0.0
            };
            let sats = self.sats() as f64;
            let s = &mut self.series;
            push(&mut s.vel_var, tt, snap_ekf.velocity_variance as f64);
            push(&mut s.pos_var, tt, snap_ekf.pos_horiz_variance as f64);
            push(&mut s.hgt_var, tt, snap_ekf.pos_vert_variance as f64);
            push(&mut s.mag_var, tt, snap_ekf.compass_variance as f64);
            push(&mut s.gps_innov, tt, gps_innov);
            push(&mut s.vio_innov, tt, vio_innov);
            push(&mut s.vio_quality, tt, vio.quality_pct as f64);
            push(&mut s.features, tt, vio.features as f64);
            push(&mut s.vio_rate, tt, vio.rate_hz as f64);
            push(&mut s.latency, tt, vio.latency_ms as f64);
            push(&mut s.drift, tt, vio.drift_m as f64);
            push(&mut s.satellites, tt, sats);
        }
    }

    fn calib_step(&mut self) {
        if self.calib.compass_active {
            let el = self.t - self.compass_t0;
            for (i, c) in self.calib.compass.iter_mut().enumerate() {
                if c.status != CompassCalStatus::Running {
                    continue;
                }
                let rate = [9.0, 7.5, 6.0][i % 3];
                c.progress_pct = (el * rate).min(100.0) as f32;
                if c.progress_pct >= 100.0 {
                    c.status = if i == 2 {
                        CompassCalStatus::Failed
                    } else {
                        CompassCalStatus::Success
                    };
                    c.fitness = [4.2, 7.9, 41.0][i % 3];
                    c.offsets = [
                        [-31.0, 18.0, -44.0],
                        [102.0, -57.0, 12.0],
                        [400.0, 380.0, -390.0],
                    ][i % 3];
                }
            }
        }
        if let Some(t0) = self.esc_t0 {
            let el = self.t - t0;
            self.calib.esc_message = if el < 2.0 {
                "ESC calibration armed. Disconnect battery, then reconnect.".into()
            } else if el < 5.0 {
                "Waiting for ESCs to beep (max throttle)…".into()
            } else if el < 8.0 {
                "Throttle to minimum. ESCs should play a long beep.".into()
            } else {
                self.esc_t0 = None;
                "ESC calibration complete. Reboot the vehicle.".into()
            };
        }
        if self.t > self.motor_test_until
            && !self.calib.motor_test_message.is_empty()
            && !self.calib.motor_test_message.ends_with("done")
        {
            self.calib.motor_test_message.push_str(" — done");
        }
    }

    fn ekf(&self) -> EkfInfo {
        let set = self.source_set(self.active_set);
        let jammed = self.gps_jammed();
        let uses_gps = !set.gnss_free();
        let mut pos = 0.08 + 0.03 * (self.t * 0.4).sin().abs();
        let mut vel = 0.06 + 0.02 * (self.t * 0.3).cos().abs();
        if uses_gps && jammed {
            let since = self.gps_lost_since.map(|s| self.t - s).unwrap_or(0.0);
            pos = (0.2 + since * 0.04).min(1.2);
            vel = (0.15 + since * 0.03).min(1.0);
        }
        if set.gnss_free() && !self.vio_tracking() {
            pos = 0.95;
            vel = 0.9;
        }
        if uses_gps {
            pos += (self.spoof_offset.1 * 0.05).min(0.5);
        }
        let flags = if pos > 0.8 {
            0x0001 | 0x0002
        } else {
            0x0001 | 0x0002 | 0x0004 | 0x0008 | 0x0010 | 0x0020
        };
        EkfInfo {
            velocity_variance: vel as f32,
            pos_horiz_variance: pos as f32,
            pos_vert_variance: (0.05 + 0.02 * (self.t * 0.2).sin().abs()) as f32,
            compass_variance: (0.04
                + 0.03 * (self.t * 0.15).sin().abs()
                + if self.gust_until > self.t { 0.15 } else { 0.0 })
                as f32,
            terrain_alt_variance: 0.0,
            flags,
        }
    }

    fn vio(&self) -> VioStatus {
        let tracking = self.vio_tracking();
        let q = self.vio_quality();
        VioStatus {
            tracking,
            quality_pct: q as f32,
            features: if tracking { (60.0 + q * 1.6) as u32 } else { 0 },
            rate_hz: if tracking {
                (29.0 + (self.t * 1.7).sin()) as f32
            } else {
                0.0
            },
            latency_ms: if tracking {
                (22.0 + 6.0 * (self.t * 0.9).sin().abs()) as f32
            } else {
                0.0
            },
            drift_m: (self.vio_drift.0.powi(2) + self.vio_drift.1.powi(2)).sqrt() as f32,
        }
    }

    fn checklist(&self, gnss: &GnssDeniedStatus, v: &VehicleSnapshot) -> Vec<ChecklistItem> {
        let running = self.t < self.checklist_rerun_until;
        let item = |id: &str, title: &str, state: CheckState, detail: String, fix: Option<&str>| {
            ChecklistItem {
                id: id.into(),
                title: title.into(),
                detail,
                state: if running { CheckState::Running } else { state },
                fix_hint: fix.map(str::to_owned),
            }
        };
        let set = &gnss.source_sets[(gnss.active_set.clamp(1, 3) - 1) as usize];
        let gps_state = match gnss.gnss_level {
            Grade::Good => CheckState::Pass,
            Grade::Fair => CheckState::Warn,
            _ if set.gnss_free() => CheckState::Warn,
            _ => CheckState::Fail,
        };
        let hand = match gnss.hand_test.state {
            HandTestState::Passed => CheckState::Pass,
            HandTestState::Failed => CheckState::Fail,
            HandTestState::WaitingMove { .. } => CheckState::Running,
            HandTestState::Idle => CheckState::Pending,
        };
        vec![
            item(
                "ekf_origin",
                "EKF origin set",
                if gnss.ekf_origin_set {
                    CheckState::Pass
                } else {
                    CheckState::Fail
                },
                "Required for local-frame navigation without GPS".into(),
                Some("Set origin from the map (GNSS-Denied ▸ Setup Wizard)"),
            ),
            item(
                "source_set",
                "Active source set is valid",
                if set.pos_xy == SourceKind::None && set.vel_xy == SourceKind::None {
                    CheckState::Fail
                } else {
                    CheckState::Pass
                },
                set.describe(),
                None,
            ),
            item(
                "gps",
                "GNSS health",
                gps_state,
                format!(
                    "{} sats, HDOP {:.1}, {}",
                    v.gps[0].satellites,
                    v.gps[0].hdop,
                    v.gps[0].fix_label()
                ),
                Some("Move to open sky or select a GNSS-free source set"),
            ),
            item(
                "vio",
                "VIO tracking",
                if gnss.vio.tracking {
                    if gnss.vio.quality_pct > 60.0 {
                        CheckState::Pass
                    } else {
                        CheckState::Warn
                    }
                } else {
                    CheckState::Fail
                },
                format!(
                    "quality {:.0}%, {} features, {:.0} Hz, {:.0} ms",
                    gnss.vio.quality_pct, gnss.vio.features, gnss.vio.rate_hz, gnss.vio.latency_ms
                ),
                Some("Check camera exposure and texture in view"),
            ),
            item(
                "estimator",
                "Estimator grade",
                match gnss.estimator_grade {
                    Grade::Good => CheckState::Pass,
                    Grade::Fair => CheckState::Warn,
                    _ => CheckState::Fail,
                },
                gnss.grade_reasons.join("; "),
                None,
            ),
            item(
                "handtest",
                "Guided \"move by hand\" test",
                hand,
                "Confirms VIO axes map to NED correctly".into(),
                Some("Run the hand test below"),
            ),
            item(
                "battery",
                "Battery",
                if v.battery.voltage > 14.2 {
                    CheckState::Pass
                } else {
                    CheckState::Warn
                },
                format!("{:.2} V", v.battery.voltage),
                None,
            ),
            item(
                "fence",
                "Geofence enabled",
                if self.param("FENCE_ENABLE").unwrap_or(0.0) > 0.0 {
                    CheckState::Pass
                } else {
                    CheckState::Warn
                },
                "Recommended for GNSS-denied flight".into(),
                Some("Set FENCE_ENABLE = 1"),
            ),
            item(
                "rc_fs",
                "RC failsafe configured",
                if self.param("FS_THR_ENABLE").unwrap_or(0.0) > 0.0 {
                    CheckState::Pass
                } else {
                    CheckState::Fail
                },
                "FS_THR_ENABLE".into(),
                None,
            ),
            item(
                "compass",
                "Compass / yaw source healthy",
                if v.ekf.compass_variance < 0.5 {
                    CheckState::Pass
                } else {
                    CheckState::Warn
                },
                format!("compass variance {:.2}", v.ekf.compass_variance),
                None,
            ),
        ]
    }

    fn wizard(&self) -> Vec<WizardStep> {
        let viso = self.param("VISO_TYPE").unwrap_or(0.0);
        let s2 = self.source_set(2);
        let latency = self.vio().latency_ms;
        let pos = [
            self.param("VISO_POS_X").unwrap_or(0.0),
            self.param("VISO_POS_Y").unwrap_or(0.0),
            self.param("VISO_POS_Z").unwrap_or(0.0),
        ];
        let serial_mav = (1..=7).any(|n| self.param(&format!("SERIAL{n}_PROTOCOL")) == Some(2.0));
        let rc_switch = (5..=16).any(|n| self.param(&format!("RC{n}_OPTION")) == Some(90.0));
        let step = |id: &str,
                    title: &str,
                    desc: &str,
                    ok: bool,
                    warn: bool,
                    findings: Vec<String>,
                    fixes: Vec<SuggestedFix>| WizardStep {
            id: id.into(),
            title: title.into(),
            description: desc.into(),
            state: if ok {
                CheckState::Pass
            } else if warn {
                CheckState::Warn
            } else {
                CheckState::Fail
            },
            findings,
            fixes: if ok { vec![] } else { fixes },
        };
        vec![
            step(
                "companion",
                "Companion computer link",
                "A serial port must run MAVLink2 so the companion can send VISION_POSITION_ESTIMATE / ODOMETRY.",
                serial_mav,
                false,
                vec![if serial_mav {
                    "A SERIALn_PROTOCOL is MAVLink2".into()
                } else {
                    "No serial port is configured for MAVLink2".into()
                }],
                vec![SuggestedFix {
                    id: "serial2".into(),
                    description: "Set SERIAL2_PROTOCOL = 2 (MAVLink2) at 921600".into(),
                    params: vec![
                        ("SERIAL2_PROTOCOL".into(), 2.0),
                        ("SERIAL2_BAUD".into(), 921.0),
                    ],
                }],
            ),
            step(
                "viso",
                "Visual odometry enabled",
                "VISO_TYPE selects how external navigation data arrives.",
                viso > 0.0,
                false,
                vec![format!("VISO_TYPE = {viso}")],
                vec![SuggestedFix {
                    id: "viso_type".into(),
                    description: "Set VISO_TYPE = 1 (MAVLink)".into(),
                    params: vec![("VISO_TYPE".into(), 1.0)],
                }],
            ),
            step(
                "srcset",
                "Source set 2 uses external nav",
                "Set 2 should take position, velocity and yaw from ExternalNav so you can switch to it when GNSS fails.",
                s2.pos_xy == SourceKind::ExternalNav && s2.vel_xy == SourceKind::ExternalNav,
                false,
                vec![s2.describe()],
                vec![SuggestedFix {
                    id: "src2".into(),
                    description: "EK3_SRC2_POSXY/VELXY/VELZ/YAW = ExternalNav, POSZ = Baro".into(),
                    params: vec![
                        ("EK3_SRC2_POSXY".into(), 6.0),
                        ("EK3_SRC2_VELXY".into(), 6.0),
                        ("EK3_SRC2_POSZ".into(), 1.0),
                        ("EK3_SRC2_VELZ".into(), 6.0),
                        ("EK3_SRC2_YAW".into(), 6.0),
                    ],
                }],
            ),
            step(
                "switch",
                "Source-set switch available",
                "An RC switch (option 90) or a Lua script lets the pilot change source sets without a GCS.",
                rc_switch,
                true,
                vec![if rc_switch {
                    "RC option 90 (EKF Source Set) assigned".into()
                } else {
                    "No RC channel has option 90".into()
                }],
                vec![SuggestedFix {
                    id: "rc7".into(),
                    description: "Set RC7_OPTION = 90".into(),
                    params: vec![("RC7_OPTION".into(), 90.0)],
                }],
            ),
            step(
                "extrinsics",
                "Camera extrinsics",
                "VISO_POS_X/Y/Z is the camera position in the body frame (forward, right, down). All zeros usually means it was never measured.",
                pos.iter().any(|v| *v != 0.0),
                true,
                vec![format!(
                    "VISO_POS = ({:.2}, {:.2}, {:.2}) m, VISO_ORIENT = {}",
                    pos[0],
                    pos[1],
                    pos[2],
                    self.param("VISO_ORIENT").unwrap_or(0.0)
                )],
                vec![SuggestedFix {
                    id: "extr".into(),
                    description: "Use typical forward-mounted offset (0.10, 0.00, -0.05) m".into(),
                    params: vec![("VISO_POS_X".into(), 0.10), ("VISO_POS_Z".into(), -0.05)],
                }],
            ),
            step(
                "timesync",
                "Time synchronisation",
                "VIO latency should be below 50 ms and VISO_DELAY_MS should match it.",
                latency < 50.0
                    && (self.param("VISO_DELAY_MS").unwrap_or(10.0) - latency as f64).abs() < 25.0,
                true,
                vec![format!(
                    "Measured latency {latency:.0} ms, VISO_DELAY_MS = {:.0}",
                    self.param("VISO_DELAY_MS").unwrap_or(0.0)
                )],
                vec![SuggestedFix {
                    id: "delay".into(),
                    description: format!("Set VISO_DELAY_MS = {:.0}", latency.round()),
                    params: vec![("VISO_DELAY_MS".into(), latency.round() as f64)],
                }],
            ),
            step(
                "frames",
                "NED/ENU frame sanity",
                "ROS publishes ENU; ArduPilot expects NED. Run the hand test: forward must increase North.",
                self.hand_test.state == HandTestState::Passed,
                self.hand_test.state != HandTestState::Failed,
                vec![match self.hand_test.state {
                    HandTestState::Passed => "Hand test passed".into(),
                    HandTestState::Failed => "Hand test failed — axes or signs do not match".into(),
                    _ => "Hand test not run yet (Pre-arm Checklist tab)".into(),
                }],
                vec![],
            ),
            step(
                "origin",
                "EKF origin",
                "Without GPS the EKF needs an origin (SET_GPS_GLOBAL_ORIGIN) before it can report a global position.",
                self.origin_set,
                false,
                vec![if self.origin_set {
                    "Origin set at home".into()
                } else {
                    "No origin".into()
                }],
                vec![SuggestedFix {
                    id: "origin".into(),
                    description: "Send SET_GPS_GLOBAL_ORIGIN at the home location".into(),
                    params: vec![],
                }],
            ),
            step(
                "options",
                "EKF source options",
                "EK3_SRC_OPTIONS bit 0 (FuseAllVelocities) helps when both GPS and VIO velocities are good.",
                self.param("EK3_SRC_OPTIONS").unwrap_or(0.0) as u32 & 1 == 1,
                true,
                vec![format!(
                    "EK3_SRC_OPTIONS = {}",
                    self.param("EK3_SRC_OPTIONS").unwrap_or(0.0)
                )],
                vec![SuggestedFix {
                    id: "srcopt".into(),
                    description: "Set EK3_SRC_OPTIONS = 1".into(),
                    params: vec![("EK3_SRC_OPTIONS".into(), 1.0)],
                }],
            ),
        ]
    }

    fn tools_ctx(&self) -> ToolsCtx {
        let (lat, lon) = self.latlon();
        let capacity = self.param("BATT_CAPACITY").unwrap_or(5200.0);
        let gs = self.groundspeed();
        let wp_dist = self.mission[0]
            .get(self.wp_index)
            .filter(|r| r.lat != 0.0 && self.mode == "Auto")
            .map(|r| geo::haversine_m(lat, lon, r.lat, r.lon) as f32)
            .unwrap_or(0.0);
        ToolsCtx {
            connected: self.connected,
            sysid: self.sysid,
            vtype: self.vtype,
            lat,
            lon,
            alt_rel: self.alt,
            home: self.home,
            heading_deg: self.heading,
            roll_deg: self.roll.to_degrees(),
            pitch_deg: self.pitch.to_degrees(),
            groundspeed: gs,
            armed: self.armed,
            mode: self.mode.clone(),
            voltage: (16.6 - self.battery_mah / capacity * 3.0) as f32,
            current_a: if self.armed {
                (14.0 + gs * 1.2) as f32
            } else {
                0.4
            },
            mah_used: self.battery_mah as f32,
            capacity_mah: capacity as f32,
            remaining_pct: (100.0 * (1.0 - self.battery_mah / capacity)).clamp(0.0, 100.0) as f32,
            wp_dist,
            time_in_air: self.time_in_air as f32,
        }
    }

    fn snapshot(&self) -> BackendSnapshot {
        let (lat, lon) = self.latlon();
        let jammed = self.gps_jammed();
        let sats = self.sats();
        let hdop = if jammed {
            99.9
        } else if self.sim.scenario.as_deref() == Some("urban-canyon") {
            (1.0 + 1.5 * (self.t * 0.21).cos().abs()) as f32
        } else {
            0.7 + 0.1 * (self.t * 0.1).sin() as f32
        };
        let (glat, glon) = geo::from_offset_ne(
            self.home.lat,
            self.home.lon,
            self.pos_ne.0 + self.spoof_offset.0,
            self.pos_ne.1 + self.spoof_offset.1,
        );
        let gps0 = GpsInfo {
            fix_type: if jammed { 1 } else { 6 },
            satellites: sats,
            hdop,
            lat: glat,
            lon: glon,
            alt_amsl: self.home.alt + self.alt,
        };
        let gps1 = GpsInfo {
            fix_type: if jammed { 1 } else { 3 },
            satellites: sats.saturating_sub(3),
            hdop: hdop + 0.3,
            lat: glat,
            lon: glon,
            alt_amsl: self.home.alt + self.alt,
        };
        let ekf = self.ekf();
        let capacity = self.param("BATT_CAPACITY").unwrap_or(5200.0);
        let remaining = (100.0 * (1.0 - self.battery_mah / capacity)).clamp(0.0, 100.0);
        let gs = self.groundspeed();
        let rows = &self.mission[0];
        let wp_target = rows
            .get(self.wp_index)
            .filter(|r| r.lat != 0.0)
            .map(|r| (r.lat, r.lon, r.alt));
        let (wp_dist, wp_bearing, alt_err) = match wp_target {
            Some((la, lo, al)) if self.mode == "Auto" => (
                geo::haversine_m(lat, lon, la, lo) as f32,
                geo::bearing_deg(lat, lon, la, lo) as f32,
                al - self.alt as f32,
            ),
            _ => (0.0, self.heading as f32, 0.0),
        };
        let vehicle = VehicleSnapshot {
            connected: self.connected,
            sysid: self.sysid,
            vehicle_type: self.vtype,
            firmware: firmware_for(self.vtype).0.into(),
            frame_class: firmware_for(self.vtype).1.into(),
            armed: self.armed,
            mode: self.mode.clone(),
            roll: self.roll as f32,
            pitch: self.pitch as f32,
            yaw: self.heading.to_radians() as f32,
            lat,
            lon,
            alt_rel: self.alt as f32,
            alt_amsl: (self.home.alt + self.alt) as f32,
            groundspeed: gs as f32,
            airspeed: (gs + 0.6 * (self.t * 0.5).sin()).max(0.0) as f32,
            climb_rate: self.climb as f32,
            heading_deg: self.heading as f32,
            throttle_pct: if self.armed {
                (38.0 + self.climb * 8.0 + gs).clamp(0.0, 100.0) as f32
            } else {
                0.0
            },
            battery: BatteryInfo {
                voltage: (16.6
                    - self.battery_mah / capacity * 3.0
                    - if self.armed { 0.4 } else { 0.0 }) as f32,
                current: if self.armed {
                    (14.0 + gs * 1.2) as f32
                } else {
                    0.4
                },
                remaining_pct: Some(remaining as u8),
                consumed_mah: self.battery_mah as f32,
            },
            gps: [gps0, gps1],
            ekf: ekf.clone(),
            vibration: Vibration {
                x: (8.0 + 3.0 * (self.t * 1.3).sin().abs() + if self.armed { 6.0 } else { 0.0 })
                    as f32,
                y: (7.0 + 3.0 * (self.t * 1.1).cos().abs() + if self.armed { 6.0 } else { 0.0 })
                    as f32,
                z: (12.0 + 6.0 * (self.t * 0.9).sin().abs() + if self.armed { 10.0 } else { 0.0 })
                    as f32,
                clipping: [0, 0, if self.t > 200.0 { 3 } else { 0 }],
            },
            home: Some(self.home),
            wp_index: self.wp_index as u16,
            wp_dist,
            target_bearing_deg: wp_bearing,
            nav_bearing_deg: wp_bearing,
            xtrack_error: (0.6 * (self.t * 0.4).sin()) as f32,
            alt_error: alt_err,
            mission_count: self.mission[0].len() as u16,
            rc_in: self.rc_in(),
            servo_out: self.servo_out(),
            relays: self.relays,
            rssi: 220,
            last_message: self.messages.last().cloned(),
            time_in_air_s: self.time_in_air as f32,
            dist_to_home: (self.pos_ne.0.powi(2) + self.pos_ne.1.powi(2)).sqrt() as f32,
            rangefinder: if self.alt < 7.0 {
                Some(self.alt as f32 + 0.1)
            } else {
                None
            },
            wind_dir_deg: self.wind.1 as f32,
            wind_speed: (self.wind.0 + if self.t < self.gust_until { 12.0 } else { 0.0 }) as f32,
            local_ned: [self.pos_ne.0 as f32, self.pos_ne.1 as f32, -self.alt as f32],
            uptime_s: self.t,
            load_pct: (24.0 + 3.0 * (self.t * 0.2).sin()) as f32,
            board_voltage: 5.12,
            imu_temp_c: 45.0,
            prearm_ok: !jammed,
        };
        let sets = [self.source_set(1), self.source_set(2), self.source_set(3)];
        let active = &sets[(self.active_set.clamp(1, 3) - 1) as usize];
        let vio = self.vio();
        let inputs = EstimatorInputs {
            vel_var: ekf.velocity_variance,
            pos_var: ekf.pos_horiz_variance,
            hgt_var: ekf.pos_vert_variance,
            mag_var: ekf.compass_variance,
            using_vio: active.pos_xy == SourceKind::ExternalNav
                || active.vel_xy == SourceKind::ExternalNav,
            vio_tracking: vio.tracking,
            vio_quality_pct: vio.quality_pct,
            vio_features: vio.features,
            vio_rate_hz: vio.rate_hz,
            vio_latency_ms: vio.latency_ms,
            drift_m: vio.drift_m,
            using_gps: active.pos_xy == SourceKind::Gps || active.vel_xy == SourceKind::Gps,
            gps_sats: sats,
            gps_hdop: hdop,
        };
        let (grade, reasons) = grade_estimator(&inputs);
        let gnss = GnssDeniedStatus {
            source_sets: sets.clone(),
            active_set: self.active_set,
            gnss_level: grade_gnss(sats, hdop, vehicle.gps[0].fix_type),
            estimator_grade: grade,
            grade_reasons: reasons,
            vio,
            fallback_policy: self.fallback,
            arm_policy: self.arm_policy,
            fallback_state: self.fallback_state.clone(),
            ekf_origin_set: self.origin_set,
            hand_test: self.hand_test.clone(),
            gps_vio_disagreement_m: ((self.spoof_offset.0.powi(2) + self.spoof_offset.1.powi(2))
                .sqrt()
                + (self.vio_drift.0.powi(2) + self.vio_drift.1.powi(2)).sqrt() * 0.2)
                as f32,
        };
        let checklist = self.checklist(&gnss, &vehicle);
        let link = LinkStatus {
            state: if self.connected {
                LinkState::Connected
            } else if self.connecting_until.is_some() {
                LinkState::Connecting
            } else {
                LinkState::Disconnected
            },
            description: self.link_desc.clone(),
            rx_bytes_per_s: if self.connected {
                5200.0 + 300.0 * (self.t * 0.7).sin()
            } else {
                0.0
            },
            tx_bytes_per_s: if self.connected { 240.0 } else { 0.0 },
            packets_rx: self.packets,
            packets_lost: self.lost,
            loss_pct: if self.packets > 0 {
                (self.lost as f64 / (self.packets + self.lost) as f64 * 100.0) as f32
            } else {
                0.0
            },
            latency_ms: if self.connected { 18.0 } else { 0.0 },
            since_heartbeat_s: self.connected.then_some(((self.t % 1.0) as f32).min(1.0)),
            sysids_seen: if self.connected {
                vec![self.sysid]
            } else {
                vec![]
            },
        };
        let mut firmware = FirmwareStatus {
            board: "CubeOrange (fmuv5-class, STM32H743)".into(),
            installed: if self.connected {
                "ArduCopter V4.6.2".into()
            } else {
                String::new()
            },
            git_hash: if self.connected {
                "a1b2c3d4".into()
            } else {
                String::new()
            },
            available: vec![
                FirmwareOption {
                    vehicle: "Copter".into(),
                    version: "4.6.2 stable".into(),
                    frame: "Quad/Hexa/Octa".into(),
                },
                FirmwareOption {
                    vehicle: "Heli".into(),
                    version: "4.6.2 stable".into(),
                    frame: "Traditional Heli".into(),
                },
                FirmwareOption {
                    vehicle: "Plane".into(),
                    version: "4.6.1 stable".into(),
                    frame: "Plane/QuadPlane".into(),
                },
                FirmwareOption {
                    vehicle: "Rover".into(),
                    version: "4.6.0 stable".into(),
                    frame: "Rover/Boat".into(),
                },
                FirmwareOption {
                    vehicle: "Sub".into(),
                    version: "4.5.3 stable".into(),
                    frame: "ArduSub".into(),
                },
                FirmwareOption {
                    vehicle: "Copter".into(),
                    version: "4.7.0-beta2".into(),
                    frame: "Quad/Hexa/Octa".into(),
                },
            ],
            install_progress: None,
            port_choices: Vec::new(),
        };
        if let FirmwareJob::Running { started, total } = self.firmware {
            let f = ((self.t - started) / total).clamp(0.0, 1.0) as f32;
            let msg = if f < 0.15 {
                "Downloading firmware"
            } else if f < 0.3 {
                "Erasing flash"
            } else if f < 0.9 {
                "Programming"
            } else {
                "Verifying"
            };
            firmware.install_progress = Some((f, msg.into()));
        }
        BackendSnapshot {
            time_s: self.t,
            link,
            serial_ports: vec![
                SerialPortInfo {
                    name: if cfg!(windows) {
                        "COM3".into()
                    } else if cfg!(target_os = "macos") {
                        "/dev/cu.usbmodem14101".into()
                    } else {
                        "/dev/ttyACM0".into()
                    },
                    description: "CubeOrange (ArduPilot)".into(),
                },
                SerialPortInfo {
                    name: if cfg!(windows) {
                        "COM7".into()
                    } else if cfg!(target_os = "macos") {
                        "/dev/cu.usbserial-A10K5D".into()
                    } else {
                        "/dev/ttyUSB0".into()
                    },
                    description: "SiK telemetry radio (FTDI)".into(),
                },
            ],
            vehicle,
            gnss,
            estimator: Arc::new(self.series.clone()),
            alerts: self.alerts.clone(),
            checklist,
            wizard: self.wizard(),
            calibration: self.calib.clone(),
            firmware,
            sim: self.sim.clone(),
            gazebo: Default::default(),
            ros: Default::default(),
            tlog: self.tlog.clone(),
            scripts: self.scripts.clone(),
            messages: self.messages.clone(),
            log_list: if self.connected {
                vec![
                    LogFile {
                        id: 1,
                        size_bytes: 1_843_200,
                        date: "2026-12-20 09:14".into(),
                    },
                    LogFile {
                        id: 2,
                        size_bytes: 12_582_912,
                        date: "2026-12-21 15:02".into(),
                    },
                    LogFile {
                        id: 3,
                        size_bytes: 7_340_032,
                        date: "2026-12-22 11:47".into(),
                    },
                    LogFile {
                        id: 4,
                        size_bytes: 524_288,
                        date: "2026-12-23 08:30".into(),
                    },
                    LogFile {
                        id: 5,
                        size_bytes: 20_971_520,
                        date: "2026-12-24 07:55".into(),
                    },
                ]
            } else {
                vec![]
            },
            log_download: self
                .log_download
                .as_ref()
                .map(|(id, t0, _)| (*id, ((self.t - t0) / 3.0).clamp(0.0, 1.0) as f32)),
            joystick: self.hw.joystick.clone(),
            sik: self.hw.sik.clone(),
            dronecan: self.hw.can.clone(),
            adsb: if self.connected {
                self.hw.adsb.clone()
            } else {
                Vec::new()
            },
            tracker: self.hw.tracker.clone(),
            inspector: self.tools.inspector.clone(),
            follow_me: self.tools.follow_me.clone(),
            swarm: self.tools.swarm.clone(),
            geotag: self.tools.geotag.clone(),
            quick: self.tools.quick,
            terrain: self.tools.terrain.clone(),
            camera: self.tools.camera.clone(),
            nmea_out: self.tools.nmea_out.clone(),
        }
    }
}

fn kind_idx(k: MissionKind) -> usize {
    match k {
        MissionKind::Mission => 0,
        MissionKind::Fence => 1,
        MissionKind::Rally => 2,
    }
}

fn toward(from: (f64, f64), to: (f64, f64), speed: f64) -> (f64, f64, f64) {
    let dn = to.0 - from.0;
    let de = to.1 - from.1;
    let dist = (dn * dn + de * de).sqrt();
    if dist < 0.01 {
        return (0.0, 0.0, dist);
    }
    let s = speed.min(dist * 0.8);
    (dn / dist * s, de / dist * s, dist)
}

fn push(v: &mut Vec<[f64; 2]>, t: f64, y: f64) {
    v.push([t, y]);
    let cut = t - SERIES_WINDOW_S;
    let drop = v.iter().take_while(|p| p[0] < cut).count();
    if drop > 0 {
        v.drain(..drop);
    }
}

fn hand_instruction(step: u8) -> &'static str {
    match step {
        0 => "Pick up the vehicle and move it 1 m FORWARD (North if facing North), then press Next",
        1 => "Move the vehicle 1 m to its RIGHT (East), then press Next",
        _ => "Raise the vehicle 1 m UP, then press Next",
    }
}

/// (axis index in NED, expected sign)
fn hand_expect(step: u8) -> (usize, f32) {
    match step {
        0 => (0, 1.0),
        1 => (1, 1.0),
        _ => (2, -1.0),
    }
}

fn demo_fence() -> Vec<(f64, f64)> {
    [
        (-200.0, -150.0),
        (260.0, -150.0),
        (300.0, 350.0),
        (-220.0, 340.0),
    ]
    .iter()
    .map(|(n, e)| geo::from_offset_ne(HOME_LAT, HOME_LON, *n, *e))
    .collect()
}

fn demo_rally() -> Vec<MissionRow> {
    [(80.0, -80.0), (-100.0, 280.0)]
        .iter()
        .map(|(n, e)| {
            let (lat, lon) = geo::from_offset_ne(HOME_LAT, HOME_LON, *n, *e);
            let mut r = MissionRow::waypoint(lat, lon, 30.0);
            r.command = 5100;
            r
        })
        .collect()
}

/// A small ArduPilot text-format log (FMT + data lines), as the demo "downloaded" log.
pub fn synth_text_log(seed: u16) -> String {
    let mut s = String::new();
    s.push_str("FMT, 128, 89, FMT, BBnNZ, Type,Length,Name,Format,Columns\n");
    s.push_str("FMT, 129, 23, ATT, QccC, TimeUS,Roll,Pitch,Yaw\n");
    s.push_str("FMT, 130, 31, GPS, QBBff, TimeUS,Status,NSats,HDop,Alt\n");
    s.push_str("FMT, 131, 27, VIBE, Qfff, TimeUS,VibeX,VibeY,VibeZ\n");
    s.push_str("FMT, 132, 23, BAT, Qff, TimeUS,Volt,Curr\n");
    s.push_str("FMT, 133, 31, XKF4, Qfff, TimeUS,SV,SP,SH\n");
    let k = seed as f64 * 0.37 + 1.0;
    for i in 0..600 {
        let t = i as f64 * 0.1;
        let us = (t * 1e6) as u64;
        s.push_str(&format!(
            "ATT, {us}, {:.2}, {:.2}, {:.2}\n",
            8.0 * (t * 0.5 * k).sin(),
            5.0 * (t * 0.3).cos(),
            (t * 6.0) % 360.0
        ));
        let lost = (25.0..35.0).contains(&t);
        s.push_str(&format!(
            "GPS, {us}, {}, {}, {:.2}, {:.1}\n",
            if lost { 1 } else { 6 },
            if lost { 0 } else { 15 },
            if lost { 99.9 } else { 0.7 },
            584.0 + 30.0 * (t / 60.0).min(1.0)
        ));
        s.push_str(&format!(
            "VIBE, {us}, {:.2}, {:.2}, {:.2}\n",
            12.0 + 4.0 * (t * 2.1).sin().abs(),
            11.0 + 3.0 * (t * 1.7).cos().abs(),
            22.0 + 8.0 * (t * 1.3).sin().abs() + if t > 50.0 { 20.0 } else { 0.0 }
        ));
        s.push_str(&format!(
            "BAT, {us}, {:.2}, {:.2}\n",
            16.6 - t * 0.02,
            18.0 + 4.0 * (t * 0.2).sin()
        ));
        s.push_str(&format!(
            "XKF4, {us}, {:.3}, {:.3}, {:.3}\n",
            0.1 + if lost { 0.5 } else { 0.0 },
            0.1 + if lost { 0.7 } else { 0.0 },
            0.05
        ));
    }
    s
}

/// Parse an ArduPilot text log (FMT + CSV lines) into plot series.
pub fn parse_text_log(path: &str, text: &str) -> LogData {
    use std::collections::BTreeMap;
    let mut fmts: BTreeMap<String, Vec<String>> = BTreeMap::new();
    let mut data: BTreeMap<String, Vec<Vec<[f64; 2]>>> = BTreeMap::new();
    let mut tmax: f64 = 0.0;
    for line in text.lines() {
        let f: Vec<&str> = line.split(',').map(str::trim).collect();
        let Some(name) = f.first() else { continue };
        if *name == "FMT" {
            if f.len() >= 6 {
                let cols: Vec<String> = f[5..]
                    .iter()
                    .flat_map(|c| c.split(','))
                    .map(|c| c.trim().to_owned())
                    .filter(|c| !c.is_empty())
                    .collect();
                fmts.insert(f[3].to_owned(), cols);
            }
            continue;
        }
        let Some(cols) = fmts.get(*name) else {
            continue;
        };
        let vals: Vec<f64> = f[1..]
            .iter()
            .map(|v| v.parse::<f64>().unwrap_or(f64::NAN))
            .collect();
        let t = if cols.first().map(String::as_str) == Some("TimeUS") {
            vals.first().copied().unwrap_or(0.0) / 1e6
        } else {
            0.0
        };
        tmax = tmax.max(t);
        let series = data
            .entry((*name).to_owned())
            .or_insert_with(|| vec![Vec::new(); cols.len()]);
        for (i, v) in vals.iter().enumerate() {
            if let Some(s) = series.get_mut(i) {
                if v.is_finite() {
                    s.push([t, *v]);
                }
            }
        }
    }
    let messages: Vec<LogMessageType> = data
        .into_iter()
        .map(|(name, series)| {
            let cols = fmts.get(&name).cloned().unwrap_or_default();
            LogMessageType {
                fields: series
                    .into_iter()
                    .zip(cols)
                    .filter(|(_, c)| c != "TimeUS")
                    .map(|(d, c)| LogField {
                        name: c,
                        unit: String::new(),
                        data: d,
                    })
                    .collect(),
                name,
            }
        })
        .collect();
    let mut out = LogData {
        path: path.to_owned(),
        duration_s: tmax,
        messages,
        analysis: Vec::new(),
    };
    out.analysis = analyse(&out);
    out
}

fn field<'a>(d: &'a LogData, msg: &str, f: &str) -> Option<&'a [[f64; 2]]> {
    d.messages
        .iter()
        .find(|m| m.name == msg)?
        .fields
        .iter()
        .find(|x| x.name == f)
        .map(|x| x.data.as_slice())
}

/// Simple automatic checks in the spirit of Mission Planner's log analyzer.
pub fn analyse(d: &LogData) -> Vec<AnalysisResult> {
    let mut out = Vec::new();
    let max = |s: &[[f64; 2]]| s.iter().map(|p| p[1]).fold(f64::NEG_INFINITY, f64::max);
    let min = |s: &[[f64; 2]]| s.iter().map(|p| p[1]).fold(f64::INFINITY, f64::min);
    match field(d, "VIBE", "VibeZ") {
        Some(z) if !z.is_empty() => {
            let m = max(z);
            out.push(AnalysisResult {
                check: "Vibration".into(),
                state: if m > 60.0 {
                    CheckState::Fail
                } else if m > 30.0 {
                    CheckState::Warn
                } else {
                    CheckState::Pass
                },
                detail: format!("max Z vibration {m:.1} m/s/s (warn > 30, fail > 60)"),
            });
        }
        _ => out.push(AnalysisResult {
            check: "Vibration".into(),
            state: CheckState::Pending,
            detail: "No VIBE messages".into(),
        }),
    }
    match field(d, "GPS", "NSats") {
        Some(s) if !s.is_empty() => {
            let m = min(s);
            let glitches = s
                .windows(2)
                .filter(|w| w[0][1] >= 6.0 && w[1][1] < 6.0)
                .count();
            out.push(AnalysisResult {
                check: "GPS".into(),
                state: if m < 6.0 {
                    CheckState::Fail
                } else {
                    CheckState::Pass
                },
                detail: format!("min satellites {m:.0}, {glitches} loss event(s)"),
            });
        }
        _ => out.push(AnalysisResult {
            check: "GPS".into(),
            state: CheckState::Pending,
            detail: "No GPS messages".into(),
        }),
    }
    match field(d, "BAT", "Volt") {
        Some(v) if !v.is_empty() => {
            let drop = max(v) - min(v);
            out.push(AnalysisResult {
                check: "Power".into(),
                state: if min(v) < 13.5 {
                    CheckState::Warn
                } else {
                    CheckState::Pass
                },
                detail: format!("voltage {:.2}–{:.2} V (sag {drop:.2} V)", min(v), max(v)),
            });
        }
        _ => out.push(AnalysisResult {
            check: "Power".into(),
            state: CheckState::Pending,
            detail: "No BAT messages".into(),
        }),
    }
    match field(d, "XKF4", "SP") {
        Some(v) if !v.is_empty() => {
            let m = max(v);
            out.push(AnalysisResult {
                check: "EKF".into(),
                state: if m >= 0.8 {
                    CheckState::Fail
                } else if m >= 0.5 {
                    CheckState::Warn
                } else {
                    CheckState::Pass
                },
                detail: format!("max position variance {m:.2}"),
            });
        }
        _ => out.push(AnalysisResult {
            check: "EKF".into(),
            state: CheckState::Pending,
            detail: "No XKF4 messages".into(),
        }),
    }
    out
}

/// Open a log on the worker thread. Text logs are parsed; binary formats get a synthetic
/// stand-in until the mp-logs adapter is wired in.
fn load_log(path: &str) -> LogData {
    let lower = path.to_lowercase();
    if lower.ends_with(".log") || lower.ends_with(".txt") {
        if let Ok(text) = std::fs::read_to_string(path) {
            return parse_text_log(path, &text);
        }
    }
    let seed = std::fs::metadata(path)
        .map(|m| (m.len() % 997) as u16)
        .unwrap_or(7);
    let mut d = parse_text_log(path, &synth_text_log(seed));
    d.analysis.insert(
        0,
        AnalysisResult { check: "Parser".into(), state: CheckState::Warn, detail: "Demo backend: binary .bin/.tlog decoding is provided by mp-logs; showing synthetic data".into() },
    );
    d
}

#[cfg(test)]
mod tests {
    use super::*;

    fn connected() -> DemoBackend {
        let b = DemoBackend::manual();
        b.send(Command::Connect(ConnectionRequest {
            kind: ConnectionKind::Udp { port: 14550 },
            target_sysid: None,
        }));
        for _ in 0..90 {
            b.pump(0.05);
        }
        b
    }

    #[test]
    fn connects_and_fetches_params() {
        let b = connected();
        let s = b.snapshot();
        assert_eq!(s.link.state, LinkState::Connected);
        assert!(s.vehicle.connected);
        assert!(b.params().entries.len() > 400);
        assert!(!b.params().fetching);
        let ev = b.drain_events();
        assert!(ev.iter().any(|e| matches!(e, BackendEvent::Toast { .. })));
        assert!(b.drain_events().is_empty());
    }

    #[test]
    fn vehicle_moves_in_auto() {
        let b = connected();
        let p0 = b.snapshot().vehicle.local_ned;
        for _ in 0..200 {
            b.pump(0.1);
        }
        let s = b.snapshot();
        assert!(s.vehicle.alt_rel > 5.0, "alt {}", s.vehicle.alt_rel);
        assert_ne!(p0, s.vehicle.local_ned);
        assert!(!s.estimator.pos_var.is_empty());
    }

    #[test]
    fn set_param_and_event() {
        let b = connected();
        b.drain_events();
        b.send(Command::SetParam {
            name: "WPNAV_SPEED".into(),
            value: 1234.0,
        });
        b.send(Command::SetParam {
            name: "NOPE".into(),
            value: 1.0,
        });
        b.pump(0.05);
        assert_eq!(b.params().value("WPNAV_SPEED"), Some(1234.0));
        let ev = b.drain_events();
        assert!(
            ev.iter()
                .any(|e| matches!(e, BackendEvent::ParamWritten { ok: true, .. }))
        );
        assert!(
            ev.iter()
                .any(|e| matches!(e, BackendEvent::ParamWritten { ok: false, .. }))
        );
    }

    #[test]
    fn mission_read_write() {
        let b = connected();
        b.drain_events();
        b.send(Command::WriteMission {
            kind: MissionKind::Mission,
            rows: vec![MissionRow::waypoint(1.0, 2.0, 3.0)],
        });
        b.send(Command::ReadMission(MissionKind::Mission));
        b.pump(0.05);
        let ev = b.drain_events();
        let rows = ev.iter().find_map(|e| match e {
            BackendEvent::MissionDownloaded { rows, .. } => Some(rows.clone()),
            _ => None,
        });
        assert_eq!(rows.unwrap().len(), 1);
    }

    #[test]
    fn gps_jam_triggers_alert_and_source_switch() {
        let b = connected();
        b.send(Command::SetFallbackPolicy(FallbackPolicy::SwitchSource));
        b.send(Command::SimInject(Injection::JamGps));
        for _ in 0..40 {
            b.pump(0.1);
        }
        let s = b.snapshot();
        assert_eq!(s.vehicle.gps[0].satellites, 0);
        assert!(s.alerts.iter().any(|a| a.level == AlertLevel::Critical));
        assert_eq!(s.gnss.active_set, 2);
        b.send(Command::SimInject(Injection::ClearAll));
        for _ in 0..5 {
            b.pump(0.1);
        }
        assert_eq!(b.snapshot().gnss.active_set, 1);
    }

    #[test]
    fn calibration_flows() {
        let b = connected();
        b.send(Command::AccelCalStart);
        b.pump(0.05);
        for _ in 0..6 {
            b.send(Command::AccelCalNext);
            b.pump(0.05);
        }
        let c = b.snapshot().calibration.clone();
        assert!(!c.accel.active);
        assert_eq!(c.accel.completed.len(), 6);
        b.send(Command::CompassCalStart);
        for _ in 0..250 {
            b.pump(0.1);
        }
        let c = b.snapshot().calibration.clone();
        assert_eq!(c.compass[0].status, CompassCalStatus::Success);
        assert_eq!(c.compass[2].status, CompassCalStatus::Failed);
        b.send(Command::CompassCalAccept);
        b.pump(0.05);
        assert_eq!(b.params().value("COMPASS_OFS_X"), Some(-31.0));
        b.send(Command::RadioCalStart);
        for _ in 0..100 {
            b.pump(0.1);
        }
        let r = b.snapshot().calibration.radio.clone();
        assert!(r.max[0] > r.min[0] + 400);
    }

    #[test]
    fn hand_test_passes() {
        let b = connected();
        b.send(Command::HandTestStart);
        for _ in 0..3 {
            for _ in 0..40 {
                b.pump(0.1);
            }
            b.send(Command::HandTestNext);
        }
        b.pump(0.05);
        assert_eq!(b.snapshot().gnss.hand_test.state, HandTestState::Passed);
    }

    #[test]
    fn wizard_fix_applies_params() {
        let b = connected();
        let s = b.snapshot();
        let step = s.wizard.iter().find(|w| w.id == "viso").unwrap();
        assert_eq!(step.state, CheckState::Fail);
        b.send(Command::ApplyFix(step.fixes[0].clone()));
        b.pump(0.05);
        assert_eq!(
            b.snapshot()
                .wizard
                .iter()
                .find(|w| w.id == "viso")
                .unwrap()
                .state,
            CheckState::Pass
        );
    }

    #[test]
    fn text_log_parse_and_analysis() {
        let d = parse_text_log("x.log", &synth_text_log(1));
        assert!(d.duration_s > 50.0);
        assert!(
            d.messages
                .iter()
                .any(|m| m.name == "ATT" && m.fields.len() == 3)
        );
        let gps = d.analysis.iter().find(|a| a.check == "GPS").unwrap();
        assert_eq!(gps.state, CheckState::Fail);
        let empty = parse_text_log("e.log", "garbage\n,,,\nFMT, 1\n");
        assert!(empty.messages.is_empty());
        assert!(
            empty
                .analysis
                .iter()
                .all(|a| a.state == CheckState::Pending)
        );
    }

    #[test]
    fn commands_when_disconnected_do_not_panic() {
        let b = DemoBackend::manual();
        for c in [
            Command::SetMode("Auto".into()),
            Command::Arm {
                arm: true,
                force: false,
            },
            Command::ReadMission(MissionKind::Fence),
            Command::RefreshParams,
            Command::FlyTo {
                lat: 0.0,
                lon: 0.0,
                alt: 10.0,
            },
            Command::GuidedLocalTargets(vec![[1.0, 1.0, -2.0]]),
            Command::SetServo {
                channel: 0,
                pwm: 1500,
            },
            Command::SetServo {
                channel: 200,
                pwm: 1500,
            },
            Command::SetRelay {
                relay: 99,
                on: true,
            },
            Command::OpenLog("/definitely/not/here.bin".into()),
        ] {
            b.send(c);
        }
        b.pump(0.1);
        let ev = b.drain_events();
        assert!(ev.iter().any(|e| matches!(e, BackendEvent::LogOpened(_))));
    }

    #[test]
    fn terrain_is_reasonable() {
        let b = DemoBackend::manual();
        let h = b.terrain_height(HOME_LAT, HOME_LON).unwrap();
        assert!((h - HOME_ALT).abs() < 30.0);
    }

    #[test]
    fn threaded_backend_runs_and_stops() {
        let b = DemoBackend::spawn();
        b.send(Command::Connect(ConnectionRequest {
            kind: ConnectionKind::Tcp {
                host: "127.0.0.1".into(),
                port: 5760,
            },
            target_sysid: Some(1),
        }));
        std::thread::sleep(Duration::from_millis(1300));
        assert_eq!(b.snapshot().link.state, LinkState::Connected);
        drop(b);
    }
}
