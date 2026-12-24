//! Hardware pages wired to mp-hw: firmware install, SiK radios, joystick, ADS-B, antenna tracker,
//! DroneCAN and camera streams. Every blocking device conversation runs on its own thread; the
//! hook only polls channels and handles.

use std::collections::BTreeMap;
use std::io::{Read, Write};
use std::path::PathBuf;
use std::sync::Arc;
use std::time::{Duration, Instant};

use crossbeam_channel::{Receiver, TryRecvError};
use mavlink::MavHeader;
use mp_app::backend::{
    self as app, AdsbTarget, BackendSnapshot, CanNode, Command, ConnectionKind, DroneCanStatus,
    FirmwareOption, FirmwareStatus, JoyButtonAction, JoystickDevice, JoystickMapping,
    JoystickStatus, SikRadio, SikRssi, SikStatus, ThreatLevel, ToastLevel, TrackerStatus,
};
use mp_core::dialect::{MavCmd, MavMessage};
use mp_core::{Frame, MavTransport, Vehicle};
use mp_hw::adsb::{AdsbTable, FeedWorker, Ownship, SbsFeed, ThreatConfig};
use mp_hw::camera::{CameraRegistry, VideoStream};
use mp_hw::dronecan::monitor::{DroneCanMonitor, MonitorConfig};
use mp_hw::dronecan::param::{GetSetRequest, GetSetResponse, ParamValue as CanParamValue};
use mp_hw::dronecan::{FirmwareUpdateEvent, FirmwareUpdateJob, ServiceClient};
use mp_hw::firmware::{
    self, BoardQuery, Fetcher, FirmwareQuery, FlashEvent, Manifest, ReleaseType,
};
use mp_hw::joystick::{
    ButtonAction, ButtonMapping, ChannelMapping, GilrsBackend, InputSource, JoystickBackend,
    JoystickConfig, JoystickWorker, OutputMode,
};
use mp_hw::sik::{ParamKind, RadioIdentity, Side, SikConfig, SikParams, SikSession, param_meta};
use parking_lot::Mutex;

use crate::hooks::{BackendHook, HookContext};

/// Anything a device flow can talk to (a serial port or a test fake).
pub trait DevicePort: Read + Write + Send {}
impl<T: Read + Write + Send + ?Sized> DevicePort for T {}

/// Opens a device port by name and baud (default: `mp_hw::port::open_serial`).
pub type PortOpener = Arc<dyn Fn(&str, u32) -> std::io::Result<Box<dyn DevicePort>> + Send + Sync>;

/// A serial port as seen by the firmware installer.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct PortCandidate {
    pub name: String,
    /// USB VID/PID/product identify an ArduPilot/PX4 bootloader.
    pub bootloader: bool,
    pub serial_number: Option<String>,
}

impl PortCandidate {
    pub fn named(name: &str) -> PortCandidate {
        PortCandidate {
            name: name.to_string(),
            ..Default::default()
        }
    }
}

/// Lists candidate bootloader ports (default: USB serial ports).
pub type PortLister = Arc<dyn Fn() -> Vec<PortCandidate> + Send + Sync>;

/// What the installer should do with the ports it currently sees.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PortPick {
    Use(String),
    /// Several plausible ports: ask the user.
    Ask(Vec<String>),
    /// Nothing suitable yet.
    Wait,
}

/// Choose the bootloader port: a port identified as a bootloader by USB ids, else the port with the
/// same USB serial number (or name) as the link that was just rebooted, else the only port that
/// appeared since `before`; several new ports mean asking the user.
pub fn pick_bootloader_port(
    now: &[PortCandidate],
    before: &[String],
    last_name: Option<&str>,
    last_serial: Option<&str>,
) -> PortPick {
    let bl: Vec<&PortCandidate> = now.iter().filter(|p| p.bootloader).collect();
    match bl.len() {
        1 => return PortPick::Use(bl[0].name.clone()),
        n if n > 1 => return PortPick::Ask(bl.iter().map(|p| p.name.clone()).collect()),
        _ => {}
    }
    if let Some(sn) = last_serial.filter(|s| !s.is_empty()) {
        if let Some(p) = now.iter().find(|p| p.serial_number.as_deref() == Some(sn)) {
            return PortPick::Use(p.name.clone());
        }
    }
    if let Some(n) = last_name {
        if now.iter().any(|p| p.name == n) {
            return PortPick::Use(n.to_string());
        }
    }
    let new: Vec<String> = now
        .iter()
        .filter(|p| !before.contains(&p.name))
        .map(|p| p.name.clone())
        .collect();
    match new.len() {
        0 => PortPick::Wait,
        1 => PortPick::Use(new[0].clone()),
        _ => PortPick::Ask(new),
    }
}

pub fn serial_opener() -> PortOpener {
    Arc::new(|name: &str, baud: u32| {
        let p = mp_hw::port::open_serial(name, baud, Duration::from_millis(500))?;
        Ok(Box::new(p) as Box<dyn DevicePort>)
    })
}

pub fn usb_lister() -> PortLister {
    Arc::new(|| {
        mp_mavlink::list_serial_ports()
            .into_iter()
            .filter(|p| p.likely_ardupilot || p.vid.is_some())
            .map(|p| PortCandidate {
                bootloader: p.hint == mp_mavlink::DeviceHint::Bootloader,
                serial_number: p.serial_number,
                name: p.name,
            })
            .collect()
    })
}

/// Configuration of the hardware hook.
pub struct HwConfig {
    /// Firmware manifest/image downloads.
    pub fetcher: Arc<dyn Fetcher>,
    /// Download the firmware manifest in the background at start-up.
    pub fetch_manifest: bool,
    pub manifest_url: String,
    pub open_port: PortOpener,
    pub list_ports: PortLister,
    /// How long to wait for the bootloader port after rebooting the board.
    pub bootloader_wait: Duration,
    /// SBS-1 (BaseStation, port 30003) ADS-B receiver, e.g. `127.0.0.1:30003`.
    pub sbs_address: Option<String>,
    /// Where the joystick mapping is persisted.
    pub joystick_file: Option<PathBuf>,
    /// Probe for gamepads (gilrs) on `JoystickRefresh`.
    pub joystick_enabled: bool,
    pub gcs: MavHeader,
}

impl Default for HwConfig {
    fn default() -> Self {
        HwConfig {
            fetcher: Arc::new(crate::net::Http::default()),
            fetch_manifest: true,
            manifest_url: firmware::MANIFEST_URL.to_string(),
            open_port: serial_opener(),
            list_ports: usb_lister(),
            bootloader_wait: Duration::from_secs(30),
            sbs_address: None,
            joystick_file: mp_app::settings::config_dir().map(|d| d.join("joystick.json")),
            joystick_enabled: true,
            gcs: MavHeader {
                system_id: 255,
                component_id: 190,
                sequence: 0,
            },
        }
    }
}

/// Firmware flow progress.
enum FwMsg {
    Progress(f32, String),
    Done(Result<String, String>),
    /// Request: reboot the connected vehicle into its bootloader and free the port.
    RebootRequest,
    /// Ask the user which port is the bootloader.
    AskPort(Vec<String>),
}

/// DroneCAN service results.
enum CanMsg {
    Params(u8, Vec<GetSetResponse>),
    Param(u8, GetSetResponse),
    Done(String, Result<String, String>),
}

/// uavcan.protocol.RestartNode (service 5).
pub const RESTART_NODE_ID: u8 = 5;
pub const RESTART_NODE_SIGNATURE: u64 = 0x569E_0539_4A30_17F0;
/// RestartNode magic number (40 bits).
pub const RESTART_MAGIC: u64 = 0xAC_CE55_1B1E;

/// RestartNode request payload.
pub fn restart_node_payload() -> Vec<u8> {
    let mut w = mp_hw::dronecan::bits::BitWriter::new();
    w.write(RESTART_MAGIC, 40);
    w.finish()
}

/// A new value with the parameter's existing DroneCAN type.
pub fn can_value_like(current: &CanParamValue, v: f64) -> CanParamValue {
    match current {
        CanParamValue::Integer(_) => CanParamValue::Integer(v.round() as i64),
        CanParamValue::Boolean(_) => CanParamValue::Boolean(v != 0.0),
        _ => CanParamValue::Real(v as f32),
    }
}

/// Node param list → GUI (name, value) rows (string/empty params are skipped).
pub fn can_param_rows(list: &[GetSetResponse]) -> Vec<(String, f64)> {
    list.iter()
        .filter_map(|r| r.value.as_f64().map(|v| (r.name.clone(), v)))
        .collect()
}

enum SikMsg {
    Progress(f32),
    Loaded {
        local: SikRadio,
        remote: Option<SikRadio>,
        rssi: Option<SikRssi>,
    },
    Done(Result<String, String>),
}

/// Shared camera stream list (no GUI slot yet; exposed for a future video panel).
pub type CameraStreams = Arc<Mutex<Vec<VideoStream>>>;

struct TrackerLink {
    vehicle: Arc<Vehicle>,
    _link: Arc<mp_mavlink::Link>,
    forwarder: Option<mp_hw::tracker::TrackerForwarder>,
    desc: String,
}

/// AntennaTracker custom modes.
pub const TRACKER_MODES: [(&str, u32); 5] = [
    ("Manual", 0),
    ("Stop", 1),
    ("Scan", 2),
    ("ServoTest", 3),
    ("Auto", 10),
];

#[derive(Default)]
struct CameraState {
    images: u32,
    recording: Option<bool>,
    last_status: Option<Instant>,
}

struct CameraJob {
    what: &'static str,
    component: u8,
    recording: Option<bool>,
    started: Instant,
    task: mp_core::Task<mp_core::CommandOutcome>,
}

/// The hardware hook (slot `hw`).
pub struct HwHook {
    cfg: HwConfig,
    // link
    transport: Option<Arc<dyn MavTransport>>,
    frames: Option<Receiver<Frame>>,
    vehicle_target: Option<(u8, u8)>,
    own: Option<(f64, f64, f64, [f64; 3])>,
    last_serial: Option<(String, Option<u32>)>,
    // firmware
    manifest: Option<Arc<Manifest>>,
    manifest_rx: Option<Receiver<Result<Manifest, String>>>,
    manifest_started: bool,
    firmware: FirmwareStatus,
    board_id: Option<u32>,
    fw_rx: Option<Receiver<FwMsg>>,
    fw_answer: Option<crossbeam_channel::Sender<String>>,
    // SiK
    sik: SikStatus,
    sik_rx: Option<Receiver<SikMsg>>,
    // joystick
    joy: JoystickStatus,
    joy_cfg: JoystickConfig,
    joy_worker: Option<JoystickWorker>,
    joy_scan: Option<Receiver<Result<Vec<JoystickDevice>, String>>>,
    // ADS-B
    adsb: Arc<Mutex<AdsbTable>>,
    _sbs: Option<FeedWorker>,
    // tracker
    tracker: Option<TrackerLink>,
    tracker_rx: Option<Receiver<Result<(mp_mavlink::Link, String), String>>>,
    // DroneCAN
    can: Option<DroneCanMonitor>,
    can_bus: Option<u8>,
    can_session: u64,
    can_cancel: Option<Arc<std::sync::atomic::AtomicBool>>,
    can_rx: Option<Receiver<CanMsg>>,
    can_busy: Option<String>,
    can_params: Option<(u8, Vec<GetSetResponse>)>,
    can_fw: Option<(u8, FirmwareUpdateJob)>,
    can_fw_progress: Option<(u8, f32)>,
    camera_state: BTreeMap<u8, CameraState>,
    selected_camera: Option<u8>,
    camera_job: Option<CameraJob>,
    // cameras
    cameras: CameraRegistry,
    streams: CameraStreams,
}

impl Default for HwHook {
    fn default() -> Self {
        Self::new(HwConfig::default())
    }
}

impl HwHook {
    pub fn new(cfg: HwConfig) -> HwHook {
        let adsb = Arc::new(Mutex::new(AdsbTable::new(Duration::from_secs(60))));
        let sbs =
            cfg.sbs_address
                .as_ref()
                .and_then(|addr| match std::net::TcpStream::connect(addr) {
                    Ok(s) => Some(FeedWorker::spawn(
                        SbsFeed::new(std::io::BufReader::new(s)),
                        adsb.clone(),
                    )),
                    Err(e) => {
                        log::warn!("SBS feed {addr}: {e}");
                        None
                    }
                });
        let joy_cfg = cfg
            .joystick_file
            .as_deref()
            .and_then(|p| JoystickConfig::load(p).ok())
            .unwrap_or_default();
        let mut joy = JoystickStatus {
            mapping: app_mapping(&joy_cfg),
            ..Default::default()
        };
        joy.output_pwm = [1500; 8];
        HwHook {
            cfg,
            transport: None,
            frames: None,
            vehicle_target: None,
            own: None,
            last_serial: None,
            manifest: None,
            manifest_rx: None,
            manifest_started: false,
            firmware: FirmwareStatus::default(),
            board_id: None,
            fw_rx: None,
            fw_answer: None,
            sik: SikStatus::default(),
            sik_rx: None,
            joy,
            joy_cfg,
            joy_worker: None,
            joy_scan: None,
            adsb,
            _sbs: sbs,
            tracker: None,
            tracker_rx: None,
            can: None,
            can_bus: None,
            can_session: 0,
            can_cancel: None,
            can_rx: None,
            can_busy: None,
            can_params: None,
            can_fw: None,
            can_fw_progress: None,
            camera_state: BTreeMap::new(),
            selected_camera: None,
            camera_job: None,
            cameras: CameraRegistry::new(),
            streams: Arc::default(),
        }
    }

    /// Video streams announced by cameras (VIDEO_STREAM_INFORMATION).
    pub fn camera_streams(&self) -> CameraStreams {
        self.streams.clone()
    }

    fn gcs(&self) -> MavHeader {
        self.cfg.gcs
    }

    // ---------------------------------------------------------------------------------------
    // firmware

    fn start_manifest(&mut self) {
        if self.manifest_started {
            return;
        }
        self.manifest_started = true;
        let (tx, rx) = crossbeam_channel::bounded(1);
        let (f, url) = (self.cfg.fetcher.clone(), self.cfg.manifest_url.clone());
        let spawned = std::thread::Builder::new()
            .name("mp:fw-manifest".into())
            .spawn(move || {
                let _ =
                    tx.send(firmware::fetch_manifest(f.as_ref(), &url).map_err(|e| e.to_string()));
            });
        if spawned.is_ok() {
            self.manifest_rx = Some(rx);
        }
    }

    fn board_query(&self) -> BoardQuery {
        BoardQuery {
            board_id: self.board_id,
            ..Default::default()
        }
    }

    fn refresh_options(&mut self) {
        let Some(m) = &self.manifest else { return };
        self.firmware.available = firmware_options(m, &self.board_query());
    }

    fn install(&mut self, opt: FirmwareOption, ctx: &mut HookContext<'_>) {
        if self.fw_rx.is_some() {
            ctx.result(
                "Install firmware",
                false,
                "an installation is already running",
            );
            return;
        }
        let local = PathBuf::from(&opt.version);
        let manifest = self.manifest.clone();
        if manifest.is_none() && !local.is_file() {
            self.start_manifest();
            ctx.result(
                "Install firmware",
                false,
                "firmware list not downloaded yet; try again in a moment",
            );
            return;
        }
        let board = self.board_query();
        let (fetcher, open, list, wait) = (
            self.cfg.fetcher.clone(),
            self.cfg.open_port.clone(),
            self.cfg.list_ports.clone(),
            self.cfg.bootloader_wait,
        );
        let connected = self.vehicle_target.is_some();
        let preferred = self.last_serial.as_ref().map(|(p, _)| p.clone());
        let (tx, rx) = crossbeam_channel::unbounded();
        let (answer_tx, answer_rx) = crossbeam_channel::bounded::<String>(1);
        let spawned = std::thread::Builder::new()
            .name("mp:fw-install".into())
            .spawn(move || {
                let send = |m: FwMsg| {
                    let _ = tx.send(m);
                };
                let image = if local.is_file() {
                    send(FwMsg::Progress(0.0, format!("Loading {}", local.display())));
                    firmware::load_firmware_file(&local, board.board_id).map_err(|e| e.to_string())
                } else {
                    let m = manifest.as_deref();
                    let want = FirmwareQuery {
                        vehicle_type: opt.vehicle.clone(),
                        release: ReleaseType::Official,
                        frame: None,
                    };
                    let entry = m.and_then(|m| {
                        firmware::select_candidates(m, &board, &want)
                            .into_iter()
                            .find(|e| {
                                opt.frame.is_empty() || e.platform.eq_ignore_ascii_case(&opt.frame)
                            })
                            .cloned()
                    });
                    match entry {
                        None => Err(format!("no {} firmware for this board", opt.vehicle)),
                        Some(e) => {
                            send(FwMsg::Progress(0.0, format!("Downloading {}", e.url)));
                            firmware::download_firmware(fetcher.as_ref(), &e)
                                .map_err(|e| e.to_string())
                        }
                    }
                };
                let image = match image {
                    Ok(i) => i,
                    Err(e) => return send(FwMsg::Done(Err(e))),
                };
                // ports present before the reboot (a board plugged in later shows up as new)
                let initial = list();
                let last_serial = preferred
                    .as_deref()
                    .and_then(|n| initial.iter().find(|p| p.name == n))
                    .and_then(|p| p.serial_number.clone());
                let before: Vec<String> = if connected {
                    initial.iter().map(|p| p.name.clone()).collect()
                } else {
                    Vec::new()
                };
                if connected {
                    send(FwMsg::RebootRequest);
                    std::thread::sleep(Duration::from_millis(1500));
                }
                send(FwMsg::Progress(
                    0.0,
                    "Waiting for the bootloader (plug the board in)".into(),
                ));
                let t0 = Instant::now();
                let mut asked = false;
                let port = loop {
                    let now = list();
                    let pick = if asked {
                        // the user decides; keep waiting for the answer
                        match answer_rx.recv_timeout(Duration::from_millis(250)) {
                            Ok(name) => PortPick::Use(name),
                            Err(_) => PortPick::Wait,
                        }
                    } else {
                        pick_bootloader_port(
                            &now,
                            &before,
                            if connected {
                                preferred.as_deref()
                            } else {
                                None
                            },
                            last_serial.as_deref(),
                        )
                    };
                    match pick {
                        PortPick::Use(name) => {
                            if let Ok(p) = open(&name, 115_200) {
                                break Some(p);
                            }
                        }
                        PortPick::Ask(names) => {
                            asked = true;
                            send(FwMsg::AskPort(names));
                        }
                        PortPick::Wait => {}
                    }
                    let limit = if asked {
                        wait.max(Duration::from_secs(120))
                    } else {
                        wait
                    };
                    if t0.elapsed() > limit {
                        break None;
                    }
                    if !asked {
                        std::thread::sleep(Duration::from_millis(250));
                    }
                };
                let Some(port) = port else {
                    return send(FwMsg::Done(Err("no bootloader port found".into())));
                };
                send(FwMsg::AskPort(Vec::new()));
                let job = firmware::spawn_upload(
                    port,
                    image,
                    firmware::BootloaderConfig::default(),
                    firmware::UploadOptions::default(),
                );
                for ev in job.events.iter() {
                    match ev {
                        FlashEvent::Progress { stage, fraction } => {
                            send(FwMsg::Progress(fraction, format!("{stage:?}")))
                        }
                        FlashEvent::Stage(stage) => {
                            send(FwMsg::Progress(0.0, format!("{stage:?}")))
                        }
                        FlashEvent::Identified(b) => {
                            send(FwMsg::Progress(0.0, format!("Board {b:?}")))
                        }
                        FlashEvent::Log(l) => send(FwMsg::Progress(0.0, l)),
                        FlashEvent::Finished(r) => {
                            return send(FwMsg::Done(
                                r.map(|_| "Firmware installed".to_string())
                                    .map_err(|e| e.to_string()),
                            ));
                        }
                    }
                }
                send(FwMsg::Done(Err(
                    "flash thread ended without a result".into()
                )));
            });
        match spawned {
            Ok(_) => {
                self.firmware.install_progress = Some((0.0, "Starting".into()));
                self.fw_rx = Some(rx);
                self.fw_answer = Some(answer_tx);
            }
            Err(e) => ctx.result("Install firmware", false, e.to_string()),
        }
    }

    fn poll_firmware(&mut self, ctx: &mut HookContext<'_>) {
        if let Some(rx) = &self.manifest_rx {
            match rx.try_recv() {
                Ok(Ok(m)) => {
                    self.manifest = Some(Arc::new(m));
                    self.manifest_rx = None;
                    self.refresh_options();
                }
                Ok(Err(e)) => {
                    log::warn!("firmware manifest: {e}");
                    self.manifest_rx = None;
                    self.manifest_started = false;
                }
                Err(TryRecvError::Disconnected) => self.manifest_rx = None,
                Err(TryRecvError::Empty) => {}
            }
        }
        let Some(rx) = &self.fw_rx else { return };
        let mut finished = None;
        let mut reboot = false;
        while let Ok(m) = rx.try_recv() {
            match m {
                FwMsg::Progress(f, msg) => {
                    let prev = self
                        .firmware
                        .install_progress
                        .as_ref()
                        .map(|p| p.0)
                        .unwrap_or(0.0);
                    let f = if msg.starts_with("Program")
                        || msg.starts_with("Verify")
                        || msg.starts_with("Erase")
                    {
                        f
                    } else {
                        prev.max(f)
                    };
                    self.firmware.install_progress = Some((f.clamp(0.0, 1.0), msg));
                }
                FwMsg::RebootRequest => reboot = true,
                FwMsg::AskPort(names) => self.firmware.port_choices = names,
                FwMsg::Done(r) => finished = Some(r),
            }
        }
        if reboot {
            if let (Some(t), Some((s, c))) = (&self.transport, self.vehicle_target) {
                if let Err(e) = firmware::request_reboot_to_bootloader(t.as_ref(), self.gcs(), s, c)
                {
                    ctx.toast(ToastLevel::Warning, format!("Reboot to bootloader: {e}"));
                }
            }
            ctx.request_disconnect();
        }
        if let Some(r) = finished {
            self.fw_rx = None;
            self.fw_answer = None;
            self.firmware.port_choices.clear();
            self.firmware.install_progress = None;
            match r {
                Ok(t) => {
                    ctx.toast(ToastLevel::Success, t.clone());
                    ctx.result("Install firmware", true, t);
                }
                Err(e) => {
                    ctx.toast(ToastLevel::Error, format!("Firmware install failed: {e}"));
                    ctx.result("Install firmware", false, e);
                }
            }
        }
    }

    // ---------------------------------------------------------------------------------------
    // SiK

    fn sik_port(&self) -> Option<(String, u32)> {
        self.last_serial
            .as_ref()
            .map(|(p, b)| (p.clone(), b.unwrap_or(57_600)))
    }

    fn sik_job(
        &mut self,
        what: &'static str,
        busy: &str,
        ctx: &mut HookContext<'_>,
        f: impl FnOnce(&mut SikSession<Box<dyn DevicePort>>) -> Result<SikMsg, String> + Send + 'static,
    ) {
        if self.sik_rx.is_some() {
            ctx.result(what, false, "the radio is busy");
            return;
        }
        let Some((port, baud)) = self.sik_port() else {
            ctx.result(
                what,
                false,
                "choose the radio's serial port in the connection bar first",
            );
            return;
        };
        if self.vehicle_target.is_some() && self.last_serial.is_some() {
            // the MAVLink link owns the port: release it (Mission Planner does the same)
            ctx.request_disconnect();
        }
        let open = self.cfg.open_port.clone();
        let (tx, rx) = crossbeam_channel::bounded(2);
        let spawned = std::thread::Builder::new()
            .name("mp:sik".into())
            .spawn(move || {
                std::thread::sleep(Duration::from_millis(300));
                let r = open(&port, baud)
                    .map_err(|e| format!("{port}: {e}"))
                    .and_then(|p| {
                        let mut s = SikSession::new(p, SikConfig::default());
                        s.enter_command_mode().map_err(|e| e.to_string())?;
                        let r = f(&mut s);
                        let _ = s.exit_command_mode();
                        r
                    });
                let _ = tx.send(r.unwrap_or_else(|e| SikMsg::Done(Err(e))));
            });
        match spawned {
            Ok(_) => {
                self.sik.busy = Some(busy.to_string());
                self.sik_rx = Some(rx);
            }
            Err(e) => ctx.result(what, false, e.to_string()),
        }
    }

    fn sik_firmware(&mut self, path: String, ctx: &mut HookContext<'_>) {
        if self.sik_rx.is_some() {
            ctx.result("SiK firmware", false, "the radio is busy");
            return;
        }
        let Some((port, baud)) = self.sik_port() else {
            ctx.result(
                "SiK firmware",
                false,
                "choose the radio's serial port in the connection bar first",
            );
            return;
        };
        let text = match std::fs::read_to_string(&path) {
            Ok(t) => t,
            Err(e) => return ctx.result("SiK firmware", false, format!("{path}: {e}")),
        };
        let img = match mp_hw::sik::SikImage::parse(&text) {
            Ok(i) => i,
            Err(e) => return ctx.result("SiK firmware", false, format!("{path}: {e}")),
        };
        if self.vehicle_target.is_some() {
            ctx.request_disconnect();
        }
        let open = self.cfg.open_port.clone();
        let (tx, rx) = crossbeam_channel::unbounded();
        let spawned = std::thread::Builder::new()
            .name("mp:sik-fw".into())
            .spawn(move || {
                std::thread::sleep(Duration::from_millis(300));
                let r = sik_upload(&open, &port, baud, &img, &tx);
                let _ = tx.send(SikMsg::Done(r));
            });
        match spawned {
            Ok(_) => {
                self.sik.busy = Some("Uploading radio firmware…".into());
                self.sik.upload_progress = Some(0.0);
                self.sik_rx = Some(rx);
            }
            Err(e) => ctx.result("SiK firmware", false, e.to_string()),
        }
    }

    fn poll_sik(&mut self, ctx: &mut HookContext<'_>) {
        let Some(rx) = self.sik_rx.clone() else {
            return;
        };
        let mut msg = rx.try_recv();
        while let Ok(SikMsg::Progress(f)) = msg {
            self.sik.upload_progress = Some(f.clamp(0.0, 1.0));
            msg = rx.try_recv();
        }
        match msg {
            Ok(SikMsg::Progress(_)) => return,
            Ok(SikMsg::Loaded {
                local,
                remote,
                rssi,
            }) => {
                let n = local.params.len();
                self.sik.local = Some(local);
                self.sik.remote = remote;
                if rssi.is_some() {
                    self.sik.rssi = rssi;
                }
                ctx.result("SiK load", true, format!("{n} parameters"));
            }
            Ok(SikMsg::Done(r)) => match r {
                Ok(t) => ctx.result("SiK", true, t),
                Err(e) => {
                    ctx.toast(ToastLevel::Error, format!("SiK radio: {e}"));
                    ctx.result("SiK", false, e);
                }
            },
            Err(TryRecvError::Empty) => return,
            Err(TryRecvError::Disconnected) => ctx.result("SiK", false, "radio thread ended"),
        }
        self.sik.busy = None;
        self.sik.upload_progress = None;
        self.sik_rx = None;
    }

    // ---------------------------------------------------------------------------------------
    // joystick

    fn scan_joysticks(&mut self, ctx: &mut HookContext<'_>) {
        if !self.cfg.joystick_enabled {
            ctx.result("Joystick", false, "joystick support disabled");
            return;
        }
        let (tx, rx) = crossbeam_channel::bounded(1);
        let spawned = std::thread::Builder::new()
            .name("mp:joy-scan".into())
            .spawn(move || {
                let r = GilrsBackend::new().map_err(|e| e.to_string()).map(|mut b| {
                    b.devices()
                        .into_iter()
                        .map(|d| JoystickDevice {
                            id: u32::try_from(d.id).unwrap_or(u32::MAX),
                            name: d.name,
                            axes: mp_hw::joystick::GILRS_AXES.len() as u8,
                            buttons: mp_hw::joystick::GILRS_BUTTONS.len() as u8,
                        })
                        .collect()
                });
                let _ = tx.send(r);
            });
        if spawned.is_ok() {
            self.joy_scan = Some(rx);
        }
    }

    fn apply_joystick_config(&mut self) {
        if let Some(w) = &self.joy_worker {
            w.set_config(self.joy_cfg.clone());
        }
        if let Some(p) = &self.cfg.joystick_file {
            if let Some(d) = p.parent() {
                let _ = std::fs::create_dir_all(d);
            }
            if let Err(e) = self.joy_cfg.save(p) {
                log::warn!("joystick config: {e}");
            }
        }
    }

    fn enable_joystick(&mut self, on: bool, ctx: &mut HookContext<'_>) {
        if let Some(w) = self.joy_worker.take() {
            w.stop();
        }
        self.joy.enabled = false;
        if !on {
            return;
        }
        let (Some(t), Some((s, c))) = (self.transport.clone(), self.vehicle_target) else {
            ctx.result("Joystick", false, "connect to a vehicle first");
            return;
        };
        if !self.cfg.joystick_enabled {
            ctx.result("Joystick", false, "joystick support disabled");
            return;
        }
        self.joy_cfg.target_system = s;
        self.joy_cfg.target_component = c;
        self.joy_worker = Some(JoystickWorker::spawn(
            GilrsBackend::new,
            self.joy_cfg.clone(),
            t,
            self.gcs(),
        ));
        self.joy.enabled = true;
    }

    // ---------------------------------------------------------------------------------------
    // tracker

    fn tracker_connect(&mut self, kind: ConnectionKind, ctx: &mut HookContext<'_>) {
        self.tracker_disconnect();
        let desc = kind.describe();
        let (tx, rx) = crossbeam_channel::bounded(1);
        let cfg = mp_mavlink::LinkConfig::default();
        let spawned = std::thread::Builder::new()
            .name("mp:tracker-connect".into())
            .spawn(move || {
                let r = crate::convert::connection_spec(&kind)
                    .and_then(|spec| mp_mavlink::Link::open(spec, cfg).map_err(|e| e.to_string()));
                let _ = tx.send(r.map(|l| (l, desc)));
            });
        match spawned {
            Ok(_) => self.tracker_rx = Some(rx),
            Err(e) => ctx.result("Tracker", false, e.to_string()),
        }
    }

    fn tracker_disconnect(&mut self) {
        self.tracker_rx = None;
        if let Some(mut t) = self.tracker.take() {
            if let Some(f) = t.forwarder.take() {
                f.stop();
            }
            t.vehicle.close();
        }
    }

    fn poll_tracker(&mut self, ctx: &mut HookContext<'_>) {
        if let Some(rx) = &self.tracker_rx {
            match rx.try_recv() {
                Ok(Ok((link, desc))) => {
                    self.tracker_rx = None;
                    let link = Arc::new(link);
                    let t: Arc<dyn MavTransport> = link.clone();
                    let vehicle = Arc::new(Vehicle::new(
                        t,
                        self.cfg.gcs.system_id as u8,
                        self.cfg.gcs.component_id,
                    ));
                    let _ = vehicle.params().fetch_all();
                    self.tracker = Some(TrackerLink {
                        vehicle,
                        _link: link,
                        forwarder: None,
                        desc: desc.clone(),
                    });
                    ctx.toast(ToastLevel::Success, format!("Tracker connected ({desc})"));
                    ctx.result("Tracker", true, desc);
                }
                Ok(Err(e)) => {
                    self.tracker_rx = None;
                    ctx.result("Tracker", false, e);
                }
                Err(TryRecvError::Disconnected) => self.tracker_rx = None,
                Err(TryRecvError::Empty) => {}
            }
        }
        // (re)start forwarding the vehicle position once both ends exist
        let (Some(tr), Some(vt), Some((sys, _))) = (
            self.tracker.as_mut(),
            self.transport.as_ref(),
            self.vehicle_target,
        ) else {
            return;
        };
        if tr.forwarder.is_none() {
            let link: Arc<dyn MavTransport> = tr._link.clone();
            tr.forwarder = Some(mp_hw::tracker::TrackerForwarder::spawn(
                vt.subscribe(),
                link,
                self.cfg.gcs,
                sys,
                Duration::from_millis(100),
            ));
        }
    }

    fn tracker_status(&self) -> TrackerStatus {
        let Some(t) = &self.tracker else {
            return TrackerStatus::default();
        };
        let st = t.vehicle.state();
        let mode = TRACKER_MODES
            .iter()
            .find(|(_, n)| *n == st.mode.number)
            .map(|(m, _)| m.to_string())
            .unwrap_or_else(|| st.mode.name.clone());
        let pos = st
            .position
            .as_ref()
            .map(|p| (p.lat, p.lon, f64::from(p.alt_msl)))
            .unwrap_or_default();
        let mut s = TrackerStatus {
            connected: st.last_heartbeat.is_some() && !st.link_lost,
            link: t.desc.clone(),
            mode,
            yaw_deg: st.attitude.yaw.to_degrees(),
            pitch_deg: st.attitude.pitch.to_degrees(),
            lat: pos.0,
            lon: pos.1,
            alt_m: pos.2,
            yaw_pwm: st.servo_out[0],
            pitch_pwm: st.servo_out[1],
            params: t
                .vehicle
                .params()
                .table()
                .params
                .iter()
                .map(|(k, p)| (k.clone(), p.value.as_f64()))
                .collect(),
            ..Default::default()
        };
        if let Some((lat, lon, alt, _)) = self.own {
            let cfg = mp_hw::tracker::TrackerConfig {
                home: mp_hw::geo::GeoPoint {
                    lat: pos.0,
                    lon: pos.1,
                    alt: pos.2,
                },
                ..Default::default()
            };
            let out = cfg.compute(mp_hw::geo::GeoPoint { lat, lon, alt });
            s.target_yaw_deg = out.look.bearing_deg as f32;
            s.target_pitch_deg = out.look.elevation_deg as f32;
        }
        s
    }

    // ---------------------------------------------------------------------------------------
    // frames

    fn drain_frames(&mut self) {
        let Some(rx) = self.frames.clone() else {
            return;
        };
        let adsb_table = self.adsb.clone();
        let mut adsb = adsb_table.lock();
        let mut streams_changed = false;
        for _ in 0..2000 {
            let Ok(f) = rx.try_recv() else { break };
            adsb.handle_frame(&f);
            if self
                .vehicle_target
                .is_some_and(|(s, _)| u32::from(s) == f.header.system_id)
                && matches!(
                    &f.msg,
                    MavMessage::CAMERA_INFORMATION(_)
                        | MavMessage::VIDEO_STREAM_INFORMATION(_)
                        | MavMessage::CAMERA_IMAGE_CAPTURED(_)
                        | MavMessage::CAMERA_CAPTURE_STATUS(_)
                )
            {
                streams_changed |= self.cameras.handle_frame(&f);
                let component = f.header.component_id;
                self.selected_camera.get_or_insert(component);
                let state = self.camera_state.entry(component).or_default();
                match &f.msg {
                    MavMessage::CAMERA_IMAGE_CAPTURED(_) => {
                        state.images = state.images.saturating_add(1)
                    }
                    MavMessage::CAMERA_CAPTURE_STATUS(d) => {
                        state.recording = Some(d.video_status == 1);
                        state.last_status = Some(f.rx_time);
                    }
                    _ => {}
                }
            }
            match &f.msg {
                MavMessage::RADIO_STATUS(d) => {
                    if self.sik_rx.is_none() {
                        self.sik.rssi = Some(SikRssi {
                            local_rssi: d.rssi,
                            remote_rssi: d.remrssi,
                            local_noise: d.noise,
                            remote_noise: d.remnoise,
                            rx_errors: d.rxerrors,
                            fixed: d.fixed,
                            tx_buffer_pct: d.txbuf,
                        });
                    }
                }
                MavMessage::AUTOPILOT_VERSION(d) => {
                    let id = d.board_version >> 16;
                    if id != 0 && self.board_id != Some(id) {
                        self.board_id = Some(id);
                        self.firmware.board = format!(
                            "board id {id} (USB {:04x}:{:04x})",
                            d.vendor_id, d.product_id
                        );
                        let (ma, mi, pa, _) =
                            mp_core::modes::decode_sw_version(d.flight_sw_version);
                        self.firmware.installed = format!("{ma}.{mi}.{pa}");
                        self.firmware.git_hash = d
                            .flight_custom_version
                            .iter()
                            .take_while(|b| **b != 0)
                            .map(|b| *b as char)
                            .collect();
                        self.refresh_options();
                    }
                }
                _ => {}
            }
        }
        drop(adsb);
        if streams_changed {
            *self.streams.lock() = self.cameras.streams.values().cloned().collect();
        }
    }

    fn camera_status(&self) -> app::CameraStatus {
        let selected = self.selected_camera.or(self.vehicle_target.map(|t| t.1));
        let state = selected.and_then(|c| self.camera_state.get(&c));
        let recording = state.and_then(|s| s.recording);
        app::CameraStatus {
            selected,
            components: self.camera_state.keys().copied().collect(),
            pending: self.camera_job.as_ref().map(|j| j.what.to_owned()),
            recording_known: recording.is_some(),
            cameras: self
                .cameras
                .cameras
                .values()
                .map(|c| app::CameraDevice {
                    sysid: c.sysid,
                    compid: c.compid,
                    vendor: c.vendor.clone(),
                    model: c.model.clone(),
                    firmware: c.firmware_version.clone(),
                    resolution: c.resolution,
                    can_capture_image: c.can_capture_image,
                    can_capture_video: c.can_capture_video,
                })
                .collect(),
            streams: self
                .cameras
                .streams
                .values()
                .filter(|s| Some(s.compid) == selected)
                .map(app_stream)
                .collect(),
            recording: recording.unwrap_or(false),
            images_captured: state.map_or(0, |s| s.images),
        }
    }

    /// Send a camera COMMAND_LONG to the vehicle.
    fn camera_cmd(
        &mut self,
        ctx: &mut HookContext<'_>,
        what: &'static str,
        cmd: MavCmd,
        p: [f32; 7],
    ) {
        let (Some(v), Some((_, autopilot))) = (&ctx.vehicle, self.vehicle_target) else {
            return ctx.result(what, false, "connect to a vehicle first");
        };
        if self.camera_job.is_some() {
            return ctx.result(what, false, "camera command already pending");
        }
        let component = if cmd == MavCmd::MAV_CMD_DO_DIGICAM_CONTROL {
            autopilot
        } else {
            self.selected_camera.unwrap_or(autopilot)
        };
        let recording = match cmd {
            MavCmd::MAV_CMD_VIDEO_START_CAPTURE => Some(true),
            MavCmd::MAV_CMD_VIDEO_STOP_CAPTURE => Some(false),
            _ => None,
        };
        self.camera_job = Some(CameraJob {
            component,
            recording,
            what,
            started: Instant::now(),
            task: v.commands().long_once_to(component, cmd, p),
        });
    }

    fn poll_camera(&mut self, ctx: &mut HookContext<'_>) {
        let Some(job) = self.camera_job.take() else {
            return;
        };
        match job.task.poll() {
            None => self.camera_job = Some(job),
            Some(Err(e)) => ctx.result(job.what, false, e.to_string()),
            Some(Ok(_)) => {
                if let Some(on) = job.recording {
                    let state = self.camera_state.entry(job.component).or_default();
                    // A status report received during the transaction takes precedence.
                    if state.last_status.is_none_or(|t| t < job.started) {
                        state.recording = Some(on);
                    }
                }
                ctx.result(job.what, true, "acknowledged");
            }
        }
    }

    /// Only address nodes on the currently monitored bus.
    fn can_config(&self) -> Option<(Arc<dyn MavTransport>, MonitorConfig)> {
        let t = self.transport.clone()?;
        let (target_system, target_component) = self.vehicle_target?;
        let cfg = MonitorConfig {
            target_system,
            target_component,
            bus: self.can_bus?.checked_sub(1)?,
            ..Default::default()
        };
        Some((t, cfg))
    }

    fn can_job(
        &mut self,
        what: &str,
        busy: String,
        ctx: &mut HookContext<'_>,
        f: impl FnOnce(&mut ServiceClient) -> Result<CanMsg, String> + Send + 'static,
    ) {
        if self.can_rx.is_some() || self.can_fw.is_some() {
            ctx.result(what, false, "a DroneCAN request is already running");
            return;
        }
        let Some((t, cfg)) = self.can_config() else {
            ctx.result(what, false, "start MAVCAN first");
            return;
        };
        let header = self.gcs();
        let what2 = what.to_string();
        let (tx, rx) = crossbeam_channel::bounded(1);
        let mut client = ServiceClient::new(t, header, cfg);
        let cancel = client.cancellation_flag();
        let spawned = std::thread::Builder::new()
            .name("mp:dronecan-svc".into())
            .spawn(move || {
                let r = f(&mut client).unwrap_or_else(|e| CanMsg::Done(what2, Err(e)));
                let _ = tx.send(r);
            });
        match spawned {
            Ok(_) => {
                self.can_busy = Some(busy);
                self.can_cancel = Some(cancel);
                self.can_rx = Some(rx);
            }
            Err(e) => ctx.result(what, false, e.to_string()),
        }
    }

    fn can_update(&mut self, node: u8, path: String, ctx: &mut HookContext<'_>) {
        if self.can_fw.is_some() || self.can_rx.is_some() {
            ctx.result(
                "CAN firmware",
                false,
                "a DroneCAN operation is already running",
            );
            return;
        }
        let Some((t, cfg)) = self.can_config() else {
            ctx.result("CAN firmware", false, "start MAVCAN first");
            return;
        };
        let image = match std::fs::read(&path) {
            Ok(b) if !b.is_empty() => b,
            Ok(_) => return ctx.result("CAN firmware", false, format!("{path} is empty")),
            Err(e) => return ctx.result("CAN firmware", false, format!("{path}: {e}")),
        };
        let job = mp_hw::dronecan::spawn_firmware_update(
            t,
            self.gcs(),
            cfg,
            node,
            image,
            "fw.bin",
            Duration::from_secs(30),
        );
        self.can_fw = Some((node, job));
        self.can_fw_progress = Some((node, 0.0));
    }

    fn poll_can(&mut self, ctx: &mut HookContext<'_>) {
        if let Some(rx) = &self.can_rx {
            let msg = match rx.try_recv() {
                Ok(m) => Some(m),
                Err(TryRecvError::Empty) => return self.poll_can_fw(ctx),
                Err(TryRecvError::Disconnected) => None,
            };
            self.can_rx = None;
            self.can_cancel = None;
            self.can_busy = None;
            match msg {
                Some(CanMsg::Params(n, l)) => {
                    ctx.result("CAN params", true, format!("{} parameters", l.len()));
                    self.can_params = Some((n, l));
                }
                Some(CanMsg::Param(n, r)) => {
                    if let Some((pn, l)) = &mut self.can_params {
                        if *pn == n {
                            if let Some(p) = l.iter_mut().find(|p| p.name == r.name) {
                                *p = r.clone();
                            }
                        }
                    }
                    ctx.result(
                        "CAN param",
                        !r.name.is_empty(),
                        format!("{} = {:?}", r.name, r.value),
                    );
                }
                Some(CanMsg::Done(what, r)) => match r {
                    Ok(t) => ctx.result(what, true, t),
                    Err(e) => ctx.result(what, false, e),
                },
                None => ctx.result("DroneCAN", false, "service thread ended"),
            }
        }
        self.poll_can_fw(ctx);
    }

    fn poll_can_fw(&mut self, ctx: &mut HookContext<'_>) {
        let Some((node, job)) = &self.can_fw else {
            return;
        };
        let node = *node;
        let mut done = None;
        while let Ok(ev) = job.events.try_recv() {
            match ev {
                FirmwareUpdateEvent::Accepted => {
                    ctx.toast(ToastLevel::Info, format!("Node {node} accepted the update"))
                }
                FirmwareUpdateEvent::Progress { offset, size } => {
                    let f = if size > 0 {
                        (offset as f64 / size as f64) as f32
                    } else {
                        0.0
                    };
                    self.can_fw_progress = Some((node, f.clamp(0.0, 1.0)));
                }
                FirmwareUpdateEvent::Finished(r) => done = Some(r),
            }
        }
        if let Some(r) = done {
            self.can_fw = None;
            self.can_fw_progress = None;
            match r {
                Ok(()) => ctx.result("CAN firmware", true, format!("node {node} updated")),
                Err(e) => ctx.result("CAN firmware", false, format!("node {node}: {e}")),
            }
        }
    }

    // Commands can arrive between selection changes and the next periodic tick.
    fn sync_target(&mut self, ctx: &HookContext<'_>) {
        // follow the vehicle link
        let same = match (&self.transport, &ctx.transport) {
            (Some(a), Some(b)) => Arc::ptr_eq(a, b),
            (None, None) => true,
            _ => false,
        };
        if !same {
            self.transport = ctx.transport.clone();
            if let Some(w) = self.joy_worker.take() {
                w.stop();
                self.joy.enabled = false;
            }
            if let Some(t) = &mut self.tracker {
                if let Some(f) = t.forwarder.take() {
                    f.stop();
                }
            }
        }
        let target = ctx
            .vehicle
            .as_ref()
            .and_then(|v| v.target())
            .map(|t| (t.sysid, t.compid));
        if !same || target != self.vehicle_target {
            self.reset_devices();
            self.frames = ctx.transport.as_ref().map(|t| t.subscribe());
            self.vehicle_target = target;
        }
    }

    fn reset_can(&mut self) {
        self.can_session = self.can_session.wrapping_add(1);
        if let Some(cancel) = self.can_cancel.take() {
            cancel.store(true, std::sync::atomic::Ordering::Relaxed);
        }
        if let Some(m) = self.can.take() {
            m.stop();
        }
        if let Some((_, job)) = self.can_fw.take() {
            job.cancel();
        }
        self.can_bus = None;
        self.can_params = None;
        self.can_fw_progress = None;
        self.can_busy = None;
        self.can_rx = None;
    }

    fn reset_devices(&mut self) {
        self.reset_can();
        if let Some(job) = self.camera_job.take() {
            job.task.cancel();
        }
        self.camera_state.clear();
        self.selected_camera = None;
        self.cameras = CameraRegistry::new();
        self.streams.lock().clear();
    }
}

/// AT&UPDATE at the radio's baud, then program the image through the SiK bootloader at 115200.
fn sik_upload(
    open: &PortOpener,
    port: &str,
    baud: u32,
    img: &mp_hw::sik::SikImage,
    tx: &crossbeam_channel::Sender<SikMsg>,
) -> Result<String, String> {
    // radios already in the bootloader (an earlier failed upload) answer at 115200 directly
    let p = open(port, baud).map_err(|e| format!("{port}: {e}"))?;
    let mut s = SikSession::new(p, SikConfig::default());
    if s.enter_command_mode().is_ok() {
        drop(s.enter_bootloader().map_err(|e| e.to_string())?);
        std::thread::sleep(Duration::from_millis(1000));
    } else {
        drop(s);
    }
    let p = open(port, 115_200).map_err(|e| format!("{port}: {e}"))?;
    let mut up = mp_hw::sik::SikUploader::new(p, mp_hw::sik::SikUploadConfig::default());
    let cancel = std::sync::atomic::AtomicBool::new(false);
    let (board, freq) = up
        .upload(
            img,
            &mut |f| {
                let _ = tx.send(SikMsg::Progress(f));
            },
            &cancel,
        )
        .map_err(|e| e.to_string())?;
    Ok(format!(
        "radio firmware installed ({board:?}, frequency code {freq})"
    ))
}

/// One card per vehicle type: the latest official build for the board (any board when unknown).
pub fn firmware_options(m: &Manifest, board: &BoardQuery) -> Vec<FirmwareOption> {
    let mut by_type: BTreeMap<String, FirmwareOption> = BTreeMap::new();
    for e in &m.entries {
        if board.board_id.is_some() && e.board_id != board.board_id {
            continue;
        }
        if e.release != ReleaseType::Official
            || !e.format.is_flashable()
            || e.vehicle_type == "AP_Periph"
        {
            continue;
        }
        let opt = FirmwareOption {
            vehicle: e.vehicle_type.clone(),
            version: e.version.clone().unwrap_or_else(|| "latest".into()),
            frame: if board.board_id.is_some() {
                e.platform.clone()
            } else {
                String::new()
            },
        };
        let better = by_type
            .get(&e.vehicle_type)
            .is_none_or(|old| e.latest && old.version != opt.version);
        if better {
            by_type.insert(e.vehicle_type.clone(), opt);
        }
    }
    by_type.into_values().collect()
}

/// mp-hw video stream → GUI stream.
pub fn app_stream(s: &VideoStream) -> app::CameraStream {
    app::CameraStream {
        sysid: s.sysid,
        compid: s.compid,
        stream_id: s.stream_id,
        name: s.name.clone(),
        uri: s.uri.clone(),
        playback_url: s.playback_url(),
        kind: format!("{:?}", s.kind),
        encoding: format!("{:?}", s.encoding),
        resolution: s.resolution,
        framerate: s.framerate,
        bitrate_bps: s.bitrate_bps,
        hfov_deg: s.hfov_deg,
        running: s.running,
        thermal: s.thermal,
    }
}

/// mp-hw SiK params + identity → GUI radio.
pub fn app_radio(id: &RadioIdentity, p: &SikParams) -> SikRadio {
    SikRadio {
        version: id.version.clone(),
        board: id.board_type.clone().unwrap_or_default(),
        frequency: id.board_frequency.clone().unwrap_or_default(),
        params: p
            .params
            .iter()
            .map(|x| {
                let (options, range) = match param_meta(&x.name).map(|m| m.kind) {
                    Some(ParamKind::Options(o)) => (o.to_vec(), None),
                    Some(ParamKind::Bool) => (vec![0, 1], None),
                    Some(ParamKind::Range(a, b)) => (Vec::new(), Some((a, b))),
                    Some(ParamKind::ReadOnly) | None => (Vec::new(), None),
                };
                app::SikParam {
                    reg: x.reg,
                    name: x.name.clone(),
                    value: x.value,
                    options,
                    range,
                }
            })
            .collect(),
    }
}

/// GUI radio → mp-hw params.
pub fn hw_params(r: &SikRadio) -> SikParams {
    SikParams {
        params: r
            .params
            .iter()
            .map(|p| mp_hw::sik::SikParam {
                reg: p.reg,
                name: p.name.clone(),
                value: p.value,
            })
            .collect(),
    }
}

fn clamp_u8(v: u32) -> u8 {
    u8::try_from(v).unwrap_or(u8::MAX)
}

/// GUI mapping ↔ mp-hw joystick config.
pub fn hw_joystick_config(
    m: &JoystickMapping,
    base: &JoystickConfig,
    vt: app::VehicleType,
) -> JoystickConfig {
    let mut cfg = base.clone();
    for (i, a) in m.channels.iter().enumerate() {
        let src = a
            .axis
            .map(|index| InputSource::Axis {
                index: usize::from(index),
            })
            .unwrap_or(InputSource::None);
        let prev = cfg.channels.get(i).copied().unwrap_or_default();
        let ch = ChannelMapping {
            source: src,
            reverse: a.reverse,
            deadzone: a.deadzone,
            expo: a.expo,
            ..prev
        };
        if let Some(c) = cfg.channels.get_mut(i) {
            *c = ch;
        }
    }
    cfg.buttons = m
        .buttons
        .iter()
        .enumerate()
        .filter_map(|(button, a)| {
            let action = match a {
                JoyButtonAction::None
                | JoyButtonAction::MountMode
                | JoyButtonAction::SubFunction(_) => return None,
                JoyButtonAction::Arm => ButtonAction::Arm,
                JoyButtonAction::Disarm => ButtonAction::Disarm,
                JoyButtonAction::ChangeMode(name) => ButtonAction::ChangeMode {
                    custom_mode: crate::convert::mode_number(vt, name)?,
                },
                JoyButtonAction::DoSetServo { channel, pwm } => ButtonAction::SetServo {
                    servo: *channel,
                    pwm: *pwm,
                },
                JoyButtonAction::DoSetRelay { relay, on } => ButtonAction::SetRelay {
                    relay: *relay,
                    on: *on,
                },
                JoyButtonAction::DigicamControl => ButtonAction::Digicam,
            };
            Some(ButtonMapping { button, action })
        })
        .collect();
    cfg.output = if m.manual_control {
        OutputMode::ManualControl
    } else {
        OutputMode::RcOverride
    };
    cfg
}

pub fn app_mapping(cfg: &JoystickConfig) -> JoystickMapping {
    let mut m = JoystickMapping {
        manual_control: cfg.output == OutputMode::ManualControl,
        ..Default::default()
    };
    for (d, c) in m.channels.iter_mut().zip(cfg.channels.iter()) {
        d.axis = match c.source {
            InputSource::Axis { index } => u8::try_from(index).ok(),
            _ => None,
        };
        d.reverse = c.reverse;
        d.deadzone = c.deadzone;
        d.expo = c.expo;
    }
    let n = cfg.buttons.iter().map(|b| b.button + 1).max().unwrap_or(0);
    m.buttons = vec![JoyButtonAction::None; n];
    for b in &cfg.buttons {
        let a = match &b.action {
            ButtonAction::Arm => JoyButtonAction::Arm,
            ButtonAction::Disarm => JoyButtonAction::Disarm,
            ButtonAction::ChangeMode { custom_mode } => {
                JoyButtonAction::ChangeMode(format!("Mode({custom_mode})"))
            }
            ButtonAction::SetServo { servo, pwm } => JoyButtonAction::DoSetServo {
                channel: *servo,
                pwm: *pwm,
            },
            ButtonAction::SetRelay { relay, on } => JoyButtonAction::DoSetRelay {
                relay: *relay,
                on: *on,
            },
            ButtonAction::Digicam => JoyButtonAction::DigicamControl,
            ButtonAction::None | ButtonAction::Command { .. } => JoyButtonAction::None,
        };
        if let Some(slot) = m.buttons.get_mut(b.button) {
            *slot = a;
        }
    }
    m
}

fn threat_level(l: mp_hw::adsb::ThreatLevel) -> ThreatLevel {
    use mp_hw::adsb::ThreatLevel as T;
    match l {
        T::None => ThreatLevel::None,
        T::Advisory => ThreatLevel::Low,
        T::Warning | T::Danger => ThreatLevel::High,
    }
}

impl BackendHook for HwHook {
    fn name(&self) -> &str {
        "hw"
    }

    fn observe(&mut self, cmd: &Command) {
        if let Command::Connect(req) = cmd {
            self.last_serial = match &req.kind {
                ConnectionKind::Serial { port, baud } => Some((port.clone(), *baud)),
                _ => None,
            };
        }
    }

    fn handles(&self, cmd: &Command) -> bool {
        use Command as C;
        matches!(
            cmd,
            C::InstallFirmware(_)
                | C::JoystickRefresh
                | C::JoystickSelect(_)
                | C::JoystickEnable(_)
                | C::JoystickSetMapping(_)
                | C::SikLoad
                | C::SikSave { .. }
                | C::SikResetDefaults
                | C::SikUploadFirmware(_)
                | C::CanStartBus(_)
                | C::CanRefreshNodes
                | C::CanRestartNode(_)
                | C::CanReadNodeParams(_)
                | C::CanSetNodeParam { .. }
                | C::CanUpdateFirmware { .. }
                | C::CanSaveNodeParams(_)
                | C::CanEraseNodeParams(_)
                | C::FirmwareSelectPort(_)
                | C::CameraRefresh
                | C::CameraSelect(_)
                | C::CameraCapture
                | C::CameraTrigger
                | C::CameraRecord(_)
                | C::TrackerConnect(_)
                | C::TrackerDisconnect
                | C::TrackerSetMode(_)
                | C::TrackerSetHomeHere
                | C::TrackerServoTest { .. }
                | C::TrackerSetParam { .. }
        )
    }

    fn handle(&mut self, cmd: Command, ctx: &mut HookContext<'_>) {
        use Command as C;
        self.sync_target(ctx);
        match cmd {
            C::InstallFirmware(opt) => self.install(opt, ctx),
            C::SikLoad => self.sik_job("SiK load", "Reading radio settings…", ctx, |s| {
                let lid = s.identify(Side::Local).map_err(|e| e.to_string())?;
                let lp = s.read_params(Side::Local).map_err(|e| e.to_string())?;
                let remote = match (s.identify(Side::Remote), s.read_params(Side::Remote)) {
                    (Ok(id), Ok(p)) if !p.params.is_empty() => Some(app_radio(&id, &p)),
                    _ => None,
                };
                let rssi = s.rssi(Side::Local).ok().map(|r| SikRssi {
                    local_rssi: clamp_u8(r.local_rssi),
                    remote_rssi: clamp_u8(r.remote_rssi),
                    local_noise: clamp_u8(r.local_noise),
                    remote_noise: clamp_u8(r.remote_noise),
                    rx_errors: u16::try_from(r.rx_errors).unwrap_or(u16::MAX),
                    fixed: u16::try_from(r.ecc_corrected).unwrap_or(u16::MAX),
                    tx_buffer_pct: 0,
                });
                Ok(SikMsg::Loaded {
                    local: app_radio(&lid, &lp),
                    remote,
                    rssi,
                })
            }),
            C::SikSave { local, remote } => {
                self.sik_job("SiK save", "Writing radio settings…", ctx, move |s| {
                    let mut n = 0;
                    if let Some(r) = &remote {
                        let cur = s.read_params(Side::Remote).map_err(|e| e.to_string())?;
                        n += s
                            .apply(Side::Remote, &cur, &hw_params(r))
                            .map_err(|e| e.to_string())?;
                        s.save(Side::Remote).map_err(|e| e.to_string())?;
                    }
                    let cur = s.read_params(Side::Local).map_err(|e| e.to_string())?;
                    n += s
                        .apply(Side::Local, &cur, &hw_params(&local))
                        .map_err(|e| e.to_string())?;
                    s.save(Side::Local).map_err(|e| e.to_string())?;
                    if remote.is_some() {
                        let _ = s.reboot(Side::Remote);
                    }
                    let _ = s.reboot(Side::Local);
                    Ok(SikMsg::Done(Ok(format!(
                        "{n} settings written; radios rebooting"
                    ))))
                })
            }
            C::SikResetDefaults => self.sik_job("SiK reset", "Restoring defaults…", ctx, |s| {
                let remote = s
                    .factory_reset(Side::Remote)
                    .and_then(|_| s.save(Side::Remote))
                    .is_ok();
                s.factory_reset(Side::Local).map_err(|e| e.to_string())?;
                s.save(Side::Local).map_err(|e| e.to_string())?;
                if remote {
                    let _ = s.reboot(Side::Remote);
                }
                let _ = s.reboot(Side::Local);
                Ok(SikMsg::Done(Ok(if remote {
                    "both radios reset".into()
                } else {
                    "local radio reset".into()
                })))
            }),
            C::SikUploadFirmware(path) => self.sik_firmware(path, ctx),
            C::JoystickRefresh => self.scan_joysticks(ctx),
            C::JoystickSelect(id) => {
                self.joy.selected = id;
                self.joy_cfg.device_name = id
                    .and_then(|i| self.joy.devices.iter().find(|d| d.id == i))
                    .map(|d| d.name.clone());
                self.apply_joystick_config();
            }
            C::JoystickEnable(on) => self.enable_joystick(on, ctx),
            C::JoystickSetMapping(m) => {
                let vt = ctx
                    .vehicle
                    .as_ref()
                    .map(|v| crate::convert::app_vehicle_type(v.state().vehicle_type))
                    .unwrap_or_default();
                self.joy_cfg = hw_joystick_config(&m, &self.joy_cfg, vt);
                self.joy.mapping = m;
                self.apply_joystick_config();
                ctx.result("Joystick mapping", true, "saved");
            }
            C::CanStartBus(bus) => {
                let (Some(t), Some((s, c))) = (self.transport.clone(), self.vehicle_target) else {
                    ctx.result("DroneCAN", false, "connect to a vehicle first");
                    return;
                };
                if bus == 0 || self.can_fw.is_some() {
                    return ctx.result(
                        "DroneCAN",
                        false,
                        "invalid bus or firmware update in progress",
                    );
                }
                self.reset_can();
                let cfg = MonitorConfig {
                    target_system: s,
                    target_component: c,
                    bus: bus.saturating_sub(1),
                    ..Default::default()
                };
                self.can = Some(DroneCanMonitor::spawn(t, self.gcs(), cfg));
                self.can_bus = Some(bus);
                ctx.result("DroneCAN", true, format!("forwarding bus {bus}"));
            }
            C::CanRefreshNodes => ctx.result(
                "DroneCAN",
                self.can.is_some(),
                if self.can.is_some() {
                    "node list refreshes continuously"
                } else {
                    "start MAVCAN first"
                },
            ),
            C::CanRestartNode(node) => self.can_job(
                "CAN restart",
                format!("Restarting node {node}…"),
                ctx,
                move |c| {
                    let t = c
                        .call(
                            node,
                            RESTART_NODE_ID,
                            RESTART_NODE_SIGNATURE,
                            &restart_node_payload(),
                            Duration::from_secs(2),
                        )
                        .map_err(|e| e.to_string())?;
                    // response: bool ok (first bit)
                    let ok = t.payload.first().is_some_and(|b| b & 0x80 != 0);
                    Ok(CanMsg::Done(
                        "CAN restart".into(),
                        if ok {
                            Ok(format!("node {node} restarting"))
                        } else {
                            Err(format!("node {node} refused to restart"))
                        },
                    ))
                },
            ),
            C::CanReadNodeParams(node) => self.can_job(
                "CAN params",
                format!("Reading node {node} parameters…"),
                ctx,
                move |c| {
                    c.param_list(node, Duration::from_millis(500))
                        .map(|l| CanMsg::Params(node, l))
                        .map_err(|e| e.to_string())
                },
            ),
            C::CanSetNodeParam { node, name, value } => {
                let Some(current) = self
                    .can_params
                    .as_ref()
                    .filter(|(n, _)| *n == node)
                    .and_then(|(_, l)| l.iter().find(|p| p.name == name))
                    .map(|p| p.value.clone())
                else {
                    return ctx.result(
                        "CAN param",
                        false,
                        "refresh parameters for this node first",
                    );
                };
                let v = can_value_like(&current, value);
                self.can_job("CAN param", format!("Setting {name}…"), ctx, move |c| {
                    c.param_get_set(node, &GetSetRequest::set(&name, v), Duration::from_secs(1))
                        .map(|r| CanMsg::Param(node, r))
                        .map_err(|e| e.to_string())
                })
            }
            C::CanSaveNodeParams(node) => self.can_job(
                "CAN save",
                format!("Saving node {node} parameters…"),
                ctx,
                move |c| {
                    c.param_save(node, Duration::from_secs(2))
                        .map(|_| {
                            CanMsg::Done(
                                "CAN save".into(),
                                Ok(format!("node {node} parameters saved")),
                            )
                        })
                        .map_err(|e| e.to_string())
                },
            ),
            C::CanEraseNodeParams(node) => self.can_job(
                "CAN erase",
                format!("Erasing node {node} parameters…"),
                ctx,
                move |c| {
                    c.param_erase(node, Duration::from_secs(2))
                        .map(|_| {
                            CanMsg::Done(
                                "CAN erase".into(),
                                Ok(format!("node {node} parameters erased; restart the node")),
                            )
                        })
                        .map_err(|e| e.to_string())
                },
            ),
            C::CanUpdateFirmware {
                node,
                path,
                session,
            } => {
                if session != self.can_session {
                    return ctx.result(
                        "CAN firmware",
                        false,
                        "DroneCAN target changed. Select the firmware again.",
                    );
                }
                self.can_update(node, path, ctx);
            }
            C::FirmwareSelectPort(name) => match &self.fw_answer {
                Some(tx) => {
                    let _ = tx.try_send(name);
                    self.firmware.port_choices.clear();
                }
                None => ctx.result(
                    "Install firmware",
                    false,
                    "no installation is waiting for a port",
                ),
            },
            C::CameraSelect(component) => {
                if self.camera_state.contains_key(&component) && self.camera_job.is_none() {
                    self.selected_camera = Some(component);
                } else {
                    ctx.result("Camera", false, "camera unavailable or command pending");
                }
            }
            C::CameraRefresh => match (&self.transport, self.vehicle_target) {
                (Some(t), Some((s, _))) => {
                    let h = self.gcs();
                    let _ = t.send(h, &mp_hw::camera::request_camera_information(s, 0));
                    let _ = t.send(h, &mp_hw::camera::request_video_streams(s, 0, 0));
                }
                _ => ctx.result("Camera", false, "connect to a vehicle first"),
            },
            C::CameraCapture => {
                self.camera_cmd(
                    ctx,
                    "Camera capture",
                    MavCmd::MAV_CMD_IMAGE_START_CAPTURE,
                    [0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
                );
            }
            C::CameraTrigger => {
                self.camera_cmd(
                    ctx,
                    "Camera trigger",
                    MavCmd::MAV_CMD_DO_DIGICAM_CONTROL,
                    [0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
                );
            }
            C::CameraRecord(on) => {
                let cmd = if on {
                    MavCmd::MAV_CMD_VIDEO_START_CAPTURE
                } else {
                    MavCmd::MAV_CMD_VIDEO_STOP_CAPTURE
                };
                self.camera_cmd(ctx, "Camera video", cmd, [0.0; 7]);
            }
            C::TrackerConnect(kind) => self.tracker_connect(kind, ctx),
            C::TrackerDisconnect => self.tracker_disconnect(),
            C::TrackerSetMode(m) => match (
                &self.tracker,
                TRACKER_MODES
                    .iter()
                    .find(|(n, _)| n.eq_ignore_ascii_case(&m)),
            ) {
                (Some(t), Some((_, n))) => drop(t.vehicle.commands().set_mode_number(*n)),
                _ => ctx.result("Tracker", false, "tracker not connected or unknown mode"),
            },
            C::TrackerSetHomeHere => match (
                &self.tracker,
                ctx.vehicle.as_ref().and_then(|v| v.state().home),
            ) {
                (Some(t), Some(h)) => drop(t.vehicle.commands().set_home(h.lat, h.lon, h.alt_msl)),
                _ => ctx.result(
                    "Tracker",
                    false,
                    "need a connected tracker and a vehicle home",
                ),
            },
            C::TrackerServoTest { yaw_pwm, pitch_pwm } => match &self.tracker {
                Some(t) => {
                    drop(t.vehicle.commands().set_servo(1, yaw_pwm));
                    drop(t.vehicle.commands().set_servo(2, pitch_pwm));
                }
                None => ctx.result("Tracker", false, "tracker not connected"),
            },
            C::TrackerSetParam { name, value } => match &self.tracker {
                Some(t) => drop(t.vehicle.params().set(&name, value)),
                None => ctx.result("Tracker", false, "tracker not connected"),
            },
            _ => {}
        }
    }

    fn tick(&mut self, ctx: &mut HookContext<'_>) {
        if self.cfg.fetch_manifest && ctx.time_s > 2.0 {
            self.start_manifest();
        }
        self.sync_target(ctx);
        self.own = ctx.vehicle.as_ref().and_then(|v| {
            let st = v.state();
            st.position.map(|p| {
                (
                    p.lat,
                    p.lon,
                    f64::from(p.alt_msl),
                    [f64::from(p.vn), f64::from(p.ve), f64::from(p.vd)],
                )
            })
        });
        self.drain_frames();
        self.poll_camera(ctx);
        self.poll_firmware(ctx);
        self.poll_sik(ctx);
        self.poll_tracker(ctx);
        self.poll_can(ctx);
        if let Some(rx) = &self.joy_scan {
            match rx.try_recv() {
                Ok(Ok(devs)) => {
                    self.joy.devices = devs;
                    if self.joy.selected.is_none() {
                        self.joy.selected = self.joy.devices.first().map(|d| d.id);
                    }
                    self.joy_scan = None;
                }
                Ok(Err(e)) => {
                    ctx.toast(ToastLevel::Warning, format!("Joystick: {e}"));
                    self.joy_scan = None;
                }
                Err(TryRecvError::Disconnected) => self.joy_scan = None,
                Err(TryRecvError::Empty) => {}
            }
        }
        if let Some(w) = &self.joy_worker {
            let s = w.status();
            self.joy.axes = s.input.axes;
            self.joy.buttons = s.input.buttons;
            for (d, c) in self.joy.output_pwm.iter_mut().zip(s.channels.iter()) {
                *d = *c;
            }
            if !w.is_running() {
                self.joy.enabled = false;
                if let Some(e) = s.last_error {
                    ctx.toast(ToastLevel::Warning, format!("Joystick stopped: {e}"));
                }
                self.joy_worker = None;
            }
        }
    }

    fn fill_snapshot(&self, snap: &mut BackendSnapshot) {
        snap.firmware = self.firmware.clone();
        snap.sik = self.sik.clone();
        snap.joystick = self.joy.clone();
        snap.tracker = self.tracker_status();
        snap.camera = self.camera_status();
        snap.dronecan = DroneCanStatus {
            session: self.can_session,
            active_bus: self.can_bus,
            node_params: self
                .can_params
                .as_ref()
                .map(|(n, l)| (*n, can_param_rows(l))),
            update_progress: self.can_fw_progress,
            busy: self.can_busy.clone(),
            nodes: self
                .can
                .as_ref()
                .map(|m| {
                    m.nodes()
                        .into_iter()
                        .map(|n| CanNode {
                            id: n.node_id,
                            name: n.name.unwrap_or_default(),
                            health: match n.status.health {
                                mp_hw::dronecan::messages::NodeHealth::Ok => app::CanNodeHealth::Ok,
                                mp_hw::dronecan::messages::NodeHealth::Warning => {
                                    app::CanNodeHealth::Warning
                                }
                                mp_hw::dronecan::messages::NodeHealth::Error => {
                                    app::CanNodeHealth::Error
                                }
                                mp_hw::dronecan::messages::NodeHealth::Critical => {
                                    app::CanNodeHealth::Critical
                                }
                            },
                            mode: match n.status.mode {
                                mp_hw::dronecan::messages::NodeMode::Operational => {
                                    app::CanNodeMode::Operational
                                }
                                mp_hw::dronecan::messages::NodeMode::Initialization => {
                                    app::CanNodeMode::Initialization
                                }
                                mp_hw::dronecan::messages::NodeMode::Maintenance => {
                                    app::CanNodeMode::Maintenance
                                }
                                mp_hw::dronecan::messages::NodeMode::SoftwareUpdate => {
                                    app::CanNodeMode::SoftwareUpdate
                                }
                                _ => app::CanNodeMode::Offline,
                            },
                            uptime_s: n.status.uptime_sec,
                            sw_version: n.software.map(|s| s.display()).unwrap_or_default(),
                            hw_version: n
                                .hardware
                                .map(|h| format!("{}.{}", h.major, h.minor))
                                .unwrap_or_default(),
                            vendor_status: n.status.vendor_status,
                        })
                        .collect()
                })
                .unwrap_or_default(),
        };
        let table = self.adsb.lock();
        let now = Instant::now();
        let threats: BTreeMap<u32, ThreatLevel> = match self.own {
            Some((lat, lon, alt, vel)) => {
                let own = Ownship {
                    position: mp_hw::geo::GeoPoint { lat, lon, alt },
                    velocity_ned: vel,
                };
                table
                    .threats(&own, &ThreatConfig::default())
                    .into_iter()
                    .map(|t| (t.icao, threat_level(t.level)))
                    .collect()
            }
            None => BTreeMap::new(),
        };
        let list: Vec<AdsbTarget> = table
            .list()
            .into_iter()
            .filter_map(|a| {
                let p = a.position?;
                Some(AdsbTarget {
                    icao: a.icao,
                    callsign: a.callsign.clone().unwrap_or_default(),
                    lat: p.lat,
                    lon: p.lon,
                    alt_m: a.alt_m.unwrap_or(p.alt),
                    heading_deg: a.heading_deg.unwrap_or(0.0) as f32,
                    speed_mps: a.ground_speed_mps.unwrap_or(0.0) as f32,
                    vert_speed_mps: a.vertical_speed_mps.unwrap_or(0.0) as f32,
                    squawk: a.squawk.unwrap_or(0),
                    emitter: a.emitter_type.to_string(),
                    threat: threats.get(&a.icao).copied().unwrap_or_default(),
                    age_s: now.saturating_duration_since(a.last_update).as_secs_f32(),
                })
            })
            .collect();
        // mp-hw's table also holds SBS-feed traffic and proper CPA threat grades; keep the
        // worker's simpler list only while this one is empty
        if !list.is_empty() {
            snap.adsb = list;
        }
    }

    fn on_link_changed(&mut self, connected: bool) {
        if !connected {
            self.reset_devices();
            self.vehicle_target = None;
        }
    }

    fn shutdown(&mut self) {
        if let Some(w) = self.joy_worker.take() {
            w.stop();
        }
        self.reset_devices();
        self.tracker_disconnect();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashMap;

    struct MapFetcher(HashMap<String, Vec<u8>>);
    impl Fetcher for MapFetcher {
        fn fetch(&self, url: &str) -> Result<Vec<u8>, String> {
            self.0.get(url).cloned().ok_or_else(|| format!("404 {url}"))
        }
    }

    fn manifest_json() -> Vec<u8> {
        br#"{"format-version":"1.0.0","firmware":[
          {"board_id":9,"mav-type":"QUADROTOR","vehicletype":"Copter","platform":"fmuv3","mav-firmware-version-type":"OFFICIAL","format":"apj","url":"https://fw/copter.apj","mav-firmware-version":"4.5.7","latest":1},
          {"board_id":9,"mav-type":"FIXED_WING","vehicletype":"Plane","platform":"fmuv3","mav-firmware-version-type":"OFFICIAL","format":"apj","url":"https://fw/plane.apj","mav-firmware-version":"4.5.7","latest":1},
          {"board_id":140,"vehicletype":"Copter","platform":"CubeOrange","mav-firmware-version-type":"OFFICIAL","format":"apj","url":"https://fw/co.apj","mav-firmware-version":"4.5.7","latest":1}
        ]}"#
        .to_vec()
    }

    #[test]
    fn firmware_options_from_manifest() {
        let m = firmware::parse_manifest(&manifest_json()).unwrap();
        let all = firmware_options(&m, &BoardQuery::default());
        assert_eq!(
            all.iter().map(|o| o.vehicle.as_str()).collect::<Vec<_>>(),
            vec!["Copter", "Plane"]
        );
        let b9 = firmware_options(
            &m,
            &BoardQuery {
                board_id: Some(9),
                ..Default::default()
            },
        );
        assert_eq!(b9.len(), 2);
        assert_eq!(b9[0].frame, "fmuv3");
        assert_eq!(b9[0].version, "4.5.7");
        assert!(
            firmware_options(
                &m,
                &BoardQuery {
                    board_id: Some(12345),
                    ..Default::default()
                }
            )
            .is_empty()
        );
    }

    #[test]
    fn joystick_mapping_round_trip() {
        let mut m = JoystickMapping::default();
        m.channels[0].axis = Some(3);
        m.channels[0].reverse = true;
        m.buttons = vec![
            JoyButtonAction::Arm,
            JoyButtonAction::None,
            JoyButtonAction::ChangeMode("Loiter".into()),
            JoyButtonAction::DoSetRelay { relay: 1, on: true },
        ];
        m.manual_control = true;
        let cfg = hw_joystick_config(&m, &JoystickConfig::default(), app::VehicleType::Copter);
        assert_eq!(cfg.output, OutputMode::ManualControl);
        assert_eq!(cfg.buttons.len(), 3);
        assert!(
            cfg.buttons
                .iter()
                .any(|b| b.action == ButtonAction::ChangeMode { custom_mode: 5 })
        );
        let back = app_mapping(&cfg);
        assert_eq!(back.channels[0].axis, Some(3));
        assert!(back.channels[0].reverse);
        assert_eq!(back.buttons[0], JoyButtonAction::Arm);
        assert_eq!(
            back.buttons[3],
            JoyButtonAction::DoSetRelay { relay: 1, on: true }
        );
    }

    fn hook_with(fetcher: MapFetcher, open: PortOpener, list: PortLister) -> HwHook {
        HwHook::new(HwConfig {
            fetcher: Arc::new(fetcher),
            fetch_manifest: false,
            open_port: open,
            list_ports: list,
            bootloader_wait: Duration::from_secs(2),
            joystick_file: None,
            joystick_enabled: false,
            ..HwConfig::default()
        })
    }

    fn run<F: FnMut(&mut HwHook, &mut HookContext<'_>)>(
        h: &mut HwHook,
        ev: &mut Vec<app::BackendEvent>,
        mut f: F,
    ) -> bool {
        let (mut at, mut dc) = (None, false);
        let mut ctx = HookContext {
            vehicle: None,
            vehicles: Vec::new(),
            transport: None,
            time_s: 0.0,
            events: ev,
            attach: &mut at,
            disconnect: &mut dc,
        };
        f(h, &mut ctx);
        dc
    }

    fn wait_result(h: &mut HwHook, what: &str) -> (bool, String) {
        let mut ev = Vec::new();
        let t0 = Instant::now();
        while t0.elapsed() < Duration::from_secs(60) {
            run(h, &mut ev, |h, ctx| h.tick(ctx));
            if let Some(app::BackendEvent::CommandResult { ok, text, .. }) = ev.iter().find(
                |e| matches!(e, app::BackendEvent::CommandResult { what: w, .. } if w == what),
            ) {
                return (*ok, text.clone());
            }
            std::thread::sleep(Duration::from_millis(10));
        }
        panic!("no result for {what}: {ev:?}");
    }

    #[test]
    fn firmware_install_from_manifest_onto_fake_bootloader() {
        // a tiny firmware image for board 9
        let apj = firmware::encode_apj(9, &[0x5A; 4096], &[]);
        let mut files = HashMap::new();
        files.insert(firmware::MANIFEST_URL.to_string(), manifest_json());
        files.insert("https://fw/copter.apj".to_string(), apj.into_bytes());
        let bl = Arc::new(Mutex::new(Some(mp_hw::fakes::FakeBootloader::new(
            9,
            64 * 1024,
        ))));
        let b2 = bl.clone();
        let open: PortOpener = Arc::new(move |name: &str, _baud| match (name, b2.lock().take()) {
            ("/dev/fake-bl", Some(f)) => Ok(Box::new(f) as Box<dyn DevicePort>),
            _ => Err(std::io::Error::new(
                std::io::ErrorKind::NotFound,
                "no such port",
            )),
        });
        let list: PortLister = Arc::new(|| vec![PortCandidate::named("/dev/fake-bl")]);
        let mut h = hook_with(MapFetcher(files), open, list);
        h.board_id = Some(9);
        h.start_manifest();
        let t0 = Instant::now();
        while h.manifest.is_none() && t0.elapsed() < Duration::from_secs(10) {
            let mut ev = Vec::new();
            run(&mut h, &mut ev, |h, ctx| h.tick(ctx));
            std::thread::sleep(Duration::from_millis(5));
        }
        assert_eq!(h.firmware.available.len(), 2);
        let opt = h.firmware.available[0].clone();
        let mut ev = Vec::new();
        run(&mut h, &mut ev, |h, ctx| {
            h.handle(Command::InstallFirmware(opt.clone()), ctx)
        });
        let (ok, text) = wait_result(&mut h, "Install firmware");
        assert!(ok, "{text}");
        let mut snap = BackendSnapshot::default();
        h.fill_snapshot(&mut snap);
        assert!(snap.firmware.install_progress.is_none());
        assert_eq!(snap.firmware.available.len(), 2);
    }

    #[test]
    fn sik_load_and_save_against_fake_modem() {
        let modem = Arc::new(Mutex::new(Some(mp_hw::fakes::FakeSikModem::new(true))));
        let m2 = modem.clone();
        let open: PortOpener = Arc::new(move |_name: &str, _baud| match m2.lock().take() {
            Some(f) => Ok(Box::new(f) as Box<dyn DevicePort>),
            None => Ok(Box::new(mp_hw::fakes::FakeSikModem::new(true)) as Box<dyn DevicePort>),
        });
        let mut h = hook_with(MapFetcher(HashMap::new()), open, Arc::new(Vec::new));
        let mut ev = Vec::new();
        run(&mut h, &mut ev, |h, ctx| h.handle(Command::SikLoad, ctx));
        assert!(
            matches!(
                ev.last(),
                Some(app::BackendEvent::CommandResult { ok: false, .. })
            ),
            "needs a port first"
        );
        h.observe(&Command::Connect(app::ConnectionRequest {
            kind: ConnectionKind::Serial {
                port: "/dev/radio".into(),
                baud: Some(57600),
            },
            target_sysid: None,
        }));
        let mut ev = Vec::new();
        run(&mut h, &mut ev, |h, ctx| h.handle(Command::SikLoad, ctx));
        let (ok, text) = wait_result(&mut h, "SiK load");
        assert!(ok, "{text}");
        let mut snap = BackendSnapshot::default();
        h.fill_snapshot(&mut snap);
        let local = snap.sik.local.clone().unwrap();
        assert!(local.get("NETID").is_some(), "{local:?}");
        assert!(snap.sik.remote.is_some());
        let mut edited = local.clone();
        if let Some(p) = edited.params.iter_mut().find(|p| p.name == "NETID") {
            p.value = 42;
        }
        let mut ev = Vec::new();
        run(&mut h, &mut ev, |h, ctx| {
            h.handle(
                Command::SikSave {
                    local: edited.clone(),
                    remote: None,
                },
                ctx,
            )
        });
        let (ok, text) = wait_result(&mut h, "SiK");
        assert!(ok, "{text}");
        let mut ev = Vec::new();
        run(&mut h, &mut ev, |h, ctx| {
            h.handle(
                Command::SikUploadFirmware("/nonexistent/radio.ihx".into()),
                ctx,
            )
        });
        assert!(matches!(
            ev.last(),
            Some(app::BackendEvent::CommandResult { ok: false, .. })
        ));
    }

    fn ihx_record(addr: u16, rtype: u8, data: &[u8]) -> String {
        let mut b = vec![data.len() as u8, (addr >> 8) as u8, addr as u8, rtype];
        b.extend_from_slice(data);
        let sum = b.iter().fold(0u8, |a, x| a.wrapping_add(*x));
        b.push(sum.wrapping_neg());
        format!(
            ":{}",
            b.iter().map(|x| format!("{x:02X}")).collect::<String>()
        )
    }

    #[test]
    fn sik_firmware_upload_through_bootloader() {
        let dir = std::env::temp_dir().join(format!("mp-hw-sik-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("radio.ihx");
        let data: Vec<u8> = (0..64u8).collect();
        std::fs::write(
            &path,
            [ihx_record(0x0400, 0, &data), ihx_record(0, 1, &[])].join("\n"),
        )
        .unwrap();
        let open: PortOpener = Arc::new(|_name: &str, baud| {
            if baud == 115_200 {
                Ok(Box::new(mp_hw::fakes::FakeSikBootloader::new(0x4e, 0x91))
                    as Box<dyn DevicePort>)
            } else {
                Ok(Box::new(mp_hw::fakes::FakeSikModem::new(false)) as Box<dyn DevicePort>)
            }
        });
        let mut h = hook_with(MapFetcher(HashMap::new()), open, Arc::new(Vec::new));
        h.observe(&Command::Connect(app::ConnectionRequest {
            kind: ConnectionKind::Serial {
                port: "/dev/radio".into(),
                baud: Some(57600),
            },
            target_sysid: None,
        }));
        let mut ev = Vec::new();
        run(&mut h, &mut ev, |h, ctx| {
            h.handle(
                Command::SikUploadFirmware(path.to_string_lossy().to_string()),
                ctx,
            )
        });
        assert!(h.sik.busy.is_some());
        let (ok, text) = wait_result(&mut h, "SiK");
        assert!(ok, "{text}");
        assert!(h.sik.upload_progress.is_none() && h.sik.busy.is_none());
    }

    #[test]
    fn bootloader_port_choice() {
        let c = |n: &str, bl: bool, sn: Option<&str>| PortCandidate {
            name: n.into(),
            bootloader: bl,
            serial_number: sn.map(String::from),
        };
        let before = vec!["/dev/a".to_string()];
        // USB ids say bootloader
        assert_eq!(
            pick_bootloader_port(
                &[c("/dev/a", false, None), c("/dev/b", true, None)],
                &before,
                None,
                None
            ),
            PortPick::Use("/dev/b".into())
        );
        assert_eq!(
            pick_bootloader_port(
                &[c("/dev/b", true, None), c("/dev/c", true, None)],
                &before,
                None,
                None
            ),
            PortPick::Ask(vec!["/dev/b".into(), "/dev/c".into()])
        );
        // same USB serial number as the rebooted link, even under a new name
        assert_eq!(
            pick_bootloader_port(
                &[
                    c("/dev/a", false, Some("X")),
                    c("/dev/z", false, Some("SN1"))
                ],
                &before,
                Some("/dev/old"),
                Some("SN1")
            ),
            PortPick::Use("/dev/z".into())
        );
        // same name comes back
        assert_eq!(
            pick_bootloader_port(&[c("/dev/a", false, None)], &before, Some("/dev/a"), None),
            PortPick::Use("/dev/a".into())
        );
        // one new port / several new ports / none
        assert_eq!(
            pick_bootloader_port(
                &[c("/dev/a", false, None), c("/dev/n", false, None)],
                &before,
                None,
                None
            ),
            PortPick::Use("/dev/n".into())
        );
        assert_eq!(
            pick_bootloader_port(
                &[
                    c("/dev/a", false, None),
                    c("/dev/n", false, None),
                    c("/dev/m", false, None)
                ],
                &before,
                None,
                None
            ),
            PortPick::Ask(vec!["/dev/n".into(), "/dev/m".into()])
        );
        assert_eq!(
            pick_bootloader_port(&[c("/dev/a", false, None)], &before, None, None),
            PortPick::Wait
        );
    }

    #[test]
    fn firmware_install_asks_for_the_port() {
        let apj = firmware::encode_apj(9, &[0x5A; 4096], &[]);
        let mut files = HashMap::new();
        files.insert("https://fw/copter.apj".to_string(), apj.into_bytes());
        let bl = Arc::new(Mutex::new(Some(mp_hw::fakes::FakeBootloader::new(
            9,
            64 * 1024,
        ))));
        let b2 = bl.clone();
        let open: PortOpener = Arc::new(move |name: &str, _baud| match (name, b2.lock().take()) {
            ("/dev/two", Some(f)) => Ok(Box::new(f) as Box<dyn DevicePort>),
            _ => Err(std::io::Error::new(
                std::io::ErrorKind::NotFound,
                "no such port",
            )),
        });
        let list: PortLister = Arc::new(|| {
            vec![
                PortCandidate::named("/dev/one"),
                PortCandidate::named("/dev/two"),
            ]
        });
        let mut h = hook_with(MapFetcher(files), open, list);
        h.board_id = Some(9);
        h.manifest = Some(Arc::new(
            firmware::parse_manifest(&manifest_json()).unwrap(),
        ));
        h.refresh_options();
        let opt = h.firmware.available[0].clone();
        let mut ev = Vec::new();
        run(&mut h, &mut ev, |h, ctx| {
            h.handle(Command::InstallFirmware(opt.clone()), ctx)
        });
        let t0 = Instant::now();
        while h.firmware.port_choices.is_empty() && t0.elapsed() < Duration::from_secs(20) {
            run(&mut h, &mut ev, |h, ctx| h.tick(ctx));
            std::thread::sleep(Duration::from_millis(10));
        }
        let mut snap = BackendSnapshot::default();
        h.fill_snapshot(&mut snap);
        assert_eq!(
            snap.firmware.port_choices,
            vec!["/dev/one".to_string(), "/dev/two".to_string()]
        );
        run(&mut h, &mut ev, |h, ctx| {
            h.handle(Command::FirmwareSelectPort("/dev/two".into()), ctx)
        });
        let (ok, text) = wait_result(&mut h, "Install firmware");
        assert!(ok, "{text}");
        assert!(h.firmware.port_choices.is_empty());
        // nothing waiting any more
        run(&mut h, &mut ev, |h, ctx| {
            h.handle(Command::FirmwareSelectPort("/dev/two".into()), ctx)
        });
        assert!(matches!(
            ev.last(),
            Some(app::BackendEvent::CommandResult { ok: false, .. })
        ));
    }

    #[test]
    fn dronecan_helpers_and_camera_mapping() {
        assert_eq!(restart_node_payload().len(), 5);
        assert_eq!(
            can_value_like(&CanParamValue::Integer(3), 4.6),
            CanParamValue::Integer(5)
        );
        assert_eq!(
            can_value_like(&CanParamValue::Boolean(false), 1.0),
            CanParamValue::Boolean(true)
        );
        assert_eq!(
            can_value_like(&CanParamValue::Real(1.0), 2.5),
            CanParamValue::Real(2.5)
        );
        let rows = can_param_rows(&[
            GetSetResponse {
                name: "A".into(),
                value: CanParamValue::Integer(2),
                ..Default::default()
            },
            GetSetResponse {
                name: "S".into(),
                value: CanParamValue::String("x".into()),
                ..Default::default()
            },
        ]);
        assert_eq!(rows, vec![("A".to_string(), 2.0)]);
        // camera frames → snapshot slot
        let mut h = hook_with(
            MapFetcher(HashMap::new()),
            serial_opener(),
            Arc::new(Vec::new),
        );
        let (tx, rx) = crossbeam_channel::unbounded();
        h.frames = Some(rx);
        h.vehicle_target = Some((1, 1));
        let hdr = MavHeader {
            system_id: 1,
            component_id: 100,
            sequence: 0,
        };
        let mut uri = [0u8; 160];
        uri[..20].copy_from_slice(b"rtsp://10.0.0.1/main");
        let d = mp_core::dialect::VIDEO_STREAM_INFORMATION_DATA {
            stream_id: 1,
            uri: uri.into(),
            ..Default::default()
        };
        tx.send(Frame {
            header: hdr,
            msg: MavMessage::VIDEO_STREAM_INFORMATION(d),
            link_id: 0,
            rx_time: Instant::now(),
        })
        .unwrap();
        tx.send(Frame {
            header: hdr,
            msg: MavMessage::CAMERA_IMAGE_CAPTURED(Default::default()),
            link_id: 0,
            rx_time: Instant::now(),
        })
        .unwrap();
        h.drain_frames();
        let mut snap = BackendSnapshot::default();
        h.fill_snapshot(&mut snap);
        assert_eq!(snap.camera.streams.len(), 1);
        assert_eq!(snap.camera.streams[0].uri, "rtsp://10.0.0.1/main");
        assert_eq!(snap.camera.images_captured, 1);
        assert_eq!(h.camera_streams().lock().len(), 1);
    }

    fn test_vehicle(link: &Arc<dyn MavTransport>, sysid: u8) -> Arc<Vehicle> {
        Arc::new(Vehicle::with_target(
            link.clone(),
            255,
            190,
            Some(mp_core::Target { sysid, compid: 1 }),
            mp_core::VehicleConfig {
                request_streams: None,
                request_version: false,
                ..Default::default()
            },
        ))
    }

    fn header(system_id: u32, component_id: u8) -> MavHeader {
        MavHeader {
            system_id,
            component_id,
            sequence: 0,
        }
    }

    #[test]
    fn dronecan_resets_before_dispatch_and_rejects_old_replies() {
        let mut h = hook_with(
            MapFetcher(HashMap::new()),
            serial_opener(),
            Arc::new(Vec::new),
        );
        let (link, _ap) = mp_mavlink::memory_pair();
        let link: Arc<dyn MavTransport> = Arc::new(link);
        run(&mut h, &mut vec![], |h, ctx| {
            ctx.transport = Some(link.clone());
            ctx.vehicle = Some(test_vehicle(&link, 1));
            h.handle(Command::CanStartBus(1), ctx);
            let old_session = h.can_session;
            let (tx, rx) = crossbeam_channel::bounded(1);
            h.can_rx = Some(rx);
            h.can_params = Some((10, vec![]));
            h.can_busy = Some("reading".into());
            let cancelled = Arc::new(std::sync::atomic::AtomicBool::new(false));
            h.can_cancel = Some(cancelled.clone());
            ctx.vehicle = Some(test_vehicle(&link, 2));
            // No tick between selecting the second vehicle and the next command.
            h.handle(Command::CanRestartNode(10), ctx);
            assert!(h.can_config().is_none() && h.can_busy.is_none() && h.can_params.is_none());
            assert!(cancelled.load(std::sync::atomic::Ordering::Relaxed));
            assert!(tx.send(CanMsg::Params(10, vec![])).is_err());
            h.handle(Command::CanStartBus(2), ctx);
            let cfg = h.can_config().unwrap().1;
            assert_eq!(
                (cfg.target_system, cfg.target_component, cfg.bus),
                (2, 1, 1)
            );
            h.handle(
                Command::CanUpdateFirmware {
                    node: 10,
                    session: old_session,
                    path: "old.bin".into(),
                },
                ctx,
            );
            assert!(
                matches!(ctx.events.last(), Some(app::BackendEvent::CommandResult { ok: false, text, .. }) if text.contains("target changed"))
            );
            h.can_params = Some((10, vec![]));
            h.handle(Command::CanStartBus(1), ctx);
            assert!(h.can_params.is_none());
            let (new_link, _peer) = mp_mavlink::memory_pair();
            ctx.transport = Some(Arc::new(new_link));
            h.sync_target(ctx);
            assert!(h.can_config().is_none());
        });
    }

    #[test]
    fn camera_frames_are_scoped_to_vehicle_and_component() {
        let mut h = hook_with(
            MapFetcher(HashMap::new()),
            serial_opener(),
            Arc::new(Vec::new),
        );
        let (link, ap) = mp_mavlink::memory_pair();
        let link: Arc<dyn MavTransport> = Arc::new(link);
        run(&mut h, &mut vec![], |h, ctx| {
            ctx.transport = Some(link.clone());
            ctx.vehicle = Some(test_vehicle(&link, 1));
            h.sync_target(ctx);
            for (s, c, on) in [(1, 100, 1), (1, 101, 0), (2, 100, 0)] {
                let hdr = header(s, c);
                ap.send(
                    hdr,
                    &MavMessage::CAMERA_CAPTURE_STATUS(
                        mp_core::dialect::CAMERA_CAPTURE_STATUS_DATA {
                            video_status: on,
                            ..Default::default()
                        },
                    ),
                )
                .unwrap();
                ap.send(
                    hdr,
                    &MavMessage::VIDEO_STREAM_INFORMATION(Default::default()),
                )
                .unwrap();
                ap.send(hdr, &MavMessage::CAMERA_IMAGE_CAPTURED(Default::default()))
                    .unwrap();
            }
            ap.send(
                header(1, 101),
                &MavMessage::CAMERA_IMAGE_CAPTURED(Default::default()),
            )
            .unwrap();
            h.drain_frames();
            let s = h.camera_status();
            assert_eq!(s.components, vec![100, 101]);
            assert!(s.recording && s.images_captured == 1);
            assert_eq!(s.streams.len(), 1);
            assert_eq!(s.streams[0].compid, 100);
            h.handle(Command::CameraSelect(101), ctx);
            let s = h.camera_status();
            assert!(!s.recording && s.recording_known && s.images_captured == 2);
            assert_eq!(s.streams[0].compid, 101);
            ctx.vehicle = Some(test_vehicle(&link, 2));
            h.sync_target(ctx);
            assert!(h.camera_streams().lock().is_empty());
            assert!(!h.camera_status().recording_known);
            h.on_link_changed(false);
            assert_eq!(h.camera_status(), app::CameraStatus::default());
        });
    }

    #[test]
    fn camera_waits_for_matching_ack_and_reports_rejection_or_timeout() {
        use mp_core::dialect::{COMMAND_ACK_DATA, MavResult};
        let mut h = hook_with(
            MapFetcher(HashMap::new()),
            serial_opener(),
            Arc::new(Vec::new),
        );
        let (link, ap) = mp_mavlink::memory_pair();
        let requests = ap.subscribe();
        let link: Arc<dyn MavTransport> = Arc::new(link);
        run(&mut h, &mut vec![], |h, ctx| {
            ctx.transport = Some(link.clone());
            let vehicle = test_vehicle(&link, 1);
            ctx.vehicle = Some(vehicle.clone());
            h.sync_target(ctx);
            ap.send(
                header(1, 101),
                &MavMessage::CAMERA_INFORMATION(Default::default()),
            )
            .unwrap();
            h.drain_frames();
            for result in [
                Some(MavResult::MAV_RESULT_DENIED),
                None,
                Some(MavResult::MAV_RESULT_ACCEPTED),
            ] {
                let mut cfg = vehicle.commands().config();
                cfg.ack_timeout = if result.is_none() {
                    Duration::from_millis(80)
                } else {
                    Duration::from_secs(2)
                };
                vehicle.commands().set_config(cfg);
                ctx.events.clear();
                h.handle(Command::CameraRecord(true), ctx);
                assert!(ctx.events.is_empty() && h.camera_status().pending.is_some());
                assert!(!h.camera_status().recording);
                let frame = requests.recv_timeout(Duration::from_secs(2)).unwrap();
                let MavMessage::COMMAND_LONG(request) = frame.msg else {
                    panic!("expected camera command")
                };
                assert_eq!((request.target_system, request.target_component), (1, 101));
                let ack = |result| {
                    MavMessage::COMMAND_ACK(COMMAND_ACK_DATA {
                        command: request.command,
                        result,
                        ..Default::default()
                    })
                };
                ap.send(header(1, 100), &ack(MavResult::MAV_RESULT_ACCEPTED))
                    .unwrap();
                if let Some(r) = result {
                    ap.send(header(1, 101), &ack(r)).unwrap();
                }
                let deadline = Instant::now() + Duration::from_secs(3);
                while h.camera_job.is_some() && Instant::now() < deadline {
                    h.poll_camera(ctx);
                    std::thread::sleep(Duration::from_millis(2));
                }
                let accepted = result == Some(MavResult::MAV_RESULT_ACCEPTED);
                assert_eq!(h.camera_status().recording, accepted);
                assert!(
                    matches!(ctx.events.as_slice(), [app::BackendEvent::CommandResult { ok, .. }] if *ok == accepted)
                );
                assert!(requests.is_empty());
            }
            ap.send(
                header(1, 101),
                &MavMessage::CAMERA_CAPTURE_STATUS(Default::default()),
            )
            .unwrap();
            h.drain_frames();
            assert!(!h.camera_status().recording);
            h.handle(Command::CameraRecord(true), ctx);
            h.on_link_changed(false);
            assert!(h.camera_job.is_none());
        });
    }

    #[test]
    fn commands_without_link_fail_cleanly() {
        let mut h = hook_with(
            MapFetcher(HashMap::new()),
            serial_opener(),
            Arc::new(Vec::new),
        );
        let mut ev = Vec::new();
        for c in [
            Command::JoystickEnable(true),
            Command::JoystickRefresh,
            Command::CanStartBus(1),
            Command::CanRestartNode(3),
            Command::TrackerSetMode("Auto".into()),
            Command::TrackerServoTest {
                yaw_pwm: 1500,
                pitch_pwm: 1500,
            },
            Command::InstallFirmware(FirmwareOption {
                vehicle: "Copter".into(),
                version: "4.5".into(),
                frame: String::new(),
            }),
            Command::CanReadNodeParams(3),
            Command::CanSaveNodeParams(3),
            Command::CanEraseNodeParams(3),
            Command::CanSetNodeParam {
                node: 3,
                name: "X".into(),
                value: 1.0,
            },
            Command::CanUpdateFirmware {
                session: 0,
                node: 3,
                path: "/nonexistent.bin".into(),
            },
            Command::CameraRefresh,
            Command::CameraCapture,
            Command::CameraRecord(true),
            Command::CameraTrigger,
        ] {
            assert!(h.handles(&c));
            run(&mut h, &mut ev, |h, ctx| h.handle(c.clone(), ctx));
        }
        assert_eq!(
            ev.iter()
                .filter(|e| matches!(e, app::BackendEvent::CommandResult { ok: false, .. }))
                .count(),
            16
        );
        assert!(!h.handles(&Command::Land));
        let mut snap = BackendSnapshot::default();
        h.fill_snapshot(&mut snap);
        assert!(!snap.tracker.connected && snap.dronecan.active_bus.is_none());
        h.shutdown();
    }
}
