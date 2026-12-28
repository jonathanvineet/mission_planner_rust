//! [`LiveBackend`]: the `mp_app::backend::Backend` that drives real vehicles.

use std::path::PathBuf;
use std::sync::Arc;
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use crossbeam_channel::Sender;
use mp_app::backend::{Backend, BackendEvent, BackendSnapshot, Command, ParamSet};
use mp_core::{MavTransport, VehicleConfig};
use mp_mavlink::LinkConfig;
use parking_lot::{Mutex, RwLock};

use crate::hooks::HookSet;
use crate::terrain::TerrainService;
use crate::worker::Worker;

/// Messages to the worker thread.
pub(crate) enum Msg {
    Cmd(Command),
    Attach {
        transport: Arc<dyn MavTransport>,
        desc: String,
    },
    Shutdown,
}

/// State shared between the UI-facing handle and the worker. Every read is a lock + Arc clone.
pub(crate) struct Shared {
    pub(crate) snapshot: RwLock<Arc<BackendSnapshot>>,
    pub(crate) params: RwLock<Arc<ParamSet>>,
    pub(crate) events: Mutex<Vec<BackendEvent>>,
    pub(crate) inspector: Mutex<mp_core::inspector::Inspector>,
    pub(crate) quick: Mutex<mp_core::quick::QuickValues>,
}

/// Backend configuration.
pub struct LiveConfig {
    /// GCS identity on the link (Mission Planner uses 255/190).
    pub gcs_sysid: u8,
    pub gcs_compid: u8,
    /// Vehicle session behaviour (link-loss timeout, stream requests).
    pub vehicle: VehicleConfig,
    /// Link options for connections opened from the GUI.
    pub link: LinkConfig,
    /// Send a 1 Hz GCS heartbeat on the link.
    pub gcs_heartbeat: bool,
    /// Download all parameters when the first vehicle appears (Mission Planner behaviour).
    pub auto_fetch_params: bool,
    /// Snapshot publication rate.
    pub snapshot_hz: f32,
    /// Enumerate serial ports (every `port_refresh`).
    pub list_serial_ports: bool,
    pub port_refresh: Duration,
    /// Where to look for `apm.pdef.xml`.
    pub metadata_paths: Vec<PathBuf>,
    /// Directory for recorded `.tlog` files.
    pub tlog_dir: Option<PathBuf>,
    /// Default directory for downloaded dataflash logs.
    pub log_dir: Option<PathBuf>,
    /// Where scripts removed from the vehicle by `StopScript` are kept (for `RunScript`).
    pub script_backup_dir: Option<PathBuf>,
    /// SRTM directory (None = memory only).
    pub srtm_dir: Option<PathBuf>,
    /// Download missing SRTM tiles from terrain.ardupilot.org.
    pub srtm_download: bool,
    /// Plug-in subsystems (simulator, GNSS-denied assistant, hardware).
    pub hooks: HookSet,
}

impl Default for LiveConfig {
    fn default() -> Self {
        let data = mp_app::settings::data_dir();
        LiveConfig {
            gcs_sysid: 255,
            gcs_compid: 190,
            vehicle: VehicleConfig::default(),
            link: LinkConfig::default(),
            gcs_heartbeat: true,
            auto_fetch_params: true,
            snapshot_hz: 15.0,
            list_serial_ports: true,
            port_refresh: Duration::from_secs(2),
            metadata_paths: crate::files::metadata_search_paths(),
            tlog_dir: data.as_ref().map(|d| d.join("tlogs")),
            log_dir: data.as_ref().map(|d| d.join("logs")),
            script_backup_dir: data.as_ref().map(|d| d.join("scripts")),
            srtm_dir: crate::terrain::default_srtm_dir(),
            srtm_download: true,
            hooks: HookSet::default(),
        }
    }
}

impl LiveConfig {
    /// Defaults plus the built-in simulator and GNSS-denied assistant hooks.
    pub fn with_builtin_hooks() -> Self {
        let mut c = LiveConfig::default();
        c.hooks.sim = Some(Box::new(crate::sim_hook::SimHook::new()));
        c.hooks.gnss = Some(Box::new(crate::gnss_hook::GnssHook::new()));
        c.hooks.hw = Some(Box::new(crate::hw_hook::HwHook::default()));
        #[cfg(target_os = "linux")]
        c.hooks
            .extra
            .push(Box::new(crate::ros_bridge::RosBridge::default()));
        c.hooks
            .extra
            .push(Box::new(crate::tools_hook::ToolsHook::new()));
        c
    }

    /// Configuration for tests: no serial scanning, no files, no metadata search, fast snapshots.
    pub fn for_tests() -> Self {
        LiveConfig {
            list_serial_ports: false,
            metadata_paths: Vec::new(),
            tlog_dir: Some(std::env::temp_dir().join("missionplanner-test-tlogs")),
            log_dir: Some(std::env::temp_dir().join("missionplanner-test-logs")),
            script_backup_dir: Some(std::env::temp_dir().join("missionplanner-test-scripts")),
            srtm_dir: None,
            srtm_download: false,
            snapshot_hz: 50.0,
            ..LiveConfig::default()
        }
    }
}

/// The live backend. Cheap, non-blocking methods; all work happens on the worker thread.
pub struct LiveBackend {
    tx: Sender<Msg>,
    shared: Arc<Shared>,
    terrain: TerrainService,
    worker: Option<JoinHandle<()>>,
}

impl LiveBackend {
    /// Start the worker with `cfg`.
    pub fn spawn(mut cfg: LiveConfig) -> LiveBackend {
        let shared = Arc::new(Shared {
            snapshot: RwLock::new(Arc::new(BackendSnapshot::default())),
            params: RwLock::new(Arc::new(ParamSet::default())),
            events: Mutex::new(Vec::new()),
            inspector: Mutex::new(mp_core::inspector::Inspector::default()),
            quick: Mutex::new(Default::default()),
        });
        let terrain = match cfg.srtm_dir.take() {
            Some(d) => TerrainService::with_dir_and_fetcher(
                d,
                cfg.srtm_download.then(|| {
                    Box::new(crate::net::SrtmFetcher::default())
                        as Box<dyn mp_geo::srtm::TileFetcher>
                }),
            ),
            None => TerrainService::new(mp_geo::srtm::SrtmCache::in_memory(), None),
        };
        let (tx, rx) = crossbeam_channel::unbounded();
        let w = Worker::new(cfg, rx, shared.clone(), &terrain);
        let worker = match std::thread::Builder::new()
            .name("mp:live-backend".into())
            .spawn(move || w.run())
        {
            Ok(h) => Some(h),
            Err(e) => {
                log::error!("cannot start backend worker: {e}");
                None
            }
        };
        LiveBackend {
            tx,
            shared,
            terrain,
            worker,
        }
    }

    /// Default configuration with the built-in simulator and GNSS-denied hooks.
    pub fn new() -> LiveBackend {
        Self::spawn(LiveConfig::with_builtin_hooks())
    }

    /// Use an already-open transport as the vehicle link (in-process simulators, tests).
    pub fn attach_transport(
        &self,
        transport: Arc<dyn MavTransport>,
        description: impl Into<String>,
    ) {
        let _ = self.tx.send(Msg::Attach {
            transport,
            desc: description.into(),
        });
    }

    /// MAVLink inspector rows (every message type seen on the link: count, rate, last fields).
    /// The GUI has no inspector slot in `BackendSnapshot` yet; this is the data for one.
    pub fn inspector_rows(&self) -> Vec<mp_core::inspector::InspectorRow> {
        self.shared.inspector.lock().rows(Instant::now())
    }

    /// Quick-tab derived values (distance travelled, mAh/km, time left, ...).
    pub fn quick_values(&self) -> mp_core::quick::QuickValues {
        *self.shared.quick.lock()
    }

    /// Terrain service (shared with `terrain_height`).
    pub fn terrain(&self) -> &TerrainService {
        &self.terrain
    }

    /// Block until `pred(snapshot)` holds or `timeout` passes (tests and scripting; never call on
    /// the UI thread).
    pub fn wait_snapshot(
        &self,
        timeout: Duration,
        pred: impl Fn(&BackendSnapshot) -> bool,
    ) -> bool {
        let t0 = Instant::now();
        loop {
            if pred(&self.snapshot()) {
                return true;
            }
            if t0.elapsed() >= timeout {
                return false;
            }
            std::thread::sleep(Duration::from_millis(10));
        }
    }

    /// Block until `pred(params)` holds or `timeout` passes.
    pub fn wait_params(&self, timeout: Duration, pred: impl Fn(&ParamSet) -> bool) -> bool {
        let t0 = Instant::now();
        loop {
            if pred(&self.params()) {
                return true;
            }
            if t0.elapsed() >= timeout {
                return false;
            }
            std::thread::sleep(Duration::from_millis(10));
        }
    }

    /// Drain events until one matches `pred` (others are returned in the second element).
    pub fn wait_event(
        &self,
        timeout: Duration,
        pred: impl Fn(&BackendEvent) -> bool,
    ) -> (Option<BackendEvent>, Vec<BackendEvent>) {
        let t0 = Instant::now();
        let mut others = Vec::new();
        loop {
            for e in self.drain_events() {
                if pred(&e) {
                    return (Some(e), others);
                }
                others.push(e);
            }
            if t0.elapsed() >= timeout {
                return (None, others);
            }
            std::thread::sleep(Duration::from_millis(10));
        }
    }
}

impl Default for LiveBackend {
    fn default() -> Self {
        Self::new()
    }
}

impl Drop for LiveBackend {
    fn drop(&mut self) {
        let _ = self.tx.send(Msg::Shutdown);
        if let Some(h) = self.worker.take() {
            let _ = h.join();
        }
    }
}

impl Backend for LiveBackend {
    fn name(&self) -> &str {
        "Live"
    }

    fn send(&self, cmd: Command) {
        let _ = self.tx.send(Msg::Cmd(cmd));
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
        self.terrain.height(lat, lon)
    }
}
