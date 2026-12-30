//! Read-only ROS 2 sidecar. Rust communicates over a local child-process pipe.
use std::io::{BufRead, BufReader, Read};
use std::path::PathBuf;
use std::process::{Child, Command as ProcessCommand, Stdio};
use std::sync::Arc;
use std::time::{Duration, Instant};

use base64::Engine;
use egui::{Color32, ColorImage};
use mp_app::backend::SarOverlay;
use mp_app::backend::{BackendSnapshot, Command, RosMap, RosMapPose, RosOdometry, RosStatus};
use parking_lot::Mutex;
use serde::Deserialize;

use crate::hooks::{BackendHook, HookContext};

const MAX_RECORD_BYTES: u64 = 6 * 1024 * 1024;
const MAX_MAP_SIDE: usize = 4096;
const MAX_MAP_CELLS: usize = 4 * 1024 * 1024;

#[derive(Deserialize)]
struct Record {
    version: u8,
    #[serde(flatten)]
    data: Sample,
}

#[derive(Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
enum Sample {
    Sar(Box<SarOverlay>),
    SarPreview {
        rgb: String,
    },
    Ready,
    Reset,
    Clock {
        time_ns: i64,
    },
    PoseMissing,
    Map(MapRecord),
    MapPose {
        frame: String,
        position: [f64; 2],
        yaw: f64,
    },
    Odometry {
        frame: String,
        child_frame: String,
        position: [f64; 3],
        yaw: f64,
    },
}

#[derive(Deserialize)]
struct MapRecord {
    frame: String,
    width: usize,
    height: usize,
    resolution_m: f64,
    origin: [f64; 2],
    yaw: f64,
    cells: String,
}

impl MapRecord {
    fn into_map(self) -> Option<RosMap> {
        let size = self.width.checked_mul(self.height)?;
        if size == 0
            || size > MAX_MAP_CELLS
            || self.width > MAX_MAP_SIDE
            || self.height > MAX_MAP_SIDE
            || self.cells.len() != size.div_ceil(3) * 4
            || self.frame.is_empty()
            || !self.resolution_m.is_finite()
            || self.resolution_m <= 0.0
            || !(self.resolution_m * self.width.max(self.height) as f64).is_finite()
            || !self.yaw.is_finite()
            || !self.origin.iter().all(|v| v.is_finite())
        {
            return None;
        }
        let decoded = base64::engine::general_purpose::STANDARD
            .decode(self.cells)
            .ok()?;
        if decoded.len() != size {
            return None;
        }
        // ROS data starts at the bottom-left cell; an egui texture starts at the top-left.
        let pixels = decoded
            .chunks_exact(self.width)
            .rev()
            .flatten()
            .map(|&value| {
                if value <= 100 {
                    Color32::from_gray(235 - value * 2)
                } else {
                    Color32::from_rgb(84, 96, 108)
                }
            })
            .collect();
        let image = Arc::new(ColorImage::new([self.width, self.height], pixels));
        Some(RosMap {
            frame: self.frame,
            resolution_m: self.resolution_m,
            origin: self.origin,
            yaw: self.yaw,
            image,
        })
    }
}

#[derive(Default)]
struct Samples {
    sar: Option<(Arc<SarOverlay>, Instant)>,
    preview: Option<(Arc<ColorImage>, Instant)>,
    ready: bool,
    clock: Option<(i64, Instant)>,
    odometry: Option<(RosOdometry, Instant)>,
    map: Option<(Arc<RosMap>, Instant)>,
    pose: Option<(RosMapPose, Instant)>,
}

impl Samples {
    fn apply(&mut self, sample: Sample, received: Instant) {
        match sample {
            Sample::Sar(data) => {
                let report = &data.report;
                if report.people.len() <= 100
                    && report.trail.len() <= 2000
                    && report.route.len() <= 2000
                    && report.boundary.len() <= 100
                {
                    self.sar = Some((Arc::from(data), received));
                }
            }
            Sample::SarPreview { rgb } => {
                if rgb.len() == 172800
                    && let Ok(bytes) = base64::engine::general_purpose::STANDARD.decode(rgb)
                    && bytes.len() == 129600
                {
                    self.preview =
                        Some((Arc::new(ColorImage::from_rgb([240, 180], &bytes)), received));
                }
            }
            Sample::Ready => self.ready = true,
            Sample::Reset => {
                self.sar = None;
                self.preview = None;
                self.clock = None;
                self.odometry = None;
                self.pose = None;
            }
            Sample::Map(_) => {}
            Sample::PoseMissing => self.pose = None,
            Sample::MapPose {
                frame,
                position,
                yaw,
            } => {
                if self.map.as_ref().is_some_and(|(map, _)| map.frame == frame)
                    && position.iter().all(|v| v.is_finite())
                    && yaw.is_finite()
                {
                    self.pose = Some((
                        RosMapPose {
                            frame,
                            position,
                            yaw,
                        },
                        received,
                    ));
                }
            }
            Sample::Clock { time_ns } => self.clock = Some((time_ns, received)),
            Sample::Odometry {
                frame,
                child_frame,
                position,
                yaw,
            } => {
                if position.iter().all(|v| v.is_finite()) && yaw.is_finite() {
                    self.odometry = Some((
                        RosOdometry {
                            frame,
                            child_frame,
                            position,
                            yaw,
                        },
                        received,
                    ));
                }
            }
        }
    }
}

fn read_samples(stdout: impl Read, samples: &Mutex<Samples>) -> std::io::Result<()> {
    let mut stdout = BufReader::new(stdout);
    let mut line = Vec::new();
    loop {
        line.clear();
        if (&mut stdout)
            .take(MAX_RECORD_BYTES + 1)
            .read_until(b'\n', &mut line)?
            == 0
        {
            return Ok(());
        }
        if line.len() as u64 > MAX_RECORD_BYTES {
            return Err(std::io::Error::new(
                std::io::ErrorKind::InvalidData,
                "ROS record exceeds size limit",
            ));
        }
        match serde_json::from_slice::<Record>(&line) {
            Ok(Record {
                version: 1,
                data: Sample::Map(map),
            }) => {
                // Decode and build the texture pixels off the UI and outside the snapshot lock.
                if let Some(map) = map.into_map() {
                    let mut state = samples.lock();
                    if state
                        .pose
                        .as_ref()
                        .is_some_and(|(pose, _)| pose.frame != map.frame)
                    {
                        state.pose = None;
                    }
                    state.map = Some((Arc::new(map), Instant::now()));
                } else {
                    log::warn!("invalid ROS occupancy grid");
                }
            }
            Ok(Record { version: 1, data }) => samples.lock().apply(data, Instant::now()),
            Ok(_) => {
                return Err(std::io::Error::new(
                    std::io::ErrorKind::InvalidData,
                    "unsupported ROS bridge protocol version",
                ));
            }
            Err(error) => log::warn!("invalid ROS bridge record: {error}"),
        }
    }
}

struct Sidecar {
    child: Child,
    started: Instant,
    samples: Arc<Mutex<Samples>>,
    reader: crossbeam_channel::Receiver<std::io::Result<()>>,
    log: PathBuf,
}

impl Sidecar {
    fn start(odometry: &str, map_topic: &str, base_frame: &str) -> Result<Self, String> {
        let log = tempfile::Builder::new()
            .prefix("missionplanner-ros-")
            .suffix(".log")
            .tempfile()
            .map_err(|e| e.to_string())?
            .keep()
            .map_err(|e| e.to_string())?;
        let (output, log) = log;
        let samples = Arc::new(Mutex::new(Samples::default()));
        let (sender, reader) = crossbeam_channel::bounded(1);
        let child = ProcessCommand::new("/usr/bin/python3")
            .args([
                "-u",
                "-c",
                include_str!("../../../integrations/ros2_gazebo/ros-bridge.py"),
                "--odometry",
                odometry,
                "--map",
                map_topic,
                "--base-frame",
                base_frame,
            ])
            .stdin(Stdio::null())
            .stdout(Stdio::piped())
            .stderr(output)
            .spawn()
            .map_err(|e| format!("{}: {e}", log.display()))?;
        let mut process = Self {
            child,
            started: Instant::now(),
            samples,
            reader,
            log,
        };
        let stdout = process
            .child
            .stdout
            .take()
            .ok_or("ROS stdout pipe missing")?;
        let state = process.samples.clone();
        std::thread::Builder::new()
            .name("mp:ros-bridge".into())
            .spawn(move || {
                let _ = sender.send(read_samples(stdout, &state));
            })
            .map_err(|e| e.to_string())?;
        Ok(process)
    }
}

impl Drop for Sidecar {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

#[derive(Default)]
pub(crate) struct RosBridge {
    process: Option<Sidecar>,
    status: RosStatus,
}

impl BackendHook for RosBridge {
    fn name(&self) -> &str {
        "ROS 2"
    }

    fn handles(&self, cmd: &Command) -> bool {
        matches!(cmd, Command::RosStart { .. } | Command::RosStop)
    }

    fn handle(&mut self, cmd: Command, ctx: &mut HookContext<'_>) {
        match cmd {
            Command::RosStart {
                odometry,
                map_topic,
                base_frame,
            } => {
                if self.process.is_some() {
                    ctx.result("Connect ROS 2", false, "ROS 2 bridge already running");
                    return;
                }
                self.status = RosStatus::default();
                match Sidecar::start(odometry.trim(), map_topic.trim(), base_frame.trim()) {
                    Ok(process) => {
                        self.status.log = Some(process.log.clone());
                        self.status.starting = true;
                        self.process = Some(process);
                    }
                    Err(error) => self.status.error = Some(error),
                }
            }
            Command::RosStop => {
                self.process = None;
                self.status = RosStatus::default();
            }
            _ => {}
        }
    }

    fn tick(&mut self, _ctx: &mut HookContext<'_>) {
        let Some(process) = self.process.as_mut() else {
            return;
        };
        let ready = process.samples.lock().ready;
        let error = match process.child.try_wait() {
            Ok(Some(exit)) => Some(format!("ROS 2 bridge exited ({exit})")),
            Err(error) => Some(error.to_string()),
            Ok(None) if !ready && process.started.elapsed() > Duration::from_secs(15) => {
                Some("Timed out starting the ROS 2 bridge".into())
            }
            Ok(None) => match process.reader.try_recv() {
                Ok(Err(error)) => Some(error.to_string()),
                Ok(Ok(())) => Some("ROS 2 bridge closed its output".into()),
                Err(_) => None,
            },
        };
        if let Some(error) = error {
            self.process = None;
            self.status.starting = false;
            self.status.connected = false;
            self.status.error = Some(error);
        } else {
            self.status.starting = !ready;
            self.status.connected = ready;
        }
    }

    fn fill_snapshot(&self, snap: &mut BackendSnapshot) {
        snap.ros = self.status.clone();
        if let Some(process) = &self.process {
            let samples = process.samples.lock();
            let now = Instant::now();
            snap.ros.sar = samples
                .sar
                .as_ref()
                .map(|(v, t)| (v.clone(), now.saturating_duration_since(*t).as_secs_f64()));
            snap.ros.preview = samples
                .preview
                .as_ref()
                .map(|(v, t)| (v.clone(), now.saturating_duration_since(*t).as_secs_f64()));
            snap.ros.clock = samples
                .clock
                .map(|(ns, at)| (ns, now.saturating_duration_since(at).as_secs_f64()));
            snap.ros.map = samples.map.as_ref().map(|(map, at)| {
                (
                    map.clone(),
                    now.saturating_duration_since(*at).as_secs_f64(),
                )
            });
            snap.ros.map_pose = samples.pose.as_ref().map(|(pose, at)| {
                (
                    pose.clone(),
                    now.saturating_duration_since(*at).as_secs_f64(),
                )
            });
            snap.ros.odometry = samples.odometry.as_ref().map(|(odom, at)| {
                (
                    odom.clone(),
                    now.saturating_duration_since(*at).as_secs_f64(),
                )
            });
        }
    }

    fn shutdown(&mut self) {
        self.process = None;
    }
}

#[cfg(test)]
mod sar_tests {
    use super::*;
    #[test]
    fn validate_and_clear_camera() {
        let mut samples = Samples::default();
        samples.apply(Sample::SarPreview { rgb: "AA==".into() }, Instant::now());
        assert!(samples.preview.is_none());
        let rgb = base64::engine::general_purpose::STANDARD.encode(vec![128; 129600]);
        samples.apply(Sample::SarPreview { rgb }, Instant::now());
        assert_eq!(samples.preview.as_ref().unwrap().0.resolution(), [240, 180]);
        samples.apply(Sample::Reset, Instant::now());
        assert!(samples.preview.is_none());
    }
}

#[test]
fn sar_bridge_round_trip() {
    let json = serde_json::json!({
        "version":1,"kind":"sar","frame":"map","offset":[1.0,2.0],"yaw":0.3,
        "report":{"frame":"odom","phase":"SEARCH","elapsed":10.0,"remaining":0.83,
        "reserve":41.0,"localization":"LiDAR + IMU","fence_state":"Inside","result_dir":"run",
        "boundary":[[1.0,2.0]],"trail":[],"route":[],
        "people":[{"id":"H01","xy":[0.2,2.0],"score":0.91,"evidence":"evidence/H01.jpg"}]}
    });
    let record: Record = serde_json::from_value(json).unwrap();
    let mut samples = Samples::default();
    samples.apply(record.data, Instant::now());
    let overlay = samples.sar.as_ref().unwrap();
    assert_eq!(overlay.0.report.people[0].id.as_deref(), Some("H01"));
    samples.apply(Sample::Reset, Instant::now());
    assert!(samples.sar.is_none());
}
