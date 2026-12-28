//! Read-only ROS 2 sidecar. Rust communicates over a local child-process pipe.
use std::io::{BufRead, BufReader, Read};
use std::path::PathBuf;
use std::process::{Child, Command as ProcessCommand, Stdio};
use std::sync::Arc;
use std::time::{Duration, Instant};

use mp_app::backend::{BackendSnapshot, Command, RosOdometry, RosStatus};
use parking_lot::Mutex;
use serde::Deserialize;

use crate::hooks::{BackendHook, HookContext};

const MAX_RECORD_BYTES: u64 = 8 * 1024;

#[derive(Deserialize)]
struct Record {
    version: u8,
    #[serde(flatten)]
    data: Sample,
}

#[derive(Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
enum Sample {
    Ready,
    Reset,
    Clock {
        time_ns: i64,
    },
    Odometry {
        frame: String,
        child_frame: String,
        position: [f64; 3],
        yaw: f64,
    },
}

#[derive(Default)]
struct Samples {
    ready: bool,
    clock: Option<(i64, Instant)>,
    odometry: Option<(RosOdometry, Instant)>,
}

impl Samples {
    fn apply(&mut self, sample: Sample, received: Instant) {
        match sample {
            Sample::Ready => self.ready = true,
            Sample::Reset => {
                self.clock = None;
                self.odometry = None;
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
    fn start(odometry: &str) -> Result<Self, String> {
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
            Command::RosStart { odometry } => {
                if self.process.is_some() {
                    ctx.result("Connect ROS 2", false, "ROS 2 bridge already running");
                    return;
                }
                self.status = RosStatus::default();
                match Sidecar::start(odometry.trim()) {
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
            snap.ros.clock = samples
                .clock
                .map(|(ns, at)| (ns, now.saturating_duration_since(at).as_secs_f64()));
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
