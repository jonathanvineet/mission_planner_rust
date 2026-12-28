//! Lifecycle of the optional external Gazebo session.
use std::path::PathBuf;
use std::process::{Child, ExitStatus};
use std::time::{Duration, Instant};

pub(crate) struct GazeboProcess {
    child: Child,
    pub(crate) log: PathBuf,
    pub(crate) started: Instant,
    pub(crate) stopping: Option<Instant>,
}

impl GazeboProcess {
    #[cfg(target_os = "linux")]
    pub(crate) fn start(headless: bool) -> Result<Self, String> {
        use std::fs::File;
        use std::os::unix::process::CommandExt;
        use std::process::{Command, Stdio};

        let dir = tempfile::Builder::new()
            .prefix("missionplanner-gazebo-")
            .tempdir()
            .map_err(|e| e.to_string())?
            .keep();
        let log = dir.join("launch.log");
        let output = File::create(&log).map_err(|e| e.to_string())?;
        let errors = output.try_clone().map_err(|e| e.to_string())?;
        let mut command = Command::new("bash");
        command
            .args([
                "-c",
                include_str!("../../../integrations/ros2_gazebo/launch-iris.sh"),
                "launch-iris.sh",
            ])
            .env("TMPDIR", dir)
            .stdin(Stdio::null())
            .stdout(output)
            .stderr(errors)
            .process_group(0);
        if headless {
            command.arg("--headless");
        }
        let child = command
            .spawn()
            .map_err(|e| format!("{}: {e}", log.display()))?;
        Ok(Self {
            child,
            log,
            started: Instant::now(),
            stopping: None,
        })
    }

    #[cfg(not(target_os = "linux"))]
    pub(crate) fn start(_headless: bool) -> Result<Self, String> {
        Err("Managed Gazebo requires a Linux ROS 2 host".into())
    }

    fn signal_group(&self, force: bool) {
        #[cfg(target_os = "linux")]
        if let Ok(pid) = i32::try_from(self.child.id()) {
            use nix::sys::signal::{Signal, killpg};
            use nix::unistd::Pid;
            let signal = if force {
                Signal::SIGKILL
            } else {
                Signal::SIGINT
            };
            let _ = killpg(Pid::from_raw(pid), signal);
        }
        #[cfg(not(target_os = "linux"))]
        let _ = force;
    }

    pub(crate) fn stop(&mut self) {
        if self.stopping.is_none() {
            self.signal_group(false);
            self.stopping = Some(Instant::now());
        }
    }

    pub(crate) fn poll(&mut self) -> std::io::Result<Option<ExitStatus>> {
        if self
            .stopping
            .is_some_and(|t| t.elapsed() >= Duration::from_secs(8))
        {
            self.signal_group(true);
        }
        self.child.try_wait()
    }
}

impl Drop for GazeboProcess {
    fn drop(&mut self) {
        self.signal_group(true);
        let _ = self.child.wait();
    }
}
