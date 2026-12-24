//! Optional launcher for real ArduPilot SITL binaries (arducopter / arduplane / ardurover) when installed.
//! The GCS then connects with a TCP client to `127.0.0.1:5760 + 10 * instance`.

use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};

use crate::geo::Lla;
use crate::physics::VehicleKind;

#[derive(Debug, thiserror::Error)]
pub enum SitlError {
    #[error("ArduPilot SITL binary '{0}' not found (set ARDUPILOT_HOME or add it to PATH)")]
    NotFound(String),
    #[error("failed to start SITL: {0}")]
    Spawn(#[from] std::io::Error),
}

#[derive(Debug, Clone, PartialEq)]
pub struct SitlConfig {
    pub kind: VehicleKind,
    /// Explicit binary path; otherwise searched.
    pub binary: Option<PathBuf>,
    /// SITL physics model (`quad`, `plane`, `rover`, ...).
    pub model: Option<String>,
    pub home: Lla,
    pub heading_deg: f64,
    pub speedup: f64,
    pub instance: u8,
    pub defaults: Vec<PathBuf>,
    /// Wipe EEPROM (`-w`).
    pub wipe: bool,
    pub workdir: PathBuf,
}

impl Default for SitlConfig {
    fn default() -> Self {
        Self {
            kind: VehicleKind::Copter,
            binary: None,
            model: None,
            home: Lla::new(-35.363261, 149.165230, 584.0),
            heading_deg: 353.0,
            speedup: 1.0,
            instance: 0,
            defaults: Vec::new(),
            wipe: false,
            workdir: std::env::temp_dir().join("mp-sitl"),
        }
    }
}

/// Executable name for a vehicle kind on this OS.
pub fn binary_name(kind: VehicleKind) -> String {
    let base = match kind {
        VehicleKind::Copter => "arducopter",
        VehicleKind::Plane => "arduplane",
        VehicleKind::Rover => "ardurover",
        VehicleKind::Sub => "ardusub",
    };
    if cfg!(windows) {
        format!("{base}.exe")
    } else {
        base.to_string()
    }
}

/// Default SITL model name.
pub fn default_model(kind: VehicleKind) -> &'static str {
    match kind {
        VehicleKind::Copter => "quad",
        VehicleKind::Plane => "plane",
        VehicleKind::Rover => "rover",
        VehicleKind::Sub => "vectored",
    }
}

/// TCP port of SITL's first serial port for an instance.
pub fn tcp_port(instance: u8) -> u16 {
    5760 + 10 * u16::from(instance)
}

/// Directories searched for SITL binaries: `$ARDUPILOT_HOME/build/sitl/bin`, `~/ardupilot/build/sitl/bin`,
/// then every `PATH` entry.
pub fn default_search_dirs() -> Vec<PathBuf> {
    let mut v = Vec::new();
    if let Some(h) = std::env::var_os("ARDUPILOT_HOME") {
        v.push(PathBuf::from(h).join("build").join("sitl").join("bin"));
    }
    if let Some(home) = std::env::var_os("HOME").or_else(|| std::env::var_os("USERPROFILE")) {
        v.push(
            PathBuf::from(home)
                .join("ardupilot")
                .join("build")
                .join("sitl")
                .join("bin"),
        );
    }
    if let Some(path) = std::env::var_os("PATH") {
        v.extend(std::env::split_paths(&path));
    }
    v
}

/// Find the binary for `kind` in `dirs`.
pub fn find_binary(kind: VehicleKind, dirs: &[PathBuf]) -> Option<PathBuf> {
    let name = binary_name(kind);
    dirs.iter().map(|d| d.join(&name)).find(|p| p.is_file())
}

/// Command-line arguments for SITL.
pub fn build_args(cfg: &SitlConfig) -> Vec<String> {
    let mut a = vec![
        "--model".to_string(),
        cfg.model
            .clone()
            .unwrap_or_else(|| default_model(cfg.kind).to_string()),
        "--home".to_string(),
        format!(
            "{:.7},{:.7},{:.1},{:.0}",
            cfg.home.lat, cfg.home.lon, cfg.home.alt, cfg.heading_deg
        ),
        "--speedup".to_string(),
        format!("{}", cfg.speedup.max(0.1)),
        format!("-I{}", cfg.instance),
    ];
    if !cfg.defaults.is_empty() {
        a.push("--defaults".into());
        a.push(
            cfg.defaults
                .iter()
                .map(|p| p.display().to_string())
                .collect::<Vec<_>>()
                .join(","),
        );
    }
    if cfg.wipe {
        a.push("-w".into());
    }
    a
}

/// A running SITL process (killed on drop).
pub struct SitlProcess {
    child: Child,
    pub port: u16,
    pub binary: PathBuf,
}

impl SitlProcess {
    pub fn id(&self) -> u32 {
        self.child.id()
    }
    /// True while the process runs.
    pub fn is_running(&mut self) -> bool {
        matches!(self.child.try_wait(), Ok(None))
    }
    pub fn kill(mut self) {
        let _ = self.child.kill();
    }
}

impl Drop for SitlProcess {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

/// Start SITL with `cfg`.
pub fn launch(cfg: &SitlConfig) -> Result<SitlProcess, SitlError> {
    launch_inner(cfg, false)
}

/// Start SITL and capture its output in `sitl.log` inside the working directory.
pub fn launch_with_log(cfg: &SitlConfig) -> Result<SitlProcess, SitlError> {
    launch_inner(cfg, true)
}

fn launch_inner(cfg: &SitlConfig, log_output: bool) -> Result<SitlProcess, SitlError> {
    let binary = match &cfg.binary {
        Some(b) if b.is_file() => b.clone(),
        Some(b) => return Err(SitlError::NotFound(b.display().to_string())),
        None => find_binary(cfg.kind, &default_search_dirs())
            .ok_or_else(|| SitlError::NotFound(binary_name(cfg.kind)))?,
    };
    let binary = binary.canonicalize()?;
    std::fs::create_dir_all(&cfg.workdir)?;
    let (stdout, stderr) = if log_output {
        let log = std::fs::File::create(cfg.workdir.join("sitl.log"))?;
        (Stdio::from(log.try_clone()?), Stdio::from(log))
    } else {
        (Stdio::null(), Stdio::null())
    };
    let child = Command::new(&binary)
        .args(build_args(cfg))
        .current_dir(&cfg.workdir)
        .stdin(Stdio::null())
        .stdout(stdout)
        .stderr(stderr)
        .spawn()?;
    Ok(SitlProcess {
        child,
        port: tcp_port(cfg.instance),
        binary,
    })
}

/// True if a path looks like a SITL binary for any vehicle.
pub fn is_sitl_binary(p: &Path) -> bool {
    let n = p.file_name().and_then(|s| s.to_str()).unwrap_or("");
    VehicleKind::ALL.iter().any(|k| binary_name(*k) == n)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn names_ports_args() {
        assert!(binary_name(VehicleKind::Copter).starts_with("arducopter"));
        assert!(binary_name(VehicleKind::Plane).starts_with("arduplane"));
        assert!(binary_name(VehicleKind::Rover).starts_with("ardurover"));
        assert_eq!(default_model(VehicleKind::Rover), "rover");
        assert_eq!(tcp_port(2), 5780);
        let mut c = SitlConfig {
            defaults: vec![PathBuf::from("a.parm"), PathBuf::from("b.parm")],
            wipe: true,
            ..Default::default()
        };
        let a = build_args(&c);
        assert_eq!(a[1], "quad");
        assert!(a.contains(&"--defaults".to_string()));
        assert!(a.contains(&"a.parm,b.parm".to_string()));
        assert!(a.contains(&"-w".to_string()));
        assert!(a.iter().any(|x| x.starts_with("-35.3632610,149.1652300")));
        c.model = Some("hexa".into());
        assert_eq!(build_args(&c)[1], "hexa");
        assert!(!default_search_dirs().is_empty() || std::env::var_os("PATH").is_none());
        assert!(is_sitl_binary(Path::new(&format!(
            "/x/{}",
            binary_name(VehicleKind::Plane)
        ))));
        assert!(!is_sitl_binary(Path::new("/x/ls")));
    }

    #[test]
    fn find_and_launch_errors() {
        let dir = std::env::temp_dir().join(format!("mp-sitl-test-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        assert!(find_binary(VehicleKind::Copter, std::slice::from_ref(&dir)).is_none());
        let fake = dir.join(binary_name(VehicleKind::Copter));
        std::fs::write(&fake, b"").unwrap();
        assert_eq!(
            find_binary(VehicleKind::Copter, std::slice::from_ref(&dir)),
            Some(fake.clone())
        );
        let cfg = SitlConfig {
            binary: Some(dir.join("missing")),
            ..Default::default()
        };
        assert!(matches!(launch(&cfg), Err(SitlError::NotFound(_))));
        let _ = std::fs::remove_dir_all(&dir);
    }
}
