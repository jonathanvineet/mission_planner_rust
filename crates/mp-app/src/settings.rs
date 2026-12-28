//! Persisted application settings (JSON in the OS config dir via `directories`).

use crate::backend::{ArmPolicy, FallbackPolicy};
use crate::mission::SurveyConfig;
use crate::units::Units;
use serde::{Deserialize, Serialize};
use std::path::{Path, PathBuf};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum ConnKindSetting {
    #[default]
    Serial,
    Udp,
    UdpClient,
    Tcp,
    TcpServer,
}

impl ConnKindSetting {
    pub const ALL: [ConnKindSetting; 5] = [
        ConnKindSetting::Serial,
        ConnKindSetting::Udp,
        ConnKindSetting::UdpClient,
        ConnKindSetting::Tcp,
        ConnKindSetting::TcpServer,
    ];
    pub fn label(self) -> &'static str {
        match self {
            ConnKindSetting::Serial => "Serial",
            ConnKindSetting::Udp => "UDP",
            ConnKindSetting::UdpClient => "UDPCl",
            ConnKindSetting::Tcp => "TCP",
            ConnKindSetting::TcpServer => "TCP server",
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Settings {
    pub window_size: [f32; 2],
    pub last_tab: String,
    pub conn_kind: ConnKindSetting,
    pub serial_port: String,
    /// 0 = AUTO
    pub baud: u32,
    pub host: String,
    pub port: u16,
    pub target_sysid: Option<u8>,
    pub units: Units,
    pub default_alt: f32,
    pub show_adsb: bool,
    pub wp_radius: f32,
    pub planner_speed: f32,
    pub alt_frame: u8,
    pub quick_fields: Vec<String>,
    pub language: crate::i18n::Language,
    pub map_online: bool,
    pub map_follow: bool,
    pub show_trail: bool,
    pub trail_len: usize,
    pub hud_show_badges: bool,
    pub survey: SurveyConfig,
    pub fallback: FallbackPolicy,
    pub arm_policy: ArmPolicy,
    pub ui_scale: f32,
    pub speech: bool,
    pub recent_files: Vec<String>,
    pub ros_odometry_topic: String,
    pub ros_map_topic: String,
    pub ros_base_frame: String,
}

impl Default for Settings {
    fn default() -> Self {
        Settings {
            window_size: [1440.0, 900.0],
            last_tab: "DATA".into(),
            conn_kind: ConnKindSetting::Udp,
            serial_port: String::new(),
            baud: 115_200,
            host: "127.0.0.1".into(),
            port: 14550,
            target_sysid: None,
            units: Units::default(),
            default_alt: 50.0,
            show_adsb: true,
            wp_radius: 2.0,
            planner_speed: 8.0,
            alt_frame: 3,
            quick_fields: vec![
                "alt".into(),
                "groundspeed".into(),
                "wp_dist".into(),
                "yaw".into(),
                "verticalspeed".into(),
                "DistToHome".into(),
            ],
            language: Default::default(),
            map_online: true,
            map_follow: true,
            show_trail: true,
            trail_len: 2000,
            hud_show_badges: true,
            survey: SurveyConfig::default(),
            fallback: FallbackPolicy::SwitchSource,
            arm_policy: ArmPolicy::RequireGnss,
            ui_scale: 1.0,
            speech: false,
            recent_files: Vec::new(),
            ros_odometry_topic: "/odometry".into(),
            ros_map_topic: "/map".into(),
            ros_base_frame: "base_link".into(),
        }
    }
}

/// Where settings and caches live.
pub fn config_dir() -> Option<PathBuf> {
    directories::ProjectDirs::from("io.github", "jonathanvineet", "MissionPlannerRS")
        .map(|d| d.config_dir().to_path_buf())
}

pub fn cache_dir() -> Option<PathBuf> {
    directories::ProjectDirs::from("io.github", "jonathanvineet", "MissionPlannerRS")
        .map(|d| d.cache_dir().to_path_buf())
}

pub fn data_dir() -> Option<PathBuf> {
    directories::ProjectDirs::from("io.github", "jonathanvineet", "MissionPlannerRS")
        .map(|d| d.data_dir().to_path_buf())
}

/// Loads/saves `Settings` at a path. `path = None` makes it memory-only (tests).
#[derive(Debug, Clone)]
pub struct SettingsStore {
    path: Option<PathBuf>,
}

impl SettingsStore {
    pub fn default_location() -> Self {
        SettingsStore {
            path: config_dir().map(|d| d.join("settings.json")),
        }
    }
    pub fn at(path: impl AsRef<Path>) -> Self {
        SettingsStore {
            path: Some(path.as_ref().to_path_buf()),
        }
    }
    pub fn memory() -> Self {
        SettingsStore { path: None }
    }
    pub fn path(&self) -> Option<&Path> {
        self.path.as_deref()
    }

    /// Never fails: a missing or corrupt file yields defaults (corrupt files are logged).
    pub fn load(&self) -> Settings {
        let Some(p) = &self.path else {
            return Settings::default();
        };
        match std::fs::read_to_string(p) {
            Ok(text) => match serde_json::from_str(&text) {
                Ok(s) => s,
                Err(e) => {
                    log::warn!(
                        "settings file {} is invalid ({e}); using defaults",
                        p.display()
                    );
                    Settings::default()
                }
            },
            Err(_) => Settings::default(),
        }
    }

    /// Write atomically (temp file + rename).
    pub fn save(&self, s: &Settings) -> Result<(), String> {
        let Some(p) = &self.path else { return Ok(()) };
        if let Some(dir) = p.parent() {
            std::fs::create_dir_all(dir).map_err(|e| format!("create {}: {e}", dir.display()))?;
        }
        let text = serde_json::to_string_pretty(s).map_err(|e| e.to_string())?;
        let tmp = p.with_extension("json.tmp");
        std::fs::write(&tmp, text).map_err(|e| format!("write {}: {e}", tmp.display()))?;
        std::fs::rename(&tmp, p).map_err(|e| format!("rename to {}: {e}", p.display()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tmpdir(name: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("mp-app-test-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        d
    }

    #[test]
    fn roundtrip() {
        let d = tmpdir("settings");
        let store = SettingsStore::at(d.join("nested/settings.json"));
        let mut s = Settings::default();
        assert_eq!(store.load(), s);
        s.default_alt = 123.0;
        s.quick_fields = vec!["alt".into()];
        s.target_sysid = Some(7);
        store.save(&s).unwrap();
        assert_eq!(store.load(), s);
        let _ = std::fs::remove_dir_all(&d);
    }

    #[test]
    fn corrupt_and_partial_files() {
        let d = tmpdir("corrupt");
        std::fs::create_dir_all(&d).unwrap();
        let p = d.join("settings.json");
        std::fs::write(&p, "{not json").unwrap();
        assert_eq!(SettingsStore::at(&p).load(), Settings::default());
        std::fs::write(&p, "{\"default_alt\": 77.0}").unwrap();
        let s = SettingsStore::at(&p).load();
        assert_eq!(s.default_alt, 77.0);
        assert_eq!(s.port, 14550);
        let _ = std::fs::remove_dir_all(&d);
    }

    #[test]
    fn memory_store_is_noop() {
        let m = SettingsStore::memory();
        assert!(m.save(&Settings::default()).is_ok());
        assert!(m.path().is_none());
        assert_eq!(ConnKindSetting::ALL.len(), 5);
        assert_eq!(ConnKindSetting::UdpClient.label(), "UDPCl");
    }
}
