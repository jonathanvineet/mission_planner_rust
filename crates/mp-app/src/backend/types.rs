//! Plain data passed across the GUI ⇄ backend boundary. No behaviour beyond formatting helpers.
//!
//! Units: SI (m, m/s, rad, s) unless the field name says otherwise (`_deg`, `_pct`, `_ms`).
//! Lat/lon are `f64` degrees.

use serde::{Deserialize, Serialize};
use std::sync::Arc;

// ---------------------------------------------------------------------------------------------
// Connection
// ---------------------------------------------------------------------------------------------

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum ConnectionKind {
    /// `baud = None` means AUTO (baud autodetect).
    Serial { port: String, baud: Option<u32> },
    /// UDP server listening on a local port (MP "UDP").
    Udp { port: u16 },
    /// UDP client sending to a remote host (MP "UDPCl").
    UdpClient { host: String, port: u16 },
    /// TCP client (MP "TCP").
    Tcp { host: String, port: u16 },
    /// TCP server listening locally.
    TcpServer { port: u16 },
    /// Local MAVProxy output from the upstream Gazebo Iris runway launch.
    GazeboIris,
}

pub const GAZEBO_IRIS_MAVLINK_PORT: u16 = 14550;

impl ConnectionKind {
    pub fn describe(&self) -> String {
        match self {
            ConnectionKind::Serial { port, baud } => match baud {
                Some(b) => format!("{port} @ {b}"),
                None => format!("{port} @ AUTO"),
            },
            ConnectionKind::Udp { port } => format!("UDP :{port}"),
            ConnectionKind::UdpClient { host, port } => format!("UDPCl {host}:{port}"),
            ConnectionKind::Tcp { host, port } => format!("TCP {host}:{port}"),
            ConnectionKind::TcpServer { port } => format!("TCP server :{port}"),
            ConnectionKind::GazeboIris => format!("Gazebo Iris (UDP {GAZEBO_IRIS_MAVLINK_PORT})"),
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ConnectionRequest {
    pub kind: ConnectionKind,
    /// Only talk to this system id (None = first heartbeat seen).
    pub target_sysid: Option<u8>,
}

#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub enum LinkState {
    #[default]
    Disconnected,
    Connecting,
    Connected,
    Error(String),
}

#[derive(Debug, Clone, Default)]
pub struct LinkStatus {
    pub state: LinkState,
    pub description: String,
    pub rx_bytes_per_s: f64,
    pub tx_bytes_per_s: f64,
    pub packets_rx: u64,
    pub packets_lost: u64,
    pub loss_pct: f32,
    pub latency_ms: f32,
    /// Seconds since the last HEARTBEAT, if any was ever received.
    pub since_heartbeat_s: Option<f32>,
    /// All system ids seen on the link (for the sysid selector).
    pub sysids_seen: Vec<u8>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SerialPortInfo {
    pub name: String,
    pub description: String,
}

// ---------------------------------------------------------------------------------------------
// Vehicle
// ---------------------------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize, Hash)]
pub enum VehicleType {
    #[default]
    Copter,
    Plane,
    Rover,
    Sub,
    Heli,
    QuadPlane,
}

impl VehicleType {
    pub const ALL: [VehicleType; 6] = [
        VehicleType::Copter,
        VehicleType::Plane,
        VehicleType::Rover,
        VehicleType::Sub,
        VehicleType::Heli,
        VehicleType::QuadPlane,
    ];
    pub fn label(self) -> &'static str {
        match self {
            VehicleType::Copter => "Copter",
            VehicleType::Plane => "Plane",
            VehicleType::Rover => "Rover",
            VehicleType::Sub => "Sub",
            VehicleType::Heli => "Heli",
            VehicleType::QuadPlane => "QuadPlane",
        }
    }
    /// Flight mode names in ArduPilot order.
    pub fn modes(self) -> Vec<&'static str> {
        self.mode_table().iter().map(|(_, n)| *n).collect()
    }

    /// (custom_mode number, name) as used by HEARTBEAT and the FLTMODEn / MODEn parameters.
    pub fn mode_table(self) -> &'static [(u32, &'static str)] {
        match self {
            VehicleType::Copter | VehicleType::Heli => &[
                (0, "Stabilize"),
                (1, "Acro"),
                (2, "AltHold"),
                (3, "Auto"),
                (4, "Guided"),
                (5, "Loiter"),
                (6, "RTL"),
                (7, "Circle"),
                (9, "Land"),
                (11, "Drift"),
                (13, "Sport"),
                (14, "Flip"),
                (15, "AutoTune"),
                (16, "PosHold"),
                (17, "Brake"),
                (18, "Throw"),
                (19, "Avoid_ADSB"),
                (20, "Guided_NoGPS"),
                (21, "Smart_RTL"),
                (22, "FlowHold"),
                (23, "Follow"),
                (24, "ZigZag"),
                (25, "SystemID"),
                (26, "Heli_Autorotate"),
                (27, "Auto RTL"),
            ],
            VehicleType::Plane | VehicleType::QuadPlane => &[
                (0, "Manual"),
                (1, "Circle"),
                (2, "Stabilize"),
                (3, "Training"),
                (4, "Acro"),
                (5, "FBWA"),
                (6, "FBWB"),
                (7, "Cruise"),
                (8, "Autotune"),
                (10, "Auto"),
                (11, "RTL"),
                (12, "Loiter"),
                (13, "Takeoff"),
                (14, "Avoid_ADSB"),
                (15, "Guided"),
                (17, "QStabilize"),
                (18, "QHover"),
                (19, "QLoiter"),
                (20, "QLand"),
                (21, "QRTL"),
                (22, "QAutotune"),
                (23, "QAcro"),
                (24, "Thermal"),
                (25, "Loiter to QLand"),
            ],
            VehicleType::Rover => &[
                (0, "Manual"),
                (1, "Acro"),
                (3, "Steering"),
                (4, "Hold"),
                (5, "Loiter"),
                (6, "Follow"),
                (7, "Simple"),
                (8, "Dock"),
                (9, "Circle"),
                (10, "Auto"),
                (11, "RTL"),
                (12, "SmartRTL"),
                (15, "Guided"),
            ],
            VehicleType::Sub => &[
                (0, "Stabilize"),
                (1, "Acro"),
                (2, "Depth Hold"),
                (3, "Auto"),
                (4, "Guided"),
                (7, "Circle"),
                (9, "Surface"),
                (16, "Position Hold"),
                (19, "Manual"),
                (20, "Motor Detect"),
                (21, "Surftrak"),
            ],
        }
    }

    /// Prefix of the flight-mode slot parameters (`FLTMODE1..6` / `MODE1..6`); Sub has none
    /// (modes come from joystick buttons).
    pub fn mode_param_prefix(self) -> Option<(&'static str, &'static str)> {
        match self {
            VehicleType::Copter
            | VehicleType::Heli
            | VehicleType::Plane
            | VehicleType::QuadPlane => Some(("FLTMODE", "FLTMODE_CH")),
            VehicleType::Rover => Some(("MODE", "MODE_CH")),
            VehicleType::Sub => None,
        }
    }

    pub fn is_copter_like(self) -> bool {
        matches!(self, VehicleType::Copter | VehicleType::Heli)
    }
}

#[derive(Debug, Clone, Default)]
pub struct BatteryInfo {
    pub voltage: f32,
    pub current: f32,
    pub remaining_pct: Option<u8>,
    pub consumed_mah: f32,
}

#[derive(Debug, Clone, Default)]
pub struct GpsInfo {
    /// 0 no gps, 1 no fix, 2 2D, 3 3D, 4 DGPS, 5 RTK float, 6 RTK fixed
    pub fix_type: u8,
    pub satellites: u8,
    pub hdop: f32,
    pub lat: f64,
    pub lon: f64,
    pub alt_amsl: f64,
}

impl GpsInfo {
    pub fn fix_label(&self) -> &'static str {
        match self.fix_type {
            0 => "No GPS",
            1 => "No Fix",
            2 => "2D Fix",
            3 => "3D Fix",
            4 => "3D DGPS",
            5 => "RTK Float",
            6 => "RTK Fixed",
            _ => "Unknown",
        }
    }
}

#[derive(Debug, Clone, Default)]
pub struct EkfInfo {
    pub velocity_variance: f32,
    pub pos_horiz_variance: f32,
    pub pos_vert_variance: f32,
    pub compass_variance: f32,
    pub terrain_alt_variance: f32,
    /// EKF_STATUS_FLAGS bitfield.
    pub flags: u16,
}

impl EkfInfo {
    /// Worst of the normalised variances (ArduPilot shows orange at 0.5, red at 0.8).
    pub fn worst(&self) -> f32 {
        self.velocity_variance
            .max(self.pos_horiz_variance)
            .max(self.pos_vert_variance)
            .max(self.compass_variance)
            .max(self.terrain_alt_variance)
    }
}

#[derive(Debug, Clone, Default)]
pub struct Vibration {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub clipping: [u32; 3],
}

#[derive(Debug, Clone, PartialEq)]
pub struct StatusMessage {
    pub time_s: f64,
    /// MAV_SEVERITY (0 emergency .. 7 debug).
    pub severity: u8,
    pub text: String,
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct GeoPoint {
    pub lat: f64,
    pub lon: f64,
    /// Altitude (m). Meaning depends on context; home is AMSL.
    pub alt: f64,
}

#[derive(Debug, Clone, Default)]
pub struct VehicleSnapshot {
    pub connected: bool,
    pub sysid: u8,
    pub vehicle_type: VehicleType,
    pub firmware: String,
    pub frame_class: String,
    pub armed: bool,
    pub mode: String,
    pub roll: f32,
    pub pitch: f32,
    pub yaw: f32,
    pub lat: f64,
    pub lon: f64,
    pub alt_rel: f32,
    pub alt_amsl: f32,
    pub groundspeed: f32,
    pub airspeed: f32,
    pub climb_rate: f32,
    pub heading_deg: f32,
    pub throttle_pct: f32,
    pub battery: BatteryInfo,
    pub gps: [GpsInfo; 2],
    pub ekf: EkfInfo,
    pub vibration: Vibration,
    pub home: Option<GeoPoint>,
    pub wp_index: u16,
    pub wp_dist: f32,
    pub target_bearing_deg: f32,
    pub nav_bearing_deg: f32,
    pub xtrack_error: f32,
    pub alt_error: f32,
    pub mission_count: u16,
    pub rc_in: [u16; 16],
    pub servo_out: [u16; 16],
    pub relays: [bool; 6],
    pub rssi: u8,
    pub last_message: Option<StatusMessage>,
    pub time_in_air_s: f32,
    pub dist_to_home: f32,
    pub rangefinder: Option<f32>,
    pub wind_dir_deg: f32,
    pub wind_speed: f32,
    pub local_ned: [f32; 3],
    pub uptime_s: f64,
    pub load_pct: f32,
    pub board_voltage: f32,
    pub imu_temp_c: f32,
    pub prearm_ok: bool,
}

/// A named numeric field for the Quick and Status tabs.
#[derive(Debug, Clone, PartialEq)]
pub struct NamedValue {
    pub name: &'static str,
    pub value: f64,
    pub unit: &'static str,
}

impl VehicleSnapshot {
    /// Every numeric telemetry field by name. Used by the Quick tab (user picks which), the
    /// Status tab (shows them all) and the telemetry graph.
    pub fn named_values(&self) -> Vec<NamedValue> {
        let nv = |name, value: f64, unit| NamedValue { name, value, unit };
        let mut v = vec![
            nv("alt", self.alt_rel as f64, "m"),
            nv("altasl", self.alt_amsl as f64, "m"),
            nv("groundspeed", self.groundspeed as f64, "m/s"),
            nv("airspeed", self.airspeed as f64, "m/s"),
            nv("verticalspeed", self.climb_rate as f64, "m/s"),
            nv("roll", self.roll.to_degrees() as f64, "deg"),
            nv("pitch", self.pitch.to_degrees() as f64, "deg"),
            nv("yaw", self.yaw.to_degrees() as f64, "deg"),
            nv("heading", self.heading_deg as f64, "deg"),
            nv("lat", self.lat, "deg"),
            nv("lng", self.lon, "deg"),
            nv("wp_dist", self.wp_dist as f64, "m"),
            nv("wpno", self.wp_index as f64, ""),
            nv("target_bearing", self.target_bearing_deg as f64, "deg"),
            nv("nav_bearing", self.nav_bearing_deg as f64, "deg"),
            nv("xtrack_error", self.xtrack_error as f64, "m"),
            nv("alt_error", self.alt_error as f64, "m"),
            nv("DistToHome", self.dist_to_home as f64, "m"),
            nv("timeInAir", self.time_in_air_s as f64, "s"),
            nv("throttle", self.throttle_pct as f64, "%"),
            nv("battery_voltage", self.battery.voltage as f64, "V"),
            nv("current", self.battery.current as f64, "A"),
            nv(
                "battery_remaining",
                self.battery.remaining_pct.map(f64::from).unwrap_or(-1.0),
                "%",
            ),
            nv("battery_usedmah", self.battery.consumed_mah as f64, "mAh"),
            nv("gpsstatus", self.gps[0].fix_type as f64, ""),
            nv("satcount", self.gps[0].satellites as f64, ""),
            nv("gpshdop", self.gps[0].hdop as f64, ""),
            nv("gpsstatus2", self.gps[1].fix_type as f64, ""),
            nv("satcount2", self.gps[1].satellites as f64, ""),
            nv("gpshdop2", self.gps[1].hdop as f64, ""),
            nv("ekfvelv", self.ekf.velocity_variance as f64, ""),
            nv("ekfposhor", self.ekf.pos_horiz_variance as f64, ""),
            nv("ekfposvert", self.ekf.pos_vert_variance as f64, ""),
            nv("ekfcompv", self.ekf.compass_variance as f64, ""),
            nv("ekfteralt", self.ekf.terrain_alt_variance as f64, ""),
            nv("vibex", self.vibration.x as f64, "m/s/s"),
            nv("vibey", self.vibration.y as f64, "m/s/s"),
            nv("vibez", self.vibration.z as f64, "m/s/s"),
            nv("wind_dir", self.wind_dir_deg as f64, "deg"),
            nv("wind_vel", self.wind_speed as f64, "m/s"),
            nv("rssi", self.rssi as f64, ""),
            nv("load", self.load_pct as f64, "%"),
            nv("boardvoltage", self.board_voltage as f64, "V"),
            nv("imu_temp", self.imu_temp_c as f64, "C"),
            nv("localN", self.local_ned[0] as f64, "m"),
            nv("localE", self.local_ned[1] as f64, "m"),
            nv("localD", self.local_ned[2] as f64, "m"),
            nv("uptime", self.uptime_s, "s"),
        ];
        if let Some(r) = self.rangefinder {
            v.push(nv("sonarrange", r as f64, "m"));
        }
        for (i, pwm) in self.rc_in.iter().enumerate().take(8) {
            v.push(nv(RC_NAMES[i], *pwm as f64, "us"));
        }
        for (i, pwm) in self.servo_out.iter().enumerate().take(8) {
            v.push(nv(SERVO_NAMES[i], *pwm as f64, "us"));
        }
        v
    }

    pub fn named_value(&self, name: &str) -> Option<NamedValue> {
        self.named_values().into_iter().find(|v| v.name == name)
    }
}

const RC_NAMES: [&str; 8] = [
    "ch1in", "ch2in", "ch3in", "ch4in", "ch5in", "ch6in", "ch7in", "ch8in",
];
const SERVO_NAMES: [&str; 8] = [
    "ch1out", "ch2out", "ch3out", "ch4out", "ch5out", "ch6out", "ch7out", "ch8out",
];

// ---------------------------------------------------------------------------------------------
// Parameters
// ---------------------------------------------------------------------------------------------

#[derive(Debug, Clone, Default, PartialEq)]
pub struct ParamMeta {
    pub display_name: String,
    pub description: String,
    pub units: String,
    pub range: Option<(f64, f64)>,
    pub increment: Option<f64>,
    /// Enumerated values (value, label).
    pub values: Vec<(f64, String)>,
    /// Bitmask (bit index, label).
    pub bitmask: Vec<(u32, String)>,
    pub reboot_required: bool,
    /// "Standard" or "Advanced".
    pub user_level: String,
    pub default: Option<f64>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct ParamEntry {
    pub name: String,
    pub value: f64,
    pub meta: ParamMeta,
}

#[derive(Debug, Clone, Default)]
pub struct ParamSet {
    /// Changes whenever any entry changes.
    pub generation: u64,
    /// Sorted by name.
    pub entries: Vec<ParamEntry>,
    /// Count the vehicle announced (PARAM_VALUE.param_count).
    pub expected: usize,
    /// True while a full fetch is in progress.
    pub fetching: bool,
}

impl ParamSet {
    pub fn get(&self, name: &str) -> Option<&ParamEntry> {
        self.entries
            .binary_search_by(|e| e.name.as_str().cmp(name))
            .ok()
            .and_then(|i| self.entries.get(i))
    }
    pub fn value(&self, name: &str) -> Option<f64> {
        self.get(name).map(|e| e.value)
    }
}

// ---------------------------------------------------------------------------------------------
// Missions
// ---------------------------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize, Default)]
pub enum MissionKind {
    #[default]
    Mission,
    Fence,
    Rally,
}

impl MissionKind {
    pub fn label(self) -> &'static str {
        match self {
            MissionKind::Mission => "Mission",
            MissionKind::Fence => "Fence",
            MissionKind::Rally => "Rally",
        }
    }
}

/// One mission item as edited in the planner. Mirrors MAVLink MISSION_ITEM_INT without the
/// sequence number (the position in the list is the sequence).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MissionRow {
    pub command: u16,
    /// MAV_FRAME (0 global AMSL, 3 relative, 10 terrain, ...).
    pub frame: u8,
    pub p1: f32,
    pub p2: f32,
    pub p3: f32,
    pub p4: f32,
    pub lat: f64,
    pub lon: f64,
    pub alt: f32,
    pub autocontinue: bool,
}

impl MissionRow {
    pub fn waypoint(lat: f64, lon: f64, alt: f32) -> Self {
        MissionRow {
            command: 16,
            frame: 3,
            p1: 0.0,
            p2: 0.0,
            p3: 0.0,
            p4: 0.0,
            lat,
            lon,
            alt,
            autocontinue: true,
        }
    }
}

// ---------------------------------------------------------------------------------------------
// GNSS-denied
// ---------------------------------------------------------------------------------------------

/// Sensor choices for EK3_SRCn_* parameters (values match ArduPilot).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum SourceKind {
    #[default]
    None,
    Baro,
    RangeFinder,
    Gps,
    Beacon,
    OpticalFlow,
    ExternalNav,
    WheelEncoder,
    Compass,
    GpsWithCompassFallback,
    Gsf,
}

impl SourceKind {
    pub fn param_value(self) -> u8 {
        match self {
            SourceKind::None => 0,
            SourceKind::Baro | SourceKind::Compass => 1,
            SourceKind::RangeFinder => 2,
            SourceKind::Gps => 3,
            SourceKind::Beacon => 4,
            SourceKind::OpticalFlow => 5,
            SourceKind::ExternalNav => 6,
            SourceKind::WheelEncoder => 7,
            SourceKind::GpsWithCompassFallback => 3,
            SourceKind::Gsf => 8,
        }
    }
    pub fn words(self) -> &'static str {
        match self {
            SourceKind::None => "nothing",
            SourceKind::Baro => "the barometer",
            SourceKind::RangeFinder => "the rangefinder",
            SourceKind::Gps => "GPS",
            SourceKind::Beacon => "beacons",
            SourceKind::OpticalFlow => "optical flow",
            SourceKind::ExternalNav => "external navigation (VIO / SLAM)",
            SourceKind::WheelEncoder => "wheel encoders",
            SourceKind::Compass => "the compass",
            SourceKind::GpsWithCompassFallback => "GPS, falling back to the compass",
            SourceKind::Gsf => "the GSF yaw estimator",
        }
    }
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct SourceSet {
    /// 1, 2 or 3.
    pub index: u8,
    pub pos_xy: SourceKind,
    pub vel_xy: SourceKind,
    pub pos_z: SourceKind,
    pub vel_z: SourceKind,
    pub yaw: SourceKind,
}

impl SourceSet {
    /// Plain-language description, e.g. "Position from GPS, velocity from GPS, height from the
    /// barometer, heading from the compass".
    pub fn describe(&self) -> String {
        format!(
            "Position from {}, velocity from {}, height from {}, vertical speed from {}, heading from {}.",
            self.pos_xy.words(),
            self.vel_xy.words(),
            self.pos_z.words(),
            self.vel_z.words(),
            self.yaw.words()
        )
    }
    /// True if this set does not depend on GNSS for horizontal navigation.
    pub fn gnss_free(&self) -> bool {
        !matches!(self.pos_xy, SourceKind::Gps) && !matches!(self.vel_xy, SourceKind::Gps)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Default)]
pub enum Grade {
    #[default]
    Good,
    Fair,
    Poor,
    Bad,
}

impl Grade {
    pub fn label(self) -> &'static str {
        match self {
            Grade::Good => "GOOD",
            Grade::Fair => "FAIR",
            Grade::Poor => "POOR",
            Grade::Bad => "BAD",
        }
    }
}

#[derive(Debug, Clone, Default)]
pub struct VioStatus {
    pub tracking: bool,
    pub quality_pct: f32,
    pub features: u32,
    pub rate_hz: f32,
    pub latency_ms: f32,
    pub drift_m: f32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum FallbackPolicy {
    #[default]
    Hold,
    Land,
    Retrace,
    SwitchSource,
}

impl FallbackPolicy {
    pub const ALL: [FallbackPolicy; 4] = [
        FallbackPolicy::Hold,
        FallbackPolicy::Land,
        FallbackPolicy::Retrace,
        FallbackPolicy::SwitchSource,
    ];
    pub fn label(self) -> &'static str {
        match self {
            FallbackPolicy::Hold => "Hold position",
            FallbackPolicy::Land => "Land",
            FallbackPolicy::Retrace => "Retrace path",
            FallbackPolicy::SwitchSource => "Switch to non-GNSS source set",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum ArmPolicy {
    /// Refuse to arm unless GNSS is healthy.
    #[default]
    RequireGnss,
    /// Allow arming on a GNSS-free source set if the estimator grade is Good.
    AllowGnssFree,
    /// Warn only.
    WarnOnly,
}

impl ArmPolicy {
    pub const ALL: [ArmPolicy; 3] = [
        ArmPolicy::RequireGnss,
        ArmPolicy::AllowGnssFree,
        ArmPolicy::WarnOnly,
    ];
    pub fn label(self) -> &'static str {
        match self {
            ArmPolicy::RequireGnss => "Require healthy GNSS",
            ArmPolicy::AllowGnssFree => "Allow GNSS-free if estimator GOOD",
            ArmPolicy::WarnOnly => "Warn only",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum HandTestState {
    #[default]
    Idle,
    /// Waiting for the operator to move the vehicle along the given axis.
    WaitingMove {
        step: u8,
    },
    Passed,
    Failed,
}

#[derive(Debug, Clone, Default)]
pub struct HandMoveTest {
    pub state: HandTestState,
    pub instruction: String,
    /// Displacement measured by the estimator during the current step (N, E, D metres).
    pub measured: [f32; 3],
    pub log: Vec<String>,
}

#[derive(Debug, Clone, Default)]
pub struct GnssDeniedStatus {
    pub source_sets: [SourceSet; 3],
    /// 1..=3
    pub active_set: u8,
    pub gnss_level: Grade,
    pub estimator_grade: Grade,
    pub grade_reasons: Vec<String>,
    pub vio: VioStatus,
    pub fallback_policy: FallbackPolicy,
    pub arm_policy: ArmPolicy,
    /// Human readable fallback state machine state ("Monitoring", "Holding", ...).
    pub fallback_state: String,
    pub ekf_origin_set: bool,
    pub hand_test: HandMoveTest,
    /// GPS ⇄ VIO horizontal disagreement (m).
    pub gps_vio_disagreement_m: f32,
}

/// Rolling time series for the estimator health plots. `[t_s, value]` pairs, oldest first.
#[derive(Debug, Clone, Default)]
pub struct EstimatorSeries {
    pub vel_var: Vec<[f64; 2]>,
    pub pos_var: Vec<[f64; 2]>,
    pub hgt_var: Vec<[f64; 2]>,
    pub mag_var: Vec<[f64; 2]>,
    pub gps_innov: Vec<[f64; 2]>,
    pub vio_innov: Vec<[f64; 2]>,
    pub vio_quality: Vec<[f64; 2]>,
    pub features: Vec<[f64; 2]>,
    pub vio_rate: Vec<[f64; 2]>,
    pub latency: Vec<[f64; 2]>,
    pub drift: Vec<[f64; 2]>,
    pub satellites: Vec<[f64; 2]>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum AlertLevel {
    Info,
    Warning,
    Critical,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Alert {
    pub id: u64,
    pub time_s: f64,
    pub level: AlertLevel,
    pub source: String,
    pub text: String,
    pub acknowledged: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CheckState {
    Pending,
    Running,
    Pass,
    Warn,
    Fail,
}

#[derive(Debug, Clone, PartialEq)]
pub struct ChecklistItem {
    pub id: String,
    pub title: String,
    pub detail: String,
    pub state: CheckState,
    pub fix_hint: Option<String>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct SuggestedFix {
    pub id: String,
    pub description: String,
    /// Parameter changes that the fix applies.
    pub params: Vec<(String, f64)>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct WizardStep {
    pub id: String,
    pub title: String,
    pub description: String,
    pub state: CheckState,
    pub findings: Vec<String>,
    pub fixes: Vec<SuggestedFix>,
}

// ---------------------------------------------------------------------------------------------
// Setup / calibration
// ---------------------------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AccelPosition {
    Level,
    Left,
    Right,
    NoseDown,
    NoseUp,
    Back,
}

impl AccelPosition {
    pub const ALL: [AccelPosition; 6] = [
        AccelPosition::Level,
        AccelPosition::Left,
        AccelPosition::Right,
        AccelPosition::NoseDown,
        AccelPosition::NoseUp,
        AccelPosition::Back,
    ];
    pub fn instruction(self) -> &'static str {
        match self {
            AccelPosition::Level => "Place vehicle level",
            AccelPosition::Left => "Place vehicle on its LEFT side",
            AccelPosition::Right => "Place vehicle on its RIGHT side",
            AccelPosition::NoseDown => "Place vehicle nose DOWN",
            AccelPosition::NoseUp => "Place vehicle nose UP",
            AccelPosition::Back => "Place vehicle on its BACK",
        }
    }
}

#[derive(Debug, Clone, Default)]
pub struct AccelCal {
    pub active: bool,
    pub waiting_for: Option<AccelPosition>,
    pub completed: Vec<AccelPosition>,
    pub message: String,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CompassCalStatus {
    NotStarted,
    Running,
    Success,
    Failed,
}

#[derive(Debug, Clone)]
pub struct CompassCal {
    pub id: u8,
    pub name: String,
    pub progress_pct: f32,
    pub status: CompassCalStatus,
    pub fitness: f32,
    pub offsets: [f32; 3],
}

#[derive(Debug, Clone, Default)]
pub struct RadioCal {
    pub active: bool,
    pub min: [u16; 16],
    pub max: [u16; 16],
}

#[derive(Debug, Clone, Default)]
pub struct CalibrationProgress {
    pub accel: AccelCal,
    pub compass: Vec<CompassCal>,
    pub compass_active: bool,
    pub radio: RadioCal,
    pub esc_message: String,
    pub level_message: String,
    pub motor_test_message: String,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct FirmwareOption {
    pub vehicle: String,
    pub version: String,
    pub frame: String,
}

#[derive(Debug, Clone, Default)]
pub struct FirmwareStatus {
    pub board: String,
    pub installed: String,
    pub git_hash: String,
    pub available: Vec<FirmwareOption>,
    /// Some((fraction, message)) while an install runs.
    pub install_progress: Option<(f32, String)>,
    /// Non-empty while an install waits for the user to pick the bootloader port (send
    /// [`Command::FirmwareSelectPort`]).
    pub port_choices: Vec<String>,
}

// ---------------------------------------------------------------------------------------------
// Simulation
// ---------------------------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Injection {
    JamGps,
    SpoofGps,
    VioLoss,
    Wind,
    ClearAll,
}

impl Injection {
    pub fn label(self) -> &'static str {
        match self {
            Injection::JamGps => "Jam GPS",
            Injection::SpoofGps => "Spoof GPS (slow drift)",
            Injection::VioLoss => "VIO tracking loss",
            Injection::Wind => "Wind gust 12 m/s",
            Injection::ClearAll => "Clear injections",
        }
    }
}

pub const SCENARIOS: [(&str, &str); 4] = [
    (
        "gps-jam-mid-mission",
        "Auto mission; GPS is jammed at waypoint 3 for 40 s. Expect alert, source switch to VIO, then recovery.",
    ),
    (
        "slow-spoof-drift",
        "GPS position drifts 0.5 m/s east while VIO stays true. Tests the GPS⇄VIO disagreement detector.",
    ),
    (
        "indoor-vio-only",
        "No GNSS at all. Vehicle arms on source set 2 (external nav) and flies a local square.",
    ),
    (
        "urban-canyon",
        "Satellite count oscillates 4..14 with multipath noise and HDOP spikes.",
    ),
];

#[derive(Debug, Clone, Default)]
pub struct SimStatus {
    pub running: bool,
    pub vehicle_type: VehicleType,
    pub scenario: Option<String>,
    pub speed: f32,
    pub sim_time_s: f64,
    pub active_injections: Vec<String>,
}

// ---------------------------------------------------------------------------------------------
// Logs / telemetry / scripts
// ---------------------------------------------------------------------------------------------

#[derive(Debug, Clone, PartialEq)]
pub struct LogFile {
    pub id: u16,
    pub size_bytes: u64,
    pub date: String,
}

#[derive(Debug, Clone, Default)]
pub struct LogField {
    pub name: String,
    pub unit: String,
    pub data: Vec<[f64; 2]>,
}

#[derive(Debug, Clone, Default)]
pub struct LogMessageType {
    pub name: String,
    pub fields: Vec<LogField>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct AnalysisResult {
    pub check: String,
    pub state: CheckState,
    pub detail: String,
}

#[derive(Debug, Clone, Default)]
pub struct LogData {
    pub path: String,
    pub duration_s: f64,
    pub messages: Vec<LogMessageType>,
    pub analysis: Vec<AnalysisResult>,
}

#[derive(Debug, Clone, Default)]
pub struct TlogPlayback {
    pub path: String,
    pub position_s: f64,
    pub length_s: f64,
    pub speed: f32,
    pub paused: bool,
}

#[derive(Debug, Clone, Default)]
pub struct TelemetryLogStatus {
    pub recording: Option<String>,
    pub playback: Option<TlogPlayback>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct ScriptInfo {
    pub name: String,
    pub description: String,
    pub running: bool,
}

// ---------------------------------------------------------------------------------------------
// Snapshot, commands, events
// ---------------------------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum GazeboPhase {
    #[default]
    Stopped,
    Starting,
    Running,
    Stopping,
    Failed,
}

#[derive(Debug, Clone, Default)]
pub struct GazeboStatus {
    pub phase: GazeboPhase,
    pub log: Option<std::path::PathBuf>,
    pub error: Option<String>,
}

#[derive(Debug, Clone)]
pub struct RosOdometry {
    pub frame: String,
    pub child_frame: String,
    pub position: [f64; 3],
    pub yaw: f64,
}

#[derive(Debug, Clone)]
pub struct RosMap {
    pub frame: String,
    pub resolution_m: f64,
    pub origin: [f64; 2],
    pub yaw: f64,
    pub image: Arc<egui::ColorImage>,
}

#[derive(Debug, Clone)]
pub struct RosMapPose {
    pub frame: String,
    pub position: [f64; 2],
    pub yaw: f64,
}

#[derive(Debug, Clone, Deserialize)]
pub struct Survivor {
    pub id: Option<String>,
    pub xy: [f64; 2],
    pub score: f64,
    pub evidence: String,
}

#[derive(Debug, Clone, Deserialize)]
pub struct SarReport {
    #[serde(default)]
    pub reason: String,
    #[serde(default)]
    pub outcome: String,
    pub phase: String,
    pub elapsed: f64,
    pub remaining: f64,
    pub reserve: f64,
    pub localization: String,
    pub fence_state: String,
    pub people: Vec<Survivor>,
    pub boundary: Vec<[f64; 2]>,
    pub trail: Vec<[f64; 2]>,
    pub route: Vec<[f64; 2]>,
    pub result_dir: String,
}

#[derive(Debug, Clone, Deserialize)]
pub struct SarOverlay {
    pub frame: String,
    pub offset: [f64; 2],
    pub yaw: f64,
    pub report: SarReport,
}

#[derive(Debug, Clone, Default)]
pub struct RosStatus {
    pub sar: Option<(Arc<SarOverlay>, f64)>,
    pub preview: Option<(Arc<egui::ColorImage>, f64)>,
    pub starting: bool,
    pub connected: bool,
    pub error: Option<String>,
    pub log: Option<std::path::PathBuf>,
    /// Simulation time in nanoseconds and elapsed wall time since the last update.
    pub clock: Option<(i64, f64)>,
    /// ROS-frame odometry and elapsed wall time since receipt.
    pub odometry: Option<(RosOdometry, f64)>,
    /// Latest grid and elapsed wall time since its receipt, including latched maps.
    pub map: Option<(Arc<RosMap>, f64)>,
    /// Transform into the map frame and elapsed wall time since its last update.
    pub map_pose: Option<(RosMapPose, f64)>,
}

#[derive(Debug, Clone, Default)]
pub struct BackendSnapshot {
    pub time_s: f64,
    pub link: LinkStatus,
    pub serial_ports: Vec<SerialPortInfo>,
    pub vehicle: VehicleSnapshot,
    pub gnss: GnssDeniedStatus,
    pub estimator: Arc<EstimatorSeries>,
    pub alerts: Vec<Alert>,
    pub checklist: Vec<ChecklistItem>,
    pub wizard: Vec<WizardStep>,
    pub calibration: CalibrationProgress,
    pub firmware: FirmwareStatus,
    pub sim: SimStatus,
    pub gazebo: GazeboStatus,
    pub ros: RosStatus,
    pub tlog: TelemetryLogStatus,
    pub scripts: Vec<ScriptInfo>,
    pub messages: Vec<StatusMessage>,
    pub log_list: Vec<LogFile>,
    /// Some(fraction) while a log download runs.
    pub log_download: Option<(u16, f32)>,
    pub joystick: JoystickStatus,
    pub sik: SikStatus,
    pub dronecan: DroneCanStatus,
    pub adsb: Vec<AdsbTarget>,
    pub tracker: TrackerStatus,
    pub inspector: InspectorStatus,
    pub follow_me: FollowMeStatus,
    pub swarm: SwarmStatus,
    pub geotag: GeotagStatus,
    pub quick: QuickDerived,
    pub terrain: TerrainServerStatus,
    pub camera: CameraStatus,
    pub nmea_out: NmeaOutStatus,
}

#[derive(Debug, Clone, PartialEq)]
pub enum Command {
    // link
    Connect(ConnectionRequest),
    Disconnect,
    RefreshPorts,
    SelectSysid(u8),
    // flight actions
    SetMode(String),
    Arm {
        arm: bool,
        force: bool,
    },
    Takeoff {
        alt: f32,
    },
    ReturnToLaunch,
    Land,
    FlyTo {
        lat: f64,
        lon: f64,
        alt: f32,
    },
    SetHome {
        lat: f64,
        lon: f64,
        alt: f64,
    },
    SetHomeHere,
    SetCurrentWaypoint(u16),
    RestartMission,
    ChangeAltitude(f32),
    ChangeSpeed(f32),
    SetServo {
        channel: u8,
        pwm: u16,
    },
    SetRelay {
        relay: u8,
        on: bool,
    },
    Reboot,
    // missions
    ReadMission(MissionKind),
    WriteMission {
        kind: MissionKind,
        rows: Vec<MissionRow>,
    },
    // params
    RefreshParams,
    SetParam {
        name: String,
        value: f64,
    },
    ResetParamsToDefault,
    // setup
    InstallFirmware(FirmwareOption),
    AccelCalStart,
    AccelCalNext,
    AccelCalLevelOnly,
    CompassCalStart,
    CompassCalAccept,
    CompassCalCancel,
    RadioCalStart,
    RadioCalFinish,
    EscCalStart,
    /// MAV_CMD_DO_MOTOR_TEST: `motor` is the 1-based test-order number (A = 1). `count > 1` runs
    /// that many motors in sequence starting at `motor`.
    MotorTest {
        motor: u8,
        throttle_pct: f32,
        duration_s: f32,
        count: u8,
    },
    /// Stop every motor test immediately (throttle 0 to all outputs).
    MotorTestStopAll,
    // simulation
    SimStart(VehicleType),
    GazeboStart {
        headless: bool,
    },
    GazeboStop,
    RosStart {
        odometry: String,
        map_topic: String,
        base_frame: String,
    },
    RosStop,
    SimStop,
    SimScenario(String),
    SimInject(Injection),
    SimSpeed(f32),
    // gnss-denied
    SetSourceSet(u8),
    ApplyFix(SuggestedFix),
    RerunChecklist,
    HandTestStart,
    HandTestNext,
    GuidedLocalTargets(Vec<[f32; 3]>),
    SetFallbackPolicy(FallbackPolicy),
    SetArmPolicy(ArmPolicy),
    AcknowledgeAlert(u64),
    ClearAlerts,
    // logs
    ListLogs,
    DownloadLog {
        id: u16,
        dest: String,
    },
    OpenLog(String),
    StartTlogRecording,
    StopTlogRecording,
    PlayTlog {
        path: String,
        speed: f32,
    },
    PauseTlog(bool),
    StopTlog,
    // joystick
    JoystickRefresh,
    JoystickSelect(Option<u32>),
    JoystickEnable(bool),
    JoystickSetMapping(JoystickMapping),
    // SiK radio
    SikLoad,
    SikSave {
        local: SikRadio,
        remote: Option<SikRadio>,
    },
    SikResetDefaults,
    SikUploadFirmware(String),
    // DroneCAN
    CanStartBus(u8),
    CanRefreshNodes,
    CanRestartNode(u8),
    CanReadNodeParams(u8),
    CanSetNodeParam {
        node: u8,
        name: String,
        value: f64,
    },
    CanUpdateFirmware {
        session: u64,
        node: u8,
        path: String,
    },
    /// uavcan.protocol.param.ExecuteOpcode SAVE (persist the node's parameters).
    CanSaveNodeParams(u8),
    /// ExecuteOpcode ERASE (factory defaults after the node restarts).
    CanEraseNodeParams(u8),
    // antenna tracker
    TrackerConnect(ConnectionKind),
    TrackerDisconnect,
    TrackerSetMode(String),
    TrackerSetHomeHere,
    TrackerServoTest {
        yaw_pwm: u16,
        pitch_pwm: u16,
    },
    TrackerSetParam {
        name: String,
        value: f64,
    },
    // scripts
    RefreshScripts,
    RunScript(String),
    StopScript(String),
    /// Upload a local Lua file to `/APM/scripts` (mkdir + CRC verify).
    UploadScript(String),
    /// Delete `/APM/scripts/<name>`.
    DeleteScript(String),
    /// MAV_CMD_SCRIPTING restart (reloads every script).
    RestartScripting,
    // MAVLink inspector
    InspectorPause(bool),
    InspectorClear,
    // Follow-Me
    FollowMeStart(FollowMeConfig),
    FollowMeStop,
    // swarm
    SwarmSetLeader(u8),
    SwarmSetFormation {
        formation: Formation,
        spacing_m: f32,
    },
    /// Start/stop the followers holding formation on the leader.
    SwarmFollow(bool),
    SwarmArmAll(bool),
    SwarmSetModeAll(String),
    SwarmTakeoffAll(f32),
    // geotag
    GeotagLoad {
        log: String,
        folder: String,
    },
    GeotagEstimateOffset,
    GeotagSetOffset(f64),
    GeotagSetMode(GeotagMatch),
    /// Write location.txt to this path.
    GeotagExport(String),
    // terrain server
    TerrainServerEnable(bool),
    // firmware install
    /// Answer to [`FirmwareStatus::port_choices`]: flash through this port.
    FirmwareSelectPort(String),
    // camera
    /// Request CAMERA_INFORMATION and VIDEO_STREAM_INFORMATION from the vehicle's cameras.
    CameraRefresh,
    CameraSelect(u8),
    /// Take one picture (MAV_CMD_IMAGE_START_CAPTURE, single shot).
    CameraCapture,
    /// Start / stop video recording (MAV_CMD_VIDEO_START_CAPTURE / STOP_CAPTURE).
    CameraRecord(bool),
    /// Trigger the camera through the shutter servo / relay (MAV_CMD_DO_DIGICAM_CONTROL).
    CameraTrigger,
    // NMEA output
    /// Send the vehicle position as NMEA (GGA/RMC/VTG/GLL/HDG) to a serial port or UDP target.
    NmeaOutStart(NmeaOutput),
    NmeaOutStop,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ToastLevel {
    Info,
    Success,
    Warning,
    Error,
}

#[derive(Debug, Clone)]
pub enum BackendEvent {
    Toast {
        level: ToastLevel,
        text: String,
    },
    MissionDownloaded {
        kind: MissionKind,
        rows: Vec<MissionRow>,
        home: Option<GeoPoint>,
    },
    MissionUploaded {
        kind: MissionKind,
        count: usize,
    },
    ParamWritten {
        name: String,
        ok: bool,
    },
    LogOpened(Arc<LogData>),
    LogDownloaded {
        id: u16,
        path: String,
    },
    CommandResult {
        what: String,
        ok: bool,
        text: String,
    },
}

// ---------------------------------------------------------------------------------------------
// Hardware peripherals (logic lives in mp-hw; these are the UI-facing views)
// ---------------------------------------------------------------------------------------------

/// What a joystick button does when pressed.
#[derive(Debug, Clone, PartialEq, Default)]
pub enum JoyButtonAction {
    #[default]
    None,
    Arm,
    Disarm,
    ChangeMode(String),
    DoSetServo {
        channel: u8,
        pwm: u16,
    },
    DoSetRelay {
        relay: u8,
        on: bool,
    },
    DigicamControl,
    MountMode,
    /// Sub: one of ArduSub's BTNn_FUNCTION values, forwarded via MANUAL_CONTROL buttons.
    SubFunction(u16),
}

impl JoyButtonAction {
    pub fn label(&self) -> String {
        match self {
            JoyButtonAction::None => "—".into(),
            JoyButtonAction::Arm => "Arm".into(),
            JoyButtonAction::Disarm => "Disarm".into(),
            JoyButtonAction::ChangeMode(m) => format!("Mode {m}"),
            JoyButtonAction::DoSetServo { channel, pwm } => format!("Servo {channel} → {pwm}"),
            JoyButtonAction::DoSetRelay { relay, on } => {
                format!("Relay {relay} {}", if *on { "on" } else { "off" })
            }
            JoyButtonAction::DigicamControl => "Camera trigger".into(),
            JoyButtonAction::MountMode => "Mount mode".into(),
            JoyButtonAction::SubFunction(f) => format!("Sub function {f}"),
        }
    }
}

/// Mapping of one joystick axis to an RC channel.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JoyAxisMap {
    /// Joystick axis index, None = channel not driven.
    pub axis: Option<u8>,
    pub reverse: bool,
    /// 0..1, applied as `x*(1-e) + x^3*e`.
    pub expo: f32,
    pub deadzone: f32,
}

impl Default for JoyAxisMap {
    fn default() -> Self {
        JoyAxisMap {
            axis: None,
            reverse: false,
            expo: 0.0,
            deadzone: 0.05,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct JoystickMapping {
    /// RC channels 1..=8.
    pub channels: [JoyAxisMap; 8],
    pub buttons: Vec<JoyButtonAction>,
    /// Send MANUAL_CONTROL (Sub) instead of RC_CHANNELS_OVERRIDE.
    pub manual_control: bool,
}

#[derive(Debug, Clone, PartialEq)]
pub struct JoystickDevice {
    pub id: u32,
    pub name: String,
    pub axes: u8,
    pub buttons: u8,
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct JoystickStatus {
    pub devices: Vec<JoystickDevice>,
    pub selected: Option<u32>,
    pub enabled: bool,
    /// Raw axes -1..1 of the selected device.
    pub axes: Vec<f32>,
    pub buttons: Vec<bool>,
    /// What is being sent (PWM per channel 1..8), when enabled.
    pub output_pwm: [u16; 8],
    pub mapping: JoystickMapping,
}

/// One AT-command (S-register) setting of a SiK radio.
#[derive(Debug, Clone, PartialEq)]
pub struct SikParam {
    /// S-register number.
    pub reg: u8,
    pub name: String,
    pub value: i64,
    /// Allowed values (empty = free entry within `range`).
    pub options: Vec<i64>,
    pub range: Option<(i64, i64)>,
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct SikRadio {
    pub version: String,
    pub board: String,
    pub frequency: String,
    pub params: Vec<SikParam>,
}

impl SikRadio {
    pub fn get(&self, name: &str) -> Option<i64> {
        self.params.iter().find(|p| p.name == name).map(|p| p.value)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct SikRssi {
    pub local_rssi: u8,
    pub remote_rssi: u8,
    pub local_noise: u8,
    pub remote_noise: u8,
    pub rx_errors: u16,
    pub fixed: u16,
    pub tx_buffer_pct: u8,
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct SikStatus {
    pub local: Option<SikRadio>,
    pub remote: Option<SikRadio>,
    pub rssi: Option<SikRssi>,
    /// Set while an AT session / upload runs ("Reading settings…").
    pub busy: Option<String>,
    pub upload_progress: Option<f32>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum CanNodeHealth {
    #[default]
    Ok,
    Warning,
    Error,
    Critical,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum CanNodeMode {
    #[default]
    Operational,
    Initialization,
    Maintenance,
    SoftwareUpdate,
    Offline,
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct CanNode {
    pub id: u8,
    pub name: String,
    pub health: CanNodeHealth,
    pub mode: CanNodeMode,
    pub uptime_s: u32,
    pub sw_version: String,
    pub hw_version: String,
    pub vendor_status: u16,
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct DroneCanStatus {
    /// Changes when the link, vehicle or monitored bus changes.
    pub session: u64,
    /// Bus being inspected through MAVLink CAN forwarding / SLCAN, if any.
    pub active_bus: Option<u8>,
    pub nodes: Vec<CanNode>,
    /// Parameters of the selected node (node id, list).
    pub node_params: Option<(u8, Vec<(String, f64)>)>,
    pub update_progress: Option<(u8, f32)>,
    pub busy: Option<String>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Default)]
pub enum ThreatLevel {
    #[default]
    None,
    Low,
    High,
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct AdsbTarget {
    pub icao: u32,
    pub callsign: String,
    pub lat: f64,
    pub lon: f64,
    /// AMSL, metres.
    pub alt_m: f64,
    pub heading_deg: f32,
    pub speed_mps: f32,
    pub vert_speed_mps: f32,
    pub squawk: u16,
    pub emitter: String,
    /// Threat reported by the source (AP's ADSB avoidance or a receiver).
    pub threat: ThreatLevel,
    /// Seconds since the last update.
    pub age_s: f32,
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct TrackerStatus {
    pub connected: bool,
    pub link: String,
    pub mode: String,
    pub yaw_deg: f32,
    pub pitch_deg: f32,
    pub target_yaw_deg: f32,
    pub target_pitch_deg: f32,
    pub lat: f64,
    pub lon: f64,
    pub alt_m: f64,
    pub yaw_pwm: u16,
    pub pitch_pwm: u16,
    pub params: Vec<(String, f64)>,
}

impl TrackerStatus {
    pub const MODES: [&'static str; 5] = ["Manual", "Stop", "Scan", "ServoTest", "Auto"];
}

// ---------------------------------------------------------------------------------------------
// Tools: MAVLink inspector, Follow-Me, swarm, geotag, Quick derived values, terrain server
// (logic in mp-core: inspector, followme, swarm, geotag, quick, terrain)
// ---------------------------------------------------------------------------------------------

/// One (sysid, compid, msgid) stream seen on the link.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct InspectorEntry {
    pub sysid: u8,
    pub compid: u8,
    pub msgid: u32,
    pub name: String,
    pub count: u64,
    /// Sliding-window rate (Hz).
    pub rate_hz: f32,
    /// Last decoded fields as name/value text.
    pub fields: Vec<(String, String)>,
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct InspectorStatus {
    pub entries: Vec<InspectorEntry>,
    pub paused: bool,
}

impl InspectorStatus {
    /// Entries whose message name, ids or field names contain `filter` (case-insensitive),
    /// sorted by sysid, compid, msgid.
    pub fn filtered(&self, filter: &str) -> Vec<&InspectorEntry> {
        let f = filter.trim().to_lowercase();
        let mut v: Vec<&InspectorEntry> = self
            .entries
            .iter()
            .filter(|e| {
                f.is_empty()
                    || e.name.to_lowercase().contains(&f)
                    || e.msgid.to_string() == f
                    || format!("{}/{}", e.sysid, e.compid) == f
                    || e.fields.iter().any(|(n, _)| n.to_lowercase().contains(&f))
            })
            .collect();
        v.sort_by_key(|e| (e.sysid, e.compid, e.msgid));
        v
    }
}

/// Where Follow-Me reads the ground station's position (NMEA GGA/RMC).
#[derive(Debug, Clone, PartialEq)]
pub enum NmeaSource {
    Serial { port: String, baud: u32 },
    Udp { port: u16 },
}

impl Default for NmeaSource {
    fn default() -> Self {
        NmeaSource::Serial {
            port: String::new(),
            baud: 4800,
        }
    }
}

impl NmeaSource {
    pub fn describe(&self) -> String {
        match self {
            NmeaSource::Serial { port, baud } => format!("{port} @ {baud}"),
            NmeaSource::Udp { port } => format!("UDP :{port}"),
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct FollowMeConfig {
    pub source: NmeaSource,
    /// Offset of the vehicle from the GCS (m, north/east).
    pub offset_n_m: f32,
    pub offset_e_m: f32,
    /// Target altitude above home (m).
    pub alt_m: f32,
    /// Guided-target update rate (Hz).
    pub rate_hz: f32,
}

impl Default for FollowMeConfig {
    fn default() -> Self {
        FollowMeConfig {
            source: NmeaSource::default(),
            offset_n_m: 0.0,
            offset_e_m: 0.0,
            alt_m: 20.0,
            rate_hz: 2.0,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct FollowMeStatus {
    pub active: bool,
    pub config: FollowMeConfig,
    /// Last GCS fix from NMEA.
    pub gcs: Option<GeoPoint>,
    /// Last guided target sent.
    pub target: Option<GeoPoint>,
    pub sentences: u64,
    pub targets_sent: u64,
    pub error: Option<String>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Formation {
    #[default]
    LineAbreast,
    Column,
    Vee,
    Ring,
}

impl Formation {
    pub const ALL: [Formation; 4] = [
        Formation::LineAbreast,
        Formation::Column,
        Formation::Vee,
        Formation::Ring,
    ];
    pub fn label(self) -> &'static str {
        match self {
            Formation::LineAbreast => "Line abreast",
            Formation::Column => "Column",
            Formation::Vee => "Vee",
            Formation::Ring => "Ring",
        }
    }

    /// Follower offsets (forward, right, down) in metres in the leader's body frame, for `n`
    /// followers. Same layout as mp-core `swarm::formation_offsets`.
    pub fn offsets(self, n: usize, spacing: f32) -> Vec<[f32; 3]> {
        (0..n)
            .map(|i| {
                let k = (i / 2 + 1) as f32;
                let side = if i % 2 == 0 { 1.0 } else { -1.0 };
                match self {
                    Formation::LineAbreast => [0.0, side * k * spacing, 0.0],
                    Formation::Column => [-((i + 1) as f32) * spacing, 0.0, 0.0],
                    Formation::Vee => [-k * spacing, side * k * spacing, 0.0],
                    Formation::Ring => {
                        let a = std::f32::consts::TAU * i as f32 / n as f32;
                        [spacing * a.cos(), spacing * a.sin(), 0.0]
                    }
                }
            })
            .collect()
    }
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct SwarmVehicle {
    pub sysid: u8,
    pub vehicle_type: VehicleType,
    pub lat: f64,
    pub lon: f64,
    /// Relative altitude (m).
    pub alt_m: f32,
    pub heading_deg: f32,
    pub mode: String,
    pub armed: bool,
    pub battery_pct: f32,
    pub gps_ok: bool,
    /// Distance from its formation slot (m), followers only.
    pub slot_error_m: Option<f32>,
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct SwarmStatus {
    pub vehicles: Vec<SwarmVehicle>,
    pub leader: Option<u8>,
    pub formation: Formation,
    pub spacing_m: f32,
    pub following: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum GeotagMatch {
    /// n-th photo ↔ n-th CAM/TRIG event.
    #[default]
    Sequential,
    /// Nearest CAM event to photo time + offset.
    ByTime,
    /// Interpolate the GPS track at photo time + offset (no CAM messages needed).
    ByTrack,
}

impl GeotagMatch {
    pub const ALL: [GeotagMatch; 3] = [
        GeotagMatch::Sequential,
        GeotagMatch::ByTime,
        GeotagMatch::ByTrack,
    ];
    pub fn label(self) -> &'static str {
        match self {
            GeotagMatch::Sequential => "CAM sequence",
            GeotagMatch::ByTime => "CAM by time",
            GeotagMatch::ByTrack => "GPS track",
        }
    }
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct GeotagRow {
    pub file: String,
    /// Photo time (s since log start, before offset).
    pub photo_time_s: f64,
    pub matched: bool,
    pub lat: f64,
    pub lon: f64,
    /// AMSL altitude (m).
    pub alt_m: f64,
    pub yaw_deg: f32,
    pub pitch_deg: f32,
    pub roll_deg: f32,
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct GeotagStatus {
    pub log: Option<String>,
    pub folder: Option<String>,
    pub cam_events: usize,
    pub photos: usize,
    pub offset_s: f64,
    /// Last automatic estimate (s), if any.
    pub estimated_offset_s: Option<f64>,
    pub mode: GeotagMatch,
    pub rows: Vec<GeotagRow>,
    pub busy: bool,
    pub exported: Option<String>,
}

/// `location.txt` in Mission Planner's format: `name lat lon alt yaw pitch roll` per matched photo.
/// One camera announced with CAMERA_INFORMATION.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct CameraDevice {
    pub sysid: u8,
    pub compid: u8,
    pub vendor: String,
    pub model: String,
    pub firmware: String,
    pub resolution: (u16, u16),
    pub can_capture_image: bool,
    pub can_capture_video: bool,
}

/// One video stream announced with VIDEO_STREAM_INFORMATION.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct CameraStream {
    pub sysid: u8,
    pub compid: u8,
    pub stream_id: u8,
    pub name: String,
    /// RTSP / RTP / MPEG-TS URI as reported by the camera.
    pub uri: String,
    /// URL a video player can open (e.g. `udp://@:5600` for plain RTP), if known.
    pub playback_url: Option<String>,
    pub kind: String,
    pub encoding: String,
    pub resolution: (u16, u16),
    pub framerate: f32,
    pub bitrate_bps: u32,
    pub hfov_deg: u16,
    pub running: bool,
    pub thermal: bool,
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct CameraStatus {
    pub components: Vec<u8>,
    pub selected: Option<u8>,
    pub pending: Option<String>,
    pub recording_known: bool,
    pub cameras: Vec<CameraDevice>,
    pub streams: Vec<CameraStream>,
    pub recording: bool,
    pub images_captured: u32,
}

/// Where NMEA output goes.
#[derive(Debug, Clone, PartialEq)]
pub enum NmeaOutput {
    Serial { port: String, baud: u32 },
    Udp { host: String, port: u16 },
}

impl Default for NmeaOutput {
    fn default() -> Self {
        NmeaOutput::Udp {
            host: "127.0.0.1".into(),
            port: 10110,
        }
    }
}

impl NmeaOutput {
    pub fn describe(&self) -> String {
        match self {
            NmeaOutput::Serial { port, baud } => format!("{port} @ {baud}"),
            NmeaOutput::Udp { host, port } => format!("UDP {host}:{port}"),
        }
    }
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct NmeaOutStatus {
    pub active: bool,
    pub target: Option<NmeaOutput>,
    pub sentences_sent: u64,
    pub error: Option<String>,
}

pub fn location_txt(rows: &[GeotagRow]) -> String {
    let mut s = String::from("#name latitude/Y longitude/X height/Z yaw pitch roll\n");
    for r in rows.iter().filter(|r| r.matched) {
        s.push_str(&format!(
            "{} {:.8} {:.8} {:.2} {:.1} {:.1} {:.1}\n",
            r.file, r.lat, r.lon, r.alt_m, r.yaw_deg, r.pitch_deg, r.roll_deg
        ));
    }
    s
}

/// Quick-tab values derived over the flight (mp-core `quick::QuickTracker`).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct QuickDerived {
    pub dist_to_home_m: f32,
    pub dist_to_wp_m: f32,
    pub time_in_air_s: f32,
    pub distance_travelled_m: f32,
    pub mah_used: f32,
    pub mah_per_km: Option<f32>,
    /// Remaining range at the current consumption (m).
    pub range_left_m: Option<f32>,
    pub battery_time_left_s: Option<f32>,
}

impl QuickDerived {
    /// Named values for the Quick tab picker.
    pub fn named_values(&self) -> Vec<NamedValue> {
        let nv = |name, value: f64, unit| NamedValue { name, value, unit };
        let mut v = vec![
            nv("dist_to_home", self.dist_to_home_m as f64, "m"),
            nv("dist_to_wp", self.dist_to_wp_m as f64, "m"),
            nv("time_in_air", self.time_in_air_s as f64, "s"),
            nv("distance_travelled", self.distance_travelled_m as f64, "m"),
            nv("mah_used", self.mah_used as f64, "mAh"),
        ];
        if let Some(x) = self.mah_per_km {
            v.push(nv("mah_per_km", x as f64, "mAh/km"));
        }
        if let Some(x) = self.range_left_m {
            v.push(nv("range_left", x as f64, "m"));
        }
        if let Some(x) = self.battery_time_left_s {
            v.push(nv("battery_time_left", x as f64, "s"));
        }
        v
    }

    /// mAh/km, range and time left from totals; None while too little data.
    pub fn estimates(
        mah_used: f32,
        distance_m: f32,
        capacity_mah: f32,
        remaining_pct: f32,
        current_a: f32,
    ) -> (Option<f32>, Option<f32>, Option<f32>) {
        let left_mah = capacity_mah * remaining_pct.clamp(0.0, 100.0) / 100.0;
        let per_km =
            (distance_m > 100.0 && mah_used > 1.0).then_some(mah_used / (distance_m / 1000.0));
        let range = per_km.filter(|p| *p > 0.0).map(|p| left_mah / p * 1000.0);
        let time = (current_a > 0.5).then_some(left_mah / (current_a * 1000.0) * 3600.0);
        (per_km, range, time)
    }
}

/// GCS-side terrain server (answers TERRAIN_REQUEST with TERRAIN_DATA).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct TerrainServerStatus {
    pub enabled: bool,
    /// TERRAIN_REQUESTs answered.
    pub requests_served: u64,
    pub blocks_sent: u64,
    /// Requests ignored while a batch was being sent.
    pub requests_dropped: u64,
    pub checks: u64,
    pub last_request: Option<GeoPoint>,
    /// Where tiles come from (e.g. "SRTM1 cache").
    pub source: String,
    pub tiles_cached: usize,
}
