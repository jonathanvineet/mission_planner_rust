//! Vehicle / firmware identification and ArduPilot flight-mode tables (name ⇄ `custom_mode`).
//!
//! Tables follow ArduPilot's `COPTER_MODE`, `PLANE_MODE`, `ROVER_MODE`, `SUB_MODE`, `TRACKER_MODE` enums (as used
//! by Mission Planner's `Common.getModesList`).

use mavlink::dialects::ardupilotmega::{MavAutopilot, MavType};
use serde::{Deserialize, Serialize};

/// What kind of vehicle we are talking to (drives mode tables and UI).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, Serialize, Deserialize)]
pub enum VehicleType {
    #[default]
    Unknown,
    Copter,
    Heli,
    Plane,
    QuadPlane,
    Rover,
    Boat,
    Sub,
    Tracker,
    Blimp,
}

/// Which firmware family the autopilot runs.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, Serialize, Deserialize)]
pub enum Firmware {
    #[default]
    Unknown,
    ArduCopter,
    ArduPlane,
    ArduRover,
    ArduSub,
    AntennaTracker,
    Blimp,
    Px4,
    Other,
}

/// Autopilot (as reported in HEARTBEAT), simplified.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, Serialize, Deserialize)]
pub enum Autopilot {
    #[default]
    Unknown,
    ArduPilot,
    Px4,
    Generic,
    Invalid,
    Other(u8),
}

impl Autopilot {
    /// From the HEARTBEAT autopilot field.
    pub fn from_mav(a: MavAutopilot) -> Autopilot {
        match a {
            MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA => Autopilot::ArduPilot,
            MavAutopilot::MAV_AUTOPILOT_PX4 => Autopilot::Px4,
            MavAutopilot::MAV_AUTOPILOT_GENERIC => Autopilot::Generic,
            MavAutopilot::MAV_AUTOPILOT_INVALID => Autopilot::Invalid,
            other => Autopilot::Other(other as u8),
        }
    }
}

/// Classify a vehicle from its HEARTBEAT `type`.
pub fn vehicle_type_from_mav(t: MavType) -> VehicleType {
    use MavType::*;
    match t {
        MAV_TYPE_QUADROTOR
        | MAV_TYPE_HEXAROTOR
        | MAV_TYPE_OCTOROTOR
        | MAV_TYPE_TRICOPTER
        | MAV_TYPE_COAXIAL
        | MAV_TYPE_DODECAROTOR
        | MAV_TYPE_DECAROTOR
        | MAV_TYPE_GENERIC_MULTIROTOR => VehicleType::Copter,
        MAV_TYPE_HELICOPTER => VehicleType::Heli,
        MAV_TYPE_FIXED_WING | MAV_TYPE_FLAPPING_WING | MAV_TYPE_KITE | MAV_TYPE_PARAFOIL => {
            VehicleType::Plane
        }
        MAV_TYPE_VTOL_TAILSITTER_DUOROTOR
        | MAV_TYPE_VTOL_TAILSITTER_QUADROTOR
        | MAV_TYPE_VTOL_TILTROTOR
        | MAV_TYPE_VTOL_FIXEDROTOR
        | MAV_TYPE_VTOL_TAILSITTER
        | MAV_TYPE_VTOL_TILTWING
        | MAV_TYPE_VTOL_RESERVED5
        | MAV_TYPE_VTOL_GYRODYNE => VehicleType::QuadPlane,
        MAV_TYPE_GROUND_ROVER => VehicleType::Rover,
        MAV_TYPE_SURFACE_BOAT => VehicleType::Boat,
        MAV_TYPE_SUBMARINE => VehicleType::Sub,
        MAV_TYPE_ANTENNA_TRACKER => VehicleType::Tracker,
        MAV_TYPE_AIRSHIP => VehicleType::Blimp,
        _ => VehicleType::Unknown,
    }
}

/// Firmware family from autopilot + vehicle type.
pub fn firmware_for(autopilot: Autopilot, vt: VehicleType) -> Firmware {
    match autopilot {
        Autopilot::ArduPilot => match vt {
            VehicleType::Copter | VehicleType::Heli => Firmware::ArduCopter,
            VehicleType::Plane | VehicleType::QuadPlane => Firmware::ArduPlane,
            VehicleType::Rover | VehicleType::Boat => Firmware::ArduRover,
            VehicleType::Sub => Firmware::ArduSub,
            VehicleType::Tracker => Firmware::AntennaTracker,
            VehicleType::Blimp => Firmware::Blimp,
            VehicleType::Unknown => Firmware::Unknown,
        },
        Autopilot::Px4 => Firmware::Px4,
        Autopilot::Unknown => Firmware::Unknown,
        _ => Firmware::Other,
    }
}

/// Is this MAV_TYPE a vehicle autopilot (as opposed to a GCS, gimbal, camera, ADSB...)?
pub fn is_vehicle_type(t: MavType) -> bool {
    vehicle_type_from_mav(t) != VehicleType::Unknown
}

/// A flight mode: the raw `custom_mode` number and its name for the vehicle type.
#[derive(Debug, Clone, PartialEq, Eq, Hash, Default, Serialize, Deserialize)]
pub struct FlightMode {
    pub number: u32,
    pub name: String,
}

impl FlightMode {
    /// Resolve `custom_mode` for a vehicle type (unknown numbers are named `Mode(N)`).
    pub fn from_number(vt: VehicleType, number: u32) -> FlightMode {
        let name = mode_name(vt, number)
            .map(str::to_string)
            .unwrap_or_else(|| format!("Mode({number})"));
        FlightMode { number, name }
    }

    /// Decode PX4's packed heartbeat custom mode while retaining the wire value.
    pub fn from_px4(number: u32) -> Self {
        let [_, _, main, sub] = number.to_le_bytes();
        let name = match (main, sub) {
            (1, _) => "Manual",
            (2, _) => "Altitude",
            (3, 0) => "Position",
            (3, 1) => "Orbit",
            (4, 1) => "Ready",
            (4, 2) => "Takeoff",
            (4, 3) => "Hold",
            (4, 4) => "Mission",
            (4, 5) => "RTL",
            (4, 6) => "Land",
            (4, 8) => "Follow Target",
            (4, 9) => "Precision Land",
            (4, 10) => "VTOL Takeoff",
            (5, _) => "Acro",
            (6, _) => "Offboard",
            (7, _) => "Stabilized",
            (8, _) => "Rattitude",
            _ => {
                return Self {
                    number,
                    name: format!("PX4 mode ({main}, {sub})"),
                };
            }
        };
        Self {
            number,
            name: name.into(),
        }
    }
}

impl std::fmt::Display for FlightMode {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.name)
    }
}

const COPTER: &[(u32, &str)] = &[
    (0, "STABILIZE"),
    (1, "ACRO"),
    (2, "ALT_HOLD"),
    (3, "AUTO"),
    (4, "GUIDED"),
    (5, "LOITER"),
    (6, "RTL"),
    (7, "CIRCLE"),
    (9, "LAND"),
    (11, "DRIFT"),
    (13, "SPORT"),
    (14, "FLIP"),
    (15, "AUTOTUNE"),
    (16, "POSHOLD"),
    (17, "BRAKE"),
    (18, "THROW"),
    (19, "AVOID_ADSB"),
    (20, "GUIDED_NOGPS"),
    (21, "SMART_RTL"),
    (22, "FLOWHOLD"),
    (23, "FOLLOW"),
    (24, "ZIGZAG"),
    (25, "SYSTEMID"),
    (27, "AUTO_RTL"),
    (28, "TURTLE"),
];

const HELI: &[(u32, &str)] = &[
    (0, "STABILIZE"),
    (1, "ACRO"),
    (2, "ALT_HOLD"),
    (3, "AUTO"),
    (4, "GUIDED"),
    (5, "LOITER"),
    (6, "RTL"),
    (7, "CIRCLE"),
    (9, "LAND"),
    (11, "DRIFT"),
    (13, "SPORT"),
    (15, "AUTOTUNE"),
    (16, "POSHOLD"),
    (17, "BRAKE"),
    (18, "THROW"),
    (19, "AVOID_ADSB"),
    (20, "GUIDED_NOGPS"),
    (21, "SMART_RTL"),
    (22, "FLOWHOLD"),
    (23, "FOLLOW"),
    (24, "ZIGZAG"),
    (25, "SYSTEMID"),
    (26, "AUTOROTATE"),
    (27, "AUTO_RTL"),
];

const PLANE_FW: &[(u32, &str)] = &[
    (0, "MANUAL"),
    (1, "CIRCLE"),
    (2, "STABILIZE"),
    (3, "TRAINING"),
    (4, "ACRO"),
    (5, "FBWA"),
    (6, "FBWB"),
    (7, "CRUISE"),
    (8, "AUTOTUNE"),
    (10, "AUTO"),
    (11, "RTL"),
    (12, "LOITER"),
    (13, "TAKEOFF"),
    (14, "AVOID_ADSB"),
    (15, "GUIDED"),
    (16, "INITIALISING"),
    (24, "THERMAL"),
    (26, "AUTOLAND"),
];

const PLANE_ALL: &[(u32, &str)] = &[
    (0, "MANUAL"),
    (1, "CIRCLE"),
    (2, "STABILIZE"),
    (3, "TRAINING"),
    (4, "ACRO"),
    (5, "FBWA"),
    (6, "FBWB"),
    (7, "CRUISE"),
    (8, "AUTOTUNE"),
    (10, "AUTO"),
    (11, "RTL"),
    (12, "LOITER"),
    (13, "TAKEOFF"),
    (14, "AVOID_ADSB"),
    (15, "GUIDED"),
    (16, "INITIALISING"),
    (17, "QSTABILIZE"),
    (18, "QHOVER"),
    (19, "QLOITER"),
    (20, "QLAND"),
    (21, "QRTL"),
    (22, "QAUTOTUNE"),
    (23, "QACRO"),
    (24, "THERMAL"),
    (25, "LOITERALTQLAND"),
    (26, "AUTOLAND"),
];

const ROVER: &[(u32, &str)] = &[
    (0, "MANUAL"),
    (1, "ACRO"),
    (3, "STEERING"),
    (4, "HOLD"),
    (5, "LOITER"),
    (6, "FOLLOW"),
    (7, "SIMPLE"),
    (8, "DOCK"),
    (9, "CIRCLE"),
    (10, "AUTO"),
    (11, "RTL"),
    (12, "SMART_RTL"),
    (15, "GUIDED"),
    (16, "INITIALISING"),
];

const SUB: &[(u32, &str)] = &[
    (0, "STABILIZE"),
    (1, "ACRO"),
    (2, "ALT_HOLD"),
    (3, "AUTO"),
    (4, "GUIDED"),
    (7, "CIRCLE"),
    (9, "SURFACE"),
    (16, "POSHOLD"),
    (19, "MANUAL"),
    (20, "MOTORDETECT"),
    (21, "SURFTRAK"),
];

const TRACKER: &[(u32, &str)] = &[
    (0, "MANUAL"),
    (1, "STOP"),
    (2, "SCAN"),
    (3, "SERVO_TEST"),
    (4, "GUIDED"),
    (10, "AUTO"),
    (16, "INITIALISING"),
];

const BLIMP: &[(u32, &str)] = &[
    (0, "MANUAL"),
    (1, "LAND"),
    (2, "VELOCITY"),
    (3, "LOITER"),
    (4, "RTL"),
];

/// All selectable modes for a vehicle type, `(custom_mode, NAME)`, in number order.
pub fn modes_for(vt: VehicleType) -> &'static [(u32, &'static str)] {
    match vt {
        VehicleType::Copter => COPTER,
        VehicleType::Heli => HELI,
        VehicleType::Plane => PLANE_FW,
        VehicleType::QuadPlane => PLANE_ALL,
        VehicleType::Rover | VehicleType::Boat => ROVER,
        VehicleType::Sub => SUB,
        VehicleType::Tracker => TRACKER,
        VehicleType::Blimp => BLIMP,
        VehicleType::Unknown => &[],
    }
}

/// Name of a `custom_mode` for a vehicle type.
pub fn mode_name(vt: VehicleType, number: u32) -> Option<&'static str> {
    let table = if vt == VehicleType::Plane {
        PLANE_ALL
    } else {
        modes_for(vt)
    };
    table.iter().find(|(n, _)| *n == number).map(|(_, s)| *s)
}

fn normalize(s: &str) -> String {
    s.chars()
        .filter(|c| c.is_ascii_alphanumeric())
        .map(|c| c.to_ascii_uppercase())
        .collect()
}

/// `custom_mode` for a mode name (case-insensitive; spaces/underscores ignored, so "Alt Hold" == "ALT_HOLD";
/// "FBWA" also matches "FLY_BY_WIRE_A").
pub fn mode_number(vt: VehicleType, name: &str) -> Option<u32> {
    let want = match normalize(name).as_str() {
        "FLYBYWIREA" => "FBWA".to_string(),
        "FLYBYWIREB" => "FBWB".to_string(),
        "INITIALIZING" => "INITIALISING".to_string(),
        other => other.to_string(),
    };
    let table = if vt == VehicleType::Plane {
        PLANE_ALL
    } else {
        modes_for(vt)
    };
    table
        .iter()
        .find(|(_, s)| normalize(s) == want)
        .map(|(n, _)| *n)
}

/// Decode ArduPilot `flight_sw_version` (AUTOPILOT_VERSION): `(major, minor, patch, type)` where type is
/// 0=dev, 64=alpha, 128=beta, 192=rc, 255=official.
pub fn decode_sw_version(v: u32) -> (u8, u8, u8, u8) {
    ((v >> 24) as u8, (v >> 16) as u8, (v >> 8) as u8, v as u8)
}

/// Human string for a decoded firmware version, e.g. `4.5.7` or `4.6.0-beta`.
pub fn sw_version_string(v: u32) -> String {
    let (a, b, c, t) = decode_sw_version(v);
    let suffix = match t {
        0 => "-dev",
        1..=127 => "-alpha",
        128..=191 => "-beta",
        192..=254 => "-rc",
        _ => "",
    };
    format!("{a}.{b}.{c}{suffix}")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn classify() {
        assert_eq!(
            vehicle_type_from_mav(MavType::MAV_TYPE_QUADROTOR),
            VehicleType::Copter
        );
        assert_eq!(
            vehicle_type_from_mav(MavType::MAV_TYPE_HELICOPTER),
            VehicleType::Heli
        );
        assert_eq!(
            vehicle_type_from_mav(MavType::MAV_TYPE_VTOL_TILTROTOR),
            VehicleType::QuadPlane
        );
        assert_eq!(
            vehicle_type_from_mav(MavType::MAV_TYPE_GCS),
            VehicleType::Unknown
        );
        assert!(is_vehicle_type(MavType::MAV_TYPE_SUBMARINE));
        assert!(!is_vehicle_type(MavType::MAV_TYPE_GIMBAL));
        assert_eq!(
            firmware_for(Autopilot::ArduPilot, VehicleType::QuadPlane),
            Firmware::ArduPlane
        );
        assert_eq!(
            firmware_for(Autopilot::ArduPilot, VehicleType::Boat),
            Firmware::ArduRover
        );
        assert_eq!(
            firmware_for(Autopilot::ArduPilot, VehicleType::Heli),
            Firmware::ArduCopter
        );
        assert_eq!(
            firmware_for(Autopilot::ArduPilot, VehicleType::Sub),
            Firmware::ArduSub
        );
        assert_eq!(
            firmware_for(Autopilot::ArduPilot, VehicleType::Tracker),
            Firmware::AntennaTracker
        );
        assert_eq!(
            firmware_for(Autopilot::ArduPilot, VehicleType::Blimp),
            Firmware::Blimp
        );
        assert_eq!(
            firmware_for(Autopilot::Px4, VehicleType::Copter),
            Firmware::Px4
        );
        assert_eq!(
            firmware_for(Autopilot::Generic, VehicleType::Copter),
            Firmware::Other
        );
        assert_eq!(
            Autopilot::from_mav(MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA),
            Autopilot::ArduPilot
        );
        assert_eq!(
            Autopilot::from_mav(MavAutopilot::MAV_AUTOPILOT_PX4),
            Autopilot::Px4
        );
        assert_eq!(
            Autopilot::from_mav(MavAutopilot::MAV_AUTOPILOT_SLUGS),
            Autopilot::Other(2)
        );
    }

    #[test]
    fn mode_tables() {
        assert_eq!(mode_name(VehicleType::Copter, 5), Some("LOITER"));
        assert_eq!(mode_number(VehicleType::Copter, "alt hold"), Some(2));
        assert_eq!(mode_number(VehicleType::Copter, "AutoRotate"), None);
        assert_eq!(mode_number(VehicleType::Heli, "autorotate"), Some(26));
        assert_eq!(mode_number(VehicleType::Plane, "Fly_By_Wire_A"), Some(5));
        assert_eq!(mode_number(VehicleType::QuadPlane, "qloiter"), Some(19));
        // a pure plane still decodes Q modes if it reports one
        assert_eq!(mode_name(VehicleType::Plane, 21), Some("QRTL"));
        assert!(!modes_for(VehicleType::Plane).iter().any(|(n, _)| *n == 21));
        assert_eq!(mode_number(VehicleType::Rover, "hold"), Some(4));
        assert_eq!(mode_number(VehicleType::Boat, "auto"), Some(10));
        assert_eq!(mode_number(VehicleType::Sub, "surftrak"), Some(21));
        assert_eq!(mode_number(VehicleType::Tracker, "scan"), Some(2));
        assert_eq!(mode_number(VehicleType::Tracker, "initializing"), Some(16));
        assert_eq!(mode_number(VehicleType::Blimp, "velocity"), Some(2));
        assert!(modes_for(VehicleType::Unknown).is_empty());
        for vt in [
            VehicleType::Copter,
            VehicleType::Heli,
            VehicleType::QuadPlane,
            VehicleType::Rover,
            VehicleType::Sub,
        ] {
            for (n, name) in modes_for(vt) {
                assert_eq!(mode_number(vt, name), Some(*n), "{vt:?} {name}");
            }
        }
        let m = FlightMode::from_number(VehicleType::Copter, 6);
        assert_eq!(m.to_string(), "RTL");
        assert_eq!(
            FlightMode::from_number(VehicleType::Copter, 99).name,
            "Mode(99)"
        );
    }

    #[test]
    fn versions() {
        let v = (4u32 << 24) | (5 << 16) | (7 << 8) | 255;
        assert_eq!(decode_sw_version(v), (4, 5, 7, 255));
        assert_eq!(sw_version_string(v), "4.5.7");
        assert_eq!(sw_version_string((4 << 24) | (6 << 16) | 128), "4.6.0-beta");
        assert_eq!(sw_version_string(0), "0.0.0-dev");
        assert_eq!(sw_version_string(200), "0.0.0-rc");
        assert_eq!(sw_version_string(5), "0.0.0-alpha");
    }
}

#[test]
fn px4_custom_mode_preserves_number_and_separates_auto_submodes() {
    for (raw, name) in [
        (0x0006_0000, "Offboard"),
        (0x0003_0000, "Position"),
        (0x0103_0000, "Orbit"),
        (0x0404_0000, "Mission"),
        (0x0504_0000, "RTL"),
        (0x0704_0000, "PX4 mode (4, 7)"),
        (0, "PX4 mode (0, 0)"),
    ] {
        let mode = FlightMode::from_px4(raw);
        assert_eq!((mode.number, mode.name.as_str()), (raw, name));
    }
}
