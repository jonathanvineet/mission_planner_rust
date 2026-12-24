//! Motor / thruster layouts for every ArduPilot frame. They drive the frame diagrams and the motor
//! test page.
//!
//! Multirotor matrices come from `assets/APMotorLayout.json`. That file is the export of
//! ArduPilot's `AP_MotorsMatrix` test ("AP_Motors library test ver 1.2") that Mission Planner
//! ships. Single/coax, helicopters, tailsitters, Plane, Rover and Sub layouts are encoded by
//! hand from the ArduPilot documentation (AP_MotorsSingle/Coax/Heli*, AP_Motors6DOF).

use crate::backend::VehicleType;
use serde::Deserialize;
use std::sync::OnceLock;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Rotation {
    Cw,
    Ccw,
    /// Not a spinning-direction-sensitive output (tri tail servo, throttle, steering).
    None,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MotorRole {
    Motor,
    /// Tilt / yaw servo (tricopter tail, single/coax flaps).
    Servo,
    MainRotor,
    TailRotor,
    /// Sub thruster that pushes mostly horizontally.
    ThrusterHorizontal,
    /// Sub thruster that pushes mostly vertically.
    ThrusterVertical,
    Throttle,
    Steering,
}

#[derive(Debug, Clone, PartialEq)]
pub struct MotorDef {
    /// Output number (MOTORn / SERVO function "Motor n").
    pub number: u8,
    /// 1-based position in the test sequence (letter A = 1).
    pub test_order: u8,
    pub rotation: Rotation,
    pub role: MotorRole,
    /// Body frame position, x to the right, y forward, roughly unit arm length.
    pub x: f32,
    pub y: f32,
    /// +1 CCW, -1 CW, 0 none (AP_MOTORS_MATRIX_YAW_FACTOR_*).
    pub yaw_factor: f32,
}

impl MotorDef {
    /// Arm angle in degrees, clockwise from the nose.
    pub fn angle_deg(&self) -> f32 {
        let a = self.x.atan2(self.y).to_degrees();
        if a < 0.0 { a + 360.0 } else { a }
    }
    /// Letter shown on the motor test buttons.
    pub fn letter(&self) -> char {
        test_letter(self.test_order)
    }
}

pub fn test_letter(order: u8) -> char {
    (b'A' + order.saturating_sub(1).min(25)) as char
}

#[derive(Debug, Clone, PartialEq)]
pub struct FrameLayout {
    pub vehicle: VehicleType,
    pub class: u8,
    pub class_name: String,
    pub frame_type: u8,
    pub type_name: String,
    pub motors: Vec<MotorDef>,
    pub note: &'static str,
}

impl FrameLayout {
    pub fn title(&self) -> String {
        if self.type_name.is_empty() || self.type_name == "default" {
            self.class_name.clone()
        } else {
            format!("{} {}", self.class_name, self.type_name)
        }
    }
    /// Outputs the motor test can drive, in test order.
    pub fn test_sequence(&self) -> Vec<&MotorDef> {
        let mut v: Vec<&MotorDef> = self
            .motors
            .iter()
            .filter(|m| m.role != MotorRole::Servo && m.role != MotorRole::Steering)
            .collect();
        v.sort_by_key(|m| m.test_order);
        v
    }
    pub fn motor_count(&self) -> usize {
        self.test_sequence().len()
    }
}

/// FRAME_CLASS values (Copter) with names.
pub const FRAME_CLASSES: [(u8, &str); 17] = [
    (0, "Undefined"),
    (1, "Quad"),
    (2, "Hexa"),
    (3, "Octa"),
    (4, "OctaQuad (X8)"),
    (5, "Y6"),
    (6, "Heli"),
    (7, "Tri"),
    (8, "SingleCopter"),
    (9, "CoaxCopter"),
    (10, "BiCopter"),
    (11, "Heli Dual"),
    (12, "DodecaHexa"),
    (13, "HeliQuad"),
    (14, "Deca"),
    (15, "Scripting Matrix"),
    (17, "Dynamic Scripting Matrix"),
];

/// FRAME_TYPE values with names.
pub const FRAME_TYPES: [(u8, &str); 17] = [
    (0, "Plus"),
    (1, "X"),
    (2, "V"),
    (3, "H"),
    (4, "V-Tail"),
    (5, "A-Tail"),
    (6, "Plus Reversed"),
    (10, "Y6B"),
    (11, "Y6F"),
    (12, "BetaFlight X"),
    (13, "DJI X"),
    (14, "Clockwise X"),
    (15, "I"),
    (16, "No Yaw Torque Plus"),
    (17, "No Yaw Torque X"),
    (18, "BetaFlight X Reversed"),
    (19, "Y4"),
];

/// Classes whose FRAME_TYPE matters.
pub fn class_uses_type(class: u8) -> bool {
    matches!(class, 1 | 2 | 3 | 4 | 5 | 12 | 14)
}

#[derive(Deserialize)]
struct JsonFile {
    #[serde(rename = "Version")]
    version: String,
    layouts: Vec<JsonLayout>,
}

#[derive(Deserialize)]
struct JsonLayout {
    #[serde(rename = "Class")]
    class: u8,
    #[serde(rename = "ClassName")]
    class_name: String,
    #[serde(rename = "Type")]
    frame_type: u8,
    #[serde(rename = "TypeName")]
    type_name: String,
    motors: Vec<JsonMotor>,
}

#[derive(Deserialize)]
struct JsonMotor {
    #[serde(rename = "Number")]
    number: u8,
    #[serde(rename = "TestOrder")]
    test_order: u8,
    #[serde(rename = "Rotation")]
    rotation: String,
    #[serde(rename = "Roll")]
    roll: f32,
    #[serde(rename = "Pitch")]
    pitch: f32,
}

const LAYOUT_JSON: &str = include_str!("../assets/APMotorLayout.json");

fn class_display(class: u8, fallback: &str) -> String {
    FRAME_CLASSES
        .iter()
        .find(|(c, _)| *c == class)
        .map(|(_, n)| (*n).to_owned())
        .unwrap_or_else(|| fallback.to_owned())
}

fn type_display(t: u8, fallback: &str) -> String {
    if fallback == "default" {
        return String::new();
    }
    FRAME_TYPES
        .iter()
        .find(|(c, _)| *c == t)
        .map(|(_, n)| (*n).to_owned())
        .unwrap_or_else(|| fallback.to_owned())
}

/// Parse the AP_Motors JSON export. Roll factor is -x and pitch factor is +y in body
/// coordinates (motor 1 of a Quad X is front-right with roll -0.5, pitch +0.5).
pub fn parse_matrix_json(text: &str) -> Result<Vec<FrameLayout>, String> {
    let f: JsonFile =
        serde_json::from_str(text.trim_start_matches('\u{feff}')).map_err(|e| e.to_string())?;
    if !f.version.starts_with("AP_Motors library test") {
        return Err(format!("unknown layout version {}", f.version));
    }
    Ok(f.layouts
        .into_iter()
        .map(|l| {
            let tri = l.class == 7;
            let motors = l
                .motors
                .into_iter()
                .map(|m| {
                    // tricopter output 7 is the tail servo at the origin
                    let servo = tri && m.number == 7;
                    let rotation = match m.rotation.as_str() {
                        "CW" => Rotation::Cw,
                        "CCW" => Rotation::Ccw,
                        _ => Rotation::None,
                    };
                    let (x, y) = if servo {
                        (0.0, -1.0)
                    } else {
                        (-m.roll, m.pitch)
                    };
                    MotorDef {
                        number: m.number,
                        test_order: m.test_order,
                        rotation,
                        role: if servo {
                            MotorRole::Servo
                        } else {
                            MotorRole::Motor
                        },
                        x,
                        y,
                        yaw_factor: match rotation {
                            Rotation::Ccw => 1.0,
                            Rotation::Cw => -1.0,
                            Rotation::None => 0.0,
                        },
                    }
                })
                .collect();
            FrameLayout {
                vehicle: VehicleType::Copter,
                class: l.class,
                class_name: class_display(l.class, &l.class_name),
                frame_type: l.frame_type,
                type_name: type_display(l.frame_type, &l.type_name),
                motors,
                note: if tri {
                    "Output 7 drives the tail yaw servo"
                } else {
                    ""
                },
            }
        })
        .collect())
}

fn m(number: u8, order: u8, rotation: Rotation, role: MotorRole, x: f32, y: f32) -> MotorDef {
    let yaw_factor = match rotation {
        Rotation::Ccw => 1.0,
        Rotation::Cw => -1.0,
        Rotation::None => 0.0,
    };
    MotorDef {
        number,
        test_order: order,
        rotation,
        role,
        x,
        y,
        yaw_factor,
    }
}

fn layout(
    vehicle: VehicleType,
    class: u8,
    name: &str,
    ft: u8,
    type_name: &str,
    motors: Vec<MotorDef>,
    note: &'static str,
) -> FrameLayout {
    FrameLayout {
        vehicle,
        class,
        class_name: name.to_owned(),
        frame_type: ft,
        type_name: type_name.to_owned(),
        motors,
        note,
    }
}

/// Copter classes not in the matrix export.
fn special_copter() -> Vec<FrameLayout> {
    use MotorRole::*;
    use Rotation::*;
    let c = VehicleType::Copter;
    vec![
        layout(
            c,
            6,
            "Heli",
            0,
            "",
            vec![
                m(1, 1, None, Servo, -0.6, 0.4),
                m(2, 2, None, Servo, 0.6, 0.4),
                m(3, 3, None, Servo, 0.0, -0.5),
                m(4, 4, None, TailRotor, 0.0, -1.3),
                m(8, 5, Ccw, MainRotor, 0.0, 0.0),
            ],
            "Swashplate servos 1-3, tail servo/ESC 4, main rotor ESC on output 8 (H_RSC)",
        ),
        layout(
            c,
            8,
            "SingleCopter",
            0,
            "",
            vec![
                m(1, 1, None, Servo, 0.0, 0.6),
                m(2, 2, None, Servo, 0.6, 0.0),
                m(3, 3, None, Servo, 0.0, -0.6),
                m(4, 4, None, Servo, -0.6, 0.0),
                m(5, 5, Ccw, Motor, 0.0, 0.0),
            ],
            "Four control flaps on outputs 1-4, motor on output 5",
        ),
        layout(
            c,
            9,
            "CoaxCopter",
            0,
            "",
            vec![
                m(1, 1, None, Servo, 0.0, 0.6),
                m(2, 2, None, Servo, 0.6, 0.0),
                m(5, 3, Ccw, Motor, -0.08, 0.0),
                m(6, 4, Cw, Motor, 0.08, 0.0),
            ],
            "Two flaps on outputs 1-2, counter-rotating motors on 5 and 6",
        ),
        layout(
            c,
            10,
            "BiCopter",
            0,
            "",
            vec![m(1, 1, Ccw, Motor, -1.0, 0.0), m(2, 2, Cw, Motor, 1.0, 0.0)],
            "Tilt servos for the left/right motors are SERVO functions 39/40",
        ),
        layout(
            c,
            11,
            "Heli Dual",
            0,
            "",
            vec![
                m(1, 1, None, Servo, -0.4, 0.9),
                m(2, 2, None, Servo, 0.4, 0.9),
                m(3, 3, None, Servo, 0.0, 0.7),
                m(4, 4, None, Servo, -0.4, -0.9),
                m(5, 5, None, Servo, 0.4, -0.9),
                m(6, 6, None, Servo, 0.0, -0.7),
                m(8, 7, Ccw, MainRotor, 0.0, 0.8),
                m(9, 8, Cw, MainRotor, 0.0, -0.8),
            ],
            "Tandem: front swashplate 1-3, rear swashplate 4-6",
        ),
        layout(
            c,
            13,
            "HeliQuad",
            0,
            "",
            vec![
                m(1, 1, Ccw, MainRotor, 0.7, 0.7),
                m(2, 3, Ccw, MainRotor, -0.7, -0.7),
                m(3, 4, Cw, MainRotor, 0.7, -0.7),
                m(4, 2, Cw, MainRotor, -0.7, 0.7),
            ],
            "Four collective-pitch rotors driven from one RSC",
        ),
    ]
}

/// Plane, QuadPlane forward motor, Rover, Boat and Sub layouts.
fn other_vehicles() -> Vec<FrameLayout> {
    use MotorRole::*;
    use Rotation::*;
    let s = VehicleType::Sub;
    let h = ThrusterHorizontal;
    let v = ThrusterVertical;
    vec![
        layout(
            VehicleType::Plane,
            0,
            "Plane",
            0,
            "",
            vec![m(3, 1, Ccw, Throttle, 0.0, 1.0)],
            "Throttle output (SERVO3 by default); control surfaces are tested from Servo Output",
        ),
        layout(
            VehicleType::Plane,
            1,
            "Plane",
            1,
            "Twin engine",
            vec![
                m(73, 1, Ccw, Throttle, -0.6, 0.6),
                m(74, 2, Cw, Throttle, 0.6, 0.6),
            ],
            "Throttle Left/Right (SERVO functions 73/74)",
        ),
        layout(
            VehicleType::Rover,
            1,
            "Rover",
            0,
            "Steering + throttle",
            vec![
                m(1, 1, None, Steering, 0.0, 0.8),
                m(3, 2, None, Throttle, 0.0, -0.6),
            ],
            "Ground steering on SERVO1, throttle on SERVO3",
        ),
        layout(
            VehicleType::Rover,
            1,
            "Rover",
            1,
            "Skid steering",
            vec![
                m(1, 1, None, Throttle, -0.8, 0.0),
                m(3, 2, None, Throttle, 0.8, 0.0),
            ],
            "Throttle Left (73) and Throttle Right (74)",
        ),
        layout(
            VehicleType::Rover,
            2,
            "Boat",
            0,
            "",
            vec![
                m(1, 1, None, Steering, 0.0, -0.9),
                m(3, 2, None, Throttle, 0.0, -0.7),
            ],
            "Rudder on SERVO1, throttle on SERVO3",
        ),
        layout(
            VehicleType::Rover,
            3,
            "BalanceBot",
            0,
            "",
            vec![
                m(1, 1, None, Throttle, -0.8, 0.0),
                m(3, 2, None, Throttle, 0.8, 0.0),
            ],
            "Left/right wheel motors",
        ),
        layout(
            s,
            0,
            "Sub",
            0,
            "BlueROV1",
            vec![
                m(1, 1, Ccw, h, 0.6, -0.6),
                m(2, 2, Cw, h, -0.6, -0.6),
                m(3, 3, Ccw, v, 0.6, 0.4),
                m(4, 4, Cw, v, -0.6, 0.4),
                m(5, 5, Ccw, v, 0.0, -0.3),
                m(6, 6, Cw, h, 0.0, 0.0),
            ],
            "",
        ),
        layout(
            s,
            0,
            "Sub",
            1,
            "Vectored (BlueROV2)",
            vec![
                m(1, 1, Ccw, h, 0.6, 0.7),
                m(2, 2, Ccw, h, -0.6, 0.7),
                m(3, 3, Cw, h, 0.6, -0.7),
                m(4, 4, Cw, h, -0.6, -0.7),
                m(5, 5, Ccw, v, 0.8, 0.0),
                m(6, 6, Cw, v, -0.8, 0.0),
            ],
            "4 vectored horizontal + 2 vertical thrusters",
        ),
        layout(
            s,
            0,
            "Sub",
            2,
            "Vectored 6DOF (Heavy)",
            vec![
                m(1, 1, Ccw, h, 0.6, 0.7),
                m(2, 2, Ccw, h, -0.6, 0.7),
                m(3, 3, Cw, h, 0.6, -0.7),
                m(4, 4, Cw, h, -0.6, -0.7),
                m(5, 5, Ccw, v, 0.8, 0.6),
                m(6, 6, Cw, v, -0.8, 0.6),
                m(7, 7, Cw, v, 0.8, -0.6),
                m(8, 8, Ccw, v, -0.8, -0.6),
            ],
            "4 vectored horizontal + 4 vertical thrusters",
        ),
        layout(
            s,
            0,
            "Sub",
            3,
            "Vectored 6DOF 90°",
            vec![
                m(1, 1, Ccw, h, 0.0, 0.8),
                m(2, 2, Cw, h, 0.8, 0.0),
                m(3, 3, Ccw, h, 0.0, -0.8),
                m(4, 4, Cw, h, -0.8, 0.0),
                m(5, 5, Ccw, v, 0.6, 0.6),
                m(6, 6, Cw, v, -0.6, 0.6),
                m(7, 7, Cw, v, 0.6, -0.6),
                m(8, 8, Ccw, v, -0.6, -0.6),
            ],
            "",
        ),
        layout(
            s,
            0,
            "Sub",
            4,
            "SimpleROV-3",
            vec![
                m(1, 1, Ccw, h, 0.6, -0.5),
                m(2, 2, Cw, h, -0.6, -0.5),
                m(3, 3, Ccw, v, 0.0, 0.0),
            ],
            "",
        ),
        layout(
            s,
            0,
            "Sub",
            5,
            "SimpleROV-4",
            vec![
                m(1, 1, Ccw, h, 0.6, -0.5),
                m(2, 2, Cw, h, -0.6, -0.5),
                m(3, 3, Ccw, v, 0.6, 0.2),
                m(4, 4, Cw, v, -0.6, 0.2),
            ],
            "",
        ),
        layout(
            s,
            0,
            "Sub",
            6,
            "SimpleROV-5",
            vec![
                m(1, 1, Ccw, h, 0.6, -0.5),
                m(2, 2, Cw, h, -0.6, -0.5),
                m(3, 3, Ccw, v, 0.6, 0.2),
                m(4, 4, Cw, v, -0.6, 0.2),
                m(5, 5, Ccw, h, 0.0, 0.0),
            ],
            "Thruster 5 is lateral",
        ),
    ]
}

/// All layouts (copter matrix + special + other vehicles).
pub fn all_layouts() -> &'static [FrameLayout] {
    static ALL: OnceLock<Vec<FrameLayout>> = OnceLock::new();
    ALL.get_or_init(|| {
        let mut v = match parse_matrix_json(LAYOUT_JSON) {
            Ok(v) => v,
            Err(e) => {
                log::error!("APMotorLayout.json: {e}");
                Vec::new()
            }
        };
        v.extend(special_copter());
        v.extend(other_vehicles());
        v
    })
}

/// Copter-family layout for FRAME_CLASS/FRAME_TYPE (also used for QuadPlane Q_FRAME_*).
/// Classes that ignore FRAME_TYPE match any type.
pub fn copter_layout(class: u8, frame_type: u8) -> Option<&'static FrameLayout> {
    let copters = all_layouts()
        .iter()
        .filter(|l| l.vehicle == VehicleType::Copter && l.class == class);
    let mut first = None;
    for l in copters {
        if l.frame_type == frame_type {
            return Some(l);
        }
        first.get_or_insert(l);
    }
    if class_uses_type(class) && !matches!(class, 5) {
        None
    } else {
        first
    }
}

/// Frame types available for a copter class.
pub fn types_for_class(class: u8) -> Vec<(u8, String)> {
    let mut v: Vec<(u8, String)> = all_layouts()
        .iter()
        .filter(|l| l.vehicle == VehicleType::Copter && l.class == class)
        .filter(|l| {
            if class_uses_type(class) {
                !l.type_name.is_empty() || l.frame_type == 0
            } else {
                l.frame_type == 0
            }
        })
        .map(|l| {
            (
                l.frame_type,
                if l.type_name.is_empty() {
                    "default".to_owned()
                } else {
                    l.type_name.clone()
                },
            )
        })
        .collect();
    v.dedup_by_key(|x| x.0);
    v
}

/// Layout for the connected vehicle, from its parameters.
pub fn layout_for(
    vehicle: VehicleType,
    param: impl Fn(&str) -> Option<f64>,
) -> Option<&'static FrameLayout> {
    let get = |n: &str| param(n).map(|v| v.max(0.0) as u8);
    let find = |vt: VehicleType, class: u8, ft: u8| {
        all_layouts()
            .iter()
            .find(|l| l.vehicle == vt && l.class == class && l.frame_type == ft)
    };
    match vehicle {
        VehicleType::Copter => copter_layout(
            get("FRAME_CLASS").unwrap_or(1),
            get("FRAME_TYPE").unwrap_or(1),
        ),
        VehicleType::Heli => copter_layout(
            get("FRAME_CLASS")
                .filter(|c| matches!(c, 6 | 11 | 13))
                .unwrap_or(6),
            0,
        ),
        VehicleType::QuadPlane => match get("Q_ENABLE") {
            Some(0) => find(VehicleType::Plane, 0, 0),
            _ => copter_layout(
                get("Q_FRAME_CLASS").unwrap_or(1),
                get("Q_FRAME_TYPE").unwrap_or(1),
            ),
        },
        VehicleType::Plane => {
            let twin = (1..=16).any(|i| {
                matches!(
                    param(&format!("SERVO{i}_FUNCTION")).map(|v| v as i32),
                    Some(73 | 74)
                )
            });
            find(
                VehicleType::Plane,
                if twin { 1 } else { 0 },
                if twin { 1 } else { 0 },
            )
        }
        VehicleType::Rover => {
            let class = get("FRAME_CLASS")
                .filter(|c| (1..=3).contains(c))
                .unwrap_or(1);
            let skid = (1..=16).any(|i| {
                matches!(
                    param(&format!("SERVO{i}_FUNCTION")).map(|v| v as i32),
                    Some(73 | 74)
                )
            });
            find(
                VehicleType::Rover,
                class,
                if class == 1 && skid { 1 } else { 0 },
            )
        }
        VehicleType::Sub => find(VehicleType::Sub, 0, get("FRAME_CONFIG").unwrap_or(1)),
    }
}

/// Layouts selectable for a vehicle type (frame pages offer these).
pub fn layouts_for_vehicle(vehicle: VehicleType) -> Vec<&'static FrameLayout> {
    let family = match vehicle {
        VehicleType::Copter | VehicleType::Heli | VehicleType::QuadPlane => VehicleType::Copter,
        v => v,
    };
    all_layouts()
        .iter()
        .filter(|l| l.vehicle == family)
        .filter(|l| vehicle != VehicleType::Heli || matches!(l.class, 6 | 11 | 13))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn json_parses_all_matrix_frames() {
        let v = parse_matrix_json(LAYOUT_JSON).unwrap();
        assert!(v.len() >= 70);
        for class in [1u8, 2, 3, 4, 5, 7, 12, 14] {
            assert!(v.iter().any(|l| l.class == class), "class {class}");
        }
        assert!(parse_matrix_json("{\"Version\":\"x\",\"layouts\":[]}").is_err());
    }

    #[test]
    fn quad_x_geometry_and_order() {
        let l = copter_layout(1, 1).unwrap();
        assert_eq!(l.title(), "Quad X");
        assert_eq!(l.motor_count(), 4);
        let m1 = l.motors.iter().find(|m| m.number == 1).unwrap();
        assert!((m1.angle_deg() - 45.0).abs() < 0.5, "{}", m1.angle_deg());
        assert_eq!(m1.rotation, Rotation::Ccw);
        assert_eq!(m1.yaw_factor, 1.0);
        assert_eq!(m1.letter(), 'A');
        // test order goes clockwise from front right: A=1, B=4, C=2, D=3
        let seq: Vec<u8> = l.test_sequence().iter().map(|m| m.number).collect();
        assert_eq!(seq, vec![1, 4, 2, 3]);
    }

    #[test]
    fn motor_counts_per_class() {
        let cases = [
            (1u8, 0u8, 4usize),
            (2, 1, 6),
            (3, 1, 8),
            (4, 1, 8),
            (5, 10, 6),
            (7, 0, 3),
            (12, 1, 12),
            (14, 1, 10),
            (6, 0, 2),
            (8, 0, 1),
            (9, 0, 2),
            (13, 0, 4),
            (11, 0, 2),
        ];
        for (c, t, n) in cases {
            let l = copter_layout(c, t).unwrap_or_else(|| panic!("class {c} type {t}"));
            assert_eq!(l.motor_count(), n, "{}", l.title());
            // test orders are unique
            let mut o: Vec<u8> = l.test_sequence().iter().map(|m| m.test_order).collect();
            o.dedup();
            assert_eq!(o.len(), n);
        }
        // tri: servo is not in the test sequence but is drawn
        let tri = copter_layout(7, 0).unwrap();
        assert!(tri.motors.iter().any(|m| m.role == MotorRole::Servo));
        // unknown type of a typed class
        assert!(copter_layout(1, 99).is_none());
        assert!(copter_layout(99, 0).is_none());
    }

    #[test]
    fn vehicle_layouts_from_params() {
        let p = |pairs: &'static [(&'static str, f64)]| {
            move |n: &str| pairs.iter().find(|(k, _)| *k == n).map(|(_, v)| *v)
        };
        assert_eq!(
            layout_for(
                VehicleType::Copter,
                p(&[("FRAME_CLASS", 2.0), ("FRAME_TYPE", 1.0)])
            )
            .unwrap()
            .motor_count(),
            6
        );
        assert_eq!(
            layout_for(
                VehicleType::QuadPlane,
                p(&[("Q_FRAME_CLASS", 3.0), ("Q_FRAME_TYPE", 1.0)])
            )
            .unwrap()
            .motor_count(),
            8
        );
        assert_eq!(
            layout_for(VehicleType::Plane, p(&[]))
                .unwrap()
                .motor_count(),
            1
        );
        assert_eq!(
            layout_for(VehicleType::Plane, p(&[("SERVO7_FUNCTION", 73.0)]))
                .unwrap()
                .motor_count(),
            2
        );
        assert_eq!(
            layout_for(VehicleType::Rover, p(&[("SERVO1_FUNCTION", 73.0)]))
                .unwrap()
                .type_name,
            "Skid steering"
        );
        assert_eq!(
            layout_for(VehicleType::Rover, p(&[("FRAME_CLASS", 2.0)]))
                .unwrap()
                .class_name,
            "Boat"
        );
        assert_eq!(
            layout_for(VehicleType::Sub, p(&[("FRAME_CONFIG", 2.0)]))
                .unwrap()
                .motor_count(),
            8
        );
        assert_eq!(
            layout_for(VehicleType::Sub, p(&[])).unwrap().motor_count(),
            6
        );
        assert_eq!(
            layout_for(VehicleType::Heli, p(&[("FRAME_CLASS", 11.0)]))
                .unwrap()
                .class,
            11
        );
        for vt in VehicleType::ALL {
            assert!(!layouts_for_vehicle(vt).is_empty(), "{vt:?}");
        }
    }

    #[test]
    fn types_and_letters() {
        let t = types_for_class(1);
        assert!(t.iter().any(|(v, n)| *v == 1 && n == "X"));
        assert_eq!(test_letter(1), 'A');
        assert_eq!(test_letter(12), 'L');
        assert!(class_uses_type(1) && !class_uses_type(7));
    }
}
