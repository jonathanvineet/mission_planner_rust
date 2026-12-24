//! Flight-mode, event, error and message extraction, with ArduPilot's name tables.

use crate::data::{Column, LogData, LogKind, VehicleKind};

/// Flight mode name for a vehicle family and custom mode number.
pub fn mode_name(vehicle: VehicleKind, mode: u32) -> String {
    let n = match vehicle {
        VehicleKind::Copter | VehicleKind::Unknown => match mode {
            0 => "Stabilize",
            1 => "Acro",
            2 => "AltHold",
            3 => "Auto",
            4 => "Guided",
            5 => "Loiter",
            6 => "RTL",
            7 => "Circle",
            9 => "Land",
            11 => "Drift",
            13 => "Sport",
            14 => "Flip",
            15 => "AutoTune",
            16 => "PosHold",
            17 => "Brake",
            18 => "Throw",
            19 => "Avoid_ADSB",
            20 => "Guided_NoGPS",
            21 => "Smart_RTL",
            22 => "FlowHold",
            23 => "Follow",
            24 => "ZigZag",
            25 => "SystemID",
            26 => "Heli_Autorotate",
            27 => "Auto RTL",
            28 => "Turtle",
            _ => "",
        },
        VehicleKind::Plane => match mode {
            0 => "Manual",
            1 => "Circle",
            2 => "Stabilize",
            3 => "Training",
            4 => "Acro",
            5 => "FBWA",
            6 => "FBWB",
            7 => "Cruise",
            8 => "Autotune",
            10 => "Auto",
            11 => "RTL",
            12 => "Loiter",
            13 => "Takeoff",
            14 => "Avoid_ADSB",
            15 => "Guided",
            17 => "QStabilize",
            18 => "QHover",
            19 => "QLoiter",
            20 => "QLand",
            21 => "QRTL",
            22 => "QAutotune",
            23 => "QAcro",
            24 => "Thermal",
            25 => "Loiter to QLand",
            26 => "Autoland",
            _ => "",
        },
        VehicleKind::Rover => match mode {
            0 => "Manual",
            1 => "Acro",
            3 => "Steering",
            4 => "Hold",
            5 => "Loiter",
            6 => "Follow",
            7 => "Simple",
            8 => "Dock",
            9 => "Circle",
            10 => "Auto",
            11 => "RTL",
            12 => "SmartRTL",
            15 => "Guided",
            _ => "",
        },
        VehicleKind::Sub => match mode {
            0 => "Stabilize",
            1 => "Acro",
            2 => "Depth Hold",
            3 => "Auto",
            4 => "Guided",
            7 => "Circle",
            9 => "Surface",
            16 => "Position Hold",
            19 => "Manual",
            20 => "Motor Detect",
            21 => "SurfTrak",
            _ => "",
        },
        VehicleKind::Tracker => match mode {
            0 => "Manual",
            1 => "Stop",
            2 => "Scan",
            3 => "Servo Test",
            4 => "Guided",
            10 => "Auto",
            16 => "Initialising",
            _ => "",
        },
    };
    if n.is_empty() {
        format!("Mode({mode})")
    } else {
        n.to_string()
    }
}

/// `ERR` subsystem name.
pub fn err_subsystem_name(sub: u32) -> String {
    let n = match sub {
        1 => "MAIN",
        2 => "RADIO",
        3 => "COMPASS",
        4 => "OPTFLOW",
        5 => "FAILSAFE_RADIO",
        6 => "FAILSAFE_BATT",
        7 => "FAILSAFE_GPS",
        8 => "FAILSAFE_GCS",
        9 => "FAILSAFE_FENCE",
        10 => "FLIGHT_MODE",
        11 => "GPS",
        12 => "CRASH_CHECK",
        13 => "FLIP",
        14 => "AUTOTUNE",
        15 => "PARACHUTES",
        16 => "EKFCHECK",
        17 => "FAILSAFE_EKFINAV",
        18 => "BARO",
        19 => "CPU",
        20 => "FAILSAFE_ADSB",
        21 => "TERRAIN",
        22 => "NAVIGATION",
        23 => "FAILSAFE_TERRAIN",
        24 => "EKF_PRIMARY",
        25 => "THRUST_LOSS_CHECK",
        26 => "FAILSAFE_SENSORS",
        27 => "FAILSAFE_LEAK",
        28 => "PILOT_INPUT",
        29 => "FAILSAFE_VIBE",
        30 => "INTERNAL_ERROR",
        31 => "FAILSAFE_DEADRECKON",
        _ => "",
    };
    if n.is_empty() {
        format!("SUBSYS_{sub}")
    } else {
        n.to_string()
    }
}

/// Meaning of an `ERR` code for a subsystem.
pub fn err_code_text(sub: u32, code: u32) -> String {
    let t = match (sub, code) {
        (_, 0) => "resolved",
        (2, 2) => "late frame",
        (3, 1) => "failed to initialise",
        (3, 4) => "unhealthy",
        (5..=9 | 17 | 20 | 23 | 26 | 27 | 29 | 31, 1) => "occurred",
        (10, c) if c > 0 => "mode change failed",
        (11, 2) => "glitch",
        (12, 1) => "crash detected",
        (12, 2) => "loss of control",
        (13, 2) => "abandoned",
        (16, 2) => "bad variance",
        (18, 2) => "glitch",
        (18, 3) => "bad depth",
        (22, 2) => "failed to set destination",
        (22, 3) => "restarted RTL",
        (22, 4) => "failed circle init",
        (22, 5) => "destination outside fence",
        (22, 6) => "RTL missing rangefinder",
        (24, 1) => "lane switch",
        (25, 1) => "thrust loss detected",
        (28, 1) => "throttle not zero",
        _ => "",
    };
    if t.is_empty() {
        format!("code {code}")
    } else {
        t.to_string()
    }
}

/// `EV` id name.
pub fn event_name(id: u32) -> String {
    let n = match id {
        7 => "AP_STATE",
        8 => "SYSTEM_TIME_SET",
        9 => "INIT_SIMPLE_BEARING",
        10 => "ARMED",
        11 => "DISARMED",
        15 => "AUTO_ARMED",
        17 => "LAND_COMPLETE_MAYBE",
        18 => "LAND_COMPLETE",
        19 => "LOST_GPS",
        21 => "FLIP_START",
        22 => "FLIP_END",
        25 => "SET_HOME",
        26 => "SET_SIMPLE_ON",
        27 => "SET_SIMPLE_OFF",
        28 => "NOT_LANDED",
        29 => "SET_SUPERSIMPLE_ON",
        30 => "AUTOTUNE_INITIALISED",
        31 => "AUTOTUNE_OFF",
        32 => "AUTOTUNE_RESTART",
        33 => "AUTOTUNE_SUCCESS",
        34 => "AUTOTUNE_FAILED",
        35 => "AUTOTUNE_REACHED_LIMIT",
        36 => "AUTOTUNE_PILOT_TESTING",
        37 => "AUTOTUNE_SAVEDGAINS",
        38 => "SAVE_TRIM",
        39 => "SAVEWP_ADD_WP",
        41 => "FENCE_ENABLE",
        42 => "FENCE_DISABLE",
        43 => "ACRO_TRAINER_OFF",
        44 => "ACRO_TRAINER_LEVELING",
        45 => "ACRO_TRAINER_LIMITED",
        46 => "GRIPPER_GRAB",
        47 => "GRIPPER_RELEASE",
        49 => "PARACHUTE_DISABLED",
        50 => "PARACHUTE_ENABLED",
        51 => "PARACHUTE_RELEASED",
        52 => "LANDING_GEAR_DEPLOYED",
        53 => "LANDING_GEAR_RETRACTED",
        54 => "MOTORS_EMERGENCY_STOPPED",
        55 => "MOTORS_EMERGENCY_STOP_CLEARED",
        56 => "MOTORS_INTERLOCK_DISABLED",
        57 => "MOTORS_INTERLOCK_ENABLED",
        58 => "ROTOR_RUNUP_COMPLETE",
        59 => "ROTOR_SPEED_BELOW_CRITICAL",
        60 => "EKF_ALT_RESET",
        61 => "LAND_CANCELLED_BY_PILOT",
        62 => "EKF_YAW_RESET",
        63 => "AVOIDANCE_ADSB_ENABLE",
        64 => "AVOIDANCE_ADSB_DISABLE",
        65 => "AVOIDANCE_PROXIMITY_ENABLE",
        66 => "AVOIDANCE_PROXIMITY_DISABLE",
        67 => "GPS_PRIMARY_CHANGED",
        71 => "ZIGZAG_STORE_A",
        72 => "ZIGZAG_STORE_B",
        73 => "LAND_REPO_ACTIVE",
        74 => "STANDBY_ENABLE",
        75 => "STANDBY_DISABLE",
        80 => "FENCE_FLOOR_ENABLE",
        81 => "FENCE_FLOOR_DISABLE",
        85 => "EK3_SRC_PRIMARY",
        86 => "EK3_SRC_SECONDARY",
        87 => "EK3_SRC_TERTIARY",
        90 => "AIRSPEED_PRIMARY_CHANGED",
        163 => "SURFACED",
        164 => "NOT_SURFACED",
        165 => "BOTTOMED",
        166 => "NOT_BOTTOMED",
        _ => "",
    };
    if n.is_empty() {
        format!("EVENT_{id}")
    } else {
        n.to_string()
    }
}

/// A flight mode change.
#[derive(Debug, Clone, PartialEq)]
pub struct ModeChange {
    pub time_us: u64,
    /// Custom mode number (None when only a name was logged).
    pub mode: Option<u32>,
    pub name: String,
    /// `ModeReason` when logged.
    pub reason: Option<u32>,
}

/// Category of a log event.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EventKind {
    /// `EV` record.
    Event,
    /// `ERR` record (code 0 = cleared).
    Error,
    /// `MSG` / `STATUSTEXT`.
    Message,
    Armed,
    Disarmed,
}

/// One event on the log timeline.
#[derive(Debug, Clone, PartialEq)]
pub struct LogEvent {
    pub time_us: u64,
    pub kind: EventKind,
    pub text: String,
    /// MAVLink severity for STATUSTEXT (0 emergency .. 7 debug), ERR subsystem for errors.
    pub code: Option<u32>,
}

fn num_col<'a>(d: &'a LogData, msg: &str, field: &str) -> Option<&'a [f64]> {
    d.table(msg)?.num(field)
}

/// All flight mode changes in time order (consecutive duplicates removed).
pub fn mode_changes(d: &LogData) -> Vec<ModeChange> {
    let mut out: Vec<ModeChange> = Vec::new();
    if d.kind == LogKind::Tlog {
        if let Some(t) = d.table("HEARTBEAT") {
            let modes = t.num("custom_mode");
            let types = t.text("mavtype");
            let ap = t.text("autopilot");
            for row in 0..t.len() {
                let is_gcs = types.and_then(|v| v.get(row)).is_some_and(|s| {
                    s.contains("GCS")
                        || s.contains("ADSB")
                        || s.contains("GIMBAL")
                        || s.contains("CAMERA")
                });
                let invalid_ap = ap
                    .and_then(|v| v.get(row))
                    .is_some_and(|s| s.contains("INVALID"));
                if is_gcs || invalid_ap {
                    continue;
                }
                let Some(m) = modes.and_then(|v| v.get(row)).filter(|m| m.is_finite()) else {
                    continue;
                };
                let m = *m as u32;
                if out.last().is_some_and(|l| l.mode == Some(m)) {
                    continue;
                }
                out.push(ModeChange {
                    time_us: t.time_us.get(row).copied().unwrap_or(0),
                    mode: Some(m),
                    name: mode_name(d.vehicle, m),
                    reason: None,
                });
            }
        }
        return out;
    }
    let Some(t) = d.table("MODE") else { return out };
    let idx = t.format.column_index("Mode");
    let num_idx = t.format.column_index("ModeNum");
    let rsn = t.num("Rsn");
    for row in 0..t.len() {
        let time_us = t.time_us.get(row).copied().unwrap_or(0);
        let reason = rsn
            .and_then(|r| r.get(row))
            .filter(|v| v.is_finite())
            .map(|v| *v as u32);
        let modenum = num_idx.and_then(|i| match t.columns.get(i) {
            Some(Column::Num(c)) => c.get(row).copied(),
            _ => None,
        });
        let (mode, name) = match idx.and_then(|i| t.columns.get(i)) {
            Some(Column::Num(c)) => {
                let m = c.get(row).copied().or(modenum).unwrap_or(f64::NAN);
                if !m.is_finite() {
                    continue;
                }
                (Some(m as u32), mode_name(d.vehicle, m as u32))
            }
            Some(Column::Text(c)) => (
                modenum.filter(|v| v.is_finite()).map(|v| v as u32),
                c.get(row).cloned().unwrap_or_default(),
            ),
            _ => match modenum.filter(|v| v.is_finite()) {
                Some(m) => (Some(m as u32), mode_name(d.vehicle, m as u32)),
                None => continue,
            },
        };
        out.push(ModeChange {
            time_us,
            mode,
            name,
            reason,
        });
    }
    out
}

/// Events, errors, arm/disarm and text messages in time order.
pub fn events(d: &LogData) -> Vec<LogEvent> {
    let mut out = Vec::new();
    if let Some(t) = d.table("EV") {
        if let Some(ids) = t.num("Id") {
            for (row, id) in ids.iter().enumerate() {
                if !id.is_finite() {
                    continue;
                }
                let id = *id as u32;
                let kind = match id {
                    10 | 15 => EventKind::Armed,
                    11 => EventKind::Disarmed,
                    _ => EventKind::Event,
                };
                out.push(LogEvent {
                    time_us: t.time_us.get(row).copied().unwrap_or(0),
                    kind,
                    text: event_name(id),
                    code: Some(id),
                });
            }
        }
    }
    if let (Some(t), Some(sub), Some(code)) = (
        d.table("ERR"),
        num_col(d, "ERR", "Subsys"),
        num_col(d, "ERR", "ECode"),
    ) {
        for row in 0..t.len() {
            let (Some(s), Some(c)) = (sub.get(row), code.get(row)) else {
                continue;
            };
            if !s.is_finite() || !c.is_finite() {
                continue;
            }
            let (s, c) = (*s as u32, *c as u32);
            out.push(LogEvent {
                time_us: t.time_us.get(row).copied().unwrap_or(0),
                kind: EventKind::Error,
                text: format!("{}: {}", err_subsystem_name(s), err_code_text(s, c)),
                code: Some(s),
            });
        }
    }
    if let Some(t) = d.table("MSG") {
        if let Some(m) = t.text("Message") {
            for (row, s) in m.iter().enumerate() {
                out.push(LogEvent {
                    time_us: t.time_us.get(row).copied().unwrap_or(0),
                    kind: EventKind::Message,
                    text: s.clone(),
                    code: None,
                });
            }
        }
    }
    if let Some(t) = d.table("STATUSTEXT") {
        let sev = t.text("severity");
        if let Some(m) = t.text("text") {
            for (row, s) in m.iter().enumerate() {
                let code = sev
                    .and_then(|v| v.get(row))
                    .and_then(|s| severity_from_name(s));
                out.push(LogEvent {
                    time_us: t.time_us.get(row).copied().unwrap_or(0),
                    kind: EventKind::Message,
                    text: s.clone(),
                    code,
                });
            }
        }
    }
    if d.kind == LogKind::Tlog {
        if let Some(t) = d.table("HEARTBEAT") {
            let bm = t.text("base_mode");
            let bmn = t.num("base_mode");
            let types = t.text("mavtype");
            let mut armed: Option<bool> = None;
            for row in 0..t.len() {
                if types
                    .and_then(|v| v.get(row))
                    .is_some_and(|s| s.contains("GCS"))
                {
                    continue;
                }
                let a = match (bm.and_then(|v| v.get(row)), bmn.and_then(|v| v.get(row))) {
                    (Some(s), _) => s.contains("SAFETY_ARMED"),
                    (None, Some(n)) if n.is_finite() => (*n as u32) & 128 != 0,
                    _ => continue,
                };
                if armed.is_some_and(|p| p != a) || (armed.is_none() && a) {
                    out.push(LogEvent {
                        time_us: t.time_us.get(row).copied().unwrap_or(0),
                        kind: if a {
                            EventKind::Armed
                        } else {
                            EventKind::Disarmed
                        },
                        text: if a { "ARMED".into() } else { "DISARMED".into() },
                        code: None,
                    });
                }
                armed = Some(a);
            }
        }
    }
    out.sort_by_key(|e| e.time_us);
    out
}

/// MAVLink severity number from a `MAV_SEVERITY_*` name.
pub fn severity_from_name(s: &str) -> Option<u32> {
    const NAMES: [&str; 8] = [
        "EMERGENCY",
        "ALERT",
        "CRITICAL",
        "ERROR",
        "WARNING",
        "NOTICE",
        "INFO",
        "DEBUG",
    ];
    NAMES.iter().position(|n| s.ends_with(n)).map(|p| p as u32)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::data::{LogFormat, Value};

    #[test]
    fn name_tables() {
        assert_eq!(mode_name(VehicleKind::Copter, 5), "Loiter");
        assert_eq!(mode_name(VehicleKind::Plane, 10), "Auto");
        assert_eq!(mode_name(VehicleKind::Rover, 4), "Hold");
        assert_eq!(mode_name(VehicleKind::Sub, 19), "Manual");
        assert_eq!(mode_name(VehicleKind::Tracker, 2), "Scan");
        assert_eq!(mode_name(VehicleKind::Copter, 99), "Mode(99)");
        assert_eq!(err_subsystem_name(11), "GPS");
        assert_eq!(err_subsystem_name(200), "SUBSYS_200");
        assert_eq!(err_code_text(11, 2), "glitch");
        assert_eq!(err_code_text(6, 1), "occurred");
        assert_eq!(err_code_text(11, 0), "resolved");
        assert_eq!(err_code_text(99, 7), "code 7");
        assert_eq!(event_name(10), "ARMED");
        assert_eq!(event_name(999), "EVENT_999");
        assert_eq!(severity_from_name("MAV_SEVERITY_WARNING"), Some(4));
        assert_eq!(severity_from_name("x"), None);
    }

    fn df() -> LogData {
        let mut d = LogData::new(LogKind::DataFlashBin);
        let f = |n: &str, c: &[&str]| LogFormat {
            name: n.into(),
            columns: c.iter().map(|s| s.to_string()).collect(),
            format: "Q".into(),
            ..Default::default()
        };
        d.add_format(f("MODE", &["TimeUS", "Mode", "ModeNum", "Rsn"]));
        d.add_format(f("EV", &["TimeUS", "Id"]));
        d.add_format(f("ERR", &["TimeUS", "Subsys", "ECode"]));
        d.add_format(f("MSG", &["TimeUS", "Message"]));
        d.push(
            "MSG",
            Some(1),
            vec![Value::Num(1.0), Value::Text("ArduCopter V4.5.0".into())],
        );
        d.push(
            "MODE",
            Some(10),
            vec![
                Value::Num(10.0),
                Value::Num(0.0),
                Value::Num(0.0),
                Value::Num(1.0),
            ],
        );
        d.push("EV", Some(20), vec![Value::Num(20.0), Value::Num(10.0)]);
        d.push(
            "MODE",
            Some(30),
            vec![
                Value::Num(30.0),
                Value::Num(5.0),
                Value::Num(5.0),
                Value::Num(2.0),
            ],
        );
        d.push(
            "ERR",
            Some(40),
            vec![Value::Num(40.0), Value::Num(11.0), Value::Num(2.0)],
        );
        d.push("EV", Some(50), vec![Value::Num(50.0), Value::Num(11.0)]);
        d.push("EV", Some(55), vec![Value::Num(55.0), Value::Num(25.0)]);
        d.finalize();
        d
    }

    #[test]
    fn dataflash_modes_and_events() {
        let d = df();
        assert_eq!(d.vehicle, VehicleKind::Copter);
        let m = mode_changes(&d);
        assert_eq!(m.len(), 2);
        assert_eq!(m[1].name, "Loiter");
        assert_eq!(m[1].reason, Some(2));
        let e = events(&d);
        assert_eq!(e.len(), 5);
        assert_eq!(e[0].kind, EventKind::Message);
        assert_eq!(e[1].kind, EventKind::Armed);
        assert_eq!(e[2].text, "GPS: glitch");
        assert_eq!(e[3].kind, EventKind::Disarmed);
        assert_eq!(e[4].text, "SET_HOME");
    }

    #[test]
    fn text_mode_names() {
        let mut d = LogData::new(LogKind::DataFlashText);
        d.add_format(LogFormat {
            name: "MODE".into(),
            columns: vec!["TimeMS".into(), "Mode".into(), "ThrCrs".into()],
            ..Default::default()
        });
        d.push(
            "MODE",
            Some(1000),
            vec![
                Value::Num(1.0),
                Value::Text("STABILIZE".into()),
                Value::Num(0.0),
            ],
        );
        let m = mode_changes(&d);
        assert_eq!(m[0].name, "STABILIZE");
        assert_eq!(m[0].mode, None);
    }
}
