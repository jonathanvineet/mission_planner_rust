//! MAV_CMD table for the planner: per-vehicle command list and per-command column labels,
//! parsed from Mission Planner's `mavcmd.xml` (embedded at compile time, GPL-3.0).

use crate::backend::VehicleType;
use quick_xml::Reader;
use quick_xml::events::Event;
use std::collections::BTreeMap;
use std::sync::OnceLock;

const MAVCMD_XML: &str = include_str!("../assets/mavcmd.xml");

/// Labels for P1..P4, X (lat), Y (lon), Z (alt). Empty = column unused for this command.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct CmdDef {
    pub name: String,
    pub id: u16,
    pub labels: [String; 7],
}

impl CmdDef {
    /// True if the command carries a location.
    pub fn has_location(&self) -> bool {
        !self.labels[4].is_empty() || !self.labels[5].is_empty()
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum CmdFamily {
    Copter,
    Plane,
    Rover,
}

impl From<VehicleType> for CmdFamily {
    fn from(v: VehicleType) -> Self {
        match v {
            VehicleType::Copter | VehicleType::Heli | VehicleType::Sub => CmdFamily::Copter,
            VehicleType::Plane | VehicleType::QuadPlane => CmdFamily::Plane,
            VehicleType::Rover => CmdFamily::Rover,
        }
    }
}

#[derive(Debug, Clone, Default)]
pub struct CmdTable {
    pub families: BTreeMap<CmdFamily, Vec<CmdDef>>,
}

/// MAV_CMD numeric ids for the names used in mavcmd.xml (NAV_ prefix dropped as MP does).
pub fn cmd_id(name: &str) -> Option<u16> {
    Some(match name {
        "WAYPOINT" => 16,
        "LOITER_UNLIM" => 17,
        "LOITER_TURNS" => 18,
        "LOITER_TIME" => 19,
        "RETURN_TO_LAUNCH" => 20,
        "LAND" => 21,
        "TAKEOFF" => 22,
        "CONTINUE_AND_CHANGE_ALT" => 30,
        "LOITER_TO_ALT" => 31,
        "ARC_WAYPOINT" => 36,
        "SPLINE_WAYPOINT" => 82,
        "ALTITUDE_WAIT" => 83,
        "VTOL_TAKEOFF" => 84,
        "VTOL_LAND" => 85,
        "GUIDED_ENABLE" => 92,
        "DELAY" => 93,
        "PAYLOAD_PLACE" => 94,
        "CONDITION_DELAY" => 112,
        "CONDITION_DISTANCE" => 114,
        "CONDITION_YAW" => 115,
        "DO_SET_MODE" => 176,
        "DO_JUMP" => 177,
        "DO_CHANGE_SPEED" => 178,
        "DO_SET_HOME" => 179,
        "DO_SET_RELAY" => 181,
        "DO_REPEAT_RELAY" => 182,
        "DO_SET_SERVO" => 183,
        "DO_REPEAT_SERVO" => 184,
        "DO_RETURN_PATH_START" => 188,
        "DO_LAND_START" => 189,
        "DO_SET_REVERSE" => 194,
        "DO_SET_ROI_LOCATION" => 195,
        "DO_SET_ROI_NONE" => 197,
        "DO_SET_ROI" => 201,
        "DO_DIGICAM_CONFIGURE" => 202,
        "DO_DIGICAM_CONTROL" => 203,
        "DO_MOUNT_CONTROL" => 205,
        "DO_SET_CAM_TRIGG_DIST" => 206,
        "DO_FENCE_ENABLE" => 207,
        "DO_PARACHUTE" => 208,
        "DO_INVERTED_FLIGHT" => 210,
        "DO_GRIPPER" => 211,
        "DO_AUTOTUNE_ENABLE" => 212,
        "SET_YAW_SPEED" => 213,
        "DO_SET_RESUME_REPEAT_DIST" => 215,
        "DO_SPRAYER" => 216,
        "DO_SEND_SCRIPT_MESSAGE" => 217,
        "DO_AUX_FUNCTION" => 218,
        "DO_GUIDED_LIMITS" => 222,
        "DO_ENGINE_CONTROL" => 223,
        "SET_CAMERA_ZOOM" => 531,
        "SET_CAMERA_FOCUS" => 532,
        "SET_CAMERA_SOURCE" => 534,
        "JUMP_TAG" => 600,
        "DO_JUMP_TAG" => 601,
        "DO_GIMBAL_MANAGER_PITCHYAW" => 1000,
        "IMAGE_START_CAPTURE" => 2000,
        "IMAGE_STOP_CAPTURE" => 2001,
        "VIDEO_START_CAPTURE" => 2500,
        "VIDEO_STOP_CAPTURE" => 2501,
        "DO_VTOL_TRANSITION" => 3000,
        "DO_WINCH" => 42600,
        "SCRIPT_TIME" => 42702,
        "ATTITUDE_TIME" => 42703,
        // fence / rally items (not in mavcmd.xml, used by the fence & rally editors)
        "FENCE_RETURN_POINT" => 5000,
        "FENCE_POLYGON_VERTEX_INCLUSION" => 5001,
        "FENCE_POLYGON_VERTEX_EXCLUSION" => 5002,
        "FENCE_CIRCLE_INCLUSION" => 5003,
        "FENCE_CIRCLE_EXCLUSION" => 5004,
        "RALLY_POINT" => 5100,
        _ => return None,
    })
}

/// Parse the mavcmd.xml text. Unknown command names are skipped (logged), never fatal.
pub fn parse(xml: &str) -> Result<CmdTable, String> {
    let mut reader = Reader::from_str(xml);
    reader.config_mut().trim_text(true);
    let mut table = CmdTable::default();
    let mut depth = 0usize;
    let mut family: Option<CmdFamily> = None;
    let mut current: Option<CmdDef> = None;
    let mut field: Option<usize> = None;
    loop {
        match reader.read_event() {
            Ok(Event::Start(e)) => {
                depth += 1;
                let name = String::from_utf8_lossy(e.name().as_ref()).into_owned();
                match depth {
                    2 => {
                        family = match name.as_str() {
                            "AC2" => Some(CmdFamily::Copter),
                            "APM" => Some(CmdFamily::Plane),
                            "APRover" => Some(CmdFamily::Rover),
                            _ => None,
                        }
                    }
                    3 => {
                        current = cmd_id(&name).map(|id| CmdDef {
                            name: name.clone(),
                            id,
                            labels: Default::default(),
                        });
                        if current.is_none() {
                            log::debug!("mavcmd.xml: unknown command {name}");
                        }
                    }
                    4 => {
                        field = match name.as_str() {
                            "P1" => Some(0),
                            "P2" => Some(1),
                            "P3" => Some(2),
                            "P4" => Some(3),
                            "X" => Some(4),
                            "Y" => Some(5),
                            "Z" => Some(6),
                            _ => None,
                        }
                    }
                    _ => {}
                }
            }
            Ok(Event::Text(t)) => {
                if let (Some(c), Some(f)) = (current.as_mut(), field) {
                    let txt = t.decode().map_err(|e| e.to_string())?;
                    if let Some(slot) = c.labels.get_mut(f) {
                        slot.push_str(txt.trim());
                    }
                }
            }
            Ok(Event::End(_)) => {
                match depth {
                    4 => field = None,
                    3 => {
                        if let (Some(c), Some(fam)) = (current.take(), family) {
                            table.families.entry(fam).or_default().push(c);
                        }
                    }
                    2 => family = None,
                    _ => {}
                }
                depth = depth.saturating_sub(1);
            }
            Ok(Event::Eof) => break,
            Err(e) => {
                return Err(format!(
                    "mavcmd.xml parse error at {}: {e}",
                    reader.buffer_position()
                ));
            }
            Ok(_) => {}
        }
    }
    Ok(table)
}

/// The embedded table, parsed once.
pub fn table() -> &'static CmdTable {
    static T: OnceLock<CmdTable> = OnceLock::new();
    T.get_or_init(|| match parse(MAVCMD_XML) {
        Ok(t) => t,
        Err(e) => {
            log::error!("{e}");
            CmdTable::default()
        }
    })
}

impl CmdTable {
    pub fn commands(&self, fam: CmdFamily) -> &[CmdDef] {
        self.families.get(&fam).map(Vec::as_slice).unwrap_or(&[])
    }

    pub fn find(&self, fam: CmdFamily, id: u16) -> Option<&CmdDef> {
        self.commands(fam).iter().find(|c| c.id == id).or_else(|| {
            self.families
                .values()
                .flat_map(|v| v.iter())
                .find(|c| c.id == id)
        })
    }
}

/// Display name for a command id (falls back to the number).
pub fn cmd_name(id: u16) -> String {
    match id {
        5000 => return "FENCE_RETURN_POINT".into(),
        5001 => return "POLYGON_INCLUSION".into(),
        5002 => return "POLYGON_EXCLUSION".into(),
        5003 => return "CIRCLE_INCLUSION".into(),
        5004 => return "CIRCLE_EXCLUSION".into(),
        5100 => return "RALLY_POINT".into(),
        _ => {}
    }
    table()
        .families
        .values()
        .flat_map(|v| v.iter())
        .find(|c| c.id == id)
        .map(|c| c.name.clone())
        .unwrap_or_else(|| format!("CMD_{id}"))
}

/// Column labels for a command; generic labels when unknown.
pub fn labels(fam: CmdFamily, id: u16) -> [String; 7] {
    match id {
        5001 | 5002 => {
            return [
                "Vertices".into(),
                "".into(),
                "".into(),
                "".into(),
                "Lat".into(),
                "Long".into(),
                "".into(),
            ];
        }
        5003 | 5004 => {
            return [
                "Radius".into(),
                "".into(),
                "".into(),
                "".into(),
                "Lat".into(),
                "Long".into(),
                "".into(),
            ];
        }
        5000 | 5100 => {
            return [
                "".into(),
                "".into(),
                "".into(),
                "".into(),
                "Lat".into(),
                "Long".into(),
                "Alt".into(),
            ];
        }
        _ => {}
    }
    table()
        .find(fam, id)
        .map(|c| c.labels.clone())
        .unwrap_or_else(|| {
            [
                "P1".into(),
                "P2".into(),
                "P3".into(),
                "P4".into(),
                "Lat".into(),
                "Long".into(),
                "Alt".into(),
            ]
        })
}

/// Whether a command id is a navigation command with a position (used for path drawing and
/// distance computation).
pub fn is_nav_with_location(id: u16) -> bool {
    matches!(
        id,
        16 | 17 | 18 | 19 | 21 | 22 | 30 | 31 | 36 | 82 | 84 | 85 | 94 | 5000..=5004 | 5100
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn embedded_table_parses_all_families() {
        let t = parse(MAVCMD_XML).unwrap();
        assert!(t.commands(CmdFamily::Copter).len() > 30);
        assert!(t.commands(CmdFamily::Plane).len() > 30);
        assert!(t.commands(CmdFamily::Rover).len() > 10);
    }

    #[test]
    fn waypoint_labels_copter() {
        let l = labels(CmdFamily::Copter, 16);
        assert_eq!(l[0], "Delay");
        assert_eq!(l[4], "Lat");
        assert_eq!(l[6], "Alt");
        let lt = labels(CmdFamily::Copter, 19);
        assert_eq!(lt[0], "Time s");
    }

    #[test]
    fn unknown_command_falls_back() {
        assert_eq!(labels(CmdFamily::Copter, 65000)[0], "P1");
        assert_eq!(cmd_name(65000), "CMD_65000");
        assert_eq!(cmd_name(16), "WAYPOINT");
        assert_eq!(cmd_name(5100), "RALLY_POINT");
    }

    #[test]
    fn small_document_and_errors() {
        let xml = "<CMD><AC2><WAYPOINT><P1>Delay</P1><X>Lat</X></WAYPOINT><BOGUS><P1>x</P1></BOGUS></AC2></CMD>";
        let t = parse(xml).unwrap();
        let c = t.commands(CmdFamily::Copter);
        assert_eq!(c.len(), 1);
        assert!(c[0].has_location());
        assert!(parse("<CMD><AC2></APM></CMD>").is_err());
    }

    #[test]
    fn family_mapping() {
        assert_eq!(CmdFamily::from(VehicleType::QuadPlane), CmdFamily::Plane);
        assert_eq!(CmdFamily::from(VehicleType::Heli), CmdFamily::Copter);
        assert!(is_nav_with_location(16));
        assert!(!is_nav_with_location(177));
    }
}
