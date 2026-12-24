//! Mission / fence / rally file formats.
//!
//! * [`wpl`] — QGC WPL 110 `.waypoints` (Mission Planner's native format)
//! * [`plan`] — QGroundControl `.plan` JSON (mission, geofence, rally)
//! * [`kml`] — KML/KMZ import (polygons, linestrings, points) and KML export
//! * [`poly`] — `.poly` polygons, legacy `.fen` fence and `.ral` rally files, WPL fence/rally lists
//! * [`csv`] — CSV mission tables and lat/lon point lists
//!
//! [`WpRow`] is a plain struct so this crate never depends on the mavlink crate; `mp-core` converts.

pub mod csv;
pub mod kml;
pub mod plan;
pub mod poly;
pub mod wpl;

pub use csv::{parse_csv, parse_csv_points, write_csv};
pub use kml::{
    KmlDocument, KmlGeometry, Placemark, export_mission_kml, export_track_kml, parse_kml,
    parse_kmz, write_kmz,
};
pub use plan::{PlanFile, parse_plan, write_plan};
pub use poly::{
    RallyPoint, parse_fen, parse_poly, parse_rally, write_fen, write_poly, write_rally,
};
pub use wpl::{LineEnding, parse_wpl110, write_wpl110, write_wpl110_with};

use crate::types::Lla;
use serde::{Deserialize, Serialize};
use thiserror::Error;

/// MAV_CMD ids used by this crate (subset of the ardupilotmega dialect).
pub mod cmd {
    pub const NAV_WAYPOINT: u16 = 16;
    pub const NAV_LOITER_UNLIM: u16 = 17;
    pub const NAV_LOITER_TURNS: u16 = 18;
    pub const NAV_LOITER_TIME: u16 = 19;
    pub const NAV_RETURN_TO_LAUNCH: u16 = 20;
    pub const NAV_LAND: u16 = 21;
    pub const NAV_TAKEOFF: u16 = 22;
    pub const NAV_CONTINUE_AND_CHANGE_ALT: u16 = 30;
    pub const NAV_LOITER_TO_ALT: u16 = 31;
    pub const NAV_SPLINE_WAYPOINT: u16 = 82;
    pub const NAV_VTOL_TAKEOFF: u16 = 84;
    pub const NAV_VTOL_LAND: u16 = 85;
    pub const NAV_DELAY: u16 = 93;
    pub const NAV_PAYLOAD_PLACE: u16 = 94;
    pub const CONDITION_DELAY: u16 = 112;
    pub const CONDITION_CHANGE_ALT: u16 = 113;
    pub const CONDITION_DISTANCE: u16 = 114;
    pub const CONDITION_YAW: u16 = 115;
    pub const DO_JUMP: u16 = 177;
    pub const DO_CHANGE_SPEED: u16 = 178;
    pub const DO_SET_HOME: u16 = 179;
    pub const DO_SET_SERVO: u16 = 183;
    pub const DO_REPEAT_SERVO: u16 = 184;
    pub const DO_LAND_START: u16 = 189;
    pub const DO_SET_ROI: u16 = 201;
    pub const DO_DIGICAM_CONTROL: u16 = 203;
    pub const DO_SET_CAM_TRIGG_DIST: u16 = 206;
    pub const NAV_FENCE_RETURN_POINT: u16 = 5000;
    pub const NAV_FENCE_POLYGON_VERTEX_INCLUSION: u16 = 5001;
    pub const NAV_FENCE_POLYGON_VERTEX_EXCLUSION: u16 = 5002;
    pub const NAV_FENCE_CIRCLE_INCLUSION: u16 = 5003;
    pub const NAV_FENCE_CIRCLE_EXCLUSION: u16 = 5004;
    pub const NAV_RALLY_POINT: u16 = 5100;

    /// True for commands whose lat/lon/alt describe a location the vehicle flies to.
    pub fn is_nav_with_location(c: u16) -> bool {
        matches!(
            c,
            NAV_WAYPOINT
                | NAV_LOITER_UNLIM
                | NAV_LOITER_TURNS
                | NAV_LOITER_TIME
                | NAV_LAND
                | NAV_TAKEOFF
                | NAV_LOITER_TO_ALT
                | NAV_SPLINE_WAYPOINT
                | NAV_VTOL_TAKEOFF
                | NAV_VTOL_LAND
                | NAV_PAYLOAD_PLACE
        )
    }
}

/// MAV_FRAME ids.
pub mod frame {
    pub const GLOBAL: u8 = 0;
    pub const LOCAL_NED: u8 = 1;
    pub const MISSION: u8 = 2;
    pub const GLOBAL_RELATIVE_ALT: u8 = 3;
    pub const LOCAL_ENU: u8 = 4;
    pub const GLOBAL_INT: u8 = 5;
    pub const GLOBAL_RELATIVE_ALT_INT: u8 = 6;
    pub const GLOBAL_TERRAIN_ALT: u8 = 10;
    pub const GLOBAL_TERRAIN_ALT_INT: u8 = 11;
}

/// One mission row exactly as stored in a `.waypoints` file / sent over MAVLink.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct WpRow {
    pub seq: u16,
    pub current: bool,
    pub frame: u8,
    pub command: u16,
    pub p1: f32,
    pub p2: f32,
    pub p3: f32,
    pub p4: f32,
    /// Latitude in degrees (or x for local frames).
    pub lat: f64,
    /// Longitude in degrees (or y for local frames).
    pub lon: f64,
    /// Altitude in metres in the datum given by `frame`.
    pub alt: f32,
    pub autocontinue: bool,
}

impl Default for WpRow {
    fn default() -> Self {
        WpRow {
            seq: 0,
            current: false,
            frame: frame::GLOBAL_RELATIVE_ALT,
            command: cmd::NAV_WAYPOINT,
            p1: 0.0,
            p2: 0.0,
            p3: 0.0,
            p4: 0.0,
            lat: 0.0,
            lon: 0.0,
            alt: 0.0,
            autocontinue: true,
        }
    }
}

impl WpRow {
    /// A row with the given command and position (relative-alt frame), params zero.
    pub fn nav(command: u16, p: Lla) -> Self {
        WpRow {
            command,
            lat: p.lat,
            lon: p.lon,
            alt: p.alt as f32,
            ..Default::default()
        }
    }
    /// A non-navigation (DO_/CONDITION_) row with params.
    pub fn command(command: u16, params: [f32; 4]) -> Self {
        WpRow {
            command,
            p1: params[0],
            p2: params[1],
            p3: params[2],
            p4: params[3],
            ..Default::default()
        }
    }
    /// Location (degrees / metres) of the row.
    pub fn lla(&self) -> Lla {
        Lla::new(self.lat, self.lon, self.alt as f64)
    }
    /// True if the vehicle flies to this row's location (NAV command with non-zero lat/lon).
    pub fn has_location(&self) -> bool {
        cmd::is_nav_with_location(self.command)
            && !(self.lat == 0.0 && self.lon == 0.0)
            && self.lat.is_finite()
            && self.lon.is_finite()
    }
}

/// Renumber `seq` fields 0..n in place.
pub fn renumber(rows: &mut [WpRow]) {
    for (i, r) in rows.iter_mut().enumerate() {
        r.seq = i.min(u16::MAX as usize) as u16;
    }
}

/// Errors from file parsing.
#[derive(Debug, Error)]
pub enum FileError {
    #[error("missing or invalid header (expected {expected})")]
    Header { expected: &'static str },
    #[error("line {line}: {msg}")]
    Parse { line: usize, msg: String },
    #[error("JSON error: {0}")]
    Json(String),
    #[error("XML error: {0}")]
    Xml(String),
    #[error("archive error: {0}")]
    Archive(String),
    #[error("unsupported content: {0}")]
    Unsupported(String),
}

/// Parse a field that should be an integer, tolerating "16.0".
pub(crate) fn parse_int(tok: &str) -> Option<i64> {
    if let Ok(v) = tok.parse::<i64>() {
        return Some(v);
    }
    let f: f64 = tok.parse().ok()?;
    if f.is_finite() && f.fract() == 0.0 && f.abs() < 9.0e15 {
        Some(f as i64)
    } else {
        None
    }
}

/// Split into lines accepting LF, CRLF and CR, stripping a UTF-8 BOM.
pub(crate) fn lines(text: &str) -> impl Iterator<Item = (usize, &str)> {
    let t = text.strip_prefix('\u{feff}').unwrap_or(text);
    t.split(['\n', '\r'])
        .enumerate()
        .map(|(i, l)| (i + 1, l))
        .filter(|(_, l)| !l.trim().is_empty())
}

/// Widen an f32 to the f64 of its shortest decimal representation (so 584.09f32 → 584.09,
/// not 584.0900268…), matching how Mission Planner formats values typed by the user.
pub(crate) fn f32_dec(v: f32) -> f64 {
    if !v.is_finite() {
        return v as f64;
    }
    v.to_string().parse::<f64>().unwrap_or(v as f64)
}

/// Format a float like C#'s `ToString(InvariantCulture)` round-trip (shortest repr).
pub(crate) fn fmt_g(v: f64) -> String {
    if v == v.trunc() && v.abs() < 1e15 {
        format!("{}", v as i64)
    } else {
        format!("{v}")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wprow_helpers() {
        let r = WpRow::nav(cmd::NAV_WAYPOINT, Lla::new(1.0, 2.0, 3.0));
        assert!(r.has_location());
        assert_eq!(r.lla(), Lla::new(1.0, 2.0, 3.0));
        let c = WpRow::command(cmd::DO_CHANGE_SPEED, [0.0, 5.0, 0.0, 0.0]);
        assert!(!c.has_location());
        assert_eq!(c.p2, 5.0);
        assert!(!WpRow::nav(16, Lla::new(0.0, 0.0, 10.0)).has_location());
        let mut v = vec![r, c, r];
        renumber(&mut v);
        assert_eq!(v.iter().map(|r| r.seq).collect::<Vec<_>>(), vec![0, 1, 2]);
        assert!(cmd::is_nav_with_location(cmd::NAV_LAND));
        assert!(!cmd::is_nav_with_location(cmd::DO_JUMP));
    }

    #[test]
    fn helpers() {
        assert_eq!(parse_int("16"), Some(16));
        assert_eq!(parse_int("16.0"), Some(16));
        assert_eq!(parse_int("16.5"), None);
        assert_eq!(parse_int("x"), None);
        assert_eq!(parse_int("inf"), None);
        let l: Vec<_> = lines("\u{feff}a\r\nb\n\nc\rd").collect();
        assert_eq!(
            l.iter().map(|x| x.1).collect::<Vec<_>>(),
            vec!["a", "b", "c", "d"]
        );
        assert_eq!(fmt_g(1.0), "1");
        assert_eq!(fmt_g(1.5), "1.5");
        assert_eq!(fmt_g(-0.25), "-0.25");
        assert_eq!(f32_dec(584.09), 584.09);
        assert!(f32_dec(f32::NAN).is_nan());
    }
}
