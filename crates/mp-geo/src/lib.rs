//! mp-geo — geodesy, coordinate frames, UTM/MGRS, mission/fence/rally file formats, survey
//! patterns, splines, terrain (SRTM) and geofence logic for Mission Planner RS.
//!
//! Pure library: no I/O except the explicit file helpers in [`srtm`], no network.
//! See `docs/ARCHITECTURE.md` and `docs/mp-geo.md`.
#![cfg_attr(
    not(test),
    deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)
)]

pub mod geodesy;
pub mod geofence;
pub mod mission;
pub mod polygon;
pub mod spline;
pub mod srtm;
pub mod survey;
pub mod types;
pub mod utm;
pub mod waypoint_file;

pub use geodesy::{ecef_to_lla, enu_to_lla, lla_to_ecef, lla_to_enu, lla_to_ned, ned_to_lla};
pub use geofence::{Breach, FenceZone, Geofence};
pub use mission::AltFrame;
pub use types::{Ecef, Enu, Lla, Ned, Xy};
pub use waypoint_file::WpRow;
