//! mp-core — vehicle session logic on top of a MAVLink transport. See docs/ARCHITECTURE.md and docs/mp-core.md.
//!
//! Everything here is coded against `Arc<dyn MavTransport>` from `mp-mavlink`. Long-running protocol work
//! (parameter download, mission transfer, commands, FTP, logs, calibration) runs on background threads and is
//! exposed as a [`Task`] (progress channel + cancellation + result) so a GUI thread never blocks.
#![cfg_attr(
    not(test),
    deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)
)]
// ArduPilot still uses the legacy messages (REQUEST_DATA_STREAM, SET_MODE, MISSION_ITEM, ...) that the
// MAVLink XML marks deprecated; supporting them is a requirement, not an accident.
#![allow(deprecated)]

pub mod calibration;
pub mod commands;
pub mod conn;
pub mod error;
pub mod fence;
pub mod followme;
pub mod ftp;
pub mod geotag;
pub mod inspector;
pub mod legacy_geo;
pub mod logs;
pub mod mission;
pub mod modes;
pub mod nmea;
pub mod params;
pub mod quick;
pub mod scripts;
pub mod state;
pub mod statustext;
pub mod swarm;
pub mod task;
pub mod terrain;
pub mod testing;
pub mod vehicle;

mod util;

pub use commands::{CommandOutcome, Commands};
pub use conn::{Conn, Target};
pub use error::CoreError;
pub use mission::{MissionItem, MissionManager, MissionType, WpRow};
pub use modes::{Firmware, FlightMode, VehicleType};
pub use params::{ParamManager, ParamValue};
pub use state::VehicleState;
pub use task::{Progress, Task};
pub use vehicle::{Vehicle, VehicleConfig, VehicleEvent, VehicleManager};

pub use mp_mavlink::{Frame, MavMsg, MavTransport};

/// The ArduPilot dialect module, re-exported for callers that need message structs/enums.
pub use mavlink::dialects::ardupilotmega as dialect;
