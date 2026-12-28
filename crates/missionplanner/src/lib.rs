//! Mission Planner RS: the live backend that lets the GUI (`mp-app`) drive real vehicles.
//!
//! [`LiveBackend`] implements `mp_app::backend::Backend`. A worker thread owns the MAVLink link
//! (`mp_mavlink::LinkManager`), the vehicle sessions (`mp_core::VehicleManager`) and every
//! running task; the GUI only ever reads `Arc` snapshots and sends `Command`s.
//!
//! Subsystems plug in through [`hooks::BackendHook`]: the built-in simulator ([`sim_hook`]),
//! the GNSS-denied assistant ([`gnss_hook`]) and the hardware pages ([`hw_hook`], mp-hw).
#![cfg_attr(
    not(test),
    deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)
)]

pub mod adsb;
pub mod convert;
pub mod files;
mod gazebo;
pub mod gnss_hook;
pub mod hooks;
pub mod hw_hook;
mod live;
pub mod net;
#[cfg(target_os = "linux")]
mod ros_bridge;
pub mod sim_hook;
pub mod terrain;
pub mod tools_hook;
mod worker;

pub use hooks::{BackendHook, HookContext, HookSet};
pub use live::{LiveBackend, LiveConfig};
pub use terrain::TerrainService;
pub use worker::resolve_log_dest;

#[cfg(test)]
mod e2e_tests;
