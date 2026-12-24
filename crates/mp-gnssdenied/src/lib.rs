//! mp-gnssdenied — GNSS-denied navigation logic for the ground station. See docs/ARCHITECTURE.md and
//! docs/mp-gnssdenied.md.
//!
//! Pure, deterministic logic: no I/O, no MAVLink types. Callers (mp-core / mp-app) convert telemetry into
//! the small input structs defined here and turn the outputs (command specs, position targets, actions)
//! back into MAVLink messages.
//!
//! Modules:
//! - [`frames`]: explicit NED / ENU vector types.
//! - [`params`]: parameter-map helpers.
//! - [`source_set`]: EKF3 source sets (`EK3_SRCn_*`), validation, `MAV_CMD_SET_EKF_SOURCE_SET`, active-set tracking.
//! - [`health`]: estimator health (EKF variances/flags, VIO quality, rates, latency, drift) with ring buffers.
//! - [`frame_check`]: NED-vs-ENU / axis / yaw-offset mistake detection from "move by hand" tests.
//! - [`wizard`]: ordered GNSS-denied setup wizard.
//! - [`prearm`]: pre-arm checklist and the guided move-by-hand test.
//! - [`planning`]: occupancy grids (ROS map PGM+YAML, PNG), geofences, no-go volumes, A*, local NED targets.
//! - [`gps_degradation`]: GPS degradation / jamming / spoofing detector with hysteresis.
//! - [`fallback`]: fallback state machine (Hold / Land / Retrace / Switch source) and breadcrumbs.
#![cfg_attr(
    not(test),
    deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)
)]

pub mod fallback;
pub mod frame_check;
pub mod frames;
pub mod gps_degradation;
pub mod health;
pub mod params;
pub mod planning;
pub mod prearm;
pub mod source_set;
pub mod wizard;

pub use frames::{Enu, Ned};
pub use params::ParamMap;
