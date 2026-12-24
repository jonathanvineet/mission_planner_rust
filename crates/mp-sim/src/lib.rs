//! mp-sim — built-in SITL-style simulator speaking ArduPilot MAVLink. See docs/ARCHITECTURE.md and
//! docs/mp-sim.md.
//!
//! Layers: [`physics`] (copter / plane / rover, wind, battery) → [`sensors`] (IMU, baro, mag, GPS,
//! rangefinder, flow, VIO, LiDAR-SLAM) → [`estimator`] (EK3-style source sets) → [`autopilot`]
//! (ArduCopter-like modes, arming, failsafes, fence) → [`sim::Sim`] (fixed-step aggregate) →
//! [`server::SimServer`] (MAVLink over any `MavTransport`) → [`udp`] (UDP endpoint for external GCSs).
#![cfg_attr(
    not(test),
    deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)
)]
// ArduPilot still speaks the legacy MISSION_ITEM / REQUEST_DATA_STREAM / SET_MODE messages, so the sim must too.
#![allow(deprecated)]

pub mod autopilot;
pub mod calibration;
pub mod controller;
pub mod dataflash;
pub mod estimator;
pub mod ftp;
pub mod geo;
pub mod kf;
pub mod mission;
pub mod params;
pub mod physics;
pub mod scenario;
pub mod sensors;
pub mod server;
pub mod services;
pub mod sim;
pub mod sitl;
pub mod terrain;
pub mod udp;

pub use autopilot::Mode;
pub use geo::Lla;
pub use physics::VehicleKind;
pub use scenario::Scenario;
pub use server::{ServerHandle, SimControl, SimServer, SimSnapshot, Stream};
pub use services::SimFleet;
pub use sim::{Sim, SimConfig};

#[cfg(test)]
mod closed_loop_tests;
