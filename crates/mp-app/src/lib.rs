//! Mission Planner RS desktop application (egui/eframe).
//!
//! The UI talks to the outside world only through [`backend::Backend`]; see `docs/mp-app.md`.
#![cfg_attr(not(test), deny(clippy::unwrap_used, clippy::expect_used))]

pub mod backend;
pub mod frames;
pub mod geo;
pub mod icon;
pub mod gnss_logic;
pub mod mavcmd;
pub mod mission;
pub mod units;
pub mod settings;
pub mod speech;
pub mod app;
pub mod ui;
