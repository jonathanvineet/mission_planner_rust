//! Mission Planner RS desktop application (egui/eframe).
//!
//! The UI talks to the outside world only through [`backend::Backend`]; see `docs/mp-app.md`.
#![cfg_attr(not(test), deny(clippy::unwrap_used, clippy::expect_used))]

pub mod app;
pub mod backend;
pub mod frames;
pub mod geo;
pub mod gnss_logic;
pub mod i18n;
pub mod icon;
pub mod mavcmd;
pub mod mission;
pub mod settings;
pub mod speech;
pub mod ui;
pub mod units;
