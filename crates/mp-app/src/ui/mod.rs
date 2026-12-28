//! All egui screens. Each screen module exposes a `*State` struct owned by [`crate::app::MpApp`]
//! and a `show(ui, app)` function.

pub mod common;
pub mod config;
pub mod data;
pub mod frame_view;
pub mod gnss;
pub mod hardware;
pub mod help;
pub mod hud;
pub mod logs;
pub mod map;
pub mod plan;
mod ros_map;
pub mod setup;
pub mod sim;
pub mod tools;

#[cfg(test)]
mod tests;
