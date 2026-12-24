//! The boundary between the GUI and everything that does I/O.
//!
//! The UI never talks to a link, a vehicle, a simulator or a log parser directly. It reads
//! cheap snapshots through the [`Backend`] trait and sends [`Command`]s that are queued and
//! executed on worker threads. Results that are not part of the periodic snapshot (a downloaded
//! mission, an opened log, a toast) come back as [`BackendEvent`]s.
//!
//! [`demo::DemoBackend`] implements the trait with animated, realistic data so every screen is
//! usable without hardware. The real implementation (adapters over `mp-core`, `mp-mavlink`,
//! `mp-sim`, `mp-gnssdenied`, `mp-logs`) implements the same trait; see `docs/mp-app.md`.

pub mod demo;
mod demo_hw;
mod demo_params;
mod demo_tools;
mod types;

pub use types::*;

use std::sync::Arc;

/// Everything the GUI needs from the outside world.
///
/// Contract for implementors:
/// * Every method must return quickly (microseconds): no I/O, no waiting on a vehicle. Return the
///   latest cached value instead.
/// * [`Backend::send`] only enqueues. Outcomes are reported through the next snapshots and/or
///   [`Backend::drain_events`].
/// * Methods must not panic.
pub trait Backend: Send {
    /// Human readable name, shown in the status bar ("Demo", "MAVLink").
    fn name(&self) -> &str;

    /// Queue a command for execution on a worker thread.
    fn send(&self, cmd: Command);

    /// Latest periodic state (vehicle, link, GNSS-denied, calibration, sim, ...).
    fn snapshot(&self) -> Arc<BackendSnapshot>;

    /// Full parameter table. `ParamSet::generation` changes whenever any value/metadata changes,
    /// so the UI can cache derived views.
    fn params(&self) -> Arc<ParamSet>;

    /// One-shot results produced since the previous call (oldest first).
    fn drain_events(&self) -> Vec<BackendEvent>;

    /// Terrain height above mean sea level (m) at a location, if it is cached. Must not block:
    /// return `None` and fetch in the background if the tile is missing.
    fn terrain_height(&self, lat: f64, lon: f64) -> Option<f64>;
}
