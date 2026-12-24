//! mp-hw — firmware flashing, SiK radios, joystick, ADS-B, DroneCAN, antenna tracker, camera/video models.
//!
//! Everything that talks to a device is written against small traits (`Read + Write` byte ports,
//! [`mp_mavlink::MavTransport`], [`joystick::JoystickBackend`], [`firmware::Fetcher`]) so it can be driven by
//! in-memory fakes in tests (see [`fakes`]). Long-running flows (flashing, joystick output, ADS-B feeds,
//! DroneCAN monitoring, tracker forwarding) have `spawn` helpers that run on a worker thread and report
//! through channels / shared snapshots, so the GUI thread never blocks.
//!
//! See `docs/mp-hw.md` for an overview.
#![cfg_attr(
    not(test),
    deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)
)]

pub mod adsb;
pub mod camera;
pub mod dronecan;
pub mod fakes;
pub mod firmware;
pub mod geo;
pub mod joystick;
pub mod port;
pub mod sik;
pub mod tracker;

#[cfg(test)]
mod proptests;

pub use mp_mavlink::{Frame, MavHeader, MavMsg, MavTransport};

/// Default GCS header (sysid 255, compid 190 = MAV_COMP_ID_MISSIONPLANNER) used when callers do not supply one.
pub const GCS_HEADER: MavHeader = MavHeader {
    system_id: 255,
    component_id: 190,
    sequence: 0,
};

/// Convert a fixed byte buffer (C string, possibly not NUL terminated, possibly not UTF-8) into a `String`.
pub fn c_string(bytes: &[u8]) -> String {
    let end = bytes.iter().position(|b| *b == 0).unwrap_or(bytes.len());
    let slice = bytes.get(..end).unwrap_or(&[]);
    String::from_utf8_lossy(slice).trim().to_string()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn c_string_stops_at_nul_and_handles_garbage() {
        assert_eq!(c_string(b"abc\0def"), "abc");
        assert_eq!(c_string(b"abc"), "abc");
        assert_eq!(c_string(b""), "");
        assert_eq!(c_string(&[0xff, 0xfe, 0]), "\u{fffd}\u{fffd}");
        assert_eq!(GCS_HEADER.system_id, 255);
    }
}
