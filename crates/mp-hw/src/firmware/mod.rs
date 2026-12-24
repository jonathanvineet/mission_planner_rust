//! Firmware: manifest lookup, image formats, the PX4/ArduPilot serial bootloader protocol, and
//! reboot-to-bootloader over MAVLink.
//!
//! Typical GUI flow:
//! 1. [`fetch_manifest`] through an app-supplied [`Fetcher`]; [`select_candidates`] for the board
//!    (USB VID/PID from port enumeration, or board id from `AUTOPILOT_VERSION` / the bootloader).
//! 2. [`download_firmware`] (or [`load_firmware_file`] for a custom file).
//! 3. If connected over MAVLink: [`request_reboot_to_bootloader`]; otherwise write [`reboot_to_bootloader_bytes`]
//!    to the serial port. Then open the bootloader port (re-enumerated USB device, 115200).
//! 4. [`spawn_upload`] runs identify → erase → program → CRC verify → reboot on a worker thread and streams
//!    [`FlashEvent`]s.

pub mod bootloader;
pub mod crc;
pub mod ihex;
pub mod image;
pub mod manifest;

use std::time::Duration;

use mavlink::dialects::ardupilotmega::{COMMAND_LONG_DATA, MavCmd, MavMessage};
use mp_mavlink::{LinkError, MavHeader, MavMsg, MavTransport};

pub use bootloader::{
    BoardInfo, Bootloader, BootloaderConfig, FlashEvent, FlashJob, FlashStage, OTP_SIZE, OtpInfo,
    UploadOptions, spawn_upload,
};
pub use image::{FirmwareImage, encode_apj, load_firmware_bytes, load_firmware_file, parse_apj};
pub use manifest::{
    BoardQuery, FirmwareQuery, MANIFEST_URL, Manifest, ManifestEntry, ReleaseType, UsbId,
    fetch_manifest, parse_manifest, platforms_for_board, select_candidates,
    vehicle_types_for_board,
};

/// Errors from firmware parsing, download and flashing.
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum FirmwareError {
    #[error("manifest: {0}")]
    Manifest(String),
    #[error("apj: {0}")]
    Apj(String),
    #[error("intel hex: {0}")]
    Hex(String),
    #[error("unknown firmware format: {0}")]
    UnknownFormat(String),
    #[error("image too large ({0} bytes)")]
    TooLarge(u64),
    #[error("download failed: {0}")]
    Fetch(String),
    #[error("io: {0}")]
    Io(String),
    #[error("timeout waiting for bootloader ({0})")]
    Timeout(&'static str),
    #[error("bootloader protocol: {0}")]
    Protocol(String),
    #[error("bootloader reported INVALID for {0}")]
    Invalid(&'static str),
    #[error("bootloader reported FAILED for {0}")]
    Failed(&'static str),
    #[error("unsupported bootloader revision {0}")]
    BootloaderRev(u32),
    #[error("firmware is for board {firmware}, but the board is {board}")]
    BoardMismatch { firmware: u32, board: u32 },
    #[error("firmware ({image} bytes) does not fit flash ({flash} bytes)")]
    DoesNotFit { image: usize, flash: u32 },
    #[error("CRC mismatch: expected 0x{expected:08X}, board reports 0x{actual:08X}")]
    CrcMismatch { expected: u32, actual: u32 },
    #[error("verify failed at offset {offset}")]
    VerifyMismatch { offset: usize },
    #[error("cancelled")]
    Cancelled,
    #[error("link: {0}")]
    Link(String),
}

impl From<std::io::Error> for FirmwareError {
    fn from(e: std::io::Error) -> Self {
        if e.kind() == std::io::ErrorKind::TimedOut {
            FirmwareError::Timeout("read")
        } else {
            FirmwareError::Io(e.to_string())
        }
    }
}

/// Firmware file format as named in the manifest.
#[derive(Debug, Clone, PartialEq, Eq, Hash, Default, serde::Serialize, serde::Deserialize)]
pub enum FirmwareFormat {
    #[default]
    Apj,
    Px4,
    Hex,
    Bin,
    Other(String),
}

impl FirmwareFormat {
    pub fn parse(s: &str) -> FirmwareFormat {
        match s.trim().to_ascii_lowercase().as_str() {
            "apj" => FirmwareFormat::Apj,
            "px4" => FirmwareFormat::Px4,
            "hex" | "ihex" => FirmwareFormat::Hex,
            "bin" => FirmwareFormat::Bin,
            _ => FirmwareFormat::Other(s.trim().to_string()),
        }
    }

    /// Lower is preferred when several formats exist for one board.
    pub fn preference(&self) -> u8 {
        match self {
            FirmwareFormat::Apj => 0,
            FirmwareFormat::Px4 => 1,
            FirmwareFormat::Hex => 2,
            FirmwareFormat::Bin => 3,
            FirmwareFormat::Other(_) => 4,
        }
    }

    /// Whether [`load_firmware_bytes`] can load it.
    pub fn is_flashable(&self) -> bool {
        !matches!(self, FirmwareFormat::Other(_))
    }
}

/// Network access is the app's job (mp-hw has no HTTP client). Implementations must be blocking and are
/// called from worker threads only.
pub trait Fetcher: Send + Sync {
    /// GET `url` and return the body, or a human-readable error.
    fn fetch(&self, url: &str) -> Result<Vec<u8>, String>;
}

/// Download a manifest entry and parse it into a flashable image.
pub fn download_firmware(
    fetcher: &dyn Fetcher,
    entry: &ManifestEntry,
) -> Result<FirmwareImage, FirmwareError> {
    if !entry.format.is_flashable() {
        return Err(FirmwareError::UnknownFormat(format!("{:?}", entry.format)));
    }
    let bytes = fetcher.fetch(&entry.url).map_err(FirmwareError::Fetch)?;
    let name = entry.url.rsplit('/').next().unwrap_or("firmware.apj");
    let mut fw = load_firmware_bytes(name, &bytes, entry.board_id)?;
    if fw.board_id.is_none() {
        fw.board_id = entry.board_id;
    }
    Ok(fw)
}

/// `COMMAND_LONG MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN param1=3` (reboot autopilot and stay in bootloader).
pub fn reboot_to_bootloader_msg(target_system: u8, target_component: u8) -> MavMsg {
    MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
        param1: 3.0,
        command: MavCmd::MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN,
        target_system,
        target_component,
        ..Default::default()
    })
}

/// Send the reboot-to-bootloader command over a live MAVLink transport.
pub fn request_reboot_to_bootloader(
    transport: &dyn MavTransport,
    gcs: MavHeader,
    target_system: u8,
    target_component: u8,
) -> Result<(), FirmwareError> {
    transport
        .send(
            gcs,
            &reboot_to_bootloader_msg(target_system, target_component),
        )
        .map_err(|e: LinkError| FirmwareError::Link(e.to_string()))
}

/// Raw bytes to write to a serial port running MAVLink when no session is up: the reboot command as both
/// MAVLink 1 and MAVLink 2 frames (broadcast target) — the same trick Mission Planner uses before flashing.
pub fn reboot_to_bootloader_bytes(gcs: MavHeader) -> Vec<u8> {
    let msg = reboot_to_bootloader_msg(0, 0);
    let mut out = Vec::new();
    let _ = mavlink::write_versioned_msg(&mut out, mavlink::MavlinkVersion::V1, gcs, &msg);
    let _ = mavlink::write_versioned_msg(&mut out, mavlink::MavlinkVersion::V2, gcs, &msg);
    out
}

/// How long a board usually needs to re-enumerate in its bootloader after a reboot request.
pub const REBOOT_TO_BOOTLOADER_DELAY: Duration = Duration::from_millis(1500);

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Duration;

    #[test]
    fn format_parsing_and_preference() {
        assert_eq!(FirmwareFormat::parse("APJ"), FirmwareFormat::Apj);
        assert_eq!(FirmwareFormat::parse("px4"), FirmwareFormat::Px4);
        assert_eq!(FirmwareFormat::parse("hex"), FirmwareFormat::Hex);
        assert_eq!(FirmwareFormat::parse("bin"), FirmwareFormat::Bin);
        assert_eq!(
            FirmwareFormat::parse("ELF"),
            FirmwareFormat::Other("ELF".into())
        );
        assert!(FirmwareFormat::Apj.preference() < FirmwareFormat::Hex.preference());
        assert!(!FirmwareFormat::Other("x".into()).is_flashable());
        assert!(FirmwareFormat::Bin.is_flashable());
    }

    #[test]
    fn io_error_conversion() {
        let t: FirmwareError = std::io::Error::new(std::io::ErrorKind::TimedOut, "x").into();
        assert_eq!(t, FirmwareError::Timeout("read"));
        let o: FirmwareError = std::io::Error::other("boom").into();
        assert!(matches!(o, FirmwareError::Io(_)));
    }

    struct MapFetcher(std::collections::HashMap<String, Vec<u8>>);
    impl Fetcher for MapFetcher {
        fn fetch(&self, url: &str) -> Result<Vec<u8>, String> {
            self.0.get(url).cloned().ok_or_else(|| "404".to_string())
        }
    }

    #[test]
    fn download_selected_candidate() {
        let m = parse_manifest(manifest::sample_manifest_json().as_bytes()).unwrap();
        let entry = &m.entries[0];
        let mut map = std::collections::HashMap::new();
        map.insert(
            entry.url.clone(),
            encode_apj(140, &[1, 2, 3, 4, 5, 6, 7, 8], &[]).into_bytes(),
        );
        let f = MapFetcher(map);
        let fw = download_firmware(&f, entry).unwrap();
        assert_eq!(fw.board_id, Some(140));
        assert!(matches!(
            download_firmware(&f, &m.entries[3]),
            Err(FirmwareError::Fetch(_))
        ));
        assert!(matches!(
            download_firmware(&f, &m.entries[5]),
            Err(FirmwareError::UnknownFormat(_))
        ));
        // hex entries get the manifest's board id
        let hex_entry = &m.entries[1];
        let mut map = std::collections::HashMap::new();
        map.insert(
            hex_entry.url.clone(),
            b":0400000001020304F2\n:00000001FF\n".to_vec(),
        );
        assert_eq!(
            download_firmware(&MapFetcher(map), hex_entry)
                .unwrap()
                .board_id,
            Some(140)
        );
    }

    #[test]
    fn reboot_command_over_memory_link() {
        let (gcs, veh) = mp_mavlink::memory_pair();
        let rx = veh.subscribe();
        request_reboot_to_bootloader(&gcs, crate::GCS_HEADER, 1, 1).unwrap();
        let f = rx.recv_timeout(Duration::from_secs(1)).unwrap();
        match f.msg {
            MavMessage::COMMAND_LONG(c) => {
                assert_eq!(c.command, MavCmd::MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN);
                assert_eq!(c.param1, 3.0);
                assert_eq!(c.target_system, 1);
            }
            other => panic!("unexpected {other:?}"),
        }
        gcs.close();
        assert!(matches!(
            request_reboot_to_bootloader(&gcs, crate::GCS_HEADER, 1, 1),
            Err(FirmwareError::Link(_))
        ));
    }

    #[test]
    fn reboot_bytes_contain_v1_and_v2_frames() {
        let b = reboot_to_bootloader_bytes(crate::GCS_HEADER);
        assert_eq!(b[0], 0xFE);
        assert!(b.contains(&0xFD));
        assert!(b.len() > 40);
        assert!(REBOOT_TO_BOOTLOADER_DELAY > Duration::ZERO);
    }
}
