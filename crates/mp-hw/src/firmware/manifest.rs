//! ArduPilot firmware manifest (`https://firmware.ardupilot.org/manifest.json.gz`) parsing and
//! candidate selection for a detected board.

use std::io::Read;

use serde_json::Value;

use super::{Fetcher, FirmwareError, FirmwareFormat};

/// Official manifest location (gzip-compressed JSON).
pub const MANIFEST_URL: &str = "https://firmware.ardupilot.org/manifest.json.gz";

/// A USB vendor/product id pair.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
pub struct UsbId {
    pub vid: u16,
    pub pid: u16,
}

impl UsbId {
    /// Parse the manifest form `"0x26AC/0x0011"` (hex, `0x` optional, `/` or `:` separated).
    pub fn parse(s: &str) -> Option<UsbId> {
        let (a, b) = s.split_once('/').or_else(|| s.split_once(':'))?;
        let h = |x: &str| {
            let x = x.trim();
            let x = x
                .strip_prefix("0x")
                .or_else(|| x.strip_prefix("0X"))
                .unwrap_or(x);
            u16::from_str_radix(x, 16).ok()
        };
        Some(UsbId {
            vid: h(a)?,
            pid: h(b)?,
        })
    }
}

/// `mav-firmware-version-type` of a manifest entry.
#[derive(Debug, Clone, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
pub enum ReleaseType {
    Official,
    Beta,
    Dev,
    /// e.g. `STABLE-4.5.1` (pinned stable versions).
    Stable(String),
    Other(String),
}

impl ReleaseType {
    pub fn parse(s: &str) -> ReleaseType {
        let u = s.trim().to_ascii_uppercase();
        match u.as_str() {
            "OFFICIAL" | "STABLE" => ReleaseType::Official,
            "BETA" => ReleaseType::Beta,
            "DEV" | "LATEST" => ReleaseType::Dev,
            _ if u.starts_with("STABLE-") => ReleaseType::Stable(u),
            _ => ReleaseType::Other(s.trim().to_string()),
        }
    }
}

/// One firmware build listed in the manifest.
#[derive(Debug, Clone, PartialEq)]
pub struct ManifestEntry {
    pub board_id: Option<u32>,
    /// `Copter`, `Plane`, `Rover`, `Sub`, `AntennaTracker`, `Blimp`, `AP_Periph`, ...
    pub vehicle_type: String,
    /// Board/platform name, e.g. `CubeOrange`, `fmuv3`.
    pub platform: String,
    pub release: ReleaseType,
    pub format: FirmwareFormat,
    pub url: String,
    pub usb_ids: Vec<UsbId>,
    pub bootloader_str: Vec<String>,
    /// `heli`, `quad`, ... (older manifests) when present.
    pub frame: Option<String>,
    pub mav_type: Option<String>,
    pub version: Option<String>,
    pub git_sha: Option<String>,
    pub latest: bool,
    pub brand_name: Option<String>,
    pub manufacturer: Option<String>,
    pub image_size: Option<u64>,
}

/// A parsed manifest.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Manifest {
    pub format_version: Option<String>,
    pub entries: Vec<ManifestEntry>,
    /// Entries ignored because they were malformed (missing url/vehicletype/platform).
    pub skipped: usize,
}

fn s(v: &Value, k: &str) -> Option<String> {
    match v.get(k)? {
        Value::String(x) => Some(x.clone()),
        Value::Number(n) => Some(n.to_string()),
        _ => None,
    }
}

fn u(v: &Value, k: &str) -> Option<u64> {
    match v.get(k)? {
        Value::Number(n) => n.as_u64(),
        Value::String(x) => x.trim().parse().ok(),
        Value::Bool(b) => Some(u64::from(*b)),
        _ => None,
    }
}

fn str_list(v: &Value, k: &str) -> Vec<String> {
    match v.get(k) {
        Some(Value::Array(a)) => a
            .iter()
            .filter_map(|x| x.as_str().map(str::to_string))
            .collect(),
        Some(Value::String(x)) => vec![x.clone()],
        _ => Vec::new(),
    }
}

fn parse_entry(v: &Value) -> Option<ManifestEntry> {
    let url = s(v, "url")?;
    let vehicle_type = s(v, "vehicletype")?;
    let platform = s(v, "platform")?;
    Some(ManifestEntry {
        board_id: u(v, "board_id").and_then(|b| u32::try_from(b).ok()),
        vehicle_type,
        platform,
        release: ReleaseType::parse(&s(v, "mav-firmware-version-type").unwrap_or_default()),
        format: FirmwareFormat::parse(&s(v, "format").unwrap_or_default()),
        url,
        usb_ids: str_list(v, "USBID")
            .iter()
            .filter_map(|x| UsbId::parse(x))
            .collect(),
        bootloader_str: str_list(v, "bootloader_str"),
        frame: s(v, "frame"),
        mav_type: s(v, "mav-type"),
        version: s(v, "mav-firmware-version"),
        git_sha: s(v, "git-sha"),
        latest: u(v, "latest").unwrap_or(0) != 0,
        brand_name: s(v, "brand_name"),
        manufacturer: s(v, "manufacturer"),
        image_size: u(v, "image_size"),
    })
}

/// Parse a manifest from raw bytes; gzip input (magic `1f 8b`) is decompressed first (capped at 256 MiB).
pub fn parse_manifest(bytes: &[u8]) -> Result<Manifest, FirmwareError> {
    let owned;
    let json = if bytes.starts_with(&[0x1f, 0x8b]) {
        let mut out = Vec::new();
        flate2::read::GzDecoder::new(bytes)
            .take(256 * 1024 * 1024)
            .read_to_end(&mut out)
            .map_err(|e| FirmwareError::Manifest(format!("gzip: {e}")))?;
        owned = out;
        owned.as_slice()
    } else {
        bytes
    };
    let v: Value =
        serde_json::from_slice(json).map_err(|e| FirmwareError::Manifest(format!("json: {e}")))?;
    let list = v
        .get("firmware")
        .and_then(Value::as_array)
        .ok_or_else(|| FirmwareError::Manifest("no firmware list".into()))?;
    let mut m = Manifest {
        format_version: s(&v, "format-version"),
        ..Default::default()
    };
    for e in list {
        match parse_entry(e) {
            Some(entry) => m.entries.push(entry),
            None => m.skipped += 1,
        }
    }
    Ok(m)
}

/// Download (through the app-supplied [`Fetcher`]) and parse the manifest.
pub fn fetch_manifest(fetcher: &dyn Fetcher, url: &str) -> Result<Manifest, FirmwareError> {
    let bytes = fetcher.fetch(url).map_err(FirmwareError::Fetch)?;
    parse_manifest(&bytes)
}

/// What we know about the attached board.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct BoardQuery {
    /// From the bootloader (GET_DEVICE BOARD_ID) or AUTOPILOT_VERSION — most reliable.
    pub board_id: Option<u32>,
    /// From USB enumeration.
    pub usb: Option<UsbId>,
    /// USB product string, compared against `bootloader_str`.
    pub usb_product: Option<String>,
}

/// What firmware the user wants.
#[derive(Debug, Clone, PartialEq)]
pub struct FirmwareQuery {
    pub vehicle_type: String,
    pub release: ReleaseType,
    /// Optional frame filter (only applied to entries that carry a frame).
    pub frame: Option<String>,
}

fn board_matches(e: &ManifestEntry, b: &BoardQuery) -> bool {
    if let Some(id) = b.board_id {
        return e.board_id == Some(id);
    }
    if let Some(usb) = b.usb {
        if e.usb_ids.contains(&usb) {
            return true;
        }
    }
    if let Some(p) = &b.usb_product {
        let p = p.trim();
        if !p.is_empty()
            && e.bootloader_str
                .iter()
                .any(|x| x.trim().eq_ignore_ascii_case(p))
        {
            return true;
        }
    }
    false
}

/// Candidates for a board and vehicle/release, best first: preferred format (apj > px4 > hex > other),
/// then `latest`, then platform name. Empty if nothing identifies the board.
pub fn select_candidates<'a>(
    m: &'a Manifest,
    board: &BoardQuery,
    want: &FirmwareQuery,
) -> Vec<&'a ManifestEntry> {
    let mut out: Vec<&ManifestEntry> = m
        .entries
        .iter()
        .filter(|e| board_matches(e, board))
        .filter(|e| e.vehicle_type.eq_ignore_ascii_case(&want.vehicle_type))
        .filter(|e| e.release == want.release)
        .filter(|e| match (&want.frame, &e.frame) {
            (Some(f), Some(ef)) => f.eq_ignore_ascii_case(ef),
            _ => true,
        })
        .collect();
    out.sort_by(|a, b| {
        a.format
            .preference()
            .cmp(&b.format.preference())
            .then(b.latest.cmp(&a.latest))
            .then(a.platform.cmp(&b.platform))
    });
    out
}

/// Distinct vehicle types available for a board (for the GUI's vehicle buttons).
pub fn vehicle_types_for_board(m: &Manifest, board: &BoardQuery) -> Vec<String> {
    let mut v: Vec<String> = m
        .entries
        .iter()
        .filter(|e| board_matches(e, board))
        .map(|e| e.vehicle_type.clone())
        .collect();
    v.sort();
    v.dedup();
    v
}

/// Distinct platforms (board names) matching a board query.
pub fn platforms_for_board(m: &Manifest, board: &BoardQuery) -> Vec<String> {
    let mut v: Vec<String> = m
        .entries
        .iter()
        .filter(|e| board_matches(e, board))
        .map(|e| e.platform.clone())
        .collect();
    v.sort();
    v.dedup();
    v
}

#[cfg(test)]
pub(crate) fn sample_manifest_json() -> String {
    serde_json::json!({
        "format-version": "1.0.0",
        "firmware": [
            {"board_id": 140, "mav-type": "QUADROTOR", "vehicletype": "Copter", "platform": "CubeOrange", "latest": 1,
             "mav-firmware-version-type": "OFFICIAL", "format": "apj", "url": "https://fw/copter/CubeOrange/arducopter.apj",
             "USBID": ["0x2DAE/0x1016"], "bootloader_str": ["CubeOrange-BL"], "mav-firmware-version": "4.5.7", "git-sha": "abc"},
            {"board_id": 140, "vehicletype": "Copter", "platform": "CubeOrange", "latest": 0,
             "mav-firmware-version-type": "OFFICIAL", "format": "hex", "url": "https://fw/copter/CubeOrange/arducopter.hex",
             "USBID": ["0x2DAE/0x1016"]},
            {"board_id": 140, "vehicletype": "Copter", "platform": "CubeOrange", "latest": 1, "frame": "heli",
             "mav-firmware-version-type": "BETA", "format": "apj", "url": "https://fw/copter-heli/beta.apj"},
            {"board_id": 140, "vehicletype": "Plane", "platform": "CubeOrange", "latest": 1,
             "mav-firmware-version-type": "OFFICIAL", "format": "apj", "url": "https://fw/plane/CubeOrange/arduplane.apj"},
            {"board_id": 9, "vehicletype": "Copter", "platform": "fmuv3", "latest": "1",
             "mav-firmware-version-type": "STABLE-4.0.3", "format": "apj", "url": "https://fw/copter/stable/fmuv3.apj",
             "USBID": "0x26AC/0x0011"},
            {"vehicletype": "Copter", "platform": "broken"},
            {"board_id": 9, "vehicletype": "Rover", "platform": "fmuv3", "mav-firmware-version-type": "DEV", "format": "ELF",
             "url": "https://fw/rover/fmuv3.elf"}
        ]
    })
    .to_string()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn manifest() -> Manifest {
        parse_manifest(sample_manifest_json().as_bytes()).unwrap()
    }

    #[test]
    fn usb_id_and_release_parsing() {
        assert_eq!(
            UsbId::parse("0x26AC/0x0011"),
            Some(UsbId {
                vid: 0x26ac,
                pid: 0x11
            })
        );
        assert_eq!(
            UsbId::parse("1209:5741"),
            Some(UsbId {
                vid: 0x1209,
                pid: 0x5741
            })
        );
        assert_eq!(UsbId::parse("nope"), None);
        assert_eq!(UsbId::parse("0xZZ/1"), None);
        assert_eq!(ReleaseType::parse("official"), ReleaseType::Official);
        assert_eq!(ReleaseType::parse("BETA"), ReleaseType::Beta);
        assert_eq!(ReleaseType::parse("DEV"), ReleaseType::Dev);
        assert_eq!(
            ReleaseType::parse("stable-4.0.3"),
            ReleaseType::Stable("STABLE-4.0.3".into())
        );
        assert_eq!(
            ReleaseType::parse("weird"),
            ReleaseType::Other("weird".into())
        );
    }

    #[test]
    fn parses_entries_and_skips_broken() {
        let m = manifest();
        assert_eq!(m.format_version.as_deref(), Some("1.0.0"));
        assert_eq!(m.entries.len(), 6);
        assert_eq!(m.skipped, 1);
        let e = &m.entries[0];
        assert_eq!(e.board_id, Some(140));
        assert_eq!(
            e.usb_ids,
            vec![UsbId {
                vid: 0x2dae,
                pid: 0x1016
            }]
        );
        assert!(e.latest);
        assert_eq!(e.version.as_deref(), Some("4.5.7"));
        assert_eq!(m.entries[4].usb_ids.len(), 1);
        assert!(m.entries[4].latest);
        assert_eq!(m.entries[5].format, FirmwareFormat::Other("ELF".into()));
    }

    #[test]
    fn gzip_and_errors() {
        let mut gz = flate2::write::GzEncoder::new(Vec::new(), flate2::Compression::fast());
        std::io::Write::write_all(&mut gz, sample_manifest_json().as_bytes()).unwrap();
        let bytes = gz.finish().unwrap();
        assert_eq!(parse_manifest(&bytes).unwrap().entries.len(), 6);
        assert!(parse_manifest(b"{}").is_err());
        assert!(parse_manifest(b"xx").is_err());
        assert!(parse_manifest(&[0x1f, 0x8b, 0, 0]).is_err());
    }

    #[test]
    fn selection_by_board_id_usb_and_bootloader_string() {
        let m = manifest();
        let want = FirmwareQuery {
            vehicle_type: "copter".into(),
            release: ReleaseType::Official,
            frame: None,
        };
        let by_id = select_candidates(
            &m,
            &BoardQuery {
                board_id: Some(140),
                ..Default::default()
            },
            &want,
        );
        assert_eq!(by_id.len(), 2);
        assert_eq!(by_id[0].format, FirmwareFormat::Apj);
        let by_usb = select_candidates(
            &m,
            &BoardQuery {
                usb: Some(UsbId {
                    vid: 0x2dae,
                    pid: 0x1016,
                }),
                ..Default::default()
            },
            &want,
        );
        assert_eq!(by_usb.len(), 2);
        let by_bl = select_candidates(
            &m,
            &BoardQuery {
                usb_product: Some("cubeorange-bl".into()),
                ..Default::default()
            },
            &want,
        );
        assert_eq!(by_bl.len(), 1);
        assert!(select_candidates(&m, &BoardQuery::default(), &want).is_empty());
        let beta = FirmwareQuery {
            vehicle_type: "Copter".into(),
            release: ReleaseType::Beta,
            frame: Some("heli".into()),
        };
        assert_eq!(
            select_candidates(
                &m,
                &BoardQuery {
                    board_id: Some(140),
                    ..Default::default()
                },
                &beta
            )
            .len(),
            1
        );
        let beta_quad = FirmwareQuery {
            frame: Some("quad".into()),
            ..beta
        };
        assert!(
            select_candidates(
                &m,
                &BoardQuery {
                    board_id: Some(140),
                    ..Default::default()
                },
                &beta_quad
            )
            .is_empty()
        );
        let stable = FirmwareQuery {
            vehicle_type: "Copter".into(),
            release: ReleaseType::Stable("STABLE-4.0.3".into()),
            frame: None,
        };
        assert_eq!(
            select_candidates(
                &m,
                &BoardQuery {
                    board_id: Some(9),
                    ..Default::default()
                },
                &stable
            )
            .len(),
            1
        );
    }

    #[test]
    fn lists_for_gui() {
        let m = manifest();
        let b = BoardQuery {
            board_id: Some(140),
            ..Default::default()
        };
        assert_eq!(
            vehicle_types_for_board(&m, &b),
            vec!["Copter".to_string(), "Plane".to_string()]
        );
        assert_eq!(platforms_for_board(&m, &b), vec!["CubeOrange".to_string()]);
    }

    #[test]
    fn fetch_through_trait() {
        struct F(Vec<u8>);
        impl Fetcher for F {
            fn fetch(&self, url: &str) -> Result<Vec<u8>, String> {
                if url == MANIFEST_URL {
                    Ok(self.0.clone())
                } else {
                    Err("404".into())
                }
            }
        }
        let f = F(sample_manifest_json().into_bytes());
        assert_eq!(fetch_manifest(&f, MANIFEST_URL).unwrap().entries.len(), 6);
        assert!(matches!(
            fetch_manifest(&f, "x"),
            Err(FirmwareError::Fetch(_))
        ));
    }
}
