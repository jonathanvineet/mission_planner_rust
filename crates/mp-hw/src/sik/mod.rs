//! SiK / RFD900 telemetry radio configuration over the AT command set, plus RSSI from `RADIO_STATUS`.

pub mod params;
pub mod session;
pub mod uploader;

pub use params::{
    PARAM_META, ParamKind, ParamMeta, SikParam, SikParams, param_meta, parse_param_line, validate,
};
pub use session::{AesKeyBits, RadioIdentity, SikConfig, SikSession, normalize_aes_key};
pub use uploader::{
    SikBoard, SikImage, SikUploadConfig, SikUploadError, SikUploadEvent, SikUploader,
    frequency_mhz, spawn_sik_upload,
};

use mavlink::dialects::ardupilotmega::{MavMessage, RADIO_STATUS_DATA};
use std::time::Instant;

use mp_mavlink::Frame;

/// Errors from the SiK AT session.
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum SikError {
    #[error("io: {0}")]
    Io(String),
    #[error("radio did not enter command mode")]
    NoCommandMode,
    #[error("timeout waiting for response to {0}")]
    Timeout(String),
    #[error("radio answered ERROR to {0}")]
    CommandFailed(String),
    #[error("no remote radio answered")]
    NoRemote,
    #[error("unknown parameter {0}")]
    UnknownParam(String),
    #[error("parameter {0} is read-only")]
    ReadOnly(String),
    #[error("invalid AES key: {0}")]
    InvalidKey(String),
    #[error("invalid value {value} for {name}")]
    InvalidValue { name: String, value: i64 },
}

impl From<std::io::Error> for SikError {
    fn from(e: std::io::Error) -> Self {
        SikError::Io(e.to_string())
    }
}

/// Which radio a command addresses: the one on the serial port (`AT…`) or the far end over the air (`RT…`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
pub enum Side {
    Local,
    Remote,
}

impl Side {
    /// Command prefix, `AT` or `RT`.
    pub fn prefix(self) -> &'static str {
        match self {
            Side::Local => "AT",
            Side::Remote => "RT",
        }
    }
}

/// Convert a SiK raw RSSI/noise byte to dBm (SiK: `dBm ≈ raw / 1.9 − 127`).
pub fn rssi_to_dbm(raw: u8) -> f32 {
    f32::from(raw) / 1.9 - 127.0
}

/// Parsed `ATI7` line: `L/R RSSI: 200/154  L/R noise: 62/62 pkts: 0  txe=0 rxe=0 stx=0 srx=0 ecc=0/0 temp=21 dco=0`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub struct RssiReport {
    pub local_rssi: u32,
    pub remote_rssi: u32,
    pub local_noise: u32,
    pub remote_noise: u32,
    pub packets: u32,
    pub tx_errors: u32,
    pub rx_errors: u32,
    pub serial_tx_overflow: u32,
    pub serial_rx_overflow: u32,
    pub ecc_corrected: u32,
    pub ecc_errors: u32,
    pub temperature: Option<i32>,
    pub dco: u32,
}

fn pair(s: &str) -> Option<(u32, u32)> {
    let (a, b) = s.split_once('/')?;
    Some((a.trim().parse().ok()?, b.trim().parse().ok()?))
}

/// Parse an `ATI7` response. Returns `None` unless at least the RSSI pair is present.
pub fn parse_ati7(text: &str) -> Option<RssiReport> {
    let mut r = RssiReport::default();
    let mut have_rssi = false;
    let toks: Vec<&str> = text.split_whitespace().collect();
    let mut i = 0;
    while i < toks.len() {
        let t = toks.get(i).copied().unwrap_or("");
        let next = toks.get(i + 1).copied().unwrap_or("");
        match t {
            "RSSI:" => {
                if let Some((a, b)) = pair(next) {
                    r.local_rssi = a;
                    r.remote_rssi = b;
                    have_rssi = true;
                }
                i += 1;
            }
            "noise:" => {
                if let Some((a, b)) = pair(next) {
                    r.local_noise = a;
                    r.remote_noise = b;
                }
                i += 1;
            }
            "pkts:" => {
                r.packets = next.parse().unwrap_or(0);
                i += 1;
            }
            _ => {
                if let Some((k, v)) = t.split_once('=') {
                    let n = || v.parse::<u32>().unwrap_or(0);
                    match k {
                        "txe" => r.tx_errors = n(),
                        "rxe" => r.rx_errors = n(),
                        "stx" => r.serial_tx_overflow = n(),
                        "srx" => r.serial_rx_overflow = n(),
                        "ecc" => {
                            if let Some((a, b)) = pair(v) {
                                r.ecc_corrected = a;
                                r.ecc_errors = b;
                            }
                        }
                        "temp" => r.temperature = v.parse().ok(),
                        "dco" => r.dco = n(),
                        _ => {}
                    }
                }
            }
        }
        i += 1;
    }
    have_rssi.then_some(r)
}

/// RADIO_STATUS as reported by a SiK radio injecting MAVLink.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct RadioStatus {
    pub rssi: u8,
    pub remote_rssi: u8,
    pub noise: u8,
    pub remote_noise: u8,
    /// Free transmit buffer %.
    pub txbuf: u8,
    pub rx_errors: u16,
    pub fixed: u16,
    /// Sysid that sent it (51 = ground radio "3DR radio" convention, else the vehicle side).
    pub sysid: u8,
}

impl RadioStatus {
    pub fn from_mavlink(d: &RADIO_STATUS_DATA, sysid: u8) -> Self {
        Self {
            rssi: d.rssi,
            remote_rssi: d.remrssi,
            noise: d.noise,
            remote_noise: d.remnoise,
            txbuf: d.txbuf,
            rx_errors: d.rxerrors,
            fixed: d.fixed,
            sysid,
        }
    }

    pub fn rssi_dbm(&self) -> f32 {
        rssi_to_dbm(self.rssi)
    }

    pub fn remote_rssi_dbm(&self) -> f32 {
        rssi_to_dbm(self.remote_rssi)
    }

    /// Local link margin above the noise floor in dB.
    pub fn fade_margin_db(&self) -> f32 {
        (f32::from(self.rssi) - f32::from(self.noise)) / 1.9
    }

    pub fn remote_fade_margin_db(&self) -> f32 {
        (f32::from(self.remote_rssi) - f32::from(self.remote_noise)) / 1.9
    }
}

/// Keeps the latest RADIO_STATUS and a short history for the RSSI graph.
#[derive(Debug, Clone, Default)]
pub struct RadioStatusTracker {
    pub latest: Option<RadioStatus>,
    pub last_update: Option<Instant>,
    pub history: std::collections::VecDeque<(Instant, RadioStatus)>,
    /// History length cap (defaults to 600 samples when 0).
    pub max_history: usize,
}

impl RadioStatusTracker {
    pub fn new(max_history: usize) -> Self {
        Self {
            max_history,
            ..Default::default()
        }
    }

    /// Feed a received frame; returns true if it was a RADIO_STATUS.
    pub fn handle_frame(&mut self, f: &Frame) -> bool {
        if let MavMessage::RADIO_STATUS(d) = &f.msg {
            let rs =
                RadioStatus::from_mavlink(d, u8::try_from(f.header.system_id).unwrap_or(u8::MAX));
            self.latest = Some(rs);
            self.last_update = Some(f.rx_time);
            self.history.push_back((f.rx_time, rs));
            let cap = if self.max_history == 0 {
                600
            } else {
                self.max_history
            };
            while self.history.len() > cap {
                self.history.pop_front();
            }
            return true;
        }
        false
    }

    /// Whether the last status is older than `max_age` (or none was ever received).
    pub fn is_stale(&self, now: Instant, max_age: std::time::Duration) -> bool {
        self.last_update
            .is_none_or(|t| now.saturating_duration_since(t) > max_age)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mp_mavlink::MavHeader;
    use std::time::Duration;

    #[test]
    fn ati7_parse() {
        let r = parse_ati7("L/R RSSI: 200/154  L/R noise: 62/61 pkts: 12  txe=1 rxe=2 stx=3 srx=4 ecc=5/6 temp=21 dco=7").unwrap();
        assert_eq!(
            (r.local_rssi, r.remote_rssi, r.local_noise, r.remote_noise),
            (200, 154, 62, 61)
        );
        assert_eq!(r.packets, 12);
        assert_eq!(
            (
                r.tx_errors,
                r.rx_errors,
                r.serial_tx_overflow,
                r.serial_rx_overflow
            ),
            (1, 2, 3, 4)
        );
        assert_eq!((r.ecc_corrected, r.ecc_errors), (5, 6));
        assert_eq!(r.temperature, Some(21));
        assert_eq!(r.dco, 7);
        assert!(parse_ati7("ERROR").is_none());
        assert!(parse_ati7("RSSI: x/y").is_none());
    }

    #[test]
    fn side_prefix_and_dbm() {
        assert_eq!(Side::Local.prefix(), "AT");
        assert_eq!(Side::Remote.prefix(), "RT");
        assert!((rssi_to_dbm(0) + 127.0).abs() < 1e-6);
        assert!((rssi_to_dbm(190) + 27.0).abs() < 1e-3);
        let e: SikError = std::io::Error::other("x").into();
        assert!(matches!(e, SikError::Io(_)));
    }

    #[test]
    fn radio_status_tracking() {
        let mut t = RadioStatusTracker::new(2);
        let now = Instant::now();
        assert!(t.is_stale(now, Duration::from_secs(1)));
        let d = RADIO_STATUS_DATA {
            rssi: 190,
            remrssi: 171,
            noise: 57,
            remnoise: 38,
            txbuf: 100,
            rxerrors: 3,
            fixed: 1,
        };
        let mk = |msg| Frame {
            header: MavHeader {
                system_id: 51,
                component_id: 68,
                sequence: 0,
            },
            msg,
            link_id: 1,
            rx_time: now,
        };
        for _ in 0..3 {
            assert!(t.handle_frame(&mk(MavMessage::RADIO_STATUS(d.clone()))));
        }
        assert!(!t.handle_frame(&mk(MavMessage::HEARTBEAT(Default::default()))));
        assert_eq!(t.history.len(), 2);
        let rs = t.latest.unwrap();
        assert_eq!(rs.sysid, 51);
        assert!((rs.fade_margin_db() - 70.0).abs() < 1e-3);
        assert!((rs.remote_fade_margin_db() - 70.0).abs() < 1e-3);
        assert!(rs.rssi_dbm() > rs.remote_rssi_dbm());
        assert!(!t.is_stale(now, Duration::from_secs(1)));
        let mut unbounded = RadioStatusTracker::default();
        unbounded.handle_frame(&mk(MavMessage::RADIO_STATUS(d)));
        assert_eq!(unbounded.history.len(), 1);
    }
}
