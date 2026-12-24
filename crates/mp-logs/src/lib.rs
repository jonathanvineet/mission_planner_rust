//! mp-logs — DataFlash `.bin` / text `.log` / `.tlog` parsing, a unified graphing API, mode/event
//! extraction, CSV & KML export and LogAnalyzer-style automatic checks. See docs/ARCHITECTURE.md and
//! docs/mp-logs.md.
#![cfg_attr(
    not(test),
    deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)
)]

pub mod analysis;
pub mod data;
pub mod dataflash;
pub mod events;
pub mod export;
pub mod tlog;

use std::path::Path;

pub use analysis::{AnalysisReport, Status, TestResult, analyze};
pub use data::{
    Column, LogData, LogFormat, LogKind, MessageTable, ParseStats, Series, Value, VehicleKind,
};
pub use dataflash::{DfWriter, parse_bin, parse_text, to_text_log};
pub use events::{EventKind, LogEvent, ModeChange, events, mode_changes};
pub use export::{TrackPoint, to_csv, to_csv_all, to_kml, track};
pub use tlog::parse_tlog;

/// Errors from loading a log.
#[derive(Debug, thiserror::Error)]
pub enum LogError {
    #[error("io error: {0}")]
    Io(#[from] std::io::Error),
    #[error("not a recognisable log file")]
    Unrecognised,
}

/// Guess the log type from the file name and first bytes.
pub fn detect_kind(path: Option<&Path>, bytes: &[u8]) -> Option<LogKind> {
    let ext = path
        .and_then(|p| p.extension())
        .and_then(|e| e.to_str())
        .map(str::to_ascii_lowercase);
    match ext.as_deref() {
        Some("tlog") | Some("rlog") => return Some(LogKind::Tlog),
        Some("bin") | Some("px4log") => return Some(LogKind::DataFlashBin),
        Some("log") => {
            if bytes.starts_with(&[dataflash::HEAD1, dataflash::HEAD2]) {
                return Some(LogKind::DataFlashBin);
            }
            return Some(LogKind::DataFlashText);
        }
        _ => {}
    }
    if bytes.starts_with(&[dataflash::HEAD1, dataflash::HEAD2]) {
        Some(LogKind::DataFlashBin)
    } else if bytes.starts_with(b"FMT") || bytes.windows(4).take(4096).any(|w| w == b"FMT,") {
        Some(LogKind::DataFlashText)
    } else if bytes.len() >= 9 && matches!(bytes.get(8), Some(0xFE) | Some(0xFD)) {
        Some(LogKind::Tlog)
    } else {
        None
    }
}

/// Parse bytes of a known kind.
pub fn parse_bytes(kind: LogKind, bytes: &[u8]) -> LogData {
    match kind {
        LogKind::DataFlashBin => parse_bin(bytes),
        LogKind::DataFlashText => parse_text(&String::from_utf8_lossy(bytes)),
        LogKind::Tlog => parse_tlog(bytes),
    }
}

/// Load and parse a log file of any supported type. Call from a worker thread for large logs.
pub fn load(path: impl AsRef<Path>) -> Result<LogData, LogError> {
    let path = path.as_ref();
    let bytes = std::fs::read(path)?;
    let kind = detect_kind(Some(path), &bytes).ok_or(LogError::Unrecognised)?;
    let data = parse_bytes(kind, &bytes);
    log::debug!(
        "{}: {:?}, {} messages, {} bad bytes",
        path.display(),
        kind,
        data.stats.messages,
        data.stats.bad_bytes
    );
    Ok(data)
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn detect_and_load() {
        let bin = dataflash::tests_support::sample();
        assert_eq!(detect_kind(None, &bin), Some(LogKind::DataFlashBin));
        assert_eq!(
            detect_kind(Some(Path::new("a.log")), &bin),
            Some(LogKind::DataFlashBin)
        );
        assert_eq!(
            detect_kind(Some(Path::new("a.LOG")), b"FMT, 1"),
            Some(LogKind::DataFlashText)
        );
        assert_eq!(detect_kind(None, b"FMT, 128"), Some(LogKind::DataFlashText));
        let tl = tlog::tests::build_tlog();
        assert_eq!(detect_kind(None, &tl), Some(LogKind::Tlog));
        assert_eq!(
            detect_kind(Some(Path::new("x.tlog")), &[]),
            Some(LogKind::Tlog)
        );
        assert_eq!(detect_kind(None, b"hello"), None);

        let dir = std::env::temp_dir().join(format!("mplogs-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let p = dir.join("x.bin");
        std::fs::write(&p, &bin).unwrap();
        assert_eq!(load(&p).unwrap().count("ATT"), 10);
        let p2 = dir.join("x.tlog");
        std::fs::write(&p2, &tl).unwrap();
        assert_eq!(load(&p2).unwrap().kind, LogKind::Tlog);
        let p3 = dir.join("x.dat");
        std::fs::write(&p3, b"zzz").unwrap();
        assert!(matches!(load(&p3), Err(LogError::Unrecognised)));
        assert!(matches!(
            load(dir.join("missing.bin")),
            Err(LogError::Io(_))
        ));
        let text = to_text_log(&parse_bytes(LogKind::DataFlashBin, &bin));
        assert_eq!(
            parse_bytes(LogKind::DataFlashText, text.as_bytes()).count("GPS"),
            10
        );
        let _ = std::fs::remove_dir_all(dir);
    }

    proptest! {
        #[test]
        fn any_bytes_any_kind_never_panic(data in proptest::collection::vec(any::<u8>(), 0..2048)) {
            for k in [LogKind::DataFlashBin, LogKind::DataFlashText, LogKind::Tlog] {
                let d = parse_bytes(k, &data);
                let _ = analyze(&d);
                let _ = to_csv_all(&d);
                let _ = to_kml(&d, "x");
                let _ = events(&d);
                let _ = mode_changes(&d);
            }
            let _ = detect_kind(None, &data);
        }
    }
}
