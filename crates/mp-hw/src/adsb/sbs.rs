//! SBS-1 / BaseStation (port 30003) text protocol, as produced by dump1090, PiAware, Virtual Radar Server.
//!
//! `MSG,3,1,1,4CA2D6,1,2008/11/28,23:48:18.611,2008/11/28,23:53:19.161,,37000,,,51.45735,-1.02826,,,0,0,0,0`

use std::io::{BufRead, ErrorKind, Read as _};
use std::time::{Duration, Instant};

use super::{AdsbFeed, AircraftUpdate};

/// Default BaseStation port.
pub const SBS_PORT: u16 = 30003;

const FT: f64 = 0.3048;
const KT: f64 = 0.514_444;
const MAX_LINE: usize = 1024;

#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum SbsError {
    #[error("bad SBS line: {0}")]
    BadLine(String),
    #[error("feed closed")]
    Closed,
    #[error("io: {0}")]
    Io(String),
}

fn opt_f64(s: Option<&&str>) -> Result<Option<f64>, SbsError> {
    match s.map(|x| x.trim()) {
        None | Some("") => Ok(None),
        Some(x) => x
            .parse::<f64>()
            .map(Some)
            .map_err(|_| SbsError::BadLine(format!("number {x:?}"))),
    }
}

/// Parse one line. Non-`MSG` lines (`SEL`, `ID`, `AIR`, `STA`, `CLK`) return `Ok(None)`.
pub fn parse_sbs_line(line: &str) -> Result<Option<AircraftUpdate>, SbsError> {
    let line = line.trim();
    if line.is_empty() {
        return Ok(None);
    }
    let f: Vec<&str> = line.split(',').collect();
    match f.first().map(|s| s.trim()) {
        Some("MSG") => {}
        Some("SEL" | "ID" | "AIR" | "STA" | "CLK") => return Ok(None),
        _ => return Err(SbsError::BadLine("unknown message type".into())),
    }
    let tt: u8 = f
        .get(1)
        .and_then(|s| s.trim().parse().ok())
        .ok_or_else(|| SbsError::BadLine("transmission type".into()))?;
    if !(1..=8).contains(&tt) {
        return Err(SbsError::BadLine(format!("transmission type {tt}")));
    }
    let hex = f.get(4).map(|s| s.trim()).unwrap_or("");
    let icao = u32::from_str_radix(hex.trim_start_matches('~'), 16)
        .map_err(|_| SbsError::BadLine(format!("icao {hex:?}")))?;
    if icao > 0xFF_FFFF {
        return Err(SbsError::BadLine(format!("icao {hex:?}")));
    }
    let callsign = f
        .get(10)
        .map(|s| s.trim().to_string())
        .filter(|s| !s.is_empty());
    let alt_ft = opt_f64(f.get(11))?;
    let gs_kt = opt_f64(f.get(12))?;
    let track = opt_f64(f.get(13))?;
    let lat = opt_f64(f.get(14))?;
    let lon = opt_f64(f.get(15))?;
    let vr_fpm = opt_f64(f.get(16))?;
    let squawk = match f.get(17).map(|s| s.trim()) {
        None | Some("") => None,
        Some(x) => Some(
            x.parse::<u16>()
                .map_err(|_| SbsError::BadLine(format!("squawk {x:?}")))?,
        ),
    };
    let on_ground = match f.get(21).map(|s| s.trim()) {
        Some("-1" | "1") => Some(true),
        Some("0") => Some(false),
        _ => None,
    };
    let (lat, lon) = match (lat, lon) {
        (Some(a), Some(b)) => (Some(a), Some(b)),
        _ => (None, None),
    };
    Ok(Some(AircraftUpdate {
        icao,
        callsign,
        lat,
        lon,
        alt_m: alt_ft.map(|a| a * FT),
        heading_deg: track,
        ground_speed_mps: gs_kt.map(|s| s * KT),
        vertical_speed_mps: vr_fpm.map(|v| v * FT / 60.0),
        squawk,
        on_ground,
        emitter_type: None,
        simulated: false,
    }))
}

/// An [`AdsbFeed`] reading SBS lines from a buffered reader (TCP socket with a read timeout, file, ...).
pub struct SbsFeed<R: BufRead + Send> {
    reader: R,
    partial: Vec<u8>,
    eof: bool,
    error: Option<SbsError>,
    /// Lines that failed to parse.
    pub bad_lines: u64,
    /// Lines parsed into updates.
    pub good_lines: u64,
}

impl<R: BufRead + Send> SbsFeed<R> {
    pub fn new(reader: R) -> Self {
        Self {
            reader,
            partial: Vec::new(),
            eof: false,
            error: None,
            bad_lines: 0,
            good_lines: 0,
        }
    }

    fn take_line(&mut self, out: &mut Vec<AircraftUpdate>) {
        let line = String::from_utf8_lossy(&self.partial).to_string();
        self.partial.clear();
        match parse_sbs_line(&line) {
            Ok(Some(u)) => {
                self.good_lines += 1;
                out.push(u);
            }
            Ok(None) => {}
            Err(_) => self.bad_lines += 1,
        }
    }
}

impl<R: BufRead + Send> AdsbFeed for SbsFeed<R> {
    fn poll(&mut self, timeout: Duration) -> Result<Vec<AircraftUpdate>, SbsError> {
        if let Some(e) = self.error.take() {
            self.eof = true;
            return Err(e);
        }
        if self.eof {
            return Err(SbsError::Closed);
        }
        let deadline = Instant::now() + timeout;
        let mut out = Vec::new();
        while Instant::now() < deadline && out.len() < 1000 {
            let mut chunk = Vec::new();
            match (&mut self.reader)
                .take(MAX_LINE as u64)
                .read_until(b'\n', &mut chunk)
            {
                Ok(0) => {
                    if !self.partial.is_empty() {
                        self.take_line(&mut out);
                    }
                    self.eof = true;
                    break;
                }
                Ok(_) => {
                    let complete = chunk.last() == Some(&b'\n');
                    self.partial.extend_from_slice(&chunk);
                    if complete {
                        self.take_line(&mut out);
                    } else if self.partial.len() > MAX_LINE {
                        self.partial.clear();
                        self.bad_lines += 1;
                    }
                }
                Err(e)
                    if matches!(
                        e.kind(),
                        ErrorKind::WouldBlock | ErrorKind::TimedOut | ErrorKind::Interrupted
                    ) =>
                {
                    self.partial.extend_from_slice(&chunk);
                    break;
                }
                Err(e) => {
                    let err = SbsError::Io(e.to_string());
                    if out.is_empty() {
                        self.eof = true;
                        return Err(err);
                    }
                    self.error = Some(err);
                    break;
                }
            }
        }
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Cursor;

    #[test]
    fn parses_position_and_velocity_messages() {
        let u = parse_sbs_line("MSG,3,1,1,4CA2D6,1,2008/11/28,23:48:18.611,2008/11/28,23:53:19.161,,37000,,,51.45735,-1.02826,,,0,0,0,0")
            .unwrap()
            .unwrap();
        assert_eq!(u.icao, 0x4CA2D6);
        assert!((u.alt_m.unwrap() - 11277.6).abs() < 0.1);
        assert_eq!(u.lat, Some(51.45735));
        assert_eq!(u.on_ground, Some(false));
        let v = parse_sbs_line("MSG,4,1,1,4CA2D6,1,,,,,,,420,90.5,,,-1280,,,,,-1")
            .unwrap()
            .unwrap();
        assert!((v.ground_speed_mps.unwrap() - 216.07).abs() < 0.1);
        assert_eq!(v.heading_deg, Some(90.5));
        assert!((v.vertical_speed_mps.unwrap() + 6.5024).abs() < 1e-3);
        assert_eq!(v.on_ground, Some(true));
        assert!(v.lat.is_none());
        let id = parse_sbs_line("MSG,1,1,1,ABC123,1,,,,,QFA12  ,,,,,,,7700,,,,")
            .unwrap()
            .unwrap();
        assert_eq!(id.callsign.as_deref(), Some("QFA12"));
        assert_eq!(id.squawk, Some(7700));
        let lat_only = parse_sbs_line("MSG,3,1,1,ABC123,1,,,,,,,,,51.0,,,,,,,")
            .unwrap()
            .unwrap();
        assert!(lat_only.lat.is_none());
        assert!(parse_sbs_line("MSG,8,,,ABC123").unwrap().is_some());
    }

    #[test]
    fn ignores_and_rejects() {
        assert_eq!(parse_sbs_line(""), Ok(None));
        assert_eq!(
            parse_sbs_line("STA,,5,179,400AA5,10103,2008/11/28"),
            Ok(None)
        );
        assert!(parse_sbs_line("FOO,1").is_err());
        assert!(parse_sbs_line("MSG").is_err());
        assert!(parse_sbs_line("MSG,9,1,1,ABC").is_err());
        assert!(parse_sbs_line("MSG,3,1,1,XYZ").is_err());
        assert!(parse_sbs_line("MSG,3,1,1,1000000").is_err());
        assert!(parse_sbs_line("MSG,3,1,1,ABC,1,,,,,,abc").is_err());
        assert!(parse_sbs_line("MSG,1,1,1,ABC,1,,,,,,,,,,,,77x7").is_err());
    }

    #[test]
    fn feed_reads_lines_and_reports_eof() {
        let data = "MSG,3,1,1,4CA2D6,1,,,,,,37000,,,51.4,-1.0,,,0,0,0,0\r\ngarbage\nSTA,1\nMSG,1,1,1,ABCDEF,1,,,,,CALL";
        let mut f = SbsFeed::new(Cursor::new(data.as_bytes().to_vec()));
        let ups = f.poll(Duration::from_secs(1)).unwrap();
        assert_eq!(ups.len(), 2);
        assert_eq!(f.good_lines, 2);
        assert_eq!(f.bad_lines, 1);
        assert_eq!(f.poll(Duration::from_millis(1)), Err(SbsError::Closed));
    }

    #[test]
    fn overlong_lines_dropped() {
        let mut data = vec![b'M'; 5000];
        data.extend_from_slice(b"\nMSG,1,1,1,ABCDEF,1,,,,,CALL\n");
        let mut f = SbsFeed::new(Cursor::new(data));
        let ups = f.poll(Duration::from_secs(1)).unwrap();
        assert_eq!(ups.len(), 1);
        assert!(f.bad_lines >= 1);
    }

    struct Flaky(u8);
    impl std::io::Read for Flaky {
        fn read(&mut self, b: &mut [u8]) -> std::io::Result<usize> {
            self.0 += 1;
            match self.0 {
                1 => {
                    let s = b"MSG,1,1,1,ABC";
                    b[..s.len()].copy_from_slice(s);
                    Ok(s.len())
                }
                2 => Err(std::io::Error::new(ErrorKind::WouldBlock, "x")),
                3 => {
                    let s = b"DEF,1,,,,,X\n";
                    b[..s.len()].copy_from_slice(s);
                    Ok(s.len())
                }
                _ => Err(std::io::Error::new(ErrorKind::ConnectionReset, "reset")),
            }
        }
    }

    #[test]
    fn partial_lines_survive_timeouts_and_errors_end_feed() {
        let mut f = SbsFeed::new(std::io::BufReader::with_capacity(64, Flaky(0)));
        assert!(f.poll(Duration::from_millis(50)).unwrap().is_empty());
        // third read completes the line, fourth errors: the update is still delivered, the error comes next
        let ups = f.poll(Duration::from_millis(50)).unwrap();
        assert_eq!(ups[0].icao, 0xABCDEF);
        assert!(matches!(
            f.poll(Duration::from_millis(5)),
            Err(SbsError::Io(_))
        ));
        assert_eq!(f.poll(Duration::from_millis(5)), Err(SbsError::Closed));
    }
}
