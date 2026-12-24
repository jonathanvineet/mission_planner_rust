//! NMEA 0183: parse GGA / RMC / VTG (any talker: GP, GN, GL, GA, BD…) with checksum validation, and
//! generate GGA / RMC / VTG / GLL / HDG sentences of the vehicle position (MP "NMEA output").
//! Never panics on arbitrary input.

use serde::{Deserialize, Serialize};

use crate::state::VehicleState;

/// Knots → m/s.
pub const KNOT_MS: f64 = 0.514_444_444;

/// UTC time of day.
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct NmeaTime {
    pub hour: u8,
    pub minute: u8,
    pub second: f64,
}

/// Calendar date (UTC).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct NmeaDate {
    pub year: u16,
    pub month: u8,
    pub day: u8,
}

/// GGA fix.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Gga {
    pub time: Option<NmeaTime>,
    /// degrees
    pub lat: f64,
    pub lon: f64,
    /// 0 invalid, 1 GPS, 2 DGPS, 4 RTK fixed, 5 RTK float…
    pub quality: u8,
    pub satellites: u8,
    pub hdop: Option<f64>,
    /// metres MSL
    pub alt_msl: Option<f64>,
    /// geoid separation (m)
    pub geoid_sep: Option<f64>,
}

/// RMC fix.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Rmc {
    pub time: Option<NmeaTime>,
    /// 'A' valid
    pub valid: bool,
    pub lat: f64,
    pub lon: f64,
    /// m/s
    pub speed: f64,
    /// degrees true
    pub course: Option<f64>,
    pub date: Option<NmeaDate>,
}

/// VTG track/speed.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Vtg {
    /// degrees true
    pub course_true: Option<f64>,
    pub course_mag: Option<f64>,
    /// m/s
    pub speed: f64,
}

/// A parsed sentence.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum NmeaSentence {
    Gga(Gga),
    Rmc(Rmc),
    Vtg(Vtg),
    /// Valid checksum but a type we don't decode (talker+type, e.g. "GPGSV").
    Other(String),
}

/// Parse error.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
pub enum NmeaError {
    #[error("not an NMEA sentence")]
    Format,
    #[error("checksum mismatch")]
    Checksum,
    #[error("bad field {0}")]
    Field(&'static str),
}

/// XOR checksum of the characters between `$` and `*` (exclusive).
pub fn checksum(body: &str) -> u8 {
    body.bytes().fold(0u8, |a, b| a ^ b)
}

/// Wrap a body (without `$`/`*`) into a full sentence with checksum and CRLF.
pub fn sentence(body: &str) -> String {
    format!("${body}*{:02X}\r\n", checksum(body))
}

fn parse_time(s: &str) -> Option<NmeaTime> {
    if s.len() < 6 || !s.is_char_boundary(2) || !s.is_char_boundary(4) {
        return None;
    }
    let hour: u8 = s.get(0..2)?.parse().ok()?;
    let minute: u8 = s.get(2..4)?.parse().ok()?;
    let second: f64 = s.get(4..)?.parse().ok()?;
    (hour < 24 && minute < 60 && (0.0..61.0).contains(&second)).then_some(NmeaTime {
        hour,
        minute,
        second,
    })
}

fn parse_date(s: &str) -> Option<NmeaDate> {
    if s.len() != 6 || !s.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    let day: u8 = s.get(0..2)?.parse().ok()?;
    let month: u8 = s.get(2..4)?.parse().ok()?;
    let yy: u16 = s.get(4..6)?.parse().ok()?;
    ((1..=31).contains(&day) && (1..=12).contains(&month)).then_some(NmeaDate {
        year: if yy < 80 { 2000 + yy } else { 1900 + yy },
        month,
        day,
    })
}

/// `ddmm.mmmm` + hemisphere → degrees.
fn parse_coord(v: &str, hemi: &str, deg_digits: usize) -> Option<f64> {
    if v.len() < deg_digits + 2 || !v.is_char_boundary(deg_digits) {
        return None;
    }
    let deg: f64 = v.get(..deg_digits)?.parse().ok()?;
    let min: f64 = v.get(deg_digits..)?.parse().ok()?;
    if !(0.0..60.0).contains(&min) {
        return None;
    }
    let d = deg + min / 60.0;
    match hemi {
        "N" | "E" => Some(d),
        "S" | "W" => Some(-d),
        _ => None,
    }
}

fn opt_f(s: Option<&&str>) -> Option<f64> {
    s.and_then(|v| v.parse::<f64>().ok())
        .filter(|v| v.is_finite())
}

/// Parse one sentence (leading/trailing whitespace allowed). The checksum is required.
pub fn parse(line: &str) -> Result<NmeaSentence, NmeaError> {
    let line = line.trim();
    let rest = line
        .strip_prefix('$')
        .or_else(|| line.strip_prefix('!'))
        .ok_or(NmeaError::Format)?;
    let (body, cs) = rest.rsplit_once('*').ok_or(NmeaError::Format)?;
    let want = u8::from_str_radix(cs.get(..2).ok_or(NmeaError::Format)?, 16)
        .map_err(|_| NmeaError::Format)?;
    if checksum(body) != want {
        return Err(NmeaError::Checksum);
    }
    let f: Vec<&str> = body.split(',').collect();
    let id = f.first().copied().unwrap_or("");
    if id.len() < 5 || !id.is_ascii() {
        return Err(NmeaError::Format);
    }
    let kind = id.get(id.len() - 3..).unwrap_or("");
    match kind {
        "GGA" => {
            let lat = parse_coord(
                f.get(2).copied().unwrap_or(""),
                f.get(3).copied().unwrap_or(""),
                2,
            );
            let lon = parse_coord(
                f.get(4).copied().unwrap_or(""),
                f.get(5).copied().unwrap_or(""),
                3,
            );
            let quality: u8 = f.get(6).and_then(|v| v.parse().ok()).unwrap_or(0);
            let (lat, lon) = match (lat, lon) {
                (Some(a), Some(b)) => (a, b),
                _ if quality == 0 => (0.0, 0.0),
                _ => return Err(NmeaError::Field("GGA position")),
            };
            Ok(NmeaSentence::Gga(Gga {
                time: f.get(1).and_then(|t| parse_time(t)),
                lat,
                lon,
                quality,
                satellites: f.get(7).and_then(|v| v.parse().ok()).unwrap_or(0),
                hdop: opt_f(f.get(8)),
                alt_msl: opt_f(f.get(9)),
                geoid_sep: opt_f(f.get(11)),
            }))
        }
        "RMC" => {
            let valid = f.get(2) == Some(&"A");
            let lat = parse_coord(
                f.get(3).copied().unwrap_or(""),
                f.get(4).copied().unwrap_or(""),
                2,
            );
            let lon = parse_coord(
                f.get(5).copied().unwrap_or(""),
                f.get(6).copied().unwrap_or(""),
                3,
            );
            let (lat, lon) = match (lat, lon) {
                (Some(a), Some(b)) => (a, b),
                _ if !valid => (0.0, 0.0),
                _ => return Err(NmeaError::Field("RMC position")),
            };
            Ok(NmeaSentence::Rmc(Rmc {
                time: f.get(1).and_then(|t| parse_time(t)),
                valid,
                lat,
                lon,
                speed: opt_f(f.get(7)).unwrap_or(0.0) * KNOT_MS,
                course: opt_f(f.get(8)),
                date: f.get(9).and_then(|d| parse_date(d)),
            }))
        }
        "VTG" => {
            // $GPVTG,course,T,course,M,knots,N,kmh,K[,mode]
            let knots = opt_f(f.get(5));
            let kmh = opt_f(f.get(7));
            let speed = kmh
                .map(|k| k / 3.6)
                .or(knots.map(|k| k * KNOT_MS))
                .unwrap_or(0.0);
            Ok(NmeaSentence::Vtg(Vtg {
                course_true: opt_f(f.get(1)),
                course_mag: opt_f(f.get(3)),
                speed,
            }))
        }
        _ => Ok(NmeaSentence::Other(id.to_string())),
    }
}

/// Streaming line splitter + aggregated latest fix (feed raw serial/UDP bytes).
#[derive(Debug, Default, Clone)]
pub struct NmeaReader {
    buf: Vec<u8>,
    /// Latest GGA.
    pub gga: Option<Gga>,
    /// Latest RMC.
    pub rmc: Option<Rmc>,
    /// Latest VTG.
    pub vtg: Option<Vtg>,
    pub bad_checksums: u64,
}

/// Combined position fix from the reader.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct NmeaFix {
    pub lat: f64,
    pub lon: f64,
    pub alt_msl: Option<f64>,
    /// m/s
    pub speed: Option<f64>,
    /// degrees true
    pub course: Option<f64>,
    pub satellites: u8,
    pub hdop: Option<f64>,
}

impl NmeaReader {
    pub fn new() -> Self {
        Self::default()
    }

    /// Feed bytes; returns the sentences completed by them.
    pub fn push(&mut self, data: &[u8]) -> Vec<NmeaSentence> {
        let mut out = Vec::new();
        for &b in data {
            if b == b'\n' || b == b'\r' {
                if !self.buf.is_empty() {
                    let line = String::from_utf8_lossy(&self.buf).into_owned();
                    self.buf.clear();
                    match parse(&line) {
                        Ok(s) => {
                            match &s {
                                NmeaSentence::Gga(g) => self.gga = Some(*g),
                                NmeaSentence::Rmc(r) => self.rmc = Some(*r),
                                NmeaSentence::Vtg(v) => self.vtg = Some(*v),
                                NmeaSentence::Other(_) => {}
                            }
                            out.push(s);
                        }
                        Err(NmeaError::Checksum) => self.bad_checksums += 1,
                        Err(_) => {}
                    }
                }
            } else if self.buf.len() < 256 {
                self.buf.push(b);
            } else {
                self.buf.clear();
            }
        }
        out
    }

    /// Latest valid fix (GGA with quality > 0, else valid RMC), with speed/course from RMC/VTG.
    pub fn fix(&self) -> Option<NmeaFix> {
        let speed = self
            .rmc
            .filter(|r| r.valid)
            .map(|r| r.speed)
            .or(self.vtg.map(|v| v.speed));
        let course = self
            .rmc
            .and_then(|r| r.course)
            .or(self.vtg.and_then(|v| v.course_true));
        if let Some(g) = self.gga.filter(|g| g.quality > 0) {
            return Some(NmeaFix {
                lat: g.lat,
                lon: g.lon,
                alt_msl: g.alt_msl,
                speed,
                course,
                satellites: g.satellites,
                hdop: g.hdop,
            });
        }
        self.rmc.filter(|r| r.valid).map(|r| NmeaFix {
            lat: r.lat,
            lon: r.lon,
            alt_msl: None,
            speed,
            course,
            satellites: 0,
            hdop: None,
        })
    }
}

/// Civil date + time from Unix seconds (UTC).
pub fn utc_from_unix(secs: f64) -> (NmeaDate, NmeaTime) {
    let secs = if secs.is_finite() { secs.max(0.0) } else { 0.0 };
    let days = (secs / 86_400.0).floor() as i64;
    let sod = secs - days as f64 * 86_400.0;
    // Howard Hinnant's civil_from_days
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let y = yoe + era * 400 + i64::from(m <= 2);
    let hour = (sod / 3600.0).floor();
    let minute = ((sod - hour * 3600.0) / 60.0).floor();
    let second = sod - hour * 3600.0 - minute * 60.0;
    (
        NmeaDate {
            year: y.clamp(0, 9999) as u16,
            month: m as u8,
            day: d as u8,
        },
        NmeaTime {
            hour: hour as u8,
            minute: minute as u8,
            second,
        },
    )
}

fn fmt_lat(lat: f64) -> (String, char) {
    let a = lat.abs();
    let d = a.trunc();
    (
        format!("{:02}{:08.5}", d as u32, (a - d) * 60.0),
        if lat < 0.0 { 'S' } else { 'N' },
    )
}

fn fmt_lon(lon: f64) -> (String, char) {
    let a = lon.abs();
    let d = a.trunc();
    (
        format!("{:03}{:08.5}", d as u32, (a - d) * 60.0),
        if lon < 0.0 { 'W' } else { 'E' },
    )
}

fn fmt_time(t: NmeaTime) -> String {
    format!("{:02}{:02}{:06.3}", t.hour, t.minute, t.second)
}

/// Position source for NMEA output.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct NmeaPosition {
    pub lat: f64,
    pub lon: f64,
    pub alt_msl: f64,
    /// m/s
    pub ground_speed: f64,
    /// degrees true
    pub course: f64,
    /// degrees
    pub heading: f64,
    pub fix: bool,
    pub satellites: u8,
    pub hdop: f64,
}

impl NmeaPosition {
    /// From vehicle state (fused position preferred, GPS otherwise).
    pub fn from_state(s: &VehicleState) -> Option<NmeaPosition> {
        let g = &s.gps[0];
        let (lat, lon, alt) = match &s.position {
            Some(p) => (p.lat, p.lon, p.alt_msl as f64),
            None if g.fix_type >= 2 => (g.lat, g.lon, g.alt_msl as f64),
            None => return None,
        };
        let course = (s.vfr.heading as f64).to_degrees();
        Some(NmeaPosition {
            lat,
            lon,
            alt_msl: alt,
            ground_speed: s.vfr.groundspeed as f64,
            course: if g.ground_speed > 0.5 {
                (g.course as f64).to_degrees().rem_euclid(360.0)
            } else {
                course.rem_euclid(360.0)
            },
            heading: (s.attitude.yaw as f64).to_degrees().rem_euclid(360.0),
            fix: g.fix_type >= 3,
            satellites: g.satellites,
            hdop: g.hdop.unwrap_or(99.99) as f64,
        })
    }
}

/// GGA sentence (MP layout: quality 1 when 3D fix, geoid separation 0).
pub fn gga(p: &NmeaPosition, unix_secs: f64) -> String {
    let (_, t) = utc_from_unix(unix_secs);
    let (la, ns) = fmt_lat(p.lat);
    let (lo, ew) = fmt_lon(p.lon);
    sentence(&format!(
        "GPGGA,{},{la},{ns},{lo},{ew},{},{:02},{:.2},{:.2},M,0.0,M,,",
        fmt_time(t),
        u8::from(p.fix),
        p.satellites,
        p.hdop,
        p.alt_msl
    ))
}

/// RMC sentence.
pub fn rmc(p: &NmeaPosition, unix_secs: f64) -> String {
    let (d, t) = utc_from_unix(unix_secs);
    let (la, ns) = fmt_lat(p.lat);
    let (lo, ew) = fmt_lon(p.lon);
    sentence(&format!(
        "GPRMC,{},{},{la},{ns},{lo},{ew},{:.2},{:.1},{:02}{:02}{:02},,,A",
        fmt_time(t),
        if p.fix { 'A' } else { 'V' },
        p.ground_speed / KNOT_MS,
        p.course,
        d.day,
        d.month,
        d.year % 100
    ))
}

/// VTG sentence.
pub fn vtg(p: &NmeaPosition) -> String {
    sentence(&format!(
        "GPVTG,{:.1},T,,M,{:.2},N,{:.2},K,A",
        p.course,
        p.ground_speed / KNOT_MS,
        p.ground_speed * 3.6
    ))
}

/// GLL sentence.
pub fn gll(p: &NmeaPosition, unix_secs: f64) -> String {
    let (_, t) = utc_from_unix(unix_secs);
    let (la, ns) = fmt_lat(p.lat);
    let (lo, ew) = fmt_lon(p.lon);
    sentence(&format!("GPGLL,{la},{ns},{lo},{ew},{},A,A", fmt_time(t)))
}

/// HDG sentence (heading, MP layout).
pub fn hdg(p: &NmeaPosition) -> String {
    sentence(&format!("GPHDG,{:.1},0,E,0,E", p.heading))
}

/// The set MP's NMEA output writes each cycle (GGA, GLL, HDG) plus RMC and VTG.
pub fn output_burst(p: &NmeaPosition, unix_secs: f64) -> String {
    [
        gga(p, unix_secs),
        rmc(p, unix_secs),
        vtg(p),
        gll(p, unix_secs),
        hdg(p),
    ]
    .concat()
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn parse_gga_rmc_vtg() {
        let s = parse("$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47").unwrap();
        let NmeaSentence::Gga(g) = s else { panic!() };
        assert!((g.lat - 48.1173).abs() < 1e-6 && (g.lon - 11.516_666_6).abs() < 1e-6);
        assert_eq!((g.quality, g.satellites), (1, 8));
        assert_eq!(g.alt_msl, Some(545.4));
        assert_eq!(g.time.unwrap().hour, 12);
        let s =
            parse("$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*6A").unwrap();
        let NmeaSentence::Rmc(r) = s else { panic!() };
        assert!(r.valid && (r.speed - 22.4 * KNOT_MS).abs() < 1e-9);
        assert_eq!(
            r.date,
            Some(NmeaDate {
                year: 1994,
                month: 3,
                day: 23
            })
        );
        let s = parse(&sentence("GNVTG,054.7,T,034.4,M,005.5,N,010.2,K")).unwrap();
        let NmeaSentence::Vtg(v) = s else { panic!() };
        assert!((v.speed - 10.2 / 3.6).abs() < 1e-9 && v.course_true == Some(54.7));
        assert_eq!(
            parse("$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*48"),
            Err(NmeaError::Checksum)
        );
        assert_eq!(parse("hello"), Err(NmeaError::Format));
        assert!(matches!(
            parse(&sentence("GPGSV,1,1,00")),
            Ok(NmeaSentence::Other(_))
        ));
        // no fix GGA with empty position parses
        assert!(matches!(
            parse(&sentence("GPGGA,,,,,,0,00,,,M,,M,,")),
            Ok(NmeaSentence::Gga(Gga { quality: 0, .. }))
        ));
        assert!(
            parse(&sentence(
                "GPGGA,1,4807.038,N,01131.000,X,1,08,0.9,545.4,M,46.9,M,,"
            ))
            .is_err()
        );
    }

    #[test]
    fn reader_and_fix() {
        let mut r = NmeaReader::new();
        let mut data =
            sentence("GPGGA,123519,3521.000,S,14909.000,E,1,10,0.8,600.0,M,0.0,M,,").into_bytes();
        data.extend_from_slice(b"$GPGGA,bad*00\r\n");
        data.extend_from_slice(
            sentence("GPRMC,123519,A,3521.000,S,14909.000,E,010.0,090.0,010124,,,A").as_bytes(),
        );
        let out = r.push(&data[..10]);
        assert!(out.is_empty());
        let out = r.push(&data[10..]);
        assert_eq!(out.len(), 2);
        assert_eq!(r.bad_checksums, 1);
        let f = r.fix().unwrap();
        assert!((f.lat + 35.35).abs() < 1e-9 && (f.lon - 149.15).abs() < 1e-9);
        assert_eq!(f.course, Some(90.0));
        assert!((f.speed.unwrap() - 10.0 * KNOT_MS).abs() < 1e-9);
        assert!(NmeaReader::new().fix().is_none());
    }

    #[test]
    fn utc_conversion() {
        let (d, t) = utc_from_unix(1_704_164_645.5); // 2024-01-02 03:04:05.5
        assert_eq!(
            d,
            NmeaDate {
                year: 2024,
                month: 1,
                day: 2
            }
        );
        assert_eq!((t.hour, t.minute), (3, 4));
        assert!((t.second - 5.5).abs() < 1e-6);
        assert_eq!(
            utc_from_unix(f64::NAN).0,
            NmeaDate {
                year: 1970,
                month: 1,
                day: 1
            }
        );
    }

    #[test]
    fn output_roundtrips_through_parser() {
        let p = NmeaPosition {
            lat: -35.363_261,
            lon: 149.165_237,
            alt_msl: 584.5,
            ground_speed: 5.0,
            course: 270.0,
            heading: 271.0,
            fix: true,
            satellites: 12,
            hdop: 0.7,
        };
        let mut r = NmeaReader::new();
        let out = r.push(output_burst(&p, 1_704_164_645.0).as_bytes());
        assert_eq!(out.len(), 5);
        let f = r.fix().unwrap();
        assert!((f.lat - p.lat).abs() < 1e-6 && (f.lon - p.lon).abs() < 1e-6);
        assert_eq!(f.alt_msl, Some(584.5));
        assert!((f.speed.unwrap() - 5.0).abs() < 0.01);
        assert!(gga(&p, 0.0).starts_with("$GPGGA,000000.000,3521.79566,S,14909.91422,E,1,12,"));
        let mut st = VehicleState::new(1, 1);
        assert!(NmeaPosition::from_state(&st).is_none());
        st.position = Some(crate::state::GlobalPosition {
            lat: 1.0,
            lon: 2.0,
            alt_msl: 3.0,
            ..Default::default()
        });
        st.gps[0].fix_type = 3;
        let q = NmeaPosition::from_state(&st).unwrap();
        assert!(q.fix && q.lat == 1.0);
        assert!(hdg(&q).starts_with("$GPHDG,0.0"));
    }

    proptest! {
        #[test]
        fn parse_never_panics(s in "\\PC*") {
            let _ = parse(&s);
            let mut r = NmeaReader::new();
            let _ = r.push(s.as_bytes());
        }

        #[test]
        fn parse_never_panics_structured(body in "(GP|GN)(GGA|RMC|VTG),[0-9.,NSEWAVMK]{0,80}") {
            let _ = parse(&sentence(&body));
        }
    }
}
