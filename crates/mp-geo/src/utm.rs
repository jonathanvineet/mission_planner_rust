//! UTM and MGRS conversions on WGS84 using Krüger's 6th-order series (Karney 2011),
//! accurate to well under a millimetre within a zone and usable several degrees outside it.
//! Handles southern hemisphere false northing and the Norway / Svalbard zone exceptions.

use crate::types::{Lla, WGS84_A, WGS84_F};
use std::fmt;
use thiserror::Error;

const K0: f64 = 0.9996;
const FALSE_EASTING: f64 = 500_000.0;
const FALSE_NORTHING_SOUTH: f64 = 10_000_000.0;
const BANDS: &[u8] = b"CDEFGHJKLMNPQRSTUVWXX";

#[derive(Debug, Error, Clone, PartialEq)]
pub enum UtmError {
    #[error("latitude {0} outside UTM range (-80..84)")]
    LatitudeOutOfRange(f64),
    #[error("invalid coordinate value")]
    NotFinite,
    #[error("invalid UTM zone {0}")]
    BadZone(i64),
    #[error("cannot parse coordinate: {0}")]
    Parse(String),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Hemisphere {
    North,
    South,
}

/// A UTM coordinate.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Utm {
    pub zone: u8,
    pub hemisphere: Hemisphere,
    pub easting: f64,
    pub northing: f64,
}

impl fmt::Display for Utm {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let h = match self.hemisphere {
            Hemisphere::North => 'N',
            Hemisphere::South => 'S',
        };
        write!(
            f,
            "{}{} {:.0} {:.0}",
            self.zone, h, self.easting, self.northing
        )
    }
}

/// Latitude band letter (C..X) or `None` outside -80..84.
pub fn utm_band(lat: f64) -> Option<char> {
    if !(-80.0..=84.0).contains(&lat) {
        return None;
    }
    let idx = (((lat + 80.0) / 8.0).floor() as usize).min(BANDS.len() - 1);
    BANDS.get(idx).map(|b| *b as char)
}

/// UTM zone number (1..=60) for a position, including the Norway and Svalbard exceptions.
pub fn utm_zone(lat: f64, lon: f64) -> u8 {
    let lon = crate::types::wrap_180(lon);
    let lon = if lon >= 180.0 { -180.0 } else { lon };
    let mut zone = (((lon + 180.0) / 6.0).floor() as i64 + 1).clamp(1, 60) as u8;
    if (56.0..64.0).contains(&lat) && (3.0..12.0).contains(&lon) {
        zone = 32;
    }
    if (72.0..=84.0).contains(&lat) && (0.0..42.0).contains(&lon) {
        zone = if lon < 9.0 {
            31
        } else if lon < 21.0 {
            33
        } else if lon < 33.0 {
            35
        } else {
            37
        };
    }
    zone
}

/// Central meridian (degrees) of a UTM zone.
pub fn central_meridian(zone: u8) -> f64 {
    (zone as f64 - 1.0) * 6.0 - 180.0 + 3.0
}

struct Series {
    a_big: f64,
    alpha: [f64; 6],
    beta: [f64; 6],
    e: f64,
}

fn series() -> Series {
    let f = WGS84_F;
    let e = (f * (2.0 - f)).sqrt();
    let n = f / (2.0 - f);
    let n2 = n * n;
    let n3 = n2 * n;
    let n4 = n3 * n;
    let n5 = n4 * n;
    let n6 = n5 * n;
    let a_big = WGS84_A / (1.0 + n) * (1.0 + n2 / 4.0 + n4 / 64.0 + n6 / 256.0);
    let alpha = [
        n / 2.0 - 2.0 / 3.0 * n2 + 5.0 / 16.0 * n3 + 41.0 / 180.0 * n4 - 127.0 / 288.0 * n5
            + 7891.0 / 37800.0 * n6,
        13.0 / 48.0 * n2 - 3.0 / 5.0 * n3 + 557.0 / 1440.0 * n4 + 281.0 / 630.0 * n5
            - 1983433.0 / 1935360.0 * n6,
        61.0 / 240.0 * n3 - 103.0 / 140.0 * n4 + 15061.0 / 26880.0 * n5 + 167603.0 / 181440.0 * n6,
        49561.0 / 161280.0 * n4 - 179.0 / 168.0 * n5 + 6601661.0 / 7257600.0 * n6,
        34729.0 / 80640.0 * n5 - 3418889.0 / 1995840.0 * n6,
        212378941.0 / 319334400.0 * n6,
    ];
    let beta = [
        n / 2.0 - 2.0 / 3.0 * n2 + 37.0 / 96.0 * n3 - 1.0 / 360.0 * n4 - 81.0 / 512.0 * n5
            + 96199.0 / 604800.0 * n6,
        1.0 / 48.0 * n2 + 1.0 / 15.0 * n3 - 437.0 / 1440.0 * n4 + 46.0 / 105.0 * n5
            - 1118711.0 / 3870720.0 * n6,
        17.0 / 480.0 * n3 - 37.0 / 840.0 * n4 - 209.0 / 4480.0 * n5 + 5569.0 / 90720.0 * n6,
        4397.0 / 161280.0 * n4 - 11.0 / 504.0 * n5 - 830251.0 / 7257600.0 * n6,
        4583.0 / 161280.0 * n5 - 108847.0 / 3991680.0 * n6,
        20648693.0 / 638668800.0 * n6,
    ];
    Series {
        a_big,
        alpha,
        beta,
        e,
    }
}

/// Convert to UTM in the standard zone for the position (with Norway/Svalbard exceptions).
pub fn lla_to_utm(p: Lla) -> Result<Utm, UtmError> {
    if !p.lat.is_finite() || !p.lon.is_finite() {
        return Err(UtmError::NotFinite);
    }
    if !(-80.0..=84.0).contains(&p.lat) {
        return Err(UtmError::LatitudeOutOfRange(p.lat));
    }
    let zone = utm_zone(p.lat, p.lon);
    let hemi = if p.lat >= 0.0 {
        Hemisphere::North
    } else {
        Hemisphere::South
    };
    lla_to_utm_zone(p, zone, hemi)
}

/// Convert to UTM forcing a zone and hemisphere (useful to keep a whole polygon in one zone,
/// as Mission Planner's grid does). The -80..84 latitude limit is not enforced here.
pub fn lla_to_utm_zone(p: Lla, zone: u8, hemisphere: Hemisphere) -> Result<Utm, UtmError> {
    if !p.lat.is_finite() || !p.lon.is_finite() {
        return Err(UtmError::NotFinite);
    }
    if !(1..=60).contains(&zone) {
        return Err(UtmError::BadZone(zone as i64));
    }
    if p.lat.abs() >= 90.0 {
        return Err(UtmError::LatitudeOutOfRange(p.lat));
    }
    let s = series();
    let phi = p.lat.to_radians();
    let lambda = crate::types::wrap_180(p.lon - central_meridian(zone)).to_radians();
    let (sl, cl) = lambda.sin_cos();
    let tau = phi.tan();
    let sigma = (s.e * (s.e * tau / (1.0 + tau * tau).sqrt()).atanh()).sinh();
    let tau_p = tau * (1.0 + sigma * sigma).sqrt() - sigma * (1.0 + tau * tau).sqrt();
    let xi_p = tau_p.atan2(cl);
    let eta_p = (sl / (tau_p * tau_p + cl * cl).sqrt()).asinh();
    let mut xi = xi_p;
    let mut eta = eta_p;
    for (j, a) in s.alpha.iter().enumerate() {
        let k = 2.0 * (j as f64 + 1.0);
        xi += a * (k * xi_p).sin() * (k * eta_p).cosh();
        eta += a * (k * xi_p).cos() * (k * eta_p).sinh();
    }
    let x = K0 * s.a_big * eta + FALSE_EASTING;
    let mut y = K0 * s.a_big * xi;
    if hemisphere == Hemisphere::South {
        y += FALSE_NORTHING_SOUTH;
    }
    if !x.is_finite() || !y.is_finite() {
        return Err(UtmError::NotFinite);
    }
    Ok(Utm {
        zone,
        hemisphere,
        easting: x,
        northing: y,
    })
}

/// Convert UTM back to geodetic (altitude 0).
pub fn utm_to_lla(u: &Utm) -> Result<Lla, UtmError> {
    if !(1..=60).contains(&u.zone) {
        return Err(UtmError::BadZone(u.zone as i64));
    }
    if !u.easting.is_finite() || !u.northing.is_finite() {
        return Err(UtmError::NotFinite);
    }
    let s = series();
    let x = u.easting - FALSE_EASTING;
    let y = if u.hemisphere == Hemisphere::South {
        u.northing - FALSE_NORTHING_SOUTH
    } else {
        u.northing
    };
    let eta = x / (K0 * s.a_big);
    let xi = y / (K0 * s.a_big);
    let mut xi_p = xi;
    let mut eta_p = eta;
    for (j, b) in s.beta.iter().enumerate() {
        let k = 2.0 * (j as f64 + 1.0);
        xi_p -= b * (k * xi).sin() * (k * eta).cosh();
        eta_p -= b * (k * xi).cos() * (k * eta).sinh();
    }
    let sinh_eta = eta_p.sinh();
    let (sin_xi, cos_xi) = xi_p.sin_cos();
    let tau_p = sin_xi / (sinh_eta * sinh_eta + cos_xi * cos_xi).sqrt();
    let e2 = s.e * s.e;
    let mut tau = tau_p;
    for _ in 0..20 {
        let sigma = (s.e * (s.e * tau / (1.0 + tau * tau).sqrt()).atanh()).sinh();
        let tau_i = tau * (1.0 + sigma * sigma).sqrt() - sigma * (1.0 + tau * tau).sqrt();
        let d = (tau_p - tau_i) / (1.0 + tau_i * tau_i).sqrt() * (1.0 + (1.0 - e2) * tau * tau)
            / ((1.0 - e2) * (1.0 + tau * tau).sqrt());
        tau += d;
        if !tau.is_finite() {
            return Err(UtmError::NotFinite);
        }
        if d.abs() < 1e-12 {
            break;
        }
    }
    let lat = tau.atan().to_degrees();
    let lambda = sinh_eta.atan2(cos_xi).to_degrees();
    Ok(Lla::new(
        lat,
        crate::types::wrap_180(central_meridian(u.zone) + lambda),
        0.0,
    ))
}

/// Parse "31N 448251.8 5411932.7" / "31 N 448251 5411932" / "56H 334368 6250948"
/// (a latitude band letter is accepted: C..M = south, N..X = north).
pub fn parse_utm(s: &str) -> Result<Utm, UtmError> {
    let err = || UtmError::Parse(s.to_string());
    let compact: String = s.split_whitespace().collect::<Vec<_>>().join(" ");
    let digits: String = compact.chars().take_while(|c| c.is_ascii_digit()).collect();
    if digits.is_empty() || digits.len() > 2 {
        return Err(err());
    }
    let zone: i64 = digits.parse().map_err(|_| err())?;
    if !(1..=60).contains(&zone) {
        return Err(UtmError::BadZone(zone));
    }
    let rest = compact.get(digits.len()..).ok_or_else(err)?.trim_start();
    let mut chars = rest.chars();
    let letter = chars.next().ok_or_else(err)?.to_ascii_uppercase();
    let hemisphere = match letter {
        'N'..='X' => Hemisphere::North,
        'C'..='M' => Hemisphere::South,
        _ => return Err(err()),
    };
    let nums: Vec<f64> = chars
        .as_str()
        .split_whitespace()
        .map(|t| t.parse::<f64>())
        .collect::<Result<_, _>>()
        .map_err(|_| err())?;
    match nums.as_slice() {
        [e, n] if e.is_finite() && n.is_finite() => Ok(Utm {
            zone: zone as u8,
            hemisphere,
            easting: *e,
            northing: *n,
        }),
        _ => Err(err()),
    }
}

// ------------------------------------------------------------------------------ MGRS

const SET_COLS: [&[u8]; 3] = [b"ABCDEFGH", b"JKLMNPQR", b"STUVWXYZ"];
const ROWS: &[u8] = b"ABCDEFGHJKLMNPQRSTUV";

/// An MGRS reference.
#[derive(Debug, Clone, PartialEq)]
pub struct Mgrs {
    pub zone: u8,
    pub band: char,
    pub col: char,
    pub row: char,
    /// Easting within the 100 km square (m).
    pub easting: f64,
    /// Northing within the 100 km square (m).
    pub northing: f64,
}

impl Mgrs {
    /// Format with the given number of digits per axis (0..=5; 5 = 1 m), truncating as MGRS requires.
    pub fn format(&self, digits: usize) -> String {
        let d = digits.min(5);
        if d == 0 {
            return format!("{}{}{}{}", self.zone, self.band, self.col, self.row);
        }
        let div = 10f64.powi(5 - d as i32);
        let e = (self.easting / div).floor() as u64;
        let n = (self.northing / div).floor() as u64;
        format!(
            "{}{} {}{} {:0w$} {:0w$}",
            self.zone,
            self.band,
            self.col,
            self.row,
            e,
            n,
            w = d
        )
    }
}

impl fmt::Display for Mgrs {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.format(5))
    }
}

/// Geodetic → MGRS.
pub fn lla_to_mgrs(p: Lla) -> Result<Mgrs, UtmError> {
    let u = lla_to_utm(p)?;
    let band = utm_band(p.lat).ok_or(UtmError::LatitudeOutOfRange(p.lat))?;
    let set = SET_COLS[((u.zone as usize) - 1) % 3];
    let col_idx = ((u.easting / 100_000.0).floor() as i64 - 1).clamp(0, 7) as usize;
    let row_off = if u.zone % 2 == 0 { 5 } else { 0 };
    let row_idx = ((u.northing / 100_000.0).floor() as i64 + row_off).rem_euclid(20) as usize;
    let col = *set.get(col_idx).ok_or(UtmError::NotFinite)? as char;
    let row = *ROWS.get(row_idx).ok_or(UtmError::NotFinite)? as char;
    Ok(Mgrs {
        zone: u.zone,
        band,
        col,
        row,
        easting: u.easting.rem_euclid(100_000.0),
        northing: u.northing.rem_euclid(100_000.0),
    })
}

/// Convert an MGRS reference to UTM (the south-west corner of the referenced cell).
pub fn mgrs_to_utm(m: &Mgrs) -> Result<Utm, UtmError> {
    let bad = || UtmError::Parse(format!("{m:?}"));
    if !(1..=60).contains(&m.zone) {
        return Err(UtmError::BadZone(m.zone as i64));
    }
    if !m.easting.is_finite() || !m.northing.is_finite() {
        return Err(UtmError::NotFinite);
    }
    let band_u = m.band.to_ascii_uppercase();
    let band_idx = BANDS
        .iter()
        .position(|b| *b as char == band_u)
        .ok_or_else(bad)?;
    let set = SET_COLS[((m.zone as usize) - 1) % 3];
    let col_idx = set
        .iter()
        .position(|c| *c as char == m.col.to_ascii_uppercase())
        .ok_or_else(bad)?;
    let row_idx = ROWS
        .iter()
        .position(|c| *c as char == m.row.to_ascii_uppercase())
        .ok_or_else(bad)? as i64;
    let row_off = if m.zone % 2 == 0 { 5 } else { 0 };
    let e100k = (col_idx as f64 + 1.0) * 100_000.0;
    let n100k = (row_idx - row_off).rem_euclid(20) as f64 * 100_000.0;
    let hemisphere = if band_u >= 'N' {
        Hemisphere::North
    } else {
        Hemisphere::South
    };
    let band_lat = (-80.0 + 8.0 * band_idx as f64).min(72.0);
    let nb = lla_to_utm_zone(
        Lla::new(band_lat, central_meridian(m.zone), 0.0),
        m.zone,
        hemisphere,
    )?
    .northing;
    // a few metres of slack: the band edge at the zone edge can lie slightly south of the CM value
    let n_band = (nb / 100_000.0).floor() * 100_000.0 - 100_000.0;
    let mut n2m = 0.0;
    while n2m + n100k + m.northing < n_band {
        n2m += 2_000_000.0;
    }
    Ok(Utm {
        zone: m.zone,
        hemisphere,
        easting: e100k + m.easting,
        northing: n2m + n100k + m.northing,
    })
}

/// MGRS → geodetic.
pub fn mgrs_to_lla(m: &Mgrs) -> Result<Lla, UtmError> {
    utm_to_lla(&mgrs_to_utm(m)?)
}

/// Parse an MGRS string such as "31U DQ 48251 11932", "31UDQ4825111932" or "4QFJ12345678".
pub fn parse_mgrs(s: &str) -> Result<Mgrs, UtmError> {
    let err = || UtmError::Parse(s.to_string());
    let c: Vec<char> = s
        .chars()
        .filter(|c| !c.is_whitespace())
        .map(|c| c.to_ascii_uppercase())
        .collect();
    let nz = c.iter().take_while(|c| c.is_ascii_digit()).count();
    if nz == 0 || nz > 2 {
        return Err(err());
    }
    let zone: u8 = c[..nz]
        .iter()
        .collect::<String>()
        .parse()
        .map_err(|_| err())?;
    let rest = &c[nz..];
    if rest.len() < 3 {
        return Err(err());
    }
    let (band, col, row) = (rest[0], rest[1], rest[2]);
    if !band.is_ascii_alphabetic() || !col.is_ascii_alphabetic() || !row.is_ascii_alphabetic() {
        return Err(err());
    }
    let digits: String = rest[3..].iter().collect();
    if digits.len() % 2 != 0 || digits.len() > 10 || !digits.chars().all(|c| c.is_ascii_digit()) {
        return Err(err());
    }
    let half = digits.len() / 2;
    let scale = 10f64.powi(5 - half as i32);
    let (e, n) = if half == 0 {
        (0.0, 0.0)
    } else {
        (
            digits[..half].parse::<f64>().map_err(|_| err())? * scale,
            digits[half..].parse::<f64>().map_err(|_| err())? * scale,
        )
    };
    let m = Mgrs {
        zone,
        band,
        col,
        row,
        easting: e,
        northing: n,
    };
    mgrs_to_utm(&m)?;
    Ok(m)
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_abs_diff_eq;
    use proptest::prelude::*;

    #[test]
    fn zones_and_bands() {
        assert_eq!(utm_zone(0.0, 0.0), 31);
        assert_eq!(utm_zone(0.0, -180.0), 1);
        assert_eq!(utm_zone(0.0, 180.0), 1);
        assert_eq!(utm_zone(0.0, 179.9), 60);
        assert_eq!(utm_zone(60.0, 5.0), 32); // Norway
        assert_eq!(utm_zone(60.0, 2.0), 31);
        assert_eq!(utm_zone(78.0, 8.0), 31); // Svalbard
        assert_eq!(utm_zone(78.0, 10.0), 33);
        assert_eq!(utm_zone(78.0, 25.0), 35);
        assert_eq!(utm_zone(78.0, 40.0), 37);
        assert_eq!(utm_band(0.0), Some('N'));
        assert_eq!(utm_band(-80.0), Some('C'));
        assert_eq!(utm_band(83.0), Some('X'));
        assert_eq!(utm_band(84.0), Some('X'));
        assert_eq!(utm_band(-33.9), Some('H'));
        assert_eq!(utm_band(85.0), None);
        assert_eq!(central_meridian(31), 3.0);
    }

    #[test]
    fn utm_reference_points() {
        // GeographicLib: 0N 0E -> 31N 166021.443081 0
        let u = lla_to_utm(Lla::new(0.0, 0.0, 0.0)).unwrap();
        assert_eq!(u.zone, 31);
        assert_abs_diff_eq!(u.easting, 166_021.443_081, epsilon = 1e-4);
        assert_abs_diff_eq!(u.northing, 0.0, epsilon = 1e-6);
        let u = lla_to_utm(Lla::new(0.0, 3.0, 0.0)).unwrap();
        assert_abs_diff_eq!(u.easting, 500_000.0, epsilon = 1e-6);
        // Eiffel tower (movable-type.co.uk): 31 N 448251.795 5411932.678
        let u = lla_to_utm(Lla::new(48.8582, 2.2945, 0.0)).unwrap();
        assert_abs_diff_eq!(u.easting, 448_251.795, epsilon = 0.002);
        assert_abs_diff_eq!(u.northing, 5_411_932.678, epsilon = 0.002);
        assert_eq!(u.to_string(), "31N 448252 5411933");
        // Southern hemisphere: false northing applied (equator at 10 000 km), zone 56 for Sydney
        let u = lla_to_utm(Lla::new(-33.8568, 151.2153, 0.0)).unwrap();
        assert_eq!(u.zone, 56);
        assert_eq!(u.hemisphere, Hemisphere::South);
        assert!(u.easting > 330_000.0 && u.easting < 340_000.0);
        let mirror =
            lla_to_utm_zone(Lla::new(33.8568, 151.2153, 0.0), 56, Hemisphere::North).unwrap();
        assert_abs_diff_eq!(u.northing, 10_000_000.0 - mirror.northing, epsilon = 1e-6);
        assert_abs_diff_eq!(u.easting, mirror.easting, epsilon = 1e-6);
        let back = utm_to_lla(&u).unwrap();
        assert_abs_diff_eq!(back.lat, -33.8568, epsilon = 1e-9);
        assert_abs_diff_eq!(back.lon, 151.2153, epsilon = 1e-9);
        assert!(lla_to_utm(Lla::new(85.0, 0.0, 0.0)).is_err());
        assert!(lla_to_utm(Lla::new(f64::NAN, 0.0, 0.0)).is_err());
        assert!(lla_to_utm_zone(Lla::new(0.0, 0.0, 0.0), 0, Hemisphere::North).is_err());
        assert!(lla_to_utm_zone(Lla::new(90.0, 0.0, 0.0), 1, Hemisphere::North).is_err());
        assert!(
            utm_to_lla(&Utm {
                zone: 61,
                hemisphere: Hemisphere::North,
                easting: 0.0,
                northing: 0.0
            })
            .is_err()
        );
        assert!(
            utm_to_lla(&Utm {
                zone: 1,
                hemisphere: Hemisphere::North,
                easting: f64::NAN,
                northing: 0.0
            })
            .is_err()
        );
        let u = lla_to_utm_zone(Lla::new(10.0, 10.0, 0.0), 31, Hemisphere::North).unwrap();
        let b = utm_to_lla(&u).unwrap();
        assert_abs_diff_eq!(b.lon, 10.0, epsilon = 1e-9);
    }

    #[test]
    fn utm_parse() {
        let u = parse_utm("31N 448251.8 5411932.7").unwrap();
        assert_eq!(u.zone, 31);
        assert_eq!(u.hemisphere, Hemisphere::North);
        assert_eq!(
            parse_utm("56 H 334873 6252266").unwrap().hemisphere,
            Hemisphere::South
        );
        assert!(parse_utm("99N 1 2").is_err());
        assert!(parse_utm("31N 1").is_err());
        assert!(parse_utm("").is_err());
        assert!(parse_utm("31Z 1 2").is_err());
        assert!(parse_utm("31N x y").is_err());
    }

    #[test]
    fn mgrs_reference_points() {
        let m = lla_to_mgrs(Lla::new(0.0, 0.0, 0.0)).unwrap();
        assert_eq!(m.to_string(), "31N AA 66021 00000");
        let m = lla_to_mgrs(Lla::new(48.8582, 2.2945, 0.0)).unwrap();
        assert_eq!(m.to_string(), "31U DQ 48251 11932");
        assert_eq!(m.format(3), "31U DQ 482 119");
        assert_eq!(m.format(0), "31UDQ");
        let p = parse_mgrs("31U DQ 48251 11932").unwrap();
        let ll = mgrs_to_lla(&p).unwrap();
        assert_abs_diff_eq!(ll.lat, 48.8582, epsilon = 2e-5);
        assert_abs_diff_eq!(ll.lon, 2.2945, epsilon = 2e-5);
        assert_eq!(parse_mgrs("31uDq4825111932").unwrap().col, 'D');
        let p = parse_mgrs("31NAA").unwrap();
        assert_eq!(mgrs_to_utm(&p).unwrap().easting, 100_000.0);
        assert!(parse_mgrs("31UDQ123").is_err());
        assert!(parse_mgrs("UDQ").is_err());
        assert!(parse_mgrs("31UIQ1234").is_err());
        assert!(parse_mgrs("31U").is_err());
        assert!(parse_mgrs("123UDQ").is_err());
        let m = lla_to_mgrs(Lla::new(-33.8568, 151.2153, 0.0)).unwrap();
        assert_eq!(&m.to_string()[..6], "56H LH");
        let u = mgrs_to_utm(&m).unwrap();
        assert_eq!(u.hemisphere, Hemisphere::South);
        assert_abs_diff_eq!(
            u.northing,
            lla_to_utm(Lla::new(-33.8568, 151.2153, 0.0))
                .unwrap()
                .northing,
            epsilon = 1e-6
        );
        assert!(lla_to_mgrs(Lla::new(-85.0, 0.0, 0.0)).is_err());
    }

    proptest! {
        #[test]
        fn utm_roundtrip(lat in -79.9f64..83.9, lon in -179.99f64..179.99) {
            let u = lla_to_utm(Lla::new(lat, lon, 0.0)).unwrap();
            let p = utm_to_lla(&u).unwrap();
            prop_assert!((p.lat - lat).abs() < 1e-8, "{} {}", p.lat, lat);
            prop_assert!((p.lon - lon).abs() < 1e-8);
        }

        #[test]
        fn mgrs_roundtrip(lat in -79.9f64..83.9, lon in -179.99f64..179.99) {
            let p = Lla::new(lat, lon, 0.0);
            let m = lla_to_mgrs(p).unwrap();
            let parsed = parse_mgrs(&m.to_string()).unwrap();
            let u1 = lla_to_utm(p).unwrap();
            let u2 = mgrs_to_utm(&parsed).unwrap();
            prop_assert_eq!(u1.zone, u2.zone);
            prop_assert!((u1.northing - u2.northing).abs() < 1.5, "{} {} {}", u1.northing, u2.northing, m);
            prop_assert!((u1.easting - u2.easting).abs() < 1.5);
        }

        #[test]
        fn parse_never_panics(s in "\\PC{0,30}") {
            let _ = parse_mgrs(&s);
            let _ = parse_utm(&s);
        }
    }
}
