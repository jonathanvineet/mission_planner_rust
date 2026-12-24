//! Private geodesy helpers (flat-earth around an origin is plenty for simulation ranges of a few km).

use nalgebra::Vector3;
use serde::{Deserialize, Serialize};

/// WGS84 equatorial radius (m).
pub const EARTH_RADIUS_M: f64 = 6_378_137.0;
/// Standard gravity (m/s²).
pub const GRAVITY: f64 = 9.80665;

/// Geodetic position: degrees, metres above mean sea level.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct Lla {
    pub lat: f64,
    pub lon: f64,
    pub alt: f64,
}

impl Lla {
    pub const fn new(lat: f64, lon: f64, alt: f64) -> Self {
        Self { lat, lon, alt }
    }

    /// NED offset of `p` from `self` (flat earth).
    pub fn ned_to(&self, p: &Lla) -> Vector3<f64> {
        let dlat = (p.lat - self.lat).to_radians();
        let dlon = (p.lon - self.lon).to_radians();
        Vector3::new(
            dlat * EARTH_RADIUS_M,
            dlon * EARTH_RADIUS_M * self.lat.to_radians().cos(),
            self.alt - p.alt,
        )
    }

    /// Position at NED offset `ned` from `self`.
    pub fn offset(&self, ned: &Vector3<f64>) -> Lla {
        let lat = self.lat + (ned.x / EARTH_RADIUS_M).to_degrees();
        let c = self.lat.to_radians().cos().max(1e-9);
        let lon = self.lon + (ned.y / (EARTH_RADIUS_M * c)).to_degrees();
        Lla {
            lat,
            lon,
            alt: self.alt - ned.z,
        }
    }

    /// Latitude / longitude as MAVLink 1e7 integers.
    pub fn lat_e7(&self) -> i32 {
        deg_to_e7(self.lat)
    }
    pub fn lon_e7(&self) -> i32 {
        deg_to_e7(self.lon)
    }
}

/// Degrees → 1e7 integer, saturating.
pub fn deg_to_e7(d: f64) -> i32 {
    let v = (d * 1e7).round();
    if v.is_nan() {
        0
    } else {
        v.clamp(f64::from(i32::MIN), f64::from(i32::MAX)) as i32
    }
}

/// 1e7 integer → degrees.
pub fn e7_to_deg(v: i32) -> f64 {
    f64::from(v) / 1e7
}

/// Wrap to (-pi, pi].
pub fn wrap_pi(a: f64) -> f64 {
    if !a.is_finite() {
        return 0.0;
    }
    let mut x = a % std::f64::consts::TAU;
    if x <= -std::f64::consts::PI {
        x += std::f64::consts::TAU;
    } else if x > std::f64::consts::PI {
        x -= std::f64::consts::TAU;
    }
    x
}

/// Wrap to [0, 2pi).
pub fn wrap_2pi(a: f64) -> f64 {
    if !a.is_finite() {
        return 0.0;
    }
    a.rem_euclid(std::f64::consts::TAU)
}

/// Saturating float → integer helpers for MAVLink fields.
pub fn sat_i16(v: f64) -> i16 {
    if v.is_nan() {
        0
    } else {
        v.round().clamp(f64::from(i16::MIN), f64::from(i16::MAX)) as i16
    }
}
pub fn sat_u16(v: f64) -> u16 {
    if v.is_nan() {
        0
    } else {
        v.round().clamp(0.0, f64::from(u16::MAX)) as u16
    }
}
pub fn sat_i32(v: f64) -> i32 {
    if v.is_nan() {
        0
    } else {
        v.round().clamp(f64::from(i32::MIN), f64::from(i32::MAX)) as i32
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;

    #[test]
    fn roundtrip_offsets() {
        let o = Lla::new(-35.363261, 149.165230, 584.0);
        let n = Vector3::new(100.0, -50.0, -20.0);
        let p = o.offset(&n);
        let back = o.ned_to(&p);
        assert_relative_eq!(back.x, n.x, epsilon = 1e-6);
        assert_relative_eq!(back.y, n.y, epsilon = 1e-6);
        assert_relative_eq!(back.z, n.z, epsilon = 1e-9);
        assert_relative_eq!(p.alt, 604.0);
        assert_eq!(o.lat_e7(), -353632610);
        assert_eq!(o.lon_e7(), 1491652300);
    }

    #[test]
    fn conversions() {
        assert_eq!(deg_to_e7(f64::NAN), 0);
        assert_eq!(deg_to_e7(1e9), i32::MAX);
        assert_relative_eq!(e7_to_deg(10_000_000), 1.0);
        assert_relative_eq!(wrap_pi(4.0), 4.0 - std::f64::consts::TAU, epsilon = 1e-12);
        assert_eq!(wrap_pi(f64::INFINITY), 0.0);
        assert_relative_eq!(wrap_2pi(-1.0), std::f64::consts::TAU - 1.0, epsilon = 1e-12);
        assert_eq!(wrap_2pi(f64::NAN), 0.0);
        assert_eq!(sat_i16(1e9), i16::MAX);
        assert_eq!(sat_u16(-5.0), 0);
        assert_eq!(sat_i32(f64::NAN), 0);
        assert_eq!(sat_i16(f64::NAN), 0);
        assert_eq!(sat_u16(f64::NAN), 0);
    }
}
