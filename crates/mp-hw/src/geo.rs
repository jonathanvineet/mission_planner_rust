//! Minimal spherical-earth helpers (mp-hw cannot depend on mp-geo). Degrees at the API edge, SI otherwise.

/// Mean earth radius used for great-circle maths (m).
pub const EARTH_RADIUS_M: f64 = 6_371_008.8;

/// A geodetic point: latitude/longitude in degrees, altitude in metres (AMSL unless stated otherwise).
#[derive(Debug, Clone, Copy, PartialEq, Default, serde::Serialize, serde::Deserialize)]
pub struct GeoPoint {
    pub lat: f64,
    pub lon: f64,
    pub alt: f64,
}

impl GeoPoint {
    pub fn new(lat: f64, lon: f64, alt: f64) -> Self {
        Self { lat, lon, alt }
    }

    /// True when all components are finite and lat/lon are within their valid ranges.
    pub fn is_valid(&self) -> bool {
        self.lat.is_finite()
            && self.lon.is_finite()
            && self.alt.is_finite()
            && (-90.0..=90.0).contains(&self.lat)
            && (-180.0..=180.0).contains(&self.lon)
    }
}

/// Great-circle (haversine) ground distance in metres.
pub fn distance_m(a: GeoPoint, b: GeoPoint) -> f64 {
    let (la1, la2) = (a.lat.to_radians(), b.lat.to_radians());
    let dlat = la2 - la1;
    let dlon = (b.lon - a.lon).to_radians();
    let h = (dlat / 2.0).sin().powi(2) + la1.cos() * la2.cos() * (dlon / 2.0).sin().powi(2);
    2.0 * EARTH_RADIUS_M * h.sqrt().min(1.0).asin()
}

/// Initial bearing from `a` to `b`, degrees in [0, 360).
pub fn bearing_deg(a: GeoPoint, b: GeoPoint) -> f64 {
    let (la1, la2) = (a.lat.to_radians(), b.lat.to_radians());
    let dlon = (b.lon - a.lon).to_radians();
    let y = dlon.sin() * la2.cos();
    let x = la1.cos() * la2.sin() - la1.sin() * la2.cos() * dlon.cos();
    wrap_360(y.atan2(x).to_degrees())
}

/// Local flat-earth offset of `p` from `origin`: (north m, east m, up m). Accurate for the tens of km
/// relevant to collision avoidance and antenna tracking.
pub fn offset_neu(origin: GeoPoint, p: GeoPoint) -> (f64, f64, f64) {
    let n = (p.lat - origin.lat).to_radians() * EARTH_RADIUS_M;
    let mut dlon = p.lon - origin.lon;
    if dlon > 180.0 {
        dlon -= 360.0;
    } else if dlon < -180.0 {
        dlon += 360.0;
    }
    let e = dlon.to_radians() * EARTH_RADIUS_M * origin.lat.to_radians().cos();
    (n, e, p.alt - origin.alt)
}

/// Wrap an angle in degrees to [0, 360).
pub fn wrap_360(deg: f64) -> f64 {
    if !deg.is_finite() {
        return 0.0;
    }
    let r = deg.rem_euclid(360.0);
    if r >= 360.0 { 0.0 } else { r }
}

/// Wrap an angle in degrees to (-180, 180].
pub fn wrap_180(deg: f64) -> f64 {
    let r = wrap_360(deg);
    if r > 180.0 { r - 360.0 } else { r }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn distance_and_bearing_known_values() {
        let a = GeoPoint::new(0.0, 0.0, 0.0);
        let b = GeoPoint::new(0.0, 1.0, 0.0);
        let d = distance_m(a, b);
        assert!((d - 111_195.0).abs() < 50.0, "{d}");
        assert!((bearing_deg(a, b) - 90.0).abs() < 1e-6);
        assert!((bearing_deg(b, a) - 270.0).abs() < 1e-6);
        let n = GeoPoint::new(1.0, 0.0, 0.0);
        assert!(bearing_deg(a, n).abs() < 1e-9);
        assert_eq!(distance_m(a, a), 0.0);
    }

    #[test]
    fn offsets_and_wraps() {
        let o = GeoPoint::new(-35.0, 149.0, 100.0);
        let p = GeoPoint::new(-35.001, 149.001, 150.0);
        let (n, e, u) = offset_neu(o, p);
        assert!(n < 0.0 && e > 0.0);
        assert!((u - 50.0).abs() < 1e-9);
        let (_, e2, _) = offset_neu(
            GeoPoint::new(0.0, 179.9, 0.0),
            GeoPoint::new(0.0, -179.9, 0.0),
        );
        assert!(e2 > 0.0 && e2 < 30_000.0);
        let (_, e3, _) = offset_neu(
            GeoPoint::new(0.0, -179.9, 0.0),
            GeoPoint::new(0.0, 179.9, 0.0),
        );
        assert!(e3 < 0.0);
        assert_eq!(wrap_360(-90.0), 270.0);
        assert_eq!(wrap_360(720.0), 0.0);
        assert_eq!(wrap_360(f64::NAN), 0.0);
        assert_eq!(wrap_180(270.0), -90.0);
        assert_eq!(wrap_180(180.0), 180.0);
    }

    #[test]
    fn validity() {
        assert!(GeoPoint::new(10.0, 20.0, 0.0).is_valid());
        assert!(!GeoPoint::new(91.0, 20.0, 0.0).is_valid());
        assert!(!GeoPoint::new(f64::NAN, 20.0, 0.0).is_valid());
    }
}
