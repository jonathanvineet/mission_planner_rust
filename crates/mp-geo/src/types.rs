//! Core coordinate types. Frames are explicit in the type name so that NED/ENU
//! mix-ups are compile errors rather than silent sign flips.

use serde::{Deserialize, Serialize};

/// WGS84 semi-major axis (m).
pub const WGS84_A: f64 = 6_378_137.0;
/// WGS84 flattening.
pub const WGS84_F: f64 = 1.0 / 298.257_223_563;
/// WGS84 semi-minor axis (m).
pub const WGS84_B: f64 = WGS84_A * (1.0 - WGS84_F);
/// WGS84 first eccentricity squared.
pub const WGS84_E2: f64 = WGS84_F * (2.0 - WGS84_F);
/// Mean earth radius used by Mission Planner's `GetDistance` (m).
pub const EARTH_RADIUS_M: f64 = 6_371_000.0;

/// Geodetic position: latitude/longitude in **degrees** (WGS84), altitude in metres.
/// The altitude datum (AMSL / relative / terrain) is defined by context, see [`crate::mission::AltFrame`].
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
    /// True when lat/lon are finite and within range.
    pub fn is_valid(&self) -> bool {
        self.lat.is_finite()
            && self.lon.is_finite()
            && self.alt.is_finite()
            && (-90.0..=90.0).contains(&self.lat)
            && (-180.0..=180.0).contains(&self.lon)
    }
    /// Same horizontal position with a different altitude.
    pub fn with_alt(self, alt: f64) -> Self {
        Self { alt, ..self }
    }
    pub fn lat_rad(&self) -> f64 {
        self.lat.to_radians()
    }
    pub fn lon_rad(&self) -> f64 {
        self.lon.to_radians()
    }
}

/// Local North-East-Down offset in metres.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct Ned {
    pub n: f64,
    pub e: f64,
    pub d: f64,
}

/// Local East-North-Up offset in metres.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct Enu {
    pub e: f64,
    pub n: f64,
    pub u: f64,
}

/// Earth-centred earth-fixed cartesian position in metres.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct Ecef {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl Ned {
    pub const fn new(n: f64, e: f64, d: f64) -> Self {
        Self { n, e, d }
    }
    /// Euclidean length (m).
    pub fn norm(&self) -> f64 {
        (self.n * self.n + self.e * self.e + self.d * self.d).sqrt()
    }
    /// Horizontal length (m).
    pub fn horizontal(&self) -> f64 {
        self.n.hypot(self.e)
    }
}

impl Enu {
    pub const fn new(e: f64, n: f64, u: f64) -> Self {
        Self { e, n, u }
    }
    /// Euclidean length (m).
    pub fn norm(&self) -> f64 {
        (self.n * self.n + self.e * self.e + self.u * self.u).sqrt()
    }
}

impl Ecef {
    pub const fn new(x: f64, y: f64, z: f64) -> Self {
        Self { x, y, z }
    }
    /// Distance between two ECEF points (m).
    pub fn distance(&self, o: &Ecef) -> f64 {
        ((self.x - o.x).powi(2) + (self.y - o.y).powi(2) + (self.z - o.z).powi(2)).sqrt()
    }
}

impl From<Ned> for Enu {
    fn from(v: Ned) -> Enu {
        Enu {
            e: v.e,
            n: v.n,
            u: -v.d,
        }
    }
}

impl From<Enu> for Ned {
    fn from(v: Enu) -> Ned {
        Ned {
            n: v.n,
            e: v.e,
            d: -v.u,
        }
    }
}

macro_rules! vec_ops {
    ($t:ident, $a:ident, $b:ident, $c:ident) => {
        impl std::ops::Add for $t {
            type Output = $t;
            fn add(self, o: $t) -> $t {
                $t {
                    $a: self.$a + o.$a,
                    $b: self.$b + o.$b,
                    $c: self.$c + o.$c,
                }
            }
        }
        impl std::ops::Sub for $t {
            type Output = $t;
            fn sub(self, o: $t) -> $t {
                $t {
                    $a: self.$a - o.$a,
                    $b: self.$b - o.$b,
                    $c: self.$c - o.$c,
                }
            }
        }
        impl std::ops::Mul<f64> for $t {
            type Output = $t;
            fn mul(self, k: f64) -> $t {
                $t {
                    $a: self.$a * k,
                    $b: self.$b * k,
                    $c: self.$c * k,
                }
            }
        }
        impl std::ops::Neg for $t {
            type Output = $t;
            fn neg(self) -> $t {
                $t {
                    $a: -self.$a,
                    $b: -self.$b,
                    $c: -self.$c,
                }
            }
        }
    };
}
vec_ops!(Ned, n, e, d);
vec_ops!(Enu, e, n, u);
vec_ops!(Ecef, x, y, z);

/// Planar point in metres (local tangent plane / UTM easting-northing).
/// `x` = east, `y` = north.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct Xy {
    pub x: f64,
    pub y: f64,
}

impl Xy {
    pub const fn new(x: f64, y: f64) -> Self {
        Self { x, y }
    }
    pub fn dist(&self, o: &Xy) -> f64 {
        (self.x - o.x).hypot(self.y - o.y)
    }
    /// Move by `dist` metres along compass `bearing_deg` (0 = +y north, 90 = +x east).
    pub fn offset(&self, bearing_deg: f64, dist: f64) -> Xy {
        let b = bearing_deg.to_radians();
        Xy {
            x: self.x + dist * b.sin(),
            y: self.y + dist * b.cos(),
        }
    }
    /// Compass bearing in degrees [0,360) from self to `o`.
    pub fn bearing_to(&self, o: &Xy) -> f64 {
        let b = (o.x - self.x).atan2(o.y - self.y).to_degrees();
        (b + 360.0) % 360.0
    }
}

impl std::ops::Add for Xy {
    type Output = Xy;
    fn add(self, o: Xy) -> Xy {
        Xy::new(self.x + o.x, self.y + o.y)
    }
}
impl std::ops::Sub for Xy {
    type Output = Xy;
    fn sub(self, o: Xy) -> Xy {
        Xy::new(self.x - o.x, self.y - o.y)
    }
}
impl std::ops::Mul<f64> for Xy {
    type Output = Xy;
    fn mul(self, k: f64) -> Xy {
        Xy::new(self.x * k, self.y * k)
    }
}

/// Normalise an angle in degrees to [0, 360).
pub fn wrap_360(deg: f64) -> f64 {
    let r = deg % 360.0;
    if r < 0.0 { r + 360.0 } else { r }
}

/// Normalise an angle in degrees to (-180, 180].
pub fn wrap_180(deg: f64) -> f64 {
    let r = wrap_360(deg);
    if r > 180.0 { r - 360.0 } else { r }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ned_enu_roundtrip() {
        let n = Ned::new(1.0, 2.0, 3.0);
        let e: Enu = n.into();
        assert_eq!(e, Enu::new(2.0, 1.0, -3.0));
        let back: Ned = e.into();
        assert_eq!(back, n);
    }

    #[test]
    fn lla_helpers() {
        let p = Lla::new(10.0, 20.0, 30.0);
        assert!(p.is_valid());
        assert!(!Lla::new(91.0, 0.0, 0.0).is_valid());
        assert!(!Lla::new(f64::NAN, 0.0, 0.0).is_valid());
        assert_eq!(p.with_alt(5.0).alt, 5.0);
        assert!((p.lat_rad() - 10f64.to_radians()).abs() < 1e-15);
        assert!((p.lon_rad() - 20f64.to_radians()).abs() < 1e-15);
    }

    #[test]
    fn vec_ops_and_norms() {
        let a = Ned::new(3.0, 4.0, 0.0);
        assert_eq!(a.norm(), 5.0);
        assert_eq!(a.horizontal(), 5.0);
        assert_eq!((a + a) * 0.5, a);
        assert_eq!(a - a, Ned::default());
        assert_eq!(-a, Ned::new(-3.0, -4.0, 0.0));
        assert_eq!(Enu::new(0.0, 3.0, 4.0).norm(), 5.0);
        assert_eq!(
            Ecef::new(0.0, 0.0, 0.0).distance(&Ecef::new(3.0, 4.0, 0.0)),
            5.0
        );
        let e = Enu::new(1.0, 1.0, 1.0);
        assert_eq!(e + e - e, e);
        assert_eq!(
            -(Ecef::new(1.0, 2.0, 3.0) * 2.0),
            Ecef::new(-2.0, -4.0, -6.0)
        );
    }

    #[test]
    fn xy_ops() {
        let o = Xy::new(0.0, 0.0);
        let p = o.offset(90.0, 10.0);
        assert!((p.x - 10.0).abs() < 1e-9 && p.y.abs() < 1e-9);
        assert!((o.bearing_to(&p) - 90.0).abs() < 1e-9);
        assert!((o.bearing_to(&Xy::new(0.0, -1.0)) - 180.0).abs() < 1e-9);
        assert_eq!(o.dist(&Xy::new(3.0, 4.0)), 5.0);
        assert_eq!(
            Xy::new(1.0, 1.0) + Xy::new(1.0, 1.0) - Xy::new(1.0, 0.0),
            Xy::new(1.0, 2.0)
        );
        assert_eq!(Xy::new(1.0, 2.0) * 2.0, Xy::new(2.0, 4.0));
    }

    #[test]
    fn wraps() {
        assert_eq!(wrap_360(-10.0), 350.0);
        assert_eq!(wrap_360(370.0), 10.0);
        assert_eq!(wrap_180(190.0), -170.0);
        assert_eq!(wrap_180(180.0), 180.0);
        assert_eq!(wrap_180(-180.0), 180.0);
    }
}
