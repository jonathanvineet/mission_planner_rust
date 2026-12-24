//! Geodesy: LLA⇄ECEF⇄NED/ENU (exact WGS84 and fast flat-earth), great-circle and
//! ellipsoidal (Vincenty) distances, bearings, destination points, midpoints and
//! cross/along-track distances.
//!
//! All angles in/out of this module are **degrees** at the API edge (lat/lon/bearing) since
//! they describe positions; distances are metres.

use crate::types::{
    EARTH_RADIUS_M, Ecef, Enu, Lla, Ned, WGS84_A, WGS84_B, WGS84_E2, WGS84_F, wrap_360,
};

/// Metres per degree of latitude used by ArduPilot's flat-earth approximation
/// (`LATLON_TO_M` = 0.011131884502145034 m per 1e-7 deg).
pub const FLAT_EARTH_M_PER_DEG: f64 = 111_318.845_021_450_34;

/// Geodetic → ECEF (exact WGS84).
pub fn lla_to_ecef(p: Lla) -> Ecef {
    let (slat, clat) = p.lat_rad().sin_cos();
    let (slon, clon) = p.lon_rad().sin_cos();
    let n = WGS84_A / (1.0 - WGS84_E2 * slat * slat).sqrt();
    Ecef {
        x: (n + p.alt) * clat * clon,
        y: (n + p.alt) * clat * slon,
        z: (n * (1.0 - WGS84_E2) + p.alt) * slat,
    }
}

/// ECEF → geodetic (WGS84). Iterative, stable at the poles; sub-millimetre accurate.
pub fn ecef_to_lla(e: Ecef) -> Lla {
    let p = e.x.hypot(e.y);
    let lon = e.y.atan2(e.x);
    if p < 1e-9 {
        // On the polar axis.
        let lat = if e.z >= 0.0 { 90.0 } else { -90.0 };
        return Lla {
            lat,
            lon: 0.0,
            alt: e.z.abs() - WGS84_B,
        };
    }
    let mut lat = e.z.atan2(p * (1.0 - WGS84_E2));
    for _ in 0..10 {
        let s = lat.sin();
        let n = WGS84_A / (1.0 - WGS84_E2 * s * s).sqrt();
        let new_lat = (e.z + WGS84_E2 * n * s).atan2(p);
        let done = (new_lat - lat).abs() < 1e-15;
        lat = new_lat;
        if done {
            break;
        }
    }
    let (s, c) = lat.sin_cos();
    let n = WGS84_A / (1.0 - WGS84_E2 * s * s).sqrt();
    let alt = p * c + (e.z + WGS84_E2 * n * s) * s - n;
    Lla {
        lat: lat.to_degrees(),
        lon: lon.to_degrees(),
        alt,
    }
}

/// ECEF point → NED offset relative to `origin`.
pub fn ecef_to_ned(origin: Lla, e: Ecef) -> Ned {
    let o = lla_to_ecef(origin);
    let (dx, dy, dz) = (e.x - o.x, e.y - o.y, e.z - o.z);
    let (sl, cl) = origin.lat_rad().sin_cos();
    let (so, co) = origin.lon_rad().sin_cos();
    Ned {
        n: -sl * co * dx - sl * so * dy + cl * dz,
        e: -so * dx + co * dy,
        d: -cl * co * dx - cl * so * dy - sl * dz,
    }
}

/// NED offset relative to `origin` → ECEF point.
pub fn ned_to_ecef(origin: Lla, v: Ned) -> Ecef {
    let o = lla_to_ecef(origin);
    let (sl, cl) = origin.lat_rad().sin_cos();
    let (so, co) = origin.lon_rad().sin_cos();
    Ecef {
        x: o.x - sl * co * v.n - so * v.e - cl * co * v.d,
        y: o.y - sl * so * v.n + co * v.e - cl * so * v.d,
        z: o.z + cl * v.n - sl * v.d,
    }
}

/// Exact WGS84 geodetic → local NED around `origin`.
pub fn lla_to_ned(origin: Lla, p: Lla) -> Ned {
    ecef_to_ned(origin, lla_to_ecef(p))
}

/// Exact WGS84 local NED around `origin` → geodetic.
pub fn ned_to_lla(origin: Lla, n: Ned) -> Lla {
    ecef_to_lla(ned_to_ecef(origin, n))
}

/// Exact WGS84 geodetic → local ENU around `origin`.
pub fn lla_to_enu(origin: Lla, p: Lla) -> Enu {
    lla_to_ned(origin, p).into()
}

/// Exact WGS84 local ENU around `origin` → geodetic.
pub fn enu_to_lla(origin: Lla, e: Enu) -> Lla {
    ned_to_lla(origin, e.into())
}

/// Fast flat-earth (ArduPilot `Location::get_distance_NED`) approximation. Good to
/// ~0.1 % within a few km of the origin.
pub fn lla_to_ned_flat(origin: Lla, p: Lla) -> Ned {
    let scale = origin.lat_rad().cos();
    let mut dlon = p.lon - origin.lon;
    if dlon > 180.0 {
        dlon -= 360.0;
    } else if dlon < -180.0 {
        dlon += 360.0;
    }
    Ned {
        n: (p.lat - origin.lat) * FLAT_EARTH_M_PER_DEG,
        e: dlon * FLAT_EARTH_M_PER_DEG * scale,
        d: origin.alt - p.alt,
    }
}

/// Inverse of [`lla_to_ned_flat`].
pub fn ned_to_lla_flat(origin: Lla, n: Ned) -> Lla {
    let scale = origin.lat_rad().cos().max(1e-9);
    let mut lon = origin.lon + n.e / (FLAT_EARTH_M_PER_DEG * scale);
    if lon > 180.0 {
        lon -= 360.0;
    } else if lon < -180.0 {
        lon += 360.0;
    }
    Lla {
        lat: origin.lat + n.n / FLAT_EARTH_M_PER_DEG,
        lon,
        alt: origin.alt - n.d,
    }
}

/// Flat-earth ENU helpers.
pub fn lla_to_enu_flat(origin: Lla, p: Lla) -> Enu {
    lla_to_ned_flat(origin, p).into()
}

/// Flat-earth ENU → geodetic.
pub fn enu_to_lla_flat(origin: Lla, e: Enu) -> Lla {
    ned_to_lla_flat(origin, e.into())
}

/// Great-circle (haversine) distance in metres on a sphere of radius 6 371 km
/// (identical to Mission Planner's `PointLatLngAlt.GetDistance`). Ignores altitude.
pub fn haversine_distance(a: Lla, b: Lla) -> f64 {
    EARTH_RADIUS_M * central_angle(a, b)
}

fn central_angle(a: Lla, b: Lla) -> f64 {
    let (p1, p2) = (a.lat_rad(), b.lat_rad());
    let dp = p2 - p1;
    let dl = (b.lon - a.lon).to_radians();
    let h = (dp / 2.0).sin().powi(2) + p1.cos() * p2.cos() * (dl / 2.0).sin().powi(2);
    2.0 * h.sqrt().min(1.0).asin()
}

/// Slant distance including altitude difference (haversine horizontally).
pub fn distance_3d(a: Lla, b: Lla) -> f64 {
    haversine_distance(a, b).hypot(b.alt - a.alt)
}

/// Result of the Vincenty inverse problem.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VincentyResult {
    /// Ellipsoidal distance (m).
    pub distance: f64,
    /// Initial bearing at `a` (degrees, 0..360).
    pub initial_bearing: f64,
    /// Final bearing at `b` (degrees, 0..360).
    pub final_bearing: f64,
}

/// Vincenty inverse on the WGS84 ellipsoid. Returns `None` if the iteration fails to converge
/// (nearly antipodal points) or inputs are non-finite.
pub fn vincenty_inverse(a: Lla, b: Lla) -> Option<VincentyResult> {
    if !(a.lat.is_finite() && a.lon.is_finite() && b.lat.is_finite() && b.lon.is_finite()) {
        return None;
    }
    let f = WGS84_F;
    let l = (b.lon - a.lon).to_radians();
    let u1 = ((1.0 - f) * a.lat_rad().tan()).atan();
    let u2 = ((1.0 - f) * b.lat_rad().tan()).atan();
    let (su1, cu1) = u1.sin_cos();
    let (su2, cu2) = u2.sin_cos();
    let mut lambda = l;
    for _ in 0..200 {
        let (sl, cl) = lambda.sin_cos();
        let sin_sigma = ((cu2 * sl).powi(2) + (cu1 * su2 - su1 * cu2 * cl).powi(2)).sqrt();
        if sin_sigma == 0.0 {
            return Some(VincentyResult {
                distance: 0.0,
                initial_bearing: 0.0,
                final_bearing: 0.0,
            });
        }
        let cos_sigma = su1 * su2 + cu1 * cu2 * cl;
        let sigma = sin_sigma.atan2(cos_sigma);
        let sin_alpha = cu1 * cu2 * sl / sin_sigma;
        let cos2_alpha = 1.0 - sin_alpha * sin_alpha;
        let cos_2sm = if cos2_alpha != 0.0 {
            cos_sigma - 2.0 * su1 * su2 / cos2_alpha
        } else {
            0.0
        };
        let c = f / 16.0 * cos2_alpha * (4.0 + f * (4.0 - 3.0 * cos2_alpha));
        let prev = lambda;
        lambda = l
            + (1.0 - c)
                * f
                * sin_alpha
                * (sigma
                    + c * sin_sigma * (cos_2sm + c * cos_sigma * (-1.0 + 2.0 * cos_2sm * cos_2sm)));
        if (lambda - prev).abs() < 1e-12 {
            let u_sq = cos2_alpha * (WGS84_A * WGS84_A - WGS84_B * WGS84_B) / (WGS84_B * WGS84_B);
            let aa =
                1.0 + u_sq / 16384.0 * (4096.0 + u_sq * (-768.0 + u_sq * (320.0 - 175.0 * u_sq)));
            let bb = u_sq / 1024.0 * (256.0 + u_sq * (-128.0 + u_sq * (74.0 - 47.0 * u_sq)));
            let ds = bb
                * sin_sigma
                * (cos_2sm
                    + bb / 4.0
                        * (cos_sigma * (-1.0 + 2.0 * cos_2sm * cos_2sm)
                            - bb / 6.0
                                * cos_2sm
                                * (-3.0 + 4.0 * sin_sigma * sin_sigma)
                                * (-3.0 + 4.0 * cos_2sm * cos_2sm)));
            let distance = WGS84_B * aa * (sigma - ds);
            let (sl, cl) = lambda.sin_cos();
            let a1 = (cu2 * sl).atan2(cu1 * su2 - su1 * cu2 * cl);
            let a2 = (cu1 * sl).atan2(-su1 * cu2 + cu1 * su2 * cl);
            return Some(VincentyResult {
                distance,
                initial_bearing: wrap_360(a1.to_degrees()),
                final_bearing: wrap_360(a2.to_degrees()),
            });
        }
    }
    None
}

/// Vincenty ellipsoidal distance (m), falling back to haversine if Vincenty does not converge.
pub fn vincenty_distance(a: Lla, b: Lla) -> f64 {
    vincenty_inverse(a, b).map_or_else(|| haversine_distance(a, b), |r| r.distance)
}

/// Vincenty direct problem on WGS84: point reached from `p` travelling `dist` metres on
/// initial bearing `bearing_deg`. Altitude is carried over.
pub fn vincenty_direct(p: Lla, bearing_deg: f64, dist: f64) -> Lla {
    let f = WGS84_F;
    let alpha1 = bearing_deg.to_radians();
    let (sa1, ca1) = alpha1.sin_cos();
    let tan_u1 = (1.0 - f) * p.lat_rad().tan();
    let cu1 = 1.0 / (1.0 + tan_u1 * tan_u1).sqrt();
    let su1 = tan_u1 * cu1;
    let sigma1 = tan_u1.atan2(ca1);
    let sin_alpha = cu1 * sa1;
    let cos2_alpha = 1.0 - sin_alpha * sin_alpha;
    let u_sq = cos2_alpha * (WGS84_A * WGS84_A - WGS84_B * WGS84_B) / (WGS84_B * WGS84_B);
    let aa = 1.0 + u_sq / 16384.0 * (4096.0 + u_sq * (-768.0 + u_sq * (320.0 - 175.0 * u_sq)));
    let bb = u_sq / 1024.0 * (256.0 + u_sq * (-128.0 + u_sq * (74.0 - 47.0 * u_sq)));
    let mut sigma = dist / (WGS84_B * aa);
    let mut cos_2sm;
    let mut sin_sigma;
    let mut cos_sigma;
    let mut iter = 0;
    loop {
        cos_2sm = (2.0 * sigma1 + sigma).cos();
        sin_sigma = sigma.sin();
        cos_sigma = sigma.cos();
        let ds = bb
            * sin_sigma
            * (cos_2sm
                + bb / 4.0
                    * (cos_sigma * (-1.0 + 2.0 * cos_2sm * cos_2sm)
                        - bb / 6.0
                            * cos_2sm
                            * (-3.0 + 4.0 * sin_sigma * sin_sigma)
                            * (-3.0 + 4.0 * cos_2sm * cos_2sm)));
        let prev = sigma;
        sigma = dist / (WGS84_B * aa) + ds;
        iter += 1;
        if (sigma - prev).abs() < 1e-12 || iter > 200 {
            break;
        }
    }
    let tmp = su1 * sin_sigma - cu1 * cos_sigma * ca1;
    let lat2 = (su1 * cos_sigma + cu1 * sin_sigma * ca1)
        .atan2((1.0 - f) * (sin_alpha * sin_alpha + tmp * tmp).sqrt());
    let lambda = (sin_sigma * sa1).atan2(cu1 * cos_sigma - su1 * sin_sigma * ca1);
    let c = f / 16.0 * cos2_alpha * (4.0 + f * (4.0 - 3.0 * cos2_alpha));
    let l = lambda
        - (1.0 - c)
            * f
            * sin_alpha
            * (sigma
                + c * sin_sigma * (cos_2sm + c * cos_sigma * (-1.0 + 2.0 * cos_2sm * cos_2sm)));
    let lon2 = crate::types::wrap_180(p.lon + l.to_degrees());
    Lla {
        lat: lat2.to_degrees(),
        lon: lon2,
        alt: p.alt,
    }
}

/// Initial great-circle bearing from `a` to `b` in degrees [0,360).
pub fn bearing(a: Lla, b: Lla) -> f64 {
    let (p1, p2) = (a.lat_rad(), b.lat_rad());
    let dl = (b.lon - a.lon).to_radians();
    let y = dl.sin() * p2.cos();
    let x = p1.cos() * p2.sin() - p1.sin() * p2.cos() * dl.cos();
    wrap_360(y.atan2(x).to_degrees())
}

/// Final bearing on arrival at `b` coming from `a` (degrees).
pub fn final_bearing(a: Lla, b: Lla) -> f64 {
    wrap_360(bearing(b, a) + 180.0)
}

/// Spherical destination point (radius 6 371 km). Altitude carried over.
pub fn destination(p: Lla, bearing_deg: f64, dist: f64) -> Lla {
    let d = dist / EARTH_RADIUS_M;
    let t = bearing_deg.to_radians();
    let p1 = p.lat_rad();
    let l1 = p.lon_rad();
    let p2 = (p1.sin() * d.cos() + p1.cos() * d.sin() * t.cos())
        .clamp(-1.0, 1.0)
        .asin();
    let l2 = l1 + (t.sin() * d.sin() * p1.cos()).atan2(d.cos() - p1.sin() * p2.sin());
    Lla {
        lat: p2.to_degrees(),
        lon: crate::types::wrap_180(l2.to_degrees()),
        alt: p.alt,
    }
}

/// Great-circle midpoint (altitude averaged).
pub fn midpoint(a: Lla, b: Lla) -> Lla {
    intermediate(a, b, 0.5)
}

/// Point at fraction `f` (0..1) along the great circle from `a` to `b`; altitude interpolated linearly.
pub fn intermediate(a: Lla, b: Lla, f: f64) -> Lla {
    let delta = central_angle(a, b);
    let alt = a.alt + (b.alt - a.alt) * f;
    if delta < 1e-12 {
        return Lla { alt, ..a };
    }
    let sa = ((1.0 - f) * delta).sin() / delta.sin();
    let sb = (f * delta).sin() / delta.sin();
    let (p1, l1, p2, l2) = (a.lat_rad(), a.lon_rad(), b.lat_rad(), b.lon_rad());
    let x = sa * p1.cos() * l1.cos() + sb * p2.cos() * l2.cos();
    let y = sa * p1.cos() * l1.sin() + sb * p2.cos() * l2.sin();
    let z = sa * p1.sin() + sb * p2.sin();
    Lla {
        lat: z.atan2(x.hypot(y)).to_degrees(),
        lon: y.atan2(x).to_degrees(),
        alt,
    }
}

/// Signed cross-track distance (m) of `p` from the great circle `start`→`end`.
/// Positive = right of track.
pub fn cross_track_distance(start: Lla, end: Lla, p: Lla) -> f64 {
    let d13 = central_angle(start, p);
    let t13 = bearing(start, p).to_radians();
    let t12 = bearing(start, end).to_radians();
    (d13.sin() * (t13 - t12).sin()).clamp(-1.0, 1.0).asin() * EARTH_RADIUS_M
}

/// Along-track distance (m) from `start` to the closest point to `p` on the great circle
/// `start`→`end`. Negative when `p` is behind `start`.
pub fn along_track_distance(start: Lla, end: Lla, p: Lla) -> f64 {
    let d13 = central_angle(start, p);
    let dxt = cross_track_distance(start, end, p) / EARTH_RADIUS_M;
    let t13 = bearing(start, p).to_radians();
    let t12 = bearing(start, end).to_radians();
    let sign = (t12 - t13).cos().signum();
    let c = dxt.cos();
    let ratio = if c.abs() < 1e-15 {
        1.0
    } else {
        (d13.cos() / c).clamp(-1.0, 1.0)
    };
    sign * ratio.acos() * EARTH_RADIUS_M
}

/// Distance (m) from `p` to the great-circle *segment* `a`→`b` (clamped to the endpoints).
pub fn distance_to_segment(a: Lla, b: Lla, p: Lla) -> f64 {
    let len = haversine_distance(a, b);
    if len < 1e-9 {
        return haversine_distance(a, p);
    }
    let at = along_track_distance(a, b, p);
    if at <= 0.0 {
        haversine_distance(a, p)
    } else if at >= len {
        haversine_distance(b, p)
    } else {
        cross_track_distance(a, b, p).abs()
    }
}

/// Total haversine length of a polyline (m).
pub fn path_length(points: &[Lla]) -> f64 {
    points
        .windows(2)
        .map(|w| haversine_distance(w[0], w[1]))
        .sum()
}

/// Mission Planner compatible `newpos` (spherical, radius 6 378 100 m).
pub fn mp_newpos(p: Lla, bearing_deg: f64, dist: f64) -> Lla {
    const R: f64 = 6_378_100.0;
    let lat1 = p.lat_rad();
    let lon1 = p.lon_rad();
    let b = bearing_deg.to_radians();
    let d = dist / R;
    let lat2 = (lat1.sin() * d.cos() + lat1.cos() * d.sin() * b.cos())
        .clamp(-1.0, 1.0)
        .asin();
    let lon2 = lon1 + (b.sin() * d.sin() * lat1.cos()).atan2(d.cos() - lat1.sin() * lat2.sin());
    Lla {
        lat: lat2.to_degrees(),
        lon: lon2.to_degrees(),
        alt: p.alt,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_abs_diff_eq;
    use proptest::prelude::*;

    fn dms(d: f64, m: f64, s: f64) -> f64 {
        d.signum() * (d.abs() + m / 60.0 + s / 3600.0)
    }

    #[test]
    fn ecef_reference_points() {
        let e = lla_to_ecef(Lla::new(0.0, 0.0, 0.0));
        assert_abs_diff_eq!(e.x, 6_378_137.0, epsilon = 1e-6);
        assert_abs_diff_eq!(e.y, 0.0, epsilon = 1e-6);
        let e = lla_to_ecef(Lla::new(90.0, 0.0, 0.0));
        assert_abs_diff_eq!(e.z, 6_356_752.314_245, epsilon = 1e-3);
        let e = lla_to_ecef(Lla::new(0.0, 90.0, 100.0));
        assert_abs_diff_eq!(e.y, 6_378_237.0, epsilon = 1e-6);
        let p = ecef_to_lla(Ecef::new(0.0, 0.0, -6_356_752.314_245));
        assert_abs_diff_eq!(p.lat, -90.0, epsilon = 1e-12);
        assert_abs_diff_eq!(p.alt, 0.0, epsilon = 1e-3);
    }

    #[test]
    fn ecef_roundtrip() {
        for &(lat, lon, alt) in &[
            (45.0, 45.0, 0.0),
            (-33.9, 151.2, 1200.0),
            (89.9999, -10.0, -50.0),
            (0.0, 179.9, 10.0),
        ] {
            let p = Lla::new(lat, lon, alt);
            let q = ecef_to_lla(lla_to_ecef(p));
            assert_abs_diff_eq!(q.lat, lat, epsilon = 1e-10);
            assert_abs_diff_eq!(q.lon, lon, epsilon = 1e-10);
            assert_abs_diff_eq!(q.alt, alt, epsilon = 1e-4);
        }
    }

    #[test]
    fn ned_basic_directions() {
        let o = Lla::new(-35.363261, 149.165230, 584.0);
        let north = Lla::new(o.lat + 0.001, o.lon, o.alt);
        let n = lla_to_ned(o, north);
        assert!(n.n > 110.0 && n.n < 111.5, "{n:?}");
        assert!(n.e.abs() < 1e-3);
        let up = Lla::new(o.lat, o.lon, o.alt + 10.0);
        assert_abs_diff_eq!(lla_to_ned(o, up).d, -10.0, epsilon = 1e-6);
        assert_abs_diff_eq!(lla_to_enu(o, up).u, 10.0, epsilon = 1e-6);
        let back = ned_to_lla(o, Ned::new(100.0, -50.0, 5.0));
        let v = lla_to_ned(o, back);
        assert_abs_diff_eq!(v.n, 100.0, epsilon = 1e-6);
        assert_abs_diff_eq!(v.e, -50.0, epsilon = 1e-6);
        assert_abs_diff_eq!(v.d, 5.0, epsilon = 1e-6);
        let p = enu_to_lla(o, Enu::new(10.0, 20.0, 30.0));
        let e = lla_to_enu(o, p);
        assert_abs_diff_eq!(e.e, 10.0, epsilon = 1e-6);
        let ecef = ned_to_ecef(o, Ned::new(1.0, 2.0, 3.0));
        let n2 = ecef_to_ned(o, ecef);
        assert_abs_diff_eq!(n2.e, 2.0, epsilon = 1e-6);
    }

    #[test]
    fn flat_earth_close_to_exact() {
        let o = Lla::new(47.0, 8.0, 400.0);
        let p = Lla::new(47.01, 8.01, 450.0);
        let exact = lla_to_ned(o, p);
        let flat = lla_to_ned_flat(o, p);
        assert!((exact.n - flat.n).abs() < 5.0, "{exact:?} {flat:?}");
        assert!((exact.e - flat.e).abs() < 5.0);
        assert_abs_diff_eq!(flat.d, -50.0, epsilon = 1e-9);
        let back = ned_to_lla_flat(o, flat);
        assert_abs_diff_eq!(back.lat, p.lat, epsilon = 1e-12);
        assert_abs_diff_eq!(back.lon, p.lon, epsilon = 1e-12);
        let e = lla_to_enu_flat(o, p);
        let b2 = enu_to_lla_flat(o, e);
        assert_abs_diff_eq!(b2.alt, 450.0, epsilon = 1e-9);
        // antimeridian
        let o2 = Lla::new(0.0, 179.999, 0.0);
        let p2 = Lla::new(0.0, -179.999, 0.0);
        let v = lla_to_ned_flat(o2, p2);
        assert!(v.e > 0.0 && v.e < 300.0);
        let b3 = ned_to_lla_flat(o2, v);
        assert_abs_diff_eq!(b3.lon, -179.999, epsilon = 1e-9);
    }

    #[test]
    fn haversine_reference() {
        // movable-type.co.uk example: Land's End → John o' Groats ≈ 968.9 km
        let a = Lla::new(dms(50.0, 3.0, 59.0), -dms(5.0, 42.0, 53.0), 0.0);
        let b = Lla::new(dms(58.0, 38.0, 38.0), -dms(3.0, 4.0, 12.0), 0.0);
        assert_abs_diff_eq!(haversine_distance(a, b) / 1000.0, 968.9, epsilon = 0.1);
        assert_abs_diff_eq!(bearing(a, b), dms(9.0, 7.0, 11.0), epsilon = 1.0 / 3600.0);
        let m = midpoint(a, b);
        assert_abs_diff_eq!(m.lat, dms(54.0, 21.0, 44.0), epsilon = 1.0 / 3600.0);
        assert_abs_diff_eq!(m.lon, -dms(4.0, 31.0, 50.0), epsilon = 1.0 / 3600.0);
        assert_abs_diff_eq!(distance_3d(a, a.with_alt(3.0)), 3.0, epsilon = 1e-9);
        // 1 degree of arc on the equator
        let d = haversine_distance(Lla::new(0.0, 0.0, 0.0), Lla::new(0.0, 1.0, 0.0));
        assert_abs_diff_eq!(d, 111_194.926_6, epsilon = 0.01);
    }

    #[test]
    fn destination_reference() {
        let p = Lla::new(dms(53.0, 19.0, 14.0), -dms(1.0, 43.0, 47.0), 0.0);
        let q = destination(p, dms(96.0, 1.0, 18.0), 124_800.0);
        assert_abs_diff_eq!(q.lat, dms(53.0, 11.0, 18.0), epsilon = 2.0 / 3600.0);
        assert_abs_diff_eq!(q.lon, dms(0.0, 8.0, 0.0), epsilon = 2.0 / 3600.0);
        let r = mp_newpos(p, 90.0, 1000.0);
        assert!(r.lon > p.lon);
        assert!((final_bearing(p, q) - bearing(p, q)).abs() > 0.1);
    }

    #[test]
    fn vincenty_flinders_buninyong() {
        let a = Lla::new(-dms(37.0, 57.0, 3.72030), dms(144.0, 25.0, 29.52440), 0.0);
        let b = Lla::new(-dms(37.0, 39.0, 10.15610), dms(143.0, 55.0, 35.38390), 0.0);
        let r = vincenty_inverse(a, b).unwrap();
        assert_abs_diff_eq!(r.distance, 54_972.271, epsilon = 0.001);
        assert_abs_diff_eq!(
            r.initial_bearing,
            dms(306.0, 52.0, 5.37),
            epsilon = 0.01 / 3600.0
        );
        assert_abs_diff_eq!(
            r.final_bearing,
            dms(127.0, 10.0, 25.07) + 180.0,
            epsilon = 0.01 / 3600.0
        );
        assert_abs_diff_eq!(vincenty_distance(a, b), 54_972.271, epsilon = 0.001);
        let c = vincenty_direct(a, r.initial_bearing, r.distance);
        assert_abs_diff_eq!(c.lat, b.lat, epsilon = 1e-9);
        assert_abs_diff_eq!(c.lon, b.lon, epsilon = 1e-9);
        assert_eq!(vincenty_inverse(a, a).unwrap().distance, 0.0);
        assert!(vincenty_inverse(Lla::new(f64::NAN, 0.0, 0.0), a).is_none());
        // nearly antipodal: may fail to converge, fallback must still give a finite number
        let d = vincenty_distance(Lla::new(0.0, 0.0, 0.0), Lla::new(0.5, 179.7, 0.0));
        assert!(d.is_finite() && d > 19_000_000.0);
    }

    #[test]
    fn track_distances() {
        let s = Lla::new(0.0, 0.0, 0.0);
        let e = Lla::new(0.0, 10.0, 0.0);
        let p = Lla::new(1.0, 1.0, 0.0);
        let one_deg = EARTH_RADIUS_M * 1f64.to_radians();
        assert_abs_diff_eq!(cross_track_distance(s, e, p), -one_deg, epsilon = 1.0);
        assert_abs_diff_eq!(
            cross_track_distance(s, e, Lla::new(-1.0, 1.0, 0.0)),
            one_deg,
            epsilon = 1.0
        );
        assert_abs_diff_eq!(along_track_distance(s, e, p), one_deg, epsilon = 1.0);
        assert!(along_track_distance(s, e, Lla::new(0.0, -1.0, 0.0)) < 0.0);
        assert_abs_diff_eq!(distance_to_segment(s, e, p), one_deg, epsilon = 1.0);
        assert_abs_diff_eq!(
            distance_to_segment(s, e, Lla::new(0.0, 11.0, 0.0)),
            one_deg,
            epsilon = 1.0
        );
        assert_abs_diff_eq!(
            distance_to_segment(s, e, Lla::new(0.0, -1.0, 0.0)),
            one_deg,
            epsilon = 1.0
        );
        assert_abs_diff_eq!(
            distance_to_segment(s, s, p),
            haversine_distance(s, p),
            epsilon = 1e-9
        );
        assert_abs_diff_eq!(
            path_length(&[s, Lla::new(0.0, 1.0, 0.0), Lla::new(0.0, 2.0, 0.0)]),
            2.0 * one_deg,
            epsilon = 0.01
        );
        let i = intermediate(s, e, 0.0);
        assert_abs_diff_eq!(i.lon, 0.0, epsilon = 1e-12);
        assert_eq!(intermediate(s, s, 0.3).lat, 0.0);
    }

    proptest! {
        #[test]
        fn lla_ned_lla_roundtrip(lat in -85.0f64..85.0, lon in -180.0f64..180.0, alt in -100.0f64..5000.0,
                                 n in -20_000.0f64..20_000.0, e in -20_000.0f64..20_000.0, d in -1000.0f64..1000.0) {
            let o = Lla::new(lat, lon, alt);
            let p = ned_to_lla(o, Ned::new(n, e, d));
            let v = lla_to_ned(o, p);
            prop_assert!((v.n - n).abs() < 1e-5 && (v.e - e).abs() < 1e-5 && (v.d - d).abs() < 1e-5);
            let back = ned_to_lla(o, v);
            prop_assert!((back.lat - p.lat).abs() < 1e-10);
        }

        #[test]
        fn destination_distance_consistent(lat in -80.0f64..80.0, lon in -179.0f64..179.0, b in 0.0f64..360.0, d in 1.0f64..100_000.0) {
            let p = Lla::new(lat, lon, 0.0);
            let q = destination(p, b, d);
            prop_assert!((haversine_distance(p, q) - d).abs() < 1e-3 * d.max(1.0));
            let r = vincenty_direct(p, b, d);
            if let Some(v) = vincenty_inverse(p, r) {
                prop_assert!((v.distance - d).abs() < 1e-3);
            }
        }
    }
}
