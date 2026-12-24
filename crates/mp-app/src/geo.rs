//! Small geodesy helpers used by the UI (distances, bearings, local offsets).
//!
//! `mp-geo` owns the full implementation; these exist so `mp-app` compiles standalone during
//! parallel development. They are spherical-earth approximations, accurate to well under 0.5 %
//! over mission-sized distances.

pub const EARTH_RADIUS_M: f64 = 6_371_008.8;

/// Great-circle distance in metres.
pub fn haversine_m(lat1: f64, lon1: f64, lat2: f64, lon2: f64) -> f64 {
    let (p1, p2) = (lat1.to_radians(), lat2.to_radians());
    let dp = p2 - p1;
    let dl = (lon2 - lon1).to_radians();
    let a = (dp / 2.0).sin().powi(2) + p1.cos() * p2.cos() * (dl / 2.0).sin().powi(2);
    2.0 * EARTH_RADIUS_M * a.sqrt().min(1.0).asin()
}

/// Initial bearing from 1 to 2, degrees 0..360.
pub fn bearing_deg(lat1: f64, lon1: f64, lat2: f64, lon2: f64) -> f64 {
    let (p1, p2) = (lat1.to_radians(), lat2.to_radians());
    let dl = (lon2 - lon1).to_radians();
    let y = dl.sin() * p2.cos();
    let x = p1.cos() * p2.sin() - p1.sin() * p2.cos() * dl.cos();
    (y.atan2(x).to_degrees() + 360.0) % 360.0
}

/// Point at `dist_m` along `bearing_deg` from (lat, lon).
pub fn destination(lat: f64, lon: f64, bearing_deg: f64, dist_m: f64) -> (f64, f64) {
    let d = dist_m / EARTH_RADIUS_M;
    let b = bearing_deg.to_radians();
    let p1 = lat.to_radians();
    let l1 = lon.to_radians();
    let p2 = (p1.sin() * d.cos() + p1.cos() * d.sin() * b.cos()).asin();
    let l2 = l1 + (b.sin() * d.sin() * p1.cos()).atan2(d.cos() - p1.sin() * p2.sin());
    (p2.to_degrees(), ((l2.to_degrees() + 540.0) % 360.0) - 180.0)
}

/// North/East offset (m) of `p` relative to `origin` (equirectangular, fine for < 50 km).
pub fn offset_ne(origin_lat: f64, origin_lon: f64, lat: f64, lon: f64) -> (f64, f64) {
    let n = (lat - origin_lat).to_radians() * EARTH_RADIUS_M;
    let e = (lon - origin_lon).to_radians() * EARTH_RADIUS_M * origin_lat.to_radians().cos();
    (n, e)
}

/// Inverse of [`offset_ne`].
pub fn from_offset_ne(origin_lat: f64, origin_lon: f64, n: f64, e: f64) -> (f64, f64) {
    let lat = origin_lat + (n / EARTH_RADIUS_M).to_degrees();
    let c = origin_lat.to_radians().cos().max(1e-9);
    let lon = origin_lon + (e / (EARTH_RADIUS_M * c)).to_degrees();
    (lat, lon)
}

/// Point-in-polygon (ray casting) on (x, y) pairs.
pub fn point_in_polygon(pt: (f64, f64), poly: &[(f64, f64)]) -> bool {
    let mut inside = false;
    let n = poly.len();
    if n < 3 {
        return false;
    }
    let mut j = n - 1;
    for i in 0..n {
        let (xi, yi) = poly[i];
        let (xj, yj) = poly[j];
        if ((yi > pt.1) != (yj > pt.1)) && (pt.0 < (xj - xi) * (pt.1 - yi) / (yj - yi) + xi) {
            inside = !inside;
        }
        j = i;
    }
    inside
}

/// Polygon area (m²) of lat/lon vertices.
pub fn polygon_area_m2(pts: &[(f64, f64)]) -> f64 {
    if pts.len() < 3 {
        return 0.0;
    }
    let (olat, olon) = pts[0];
    let local: Vec<(f64, f64)> = pts
        .iter()
        .map(|&(la, lo)| offset_ne(olat, olon, la, lo))
        .collect();
    let mut a = 0.0;
    for i in 0..local.len() {
        let (n1, e1) = local[i];
        let (n2, e2) = local[(i + 1) % local.len()];
        a += e1 * n2 - e2 * n1;
    }
    (a / 2.0).abs()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn haversine_known_distance() {
        // 1 degree of latitude ≈ 111.2 km
        let d = haversine_m(0.0, 0.0, 1.0, 0.0);
        assert!((d - 111_195.0).abs() < 50.0, "{d}");
        assert_eq!(haversine_m(10.0, 10.0, 10.0, 10.0), 0.0);
    }

    #[test]
    fn bearing_cardinal() {
        assert!((bearing_deg(0.0, 0.0, 1.0, 0.0) - 0.0).abs() < 1e-6);
        assert!((bearing_deg(0.0, 0.0, 0.0, 1.0) - 90.0).abs() < 1e-6);
        assert!((bearing_deg(0.0, 0.0, -1.0, 0.0) - 180.0).abs() < 1e-6);
        assert!((bearing_deg(0.0, 0.0, 0.0, -1.0) - 270.0).abs() < 1e-6);
    }

    #[test]
    fn destination_roundtrip() {
        let (lat, lon) = destination(-35.36, 149.16, 45.0, 1000.0);
        let d = haversine_m(-35.36, 149.16, lat, lon);
        assert!((d - 1000.0).abs() < 0.5);
        assert!((bearing_deg(-35.36, 149.16, lat, lon) - 45.0).abs() < 0.1);
    }

    #[test]
    fn offset_roundtrip() {
        let (n, e) = offset_ne(-35.36, 149.16, -35.359, 149.162);
        let (lat, lon) = from_offset_ne(-35.36, 149.16, n, e);
        assert!((lat + 35.359).abs() < 1e-9);
        assert!((lon - 149.162).abs() < 1e-9);
    }

    #[test]
    fn pip() {
        let sq = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)];
        assert!(point_in_polygon((0.5, 0.5), &sq));
        assert!(!point_in_polygon((1.5, 0.5), &sq));
        assert!(!point_in_polygon((0.5, 0.5), &sq[..2]));
    }

    #[test]
    fn area_of_square() {
        let (a, b) = from_offset_ne(0.0, 0.0, 100.0, 100.0);
        let pts = [(0.0, 0.0), (a, 0.0), (a, b), (0.0, b)];
        let area = polygon_area_m2(&pts);
        assert!((area - 10_000.0).abs() < 5.0, "{area}");
    }
}
