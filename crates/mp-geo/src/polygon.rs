//! Planar and geographic polygon operations: area, centroid, point-in-polygon,
//! offset/inflate, segment intersection and Douglas–Peucker simplification.
//!
//! Planar (`*_xy`) functions work in metres on [`Xy`]. Geographic wrappers project onto a
//! local tangent plane ([`LocalProjection`]) around the polygon, which is accurate for the
//! areas a vehicle mission covers (tens of km).

use crate::geodesy::{enu_to_lla, lla_to_enu};
use crate::types::{Enu, Lla, Xy};

/// Authalic earth radius (m), used for spherical polygon areas.
pub const AUTHALIC_RADIUS_M: f64 = 6_371_007.180_9;

/// Exact local tangent-plane projection (ENU) around an origin.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LocalProjection {
    pub origin: Lla,
}

impl LocalProjection {
    pub fn new(origin: Lla) -> Self {
        Self {
            origin: origin.with_alt(0.0),
        }
    }
    /// Projection centred on the bounding-box centre of `pts` (or 0,0 if empty).
    pub fn around(pts: &[Lla]) -> Self {
        Self::new(bbox_center(pts))
    }
    pub fn to_xy(&self, p: Lla) -> Xy {
        let e = lla_to_enu(self.origin, p.with_alt(0.0));
        Xy::new(e.e, e.n)
    }
    pub fn to_lla(&self, p: Xy, alt: f64) -> Lla {
        enu_to_lla(self.origin, Enu::new(p.x, p.y, 0.0)).with_alt(alt)
    }
    pub fn to_xy_vec(&self, pts: &[Lla]) -> Vec<Xy> {
        pts.iter().map(|p| self.to_xy(*p)).collect()
    }
}

fn bbox_center(pts: &[Lla]) -> Lla {
    if pts.is_empty() {
        return Lla::default();
    }
    let (mut a, mut b, mut c, mut d) = (f64::MAX, f64::MIN, f64::MAX, f64::MIN);
    for p in pts {
        a = a.min(p.lat);
        b = b.max(p.lat);
        c = c.min(p.lon);
        d = d.max(p.lon);
    }
    Lla::new((a + b) / 2.0, (c + d) / 2.0, 0.0)
}

/// Strip a trailing point equal to the first (closed ring) so rings are handled uniformly.
pub fn open_ring<T: PartialEq + Copy>(pts: &[T]) -> &[T] {
    if pts.len() > 1 && pts.first() == pts.last() {
        &pts[..pts.len() - 1]
    } else {
        pts
    }
}

/// Signed shoelace area (m²): positive when counter-clockwise (x east, y north).
pub fn signed_area_xy(poly: &[Xy]) -> f64 {
    let p = open_ring(poly);
    let n = p.len();
    if n < 3 {
        return 0.0;
    }
    let mut s = 0.0;
    for i in 0..n {
        let a = p[i];
        let b = p[(i + 1) % n];
        s += a.x * b.y - b.x * a.y;
    }
    s / 2.0
}

/// Unsigned planar area (m²).
pub fn area_xy(poly: &[Xy]) -> f64 {
    signed_area_xy(poly).abs()
}

/// Area centroid of a planar polygon. Falls back to the vertex mean for degenerate rings.
pub fn centroid_xy(poly: &[Xy]) -> Option<Xy> {
    let p = open_ring(poly);
    let n = p.len();
    if n == 0 {
        return None;
    }
    let a = signed_area_xy(p);
    if a.abs() < 1e-12 {
        let s = p.iter().fold(Xy::default(), |acc, q| acc + *q);
        return Some(s * (1.0 / n as f64));
    }
    let (mut cx, mut cy) = (0.0, 0.0);
    for i in 0..n {
        let u = p[i];
        let v = p[(i + 1) % n];
        let k = u.x * v.y - v.x * u.y;
        cx += (u.x + v.x) * k;
        cy += (u.y + v.y) * k;
    }
    Some(Xy::new(cx / (6.0 * a), cy / (6.0 * a)))
}

/// Even-odd ray-cast point-in-polygon (same rule as Mission Planner's Grid `PointInPolygon`).
pub fn point_in_polygon_xy(pt: Xy, poly: &[Xy]) -> bool {
    let p = open_ring(poly);
    if p.len() < 3 {
        return false;
    }
    let mut inside = false;
    let mut j = p.len() - 1;
    for i in 0..p.len() {
        let (a, b) = (p[i], p[j]);
        if (a.y > pt.y) != (b.y > pt.y) && pt.x < (b.x - a.x) * (pt.y - a.y) / (b.y - a.y) + a.x {
            inside = !inside;
        }
        j = i;
    }
    inside
}

/// Intersection point of segments `a1-a2` and `b1-b2` (inclusive endpoints), or `None`
/// if they do not intersect or are parallel.
pub fn segment_intersection_xy(a1: Xy, a2: Xy, b1: Xy, b2: Xy) -> Option<Xy> {
    let (r, s) = line_params(a1, a2, b1, b2)?;
    if (0.0..=1.0).contains(&r) && (0.0..=1.0).contains(&s) {
        Some(a1 + (a2 - a1) * r)
    } else {
        None
    }
}

/// Intersection of the infinite lines through `a1-a2` and `b1-b2`, or `None` if parallel.
pub fn line_intersection_xy(a1: Xy, a2: Xy, b1: Xy, b2: Xy) -> Option<Xy> {
    let (r, _) = line_params(a1, a2, b1, b2)?;
    Some(a1 + (a2 - a1) * r)
}

fn line_params(a1: Xy, a2: Xy, b1: Xy, b2: Xy) -> Option<(f64, f64)> {
    let denom = (a2.x - a1.x) * (b2.y - b1.y) - (a2.y - a1.y) * (b2.x - b1.x);
    if denom.abs() < 1e-15 || !denom.is_finite() {
        return None;
    }
    let r = ((a1.y - b1.y) * (b2.x - b1.x) - (a1.x - b1.x) * (b2.y - b1.y)) / denom;
    let s = ((a1.y - b1.y) * (a2.x - a1.x) - (a1.x - b1.x) * (a2.y - a1.y)) / denom;
    Some((r, s))
}

/// Distance from `p` to segment `a-b` (m).
pub fn point_segment_distance_xy(p: Xy, a: Xy, b: Xy) -> f64 {
    let ab = b - a;
    let l2 = ab.x * ab.x + ab.y * ab.y;
    if l2 < 1e-18 {
        return p.dist(&a);
    }
    let t = (((p.x - a.x) * ab.x + (p.y - a.y) * ab.y) / l2).clamp(0.0, 1.0);
    p.dist(&(a + ab * t))
}

/// Offset (inflate / deflate) a closed polygon by `dist` metres using mitred joins.
/// Positive `dist` grows the polygon outward, negative shrinks it. Miter spikes are limited to
/// 4×|dist|. Self-intersections produced by large negative offsets are not resolved; an empty
/// vector is returned if the polygon collapses (orientation flips).
pub fn offset_polygon_xy(poly: &[Xy], dist: f64) -> Vec<Xy> {
    let p = open_ring(poly);
    let n = p.len();
    if n < 3 || !dist.is_finite() {
        return p.to_vec();
    }
    let orient = signed_area_xy(p).signum(); // +1 ccw
    if orient == 0.0 {
        return p.to_vec();
    }
    // outward normal of edge a->b for ccw is (dy, -dx)
    let normal = |a: Xy, b: Xy| -> Option<Xy> {
        let d = b - a;
        let l = d.x.hypot(d.y);
        if l < 1e-12 {
            None
        } else {
            Some(Xy::new(d.y / l, -d.x / l) * orient)
        }
    };
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        let prev = p[(i + n - 1) % n];
        let cur = p[i];
        let next = p[(i + 1) % n];
        let (Some(n1), Some(n2)) = (normal(prev, cur), normal(cur, next)) else {
            continue;
        };
        let a1 = prev + n1 * dist;
        let a2 = cur + n1 * dist;
        let b1 = cur + n2 * dist;
        let b2 = next + n2 * dist;
        let pt = match line_intersection_xy(a1, a2, b1, b2) {
            Some(x) if x.dist(&cur) <= 4.0 * dist.abs() => x,
            Some(_) => {
                // limit miter: bevel at 4*dist along the bisector
                let bis = n1 + n2;
                let l = bis.x.hypot(bis.y).max(1e-12);
                cur + bis * (4.0 * dist / l)
            }
            None => a2,
        };
        out.push(pt);
    }
    if out.len() >= 3 && signed_area_xy(&out).signum() != orient {
        return Vec::new();
    }
    if out.len() == n {
        // collapse detection: every offset edge must keep the direction of its source edge
        for i in 0..n {
            let src = p[(i + 1) % n] - p[i];
            let dst = out[(i + 1) % n] - out[i];
            if src.x * dst.x + src.y * dst.y <= 0.0 {
                return Vec::new();
            }
        }
    }
    out
}

/// Offset an open polyline sideways by `dist` metres (positive = right of travel direction),
/// with mitred joins. Used by corridor scans.
pub fn offset_polyline_xy(line: &[Xy], dist: f64) -> Vec<Xy> {
    let n = line.len();
    if n < 2 {
        return line.to_vec();
    }
    let right = |a: Xy, b: Xy| -> Xy {
        let d = b - a;
        let l = d.x.hypot(d.y).max(1e-12);
        Xy::new(d.y / l, -d.x / l)
    };
    let mut out = Vec::with_capacity(n);
    out.push(line[0] + right(line[0], line[1]) * dist);
    for i in 1..n - 1 {
        let n1 = right(line[i - 1], line[i]);
        let n2 = right(line[i], line[i + 1]);
        let pt = line_intersection_xy(
            line[i - 1] + n1 * dist,
            line[i] + n1 * dist,
            line[i] + n2 * dist,
            line[i + 1] + n2 * dist,
        )
        .filter(|x| x.dist(&line[i]) <= 4.0 * dist.abs() + 1e-9)
        .unwrap_or(line[i] + n1 * dist);
        out.push(pt);
    }
    out.push(line[n - 1] + right(line[n - 2], line[n - 1]) * dist);
    out
}

/// Douglas–Peucker simplification of a polyline, tolerance in metres. Endpoints are kept.
pub fn simplify_xy(pts: &[Xy], tolerance: f64) -> Vec<Xy> {
    if pts.len() < 3 {
        return pts.to_vec();
    }
    let mut keep = vec![false; pts.len()];
    keep[0] = true;
    keep[pts.len() - 1] = true;
    let mut stack = vec![(0usize, pts.len() - 1)];
    while let Some((s, e)) = stack.pop() {
        if e <= s + 1 {
            continue;
        }
        let mut best = (0.0, s);
        for i in s + 1..e {
            let d = point_segment_distance_xy(pts[i], pts[s], pts[e]);
            if d > best.0 {
                best = (d, i);
            }
        }
        if best.0 > tolerance {
            keep[best.1] = true;
            stack.push((s, best.1));
            stack.push((best.1, e));
        }
    }
    pts.iter()
        .zip(keep)
        .filter(|(_, k)| *k)
        .map(|(p, _)| *p)
        .collect()
}

/// Axis-aligned bounding box in metres: (min, max).
pub fn bbox_xy(pts: &[Xy]) -> Option<(Xy, Xy)> {
    let first = *pts.first()?;
    Some(pts.iter().fold((first, first), |(lo, hi), p| {
        (
            Xy::new(lo.x.min(p.x), lo.y.min(p.y)),
            Xy::new(hi.x.max(p.x), hi.y.max(p.y)),
        )
    }))
}

// ---------------------------------------------------------------- geographic wrappers

/// Spherical polygon area (m²) on the authalic sphere. Works for polygons of any size that do
/// not enclose a pole.
pub fn polygon_area(poly: &[Lla]) -> f64 {
    let p = open_ring(poly);
    let n = p.len();
    if n < 3 {
        return 0.0;
    }
    let mut s = 0.0;
    for i in 0..n {
        let a = p[i];
        let b = p[(i + 1) % n];
        let mut dl = (b.lon - a.lon).to_radians();
        if dl > std::f64::consts::PI {
            dl -= 2.0 * std::f64::consts::PI;
        } else if dl < -std::f64::consts::PI {
            dl += 2.0 * std::f64::consts::PI;
        }
        s += dl * (2.0 + a.lat_rad().sin() + b.lat_rad().sin());
    }
    (s * AUTHALIC_RADIUS_M * AUTHALIC_RADIUS_M / 2.0).abs()
}

/// Area centroid of a geographic polygon (altitude = mean altitude).
pub fn polygon_centroid(poly: &[Lla]) -> Option<Lla> {
    let p = open_ring(poly);
    if p.is_empty() {
        return None;
    }
    let proj = LocalProjection::around(p);
    let c = centroid_xy(&proj.to_xy_vec(p))?;
    let alt = p.iter().map(|q| q.alt).sum::<f64>() / p.len() as f64;
    Some(proj.to_lla(c, alt))
}

/// Point-in-polygon on lat/lon (even-odd rule in a local projection).
pub fn point_in_polygon(pt: Lla, poly: &[Lla]) -> bool {
    let p = open_ring(poly);
    if p.len() < 3 {
        return false;
    }
    let proj = LocalProjection::around(p);
    point_in_polygon_xy(proj.to_xy(pt), &proj.to_xy_vec(p))
}

/// Offset a geographic polygon by `dist` metres (positive = inflate).
pub fn offset_polygon(poly: &[Lla], dist: f64) -> Vec<Lla> {
    let p = open_ring(poly);
    if p.len() < 3 {
        return p.to_vec();
    }
    let proj = LocalProjection::around(p);
    let alt = p.first().map_or(0.0, |q| q.alt);
    offset_polygon_xy(&proj.to_xy_vec(p), dist)
        .into_iter()
        .map(|q| proj.to_lla(q, alt))
        .collect()
}

/// Geographic segment intersection (altitude of the result interpolated along segment `a`).
pub fn segment_intersection(a1: Lla, a2: Lla, b1: Lla, b2: Lla) -> Option<Lla> {
    let proj = LocalProjection::around(&[a1, a2, b1, b2]);
    let (pa1, pa2) = (proj.to_xy(a1), proj.to_xy(a2));
    let x = segment_intersection_xy(pa1, pa2, proj.to_xy(b1), proj.to_xy(b2))?;
    let len = pa1.dist(&pa2);
    let t = if len > 0.0 { x.dist(&pa1) / len } else { 0.0 };
    Some(proj.to_lla(x, a1.alt + (a2.alt - a1.alt) * t))
}

/// Douglas–Peucker simplification of a geographic polyline (tolerance in metres).
pub fn simplify(pts: &[Lla], tolerance: f64) -> Vec<Lla> {
    if pts.len() < 3 {
        return pts.to_vec();
    }
    let proj = LocalProjection::around(pts);
    let xy = proj.to_xy_vec(pts);
    let kept = simplify_xy(&xy, tolerance);
    // map back to original points (keeps altitude and exact coordinates)
    let mut out = Vec::with_capacity(kept.len());
    let mut j = 0;
    for (i, q) in xy.iter().enumerate() {
        if j < kept.len() && kept[j] == *q {
            out.push(pts[i]);
            j += 1;
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_abs_diff_eq;

    fn square() -> Vec<Xy> {
        vec![
            Xy::new(0.0, 0.0),
            Xy::new(10.0, 0.0),
            Xy::new(10.0, 10.0),
            Xy::new(0.0, 10.0),
        ]
    }

    #[test]
    fn area_and_centroid() {
        let s = square();
        assert_eq!(signed_area_xy(&s), 100.0);
        let mut r = s.clone();
        r.reverse();
        assert_eq!(signed_area_xy(&r), -100.0);
        assert_eq!(area_xy(&r), 100.0);
        let mut closed = s.clone();
        closed.push(s[0]);
        assert_eq!(area_xy(&closed), 100.0);
        assert_eq!(centroid_xy(&s), Some(Xy::new(5.0, 5.0)));
        assert_eq!(centroid_xy(&[]), None);
        assert_eq!(
            centroid_xy(&[Xy::new(0.0, 0.0), Xy::new(2.0, 0.0)]),
            Some(Xy::new(1.0, 0.0))
        );
        assert_eq!(area_xy(&s[..2]), 0.0);
        assert_eq!(open_ring(&closed).len(), 4);
    }

    #[test]
    fn pip() {
        let s = square();
        assert!(point_in_polygon_xy(Xy::new(5.0, 5.0), &s));
        assert!(!point_in_polygon_xy(Xy::new(15.0, 5.0), &s));
        assert!(!point_in_polygon_xy(Xy::new(5.0, 5.0), &s[..2]));
        // concave U shape
        let u = vec![
            Xy::new(0.0, 0.0),
            Xy::new(30.0, 0.0),
            Xy::new(30.0, 30.0),
            Xy::new(20.0, 30.0),
            Xy::new(20.0, 10.0),
            Xy::new(10.0, 10.0),
            Xy::new(10.0, 30.0),
            Xy::new(0.0, 30.0),
        ];
        assert!(!point_in_polygon_xy(Xy::new(15.0, 20.0), &u));
        assert!(point_in_polygon_xy(Xy::new(5.0, 20.0), &u));
    }

    #[test]
    fn intersections() {
        let x = segment_intersection_xy(
            Xy::new(0.0, 0.0),
            Xy::new(10.0, 10.0),
            Xy::new(0.0, 10.0),
            Xy::new(10.0, 0.0),
        );
        assert_eq!(x, Some(Xy::new(5.0, 5.0)));
        assert_eq!(
            segment_intersection_xy(
                Xy::new(0.0, 0.0),
                Xy::new(1.0, 1.0),
                Xy::new(0.0, 10.0),
                Xy::new(10.0, 0.0)
            ),
            None
        );
        assert_eq!(
            segment_intersection_xy(
                Xy::new(0.0, 0.0),
                Xy::new(1.0, 0.0),
                Xy::new(0.0, 1.0),
                Xy::new(1.0, 1.0)
            ),
            None
        );
        assert_eq!(
            line_intersection_xy(
                Xy::new(0.0, 0.0),
                Xy::new(1.0, 1.0),
                Xy::new(0.0, 10.0),
                Xy::new(10.0, 0.0)
            ),
            Some(Xy::new(5.0, 5.0))
        );
        assert_abs_diff_eq!(
            point_segment_distance_xy(Xy::new(5.0, 3.0), Xy::new(0.0, 0.0), Xy::new(10.0, 0.0)),
            3.0
        );
        assert_abs_diff_eq!(
            point_segment_distance_xy(Xy::new(-3.0, 4.0), Xy::new(0.0, 0.0), Xy::new(10.0, 0.0)),
            5.0
        );
        assert_abs_diff_eq!(
            point_segment_distance_xy(Xy::new(3.0, 4.0), Xy::new(0.0, 0.0), Xy::new(0.0, 0.0)),
            5.0
        );
    }

    #[test]
    fn offsets() {
        let s = square();
        let big = offset_polygon_xy(&s, 1.0);
        assert_abs_diff_eq!(area_xy(&big), 144.0, epsilon = 1e-9);
        let mut r = s.clone();
        r.reverse();
        assert_abs_diff_eq!(area_xy(&offset_polygon_xy(&r, 1.0)), 144.0, epsilon = 1e-9);
        let small = offset_polygon_xy(&s, -2.0);
        assert_abs_diff_eq!(area_xy(&small), 36.0, epsilon = 1e-9);
        assert!(offset_polygon_xy(&s, -6.0).is_empty());
        assert_eq!(offset_polygon_xy(&s[..2], 1.0).len(), 2);
        let line = vec![Xy::new(0.0, 0.0), Xy::new(10.0, 0.0), Xy::new(10.0, 10.0)];
        let off = offset_polyline_xy(&line, 1.0); // right of east-going = south
        assert_abs_diff_eq!(off[0].y, -1.0, epsilon = 1e-9);
        assert_abs_diff_eq!(off[1].x, 11.0, epsilon = 1e-9);
        assert_abs_diff_eq!(off[1].y, -1.0, epsilon = 1e-9);
        assert_abs_diff_eq!(off[2].x, 11.0, epsilon = 1e-9);
        assert_eq!(offset_polyline_xy(&line[..1], 1.0).len(), 1);
    }

    #[test]
    fn simplification() {
        let pts = vec![
            Xy::new(0.0, 0.0),
            Xy::new(1.0, 0.1),
            Xy::new(2.0, -0.1),
            Xy::new(3.0, 5.0),
            Xy::new(4.0, 6.0),
            Xy::new(5.0, 7.0),
        ];
        let s = simplify_xy(&pts, 0.5);
        assert_eq!(s.first(), Some(&pts[0]));
        assert_eq!(s.last(), Some(&pts[5]));
        assert!(s.len() < pts.len());
        assert!(s.contains(&Xy::new(2.0, -0.1)) || s.contains(&Xy::new(3.0, 5.0)));
        assert_eq!(simplify_xy(&pts[..2], 1.0).len(), 2);
        assert_eq!(bbox_xy(&pts), Some((Xy::new(0.0, -0.1), Xy::new(5.0, 7.0))));
        assert_eq!(bbox_xy(&[]), None);
    }

    #[test]
    fn geographic_wrappers() {
        // 1x1 degree cell on the equator: analytic spherical area
        let cell = vec![
            Lla::new(0.0, 0.0, 0.0),
            Lla::new(0.0, 1.0, 0.0),
            Lla::new(1.0, 1.0, 0.0),
            Lla::new(1.0, 0.0, 0.0),
        ];
        let expected = AUTHALIC_RADIUS_M.powi(2) * 1f64.to_radians() * 1f64.to_radians().sin();
        assert_abs_diff_eq!(polygon_area(&cell), expected, epsilon = expected * 1e-9);
        assert_eq!(polygon_area(&cell[..2]), 0.0);
        let c = polygon_centroid(&cell).unwrap();
        assert_abs_diff_eq!(c.lat, 0.5, epsilon = 1e-3);
        assert_abs_diff_eq!(c.lon, 0.5, epsilon = 1e-6);
        assert!(polygon_centroid(&[]).is_none());
        assert!(point_in_polygon(Lla::new(0.5, 0.5, 0.0), &cell));
        assert!(!point_in_polygon(Lla::new(1.5, 0.5, 0.0), &cell));
        assert!(!point_in_polygon(Lla::new(0.5, 0.5, 0.0), &cell[..2]));
        let small = vec![
            Lla::new(-35.0, 149.0, 0.0),
            Lla::new(-35.0, 149.001, 0.0),
            Lla::new(-35.001, 149.001, 0.0),
            Lla::new(-35.001, 149.0, 0.0),
        ];
        let a0 = polygon_area(&small);
        let grown = offset_polygon(&small, 10.0);
        assert!(polygon_area(&grown) > a0);
        let side = a0.sqrt();
        assert_abs_diff_eq!(polygon_area(&grown), (side + 20.0).powi(2), epsilon = 50.0);
        assert_eq!(offset_polygon(&small[..2], 1.0).len(), 2);
        let x = segment_intersection(small[0], small[2], small[1], small[3]).unwrap();
        assert_abs_diff_eq!(x.lat, -35.0005, epsilon = 1e-6);
        assert!(segment_intersection(small[0], small[1], small[2], small[3]).is_none());
        let line = vec![
            Lla::new(0.0, 0.0, 1.0),
            Lla::new(0.0, 0.00001, 2.0),
            Lla::new(0.0, 0.01, 3.0),
        ];
        let s = simplify(&line, 1.0);
        assert_eq!(s, vec![line[0], line[2]]);
        assert_eq!(simplify(&line[..2], 1.0).len(), 2);
        let proj = LocalProjection::new(Lla::new(10.0, 10.0, 0.0));
        let p = proj.to_lla(Xy::new(100.0, 50.0), 7.0);
        let q = proj.to_xy(p);
        assert_abs_diff_eq!(q.x, 100.0, epsilon = 1e-6);
        assert_eq!(p.alt, 7.0);
        assert_eq!(LocalProjection::around(&[]).origin, Lla::default());
        let v = proj.to_xy_vec(&[p, p]);
        assert_eq!(v.len(), 2);
        assert_eq!(v[0], q);
    }
}
