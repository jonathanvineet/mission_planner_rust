//! Port of Mission Planner's `Utilities.Grid` lawnmower generator (`CreateGrid`), corridor scan
//! (`CreateCorridor`) and rotary/spiral (`CreateRotary`) patterns. Computation is done in the
//! UTM zone of the first polygon vertex, as MP does.

use crate::polygon::{
    LocalProjection, line_intersection_xy, offset_polygon_xy, point_in_polygon_xy,
    segment_intersection_xy,
};
use crate::types::{Lla, Xy, wrap_360};
use crate::utm::{Hemisphere, Utm, lla_to_utm_zone, utm_to_lla, utm_zone};
use serde::{Deserialize, Serialize};

/// Role of a generated point (MP tags).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Tag {
    /// Start of a lane including lead-in.
    S,
    /// Start of the camera section of a lane.
    SM,
    /// Internal camera trigger point.
    M,
    /// End of the camera section.
    ME,
    /// End of lane including overshoot.
    E,
}

/// A generated point.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct GridPoint {
    pub pos: Lla,
    pub tag: Tag,
}

/// Where the pattern starts (MP `StartPosition`).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, Default)]
pub enum StartPosition {
    #[default]
    Home,
    BottomLeft,
    TopLeft,
    BottomRight,
    TopRight,
    /// Explicit start point (`GridParams::start_point`).
    Point,
}

/// Raw geometric parameters of `CreateGrid`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GridParams {
    pub altitude: f64,
    /// Distance between lanes (m).
    pub lane_spacing: f64,
    /// Distance between camera triggers along a lane (m); 0 = no internal points.
    pub trigger_distance: f64,
    /// Lane direction, compass degrees.
    pub angle: f64,
    /// Overshoot at the end of lanes flown in the +angle direction (m).
    pub overshoot1: f64,
    /// Overshoot at the end of lanes flown in the -angle direction (m).
    pub overshoot2: f64,
    /// Lead-in before lanes flown in the +angle direction (m).
    pub leadin1: f64,
    /// Lead-in before lanes flown in the -angle direction (m).
    pub leadin2: f64,
    pub start: StartPosition,
    pub home: Option<Lla>,
    pub start_point: Option<Lla>,
    /// Minimum number of lanes skipped between consecutive lanes (MP "lane separation"); 0 = adjacent.
    pub min_lane_separation: f64,
    /// Use the overshoot end point when searching for the next lane (MP default true).
    pub use_extended_endpoint: bool,
}

impl Default for GridParams {
    fn default() -> Self {
        GridParams {
            altitude: 100.0,
            lane_spacing: 50.0,
            trigger_distance: 0.0,
            angle: 0.0,
            overshoot1: 0.0,
            overshoot2: 0.0,
            leadin1: 0.0,
            leadin2: 0.0,
            start: StartPosition::Home,
            home: None,
            start_point: None,
            min_lane_separation: 0.0,
            use_extended_endpoint: true,
        }
    }
}

/// Planar frame used for pattern generation.
#[derive(Debug, Clone, Copy)]
pub(crate) enum Planar {
    Utm(u8, Hemisphere),
    Local(LocalProjection),
}

impl Planar {
    pub(crate) fn for_point(p: Lla) -> Planar {
        if (-80.0..=84.0).contains(&p.lat) && p.lon.is_finite() {
            let h = if p.lat >= 0.0 {
                Hemisphere::North
            } else {
                Hemisphere::South
            };
            Planar::Utm(utm_zone(p.lat, p.lon), h)
        } else {
            Planar::Local(LocalProjection::new(p))
        }
    }
    pub(crate) fn to_xy(self, p: Lla) -> Option<Xy> {
        match self {
            Planar::Utm(z, h) => lla_to_utm_zone(p, z, h)
                .ok()
                .map(|u| Xy::new(u.easting, u.northing)),
            Planar::Local(l) => p.lat.is_finite().then(|| l.to_xy(p)),
        }
    }
    pub(crate) fn to_lla(self, p: Xy, alt: f64) -> Option<Lla> {
        match self {
            Planar::Utm(z, h) => utm_to_lla(&Utm {
                zone: z,
                hemisphere: h,
                easting: p.x,
                northing: p.y,
            })
            .ok()
            .map(|l| l.with_alt(alt)),
            Planar::Local(l) => Some(l.to_lla(p, alt)),
        }
    }
}

/// Upper bound on generated points; patterns that would exceed it return nothing.
pub const MAX_PATTERN_POINTS: usize = 500_000;

#[derive(Debug, Clone, Copy, PartialEq)]
struct Line {
    p1: Xy,
    p2: Xy,
    base: Xy,
}

fn closest_point(start: Xy, list: &[Xy]) -> Xy {
    let mut best = (f64::MAX, start);
    for p in list {
        let d = start.dist(p);
        if d < best.0 {
            best = (d, *p);
        }
    }
    best.1
}

fn closest_line_any(start: Xy, list: &[Line]) -> usize {
    let mut best = (f64::MAX, 0);
    for (i, l) in list.iter().enumerate() {
        let d = start.dist(&l.p1).min(start.dist(&l.p2));
        if d < best.0 {
            best = (d, i);
        }
    }
    best.1
}

/// MP `findClosestLine` with minimum lane separation.
fn closest_line(start: Xy, list: &[Line], min_distance: f64, angle: f64) -> usize {
    if min_distance <= 0.0 || list.len() <= 1 {
        return closest_line_any(start, list);
    }
    const EXTEND: f64 = 5000.0;
    let perp = wrap_360(angle + 90.0);
    let a = start.offset(perp, -EXTEND);
    let b = start.offset(perp, EXTEND);
    let dists: Vec<f64> = list
        .iter()
        .map(|l| line_intersection_xy(l.p1, l.p2, a, b).map_or(f64::MAX, |p| p.dist(&start)))
        .collect();
    let mut sorted: Vec<f64> = dists.iter().copied().filter(|d| *d < f64::MAX).collect();
    sorted.sort_by(|x, y| x.total_cmp(y));
    let key = sorted
        .iter()
        .copied()
        .find(|d| *d >= min_distance)
        .or_else(|| sorted.last().copied())
        .unwrap_or(0.0);
    let candidates: Vec<usize> = (0..list.len())
        .filter(|i| dists[*i] >= key && dists[*i] < f64::MAX)
        .collect();
    if candidates.is_empty() {
        return closest_line_any(start, list);
    }
    let sub: Vec<Line> = candidates.iter().map(|i| list[*i]).collect();
    candidates[closest_line_any(start, &sub)]
}

fn bbox(pts: &[Xy]) -> (Xy, Xy) {
    crate::polygon::bbox_xy(pts).unwrap_or_default()
}

fn start_xy(
    params_start: StartPosition,
    home: Option<Xy>,
    start_point: Option<Xy>,
    lo: Xy,
    hi: Xy,
) -> Xy {
    match params_start {
        StartPosition::Home => home.unwrap_or(lo),
        StartPosition::BottomLeft => Xy::new(lo.x, lo.y),
        StartPosition::BottomRight => Xy::new(hi.x, lo.y),
        StartPosition::TopLeft => Xy::new(lo.x, hi.y),
        StartPosition::TopRight => Xy::new(hi.x, hi.y),
        StartPosition::Point => start_point.unwrap_or(lo),
    }
}

/// Generate the lawnmower pattern (MP `CreateGrid`). Returns tagged points in flight order.
pub fn create_grid(polygon: &[Lla], p: &GridParams) -> Vec<GridPoint> {
    let Some(first) = polygon.first() else {
        return Vec::new();
    };
    let lane = if p.lane_spacing.is_finite() {
        p.lane_spacing.max(0.1)
    } else {
        return Vec::new();
    };
    let spacing = if p.trigger_distance.is_finite() && p.trigger_distance > 0.0 {
        p.trigger_distance.max(0.1)
    } else {
        0.0
    };
    if !p.angle.is_finite() {
        return Vec::new();
    }
    let angle = p.angle;
    let min_sep = if p.min_lane_separation > 0.0 {
        (p.min_lane_separation + 0.5) * lane
    } else {
        0.0
    };
    let frame = Planar::for_point(*first);
    let mut poly: Vec<Xy> = polygon.iter().filter_map(|q| frame.to_xy(*q)).collect();
    if poly.len() < 3 {
        return Vec::new();
    }
    if poly.first() != poly.last() {
        poly.push(poly[0]);
    }
    let (lo, hi) = bbox(&poly);
    let diag = (hi.x - lo.x).hypot(hi.y - lo.y);
    if !diag.is_finite() || diag / lane > 5_000.0 {
        return Vec::new();
    }
    if spacing > 0.0
        && (diag / lane + 1.0) * (diag / spacing + 1.0) > MAX_PATTERN_POINTS as f64 * 4.0
    {
        return Vec::new();
    }
    let mid = Xy::new((lo.x + hi.x) / 2.0, (lo.y + hi.y) / 2.0);
    let mut cur = mid
        .offset(angle - 90.0, diag / 2.0 + lane)
        .offset(angle + 180.0, diag / 2.0 + lane);

    let mut grid: Vec<Line> = Vec::new();
    let mut lines = 0usize;
    while (lines as f64) < (diag + lane * 2.0) / lane {
        let end = cur.offset(angle, diag + lane * 2.0);
        grid.push(Line {
            p1: cur,
            p2: end,
            base: cur,
        });
        cur = cur.offset(angle + 90.0, lane);
        lines += 1;
    }

    // clip against polygon
    let mut clipped: Vec<Line> = Vec::new();
    for l in &grid {
        let mut hits: Vec<Xy> = Vec::new();
        for w in poly.windows(2) {
            if let Some(x) = segment_intersection_xy(w[0], w[1], l.p1, l.p2) {
                if !hits.iter().any(|h| h.dist(&x) < 1e-6) {
                    hits.push(x);
                }
            }
        }
        hits.sort_by(|a, b| l.p1.dist(a).total_cmp(&l.p1.dist(b)));
        match hits.len() {
            0 => {
                if point_in_polygon_xy(l.p1, &poly) || point_in_polygon_xy(l.p2, &poly) {
                    clipped.push(*l);
                }
            }
            1 => {} // tangent at a vertex
            _ => {
                for pair in hits.chunks(2) {
                    if let [a, b] = pair {
                        if a.dist(b) > 1e-6 {
                            clipped.push(Line {
                                p1: *a,
                                p2: *b,
                                base: l.base,
                            });
                        }
                    }
                }
            }
        }
    }
    let mut grid = clipped;
    if grid.is_empty() {
        return Vec::new();
    }

    let home = p.home.and_then(|h| frame.to_xy(h));
    let sp = p.start_point.and_then(|h| frame.to_xy(h));
    let start = closest_point(start_xy(p.start, home, sp, lo, hi), &poly);
    let mut idx = closest_line_any(start, &grid);
    let mut closest = grid[idx];
    let mut last = if closest.p1.dist(&start) < closest.p2.dist(&start) {
        closest.p1
    } else {
        closest.p2
    };

    let mut ans: Vec<(Xy, Tag)> = Vec::new();
    loop {
        let len = closest.p1.dist(&closest.p2);
        let next_from;
        if closest.p1.dist(&last) < closest.p2.dist(&last) {
            let newstart = closest.p1.offset(angle, -p.leadin1);
            ans.push((newstart, Tag::S));
            ans.push((
                if p.leadin1 < 0.0 {
                    newstart
                } else {
                    closest.p1
                },
                Tag::SM,
            ));
            if spacing > 0.0 {
                let mut d = spacing - (closest.base.dist(&closest.p1) % spacing);
                while d < len {
                    ans.push((closest.p1.offset(angle, d), Tag::M));
                    d += spacing;
                }
            }
            let newend = closest.p2.offset(angle, p.overshoot1);
            ans.push((
                if p.overshoot1 < 0.0 {
                    newend
                } else {
                    closest.p2
                },
                Tag::ME,
            ));
            ans.push((newend, Tag::E));
            last = closest.p2;
            next_from = if p.use_extended_endpoint {
                newend
            } else {
                closest.p2
            };
        } else {
            let newstart = closest.p2.offset(angle, p.leadin2);
            ans.push((newstart, Tag::S));
            ans.push((
                if p.leadin2 < 0.0 {
                    newstart
                } else {
                    closest.p2
                },
                Tag::SM,
            ));
            if spacing > 0.0 {
                let mut d = closest.base.dist(&closest.p2) % spacing;
                while d < len {
                    ans.push((closest.p2.offset(angle, -d), Tag::M));
                    d += spacing;
                }
            }
            let newend = closest.p1.offset(angle, -p.overshoot2);
            ans.push((
                if p.overshoot2 < 0.0 {
                    newend
                } else {
                    closest.p1
                },
                Tag::ME,
            ));
            ans.push((newend, Tag::E));
            last = closest.p1;
            next_from = if p.use_extended_endpoint {
                newend
            } else {
                closest.p1
            };
        }
        grid.remove(idx);
        if ans.len() > MAX_PATTERN_POINTS {
            return Vec::new();
        }
        if grid.is_empty() {
            break;
        }
        idx = closest_line(next_from, &grid, min_sep, angle);
        closest = grid[idx];
    }
    ans.into_iter()
        .filter_map(|(xy, tag)| {
            frame
                .to_lla(xy, p.altitude)
                .map(|pos| GridPoint { pos, tag })
        })
        .collect()
}

/// Corridor scan along a polyline (MP `CreateCorridor`): `width` metres wide, lanes every
/// `lane_spacing`, camera points every `trigger_distance` (0 = none).
pub fn create_corridor(
    polyline: &[Lla],
    altitude: f64,
    lane_spacing: f64,
    trigger_distance: f64,
    width: f64,
    start: StartPosition,
) -> Vec<GridPoint> {
    let Some(first) = polyline.first() else {
        return Vec::new();
    };
    let lane = if lane_spacing.is_finite() {
        lane_spacing.max(0.1)
    } else {
        return Vec::new();
    };
    let spacing = if trigger_distance.is_finite() && trigger_distance > 0.0 {
        trigger_distance.max(4.0)
    } else {
        0.0
    };
    let path_len: f64 = polyline
        .windows(2)
        .map(|w| crate::geodesy::haversine_distance(w[0], w[1]))
        .sum();
    if spacing > 0.0
        && (width / lane.max(0.1) + 1.0) * (path_len / spacing + 1.0) > MAX_PATTERN_POINTS as f64
    {
        return Vec::new();
    }
    if !width.is_finite() || width < 0.0 || width / lane > 10_000.0 {
        return Vec::new();
    }
    let frame = Planar::for_point(*first);
    let mut pts: Vec<Xy> = polyline.iter().filter_map(|q| frame.to_xy(*q)).collect();
    pts.dedup_by(|a, b| a.dist(b) < 1e-6);
    if pts.len() < 2 {
        return Vec::new();
    }
    if pts.len() == 2 {
        // MP needs >= 3 points; insert the midpoint so straight corridors work
        let m = (pts[0] + pts[1]) * 0.5;
        pts.insert(1, m);
    }
    let lanes = width / lane;
    let start_lane = -((lanes / 2.0) as i64);
    let end_lane = -start_lane;
    let mut out: Vec<(Xy, Tag)> = Vec::new();
    for l in start_lane..=end_lane {
        let multi = if (l - start_lane) % 2 == 1 { -1.0 } else { 1.0 };
        if start != StartPosition::Home {
            pts.reverse();
        }
        out.extend(offset_path(&pts, lane * multi * l as f64, spacing));
        if out.len() > MAX_PATTERN_POINTS {
            return Vec::new();
        }
        if start == StartPosition::Home {
            pts.reverse();
        }
    }
    out.into_iter()
        .filter_map(|(xy, tag)| frame.to_lla(xy, altitude).map(|pos| GridPoint { pos, tag }))
        .collect()
}

/// MP `GenerateOffsetPath`.
fn offset_path(c: &[Xy], distance: f64, spacing: f64) -> Vec<(Xy, Tag)> {
    let mut ans = Vec::new();
    let mut old = Xy::default();
    for a in 0..c.len().saturating_sub(2) {
        let (prev, cur, next) = (c[a], c[a + 1], c[a + 2]);
        let b1 = prev.bearing_to(&cur);
        let b2 = cur.bearing_to(&next);
        let l1p = prev.offset(b1 + 90.0, distance);
        let l1c = cur.offset(b1 + 90.0, distance);
        let l2c = cur.offset(b2 + 90.0, distance);
        let l2n = next.offset(b2 + 90.0, distance);
        let corner = line_intersection_xy(l1p, l1c, l2c, l2n).unwrap_or(l1c);
        if a == 0 {
            ans.push((l1p, Tag::S));
            ans.push((l1p, Tag::SM));
            old = l1p;
        }
        if spacing > 0.0 {
            let len = old.dist(&corner);
            let mut d = len % spacing;
            while d < len {
                ans.push((old.offset(b1, d), Tag::M));
                d += spacing;
            }
        }
        ans.push((corner, Tag::S));
        old = corner;
        if a + 3 == c.len() {
            if spacing > 0.0 {
                let len = corner.dist(&l2n);
                let mut d = len % spacing;
                while d < len {
                    ans.push((corner.offset(b2, d), Tag::M));
                    d += spacing;
                }
            }
            ans.push((l2n, Tag::ME));
            ans.push((l2n, Tag::E));
        }
    }
    ans
}

/// Rotary / spiral pattern (MP `CreateRotary`): successive inward offsets of the polygon every
/// `lane_spacing` metres, up to `laps` laps, each lap rotated to start near the previous point.
pub fn create_rotary(
    polygon: &[Lla],
    altitude: f64,
    lane_spacing: f64,
    laps: usize,
    start: StartPosition,
    home: Option<Lla>,
    clockwise: bool,
) -> Vec<GridPoint> {
    let Some(first) = polygon.first() else {
        return Vec::new();
    };
    let lane = if lane_spacing.is_finite() {
        lane_spacing.max(0.1)
    } else {
        return Vec::new();
    };
    let frame = Planar::for_point(*first);
    let mut poly: Vec<Xy> = polygon.iter().filter_map(|q| frame.to_xy(*q)).collect();
    if poly.len() > 1 && poly.first() == poly.last() {
        poly.pop();
    }
    if poly.len() < 3 {
        return Vec::new();
    }
    // orientation: clockwise means negative signed area (x east, y north)
    let area = crate::polygon::signed_area_xy(&poly);
    if (area > 0.0) == clockwise {
        poly.reverse();
    }
    let (lo, hi) = bbox(&poly);
    let mut cursor = closest_point(
        start_xy(start, home.and_then(|h| frame.to_xy(h)), None, lo, hi),
        &poly,
    );
    let mut out = Vec::new();
    for lap in 0..laps.min(10_000) {
        let ring = if lap == 0 {
            poly.clone()
        } else {
            offset_polygon_xy(&poly, -(lane * lap as f64))
        };
        if ring.len() < 3 {
            break;
        }
        let s = closest_point(cursor, &ring);
        let si = ring.iter().position(|q| *q == s).unwrap_or(0);
        let mut rotated: Vec<Xy> = ring[si..].to_vec();
        rotated.extend_from_slice(&ring[..si]);
        rotated.push(rotated[0]);
        cursor = rotated[rotated.len() - 1];
        out.extend(rotated);
        if out.len() > MAX_PATTERN_POINTS {
            return Vec::new();
        }
    }
    out.into_iter()
        .filter_map(|xy| {
            frame
                .to_lla(xy, altitude)
                .map(|pos| GridPoint { pos, tag: Tag::S })
        })
        .collect()
}

/// Compass bearing of the polygon's longest side (MP's default grid angle), degrees [0,360).
pub fn angle_of_longest_side(polygon: &[Lla]) -> f64 {
    let Some(mut last) = polygon.last().copied() else {
        return 0.0;
    };
    let mut best = (0.0, 0.0);
    for p in polygon {
        let d = crate::geodesy::haversine_distance(*p, last);
        if d > best.0 {
            best = (d, crate::geodesy::bearing(*p, last));
        }
        last = *p;
    }
    wrap_360(best.1)
}

/// Total horizontal path length (m) of generated points.
pub fn pattern_length(points: &[GridPoint]) -> f64 {
    points
        .windows(2)
        .map(|w| crate::geodesy::haversine_distance(w[0].pos, w[1].pos))
        .sum()
}

/// Search lane angles 0..180° (1° steps) for the best lane direction ("auto best angle"):
/// fewest lanes (turns) first, then shortest flight path. Returns the angle in degrees.
pub fn best_angle(polygon: &[Lla], p: &GridParams) -> f64 {
    let mut best = (usize::MAX, f64::MAX, angle_of_longest_side(polygon));
    for a in 0..180 {
        let mut q = p.clone();
        q.angle = a as f64;
        q.trigger_distance = 0.0;
        let pts = create_grid(polygon, &q);
        if pts.is_empty() {
            continue;
        }
        let lanes = pts.iter().filter(|g| g.tag == Tag::S).count();
        let len = pattern_length(&pts);
        if lanes < best.0 || (lanes == best.0 && len < best.1 - 1e-6) {
            best = (lanes, len, a as f64);
        }
    }
    best.2
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geodesy::{destination, haversine_distance};
    use approx::assert_abs_diff_eq;
    use proptest::prelude::*;

    /// 400 m x 300 m rectangle (E-W 400 m) near Canberra.
    pub(crate) fn rect() -> Vec<Lla> {
        let o = Lla::new(-35.36, 149.16, 0.0);
        let e = destination(o, 90.0, 400.0);
        let ne = destination(e, 0.0, 300.0);
        let n = destination(o, 0.0, 300.0);
        vec![o, e, ne, n]
    }

    #[test]
    fn simple_grid_lanes() {
        let p = GridParams {
            lane_spacing: 50.0,
            angle: 0.0,
            start: StartPosition::BottomLeft,
            ..Default::default()
        };
        let pts = create_grid(&rect(), &p);
        let lanes = pts.iter().filter(|g| g.tag == Tag::S).count();
        // 400 m wide / 50 m -> 8 lanes (MP floor behaviour, lanes at 50 m offsets)
        assert!((7..=9).contains(&lanes), "{lanes}");
        // each lane ~300 m long
        let s = pts.iter().position(|g| g.tag == Tag::SM).unwrap();
        let e = pts.iter().position(|g| g.tag == Tag::ME).unwrap();
        assert_abs_diff_eq!(
            haversine_distance(pts[s].pos, pts[e].pos),
            300.0,
            epsilon = 1.0
        );
        // first point is near bottom-left corner
        assert!(haversine_distance(pts[0].pos, rect()[0]) < 60.0);
        assert!(pts.iter().all(|g| g.pos.alt == 100.0));
        // lanes alternate direction (boustrophedon)
        let starts: Vec<Lla> = pts
            .iter()
            .filter(|g| g.tag == Tag::S)
            .map(|g| g.pos)
            .collect();
        assert!((starts[0].lat - starts[1].lat).abs() > 0.002);
    }

    #[test]
    fn trigger_points_and_overshoot() {
        let p = GridParams {
            lane_spacing: 100.0,
            trigger_distance: 30.0,
            overshoot1: 20.0,
            overshoot2: 20.0,
            leadin1: 10.0,
            leadin2: 10.0,
            ..Default::default()
        };
        let pts = create_grid(&rect(), &p);
        let m = pts.iter().filter(|g| g.tag == Tag::M).count();
        let lanes = pts.iter().filter(|g| g.tag == Tag::S).count();
        assert!(m >= lanes * 9, "{m} {lanes}");
        // overshoot: E is 20 m beyond ME
        let me = pts.iter().position(|g| g.tag == Tag::ME).unwrap();
        assert_abs_diff_eq!(
            haversine_distance(pts[me].pos, pts[me + 1].pos),
            20.0,
            epsilon = 0.1
        );
        // lead-in: S is 10 m before SM
        assert_abs_diff_eq!(
            haversine_distance(pts[0].pos, pts[1].pos),
            10.0,
            epsilon = 0.1
        );
        // negative overshoot: ME == E
        let q = GridParams {
            overshoot1: -5.0,
            overshoot2: -5.0,
            leadin1: -5.0,
            leadin2: -5.0,
            ..p
        };
        let pts = create_grid(&rect(), &q);
        assert_eq!(pts[0].pos, pts[1].pos);
        let me = pts.iter().position(|g| g.tag == Tag::ME).unwrap();
        assert_eq!(pts[me].pos, pts[me + 1].pos);
    }

    #[test]
    fn angle_and_lane_separation() {
        let p = GridParams {
            lane_spacing: 50.0,
            angle: 90.0,
            ..Default::default()
        };
        let pts = create_grid(&rect(), &p);
        let lanes = pts.iter().filter(|g| g.tag == Tag::S).count();
        assert!((5..=7).contains(&lanes), "{lanes}");
        let s = pts.iter().position(|g| g.tag == Tag::SM).unwrap();
        let e = pts.iter().position(|g| g.tag == Tag::ME).unwrap();
        assert_abs_diff_eq!(
            haversine_distance(pts[s].pos, pts[e].pos),
            400.0,
            epsilon = 1.0
        );
        let q = GridParams {
            min_lane_separation: 1.0,
            ..p.clone()
        };
        let sep = create_grid(&rect(), &q);
        assert_eq!(sep.iter().filter(|g| g.tag == Tag::S).count(), lanes);
        // with separation, consecutive lanes are not adjacent
        let starts: Vec<Lla> = sep
            .iter()
            .filter(|g| g.tag == Tag::SM)
            .map(|g| g.pos)
            .collect();
        assert!(haversine_distance(starts[0], starts[1]) > 75.0);
        assert_abs_diff_eq!(angle_of_longest_side(&rect()) % 180.0, 90.0, epsilon = 0.1);
        let b = best_angle(&rect(), &p);
        assert!((b - 90.0).abs() <= 10.0, "{b}");
        assert_eq!(angle_of_longest_side(&[]), 0.0);
    }

    #[test]
    fn start_positions_and_concave() {
        let r = rect();
        for sp in [
            StartPosition::TopLeft,
            StartPosition::TopRight,
            StartPosition::BottomRight,
        ] {
            let pts = create_grid(
                &r,
                &GridParams {
                    start: sp,
                    ..Default::default()
                },
            );
            assert!(!pts.is_empty());
        }
        let home = Lla::new(-35.355, 149.17, 0.0);
        let pts = create_grid(
            &r,
            &GridParams {
                home: Some(home),
                ..Default::default()
            },
        );
        let pts2 = create_grid(
            &r,
            &GridParams {
                start: StartPosition::Point,
                start_point: Some(r[2]),
                ..Default::default()
            },
        );
        assert!(haversine_distance(pts2[0].pos, r[2]) < 60.0);
        assert!(!pts.is_empty());
        // U-shaped polygon: lanes crossing the notch are split in two
        let o = Lla::new(0.0, 0.0, 0.0);
        let pt = |e: f64, n: f64| destination(destination(o, 90.0, e), 0.0, n);
        let u = vec![
            pt(0.0, 0.0),
            pt(300.0, 0.0),
            pt(300.0, 300.0),
            pt(200.0, 300.0),
            pt(200.0, 100.0),
            pt(100.0, 100.0),
            pt(100.0, 300.0),
            pt(0.0, 300.0),
        ];
        let pts = create_grid(
            &u,
            &GridParams {
                lane_spacing: 25.0,
                angle: 90.0,
                ..Default::default()
            },
        );
        let lanes = pts.iter().filter(|g| g.tag == Tag::S).count();
        assert!(lanes >= 14, "{lanes}");
        assert!(create_grid(&[], &GridParams::default()).is_empty());
        assert!(create_grid(&u[..2], &GridParams::default()).is_empty());
        assert!(
            create_grid(
                &u,
                &GridParams {
                    angle: f64::NAN,
                    ..Default::default()
                }
            )
            .is_empty()
        );
    }

    #[test]
    fn corridor() {
        let o = Lla::new(-35.0, 149.0, 0.0);
        let line = vec![
            o,
            destination(o, 90.0, 500.0),
            destination(destination(o, 90.0, 500.0), 0.0, 500.0),
        ];
        let pts = create_corridor(&line, 80.0, 20.0, 25.0, 60.0, StartPosition::Home);
        // width 60 / 20 -> lanes -1..=1 = 3 passes
        assert_eq!(pts.iter().filter(|g| g.tag == Tag::E).count(), 3);
        assert!(pts.iter().any(|g| g.tag == Tag::M));
        assert!(pts.iter().all(|g| g.pos.alt == 80.0));
        let two = create_corridor(&line[..2], 80.0, 20.0, 0.0, 0.0, StartPosition::BottomLeft);
        assert_eq!(two.iter().filter(|g| g.tag == Tag::E).count(), 1);
        assert!(create_corridor(&line[..1], 80.0, 20.0, 0.0, 0.0, StartPosition::Home).is_empty());
        assert!(create_corridor(&line, 80.0, 20.0, 0.0, f64::NAN, StartPosition::Home).is_empty());
    }

    #[test]
    fn rotary() {
        let pts = create_rotary(
            &rect(),
            50.0,
            40.0,
            10,
            StartPosition::BottomLeft,
            None,
            true,
        );
        assert!(pts.len() >= 5 * 3);
        // laps shrink: last point closer to centre than first
        let c = crate::polygon::polygon_centroid(&rect()).unwrap();
        assert!(haversine_distance(pts[pts.len() - 1].pos, c) < haversine_distance(pts[0].pos, c));
        assert!(
            create_rotary(
                &rect()[..2],
                50.0,
                40.0,
                3,
                StartPosition::Home,
                None,
                false
            )
            .is_empty()
        );
        let ccw = create_rotary(
            &rect(),
            50.0,
            40.0,
            1,
            StartPosition::Home,
            Some(rect()[0]),
            false,
        );
        assert_eq!(ccw.len(), 5);
        assert_eq!(pattern_length(&ccw).round(), 1400.0);
    }

    proptest! {
        #![proptest_config(ProptestConfig::with_cases(48))]
        #[test]
        fn grid_never_panics(pts in prop::collection::vec((-60.0f64..60.0, -170.0f64..170.0), 0..8),
                             spacing in -10.0f64..500.0, angle in -720.0f64..720.0, trig in -5.0f64..100.0) {
            let base: Vec<Lla> = pts.iter().map(|(a, b)| Lla::new(a / 10000.0 + 10.0, b / 10000.0 + 10.0, 0.0)).collect();
            let p = GridParams { lane_spacing: spacing, angle, trigger_distance: trig, min_lane_separation: 1.0, ..Default::default() };
            let _ = create_grid(&base, &p);
            let _ = create_corridor(&base, 50.0, spacing, trig, 100.0, StartPosition::TopLeft);
            let _ = create_rotary(&base, 50.0, spacing, 5, StartPosition::Home, None, true);
        }
    }
}
