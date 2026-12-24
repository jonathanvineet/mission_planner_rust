//! ArduPilot-style Hermite spline segments (as in AC_WPNav / Mission Planner `Spline2`) for
//! previewing `NAV_SPLINE_WAYPOINT` legs on the map.

use crate::geodesy::{enu_to_lla_flat, lla_to_enu_flat};
use crate::types::{Enu, Lla};

/// How a spline segment ends (ArduPilot `spline_segment_end_type`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SegmentEnd {
    /// Vehicle stops at the destination.
    Stop,
    /// Next leg is a straight waypoint.
    Straight,
    /// Next leg is another spline.
    Spline,
}

/// Cubic Hermite coefficients for one segment in a local ENU frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HermiteSegment {
    pub c: [Enu; 4],
    /// Destination velocity, used as the next segment's origin velocity.
    pub dest_vel: Enu,
}

impl HermiteSegment {
    /// Build a segment from `origin` to `dest`. `prev_dest_vel` is the previous spline segment's
    /// destination velocity (None when stopped at the start). `next` is the following waypoint.
    pub fn new(
        origin: Enu,
        dest: Enu,
        prev_dest_vel: Option<Enu>,
        end: SegmentEnd,
        next: Enu,
    ) -> Self {
        let origin_vel = prev_dest_vel.unwrap_or((dest - origin) * 0.1);
        let dest_vel = match end {
            SegmentEnd::Stop => (dest - origin) * 0.1,
            SegmentEnd::Straight => next - dest,
            SegmentEnd::Spline => next - origin,
        };
        let vel_len = (origin_vel + dest_vel).norm();
        let pos_len = (dest - origin).norm() * 4.0;
        let (v0, v1) = if vel_len > pos_len && vel_len > 0.0 {
            let k = pos_len / vel_len;
            (origin_vel * k, dest_vel * k)
        } else {
            (origin_vel, dest_vel)
        };
        HermiteSegment {
            c: [
                origin,
                v0,
                origin * -3.0 - v0 * 2.0 + dest * 3.0 - v1,
                origin * 2.0 + v0 - dest * 2.0 + v1,
            ],
            dest_vel,
        }
    }

    /// Position at parameter `t` in [0,1].
    pub fn position(&self, t: f64) -> Enu {
        let t = t.clamp(0.0, 1.0);
        self.c[0] + self.c[1] * t + self.c[2] * (t * t) + self.c[3] * (t * t * t)
    }

    /// Velocity (d/dt) at parameter `t`.
    pub fn velocity(&self, t: f64) -> Enu {
        let t = t.clamp(0.0, 1.0);
        self.c[1] + self.c[2] * (2.0 * t) + self.c[3] * (3.0 * t * t)
    }

    /// `samples + 1` points from t=0 to t=1.
    pub fn sample(&self, samples: usize) -> Vec<Enu> {
        let n = samples.clamp(1, 10_000);
        (0..=n)
            .map(|i| self.position(i as f64 / n as f64))
            .collect()
    }
}

/// Waypoint used for path preview.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PathWaypoint {
    pub pos: Lla,
    /// True if the leg *to* this waypoint is a spline.
    pub spline: bool,
}

/// Build a map-preview polyline through `wps`: straight legs between normal waypoints and
/// sampled Hermite curves for spline legs (`samples` per spline leg). Altitudes interpolate.
pub fn path_preview(wps: &[PathWaypoint], samples: usize) -> Vec<Lla> {
    let Some(first) = wps.first() else {
        return Vec::new();
    };
    let origin = first.pos;
    let to = |p: Lla| lla_to_enu_flat(origin, p);
    let mut out = vec![first.pos];
    let mut prev_vel: Option<Enu> = None;
    for i in 1..wps.len() {
        let w = wps[i];
        if !w.spline {
            out.push(w.pos);
            prev_vel = None;
            continue;
        }
        let a = to(wps[i - 1].pos);
        let b = to(w.pos);
        let (end, next) = match wps.get(i + 1) {
            Some(n) if n.spline => (SegmentEnd::Spline, to(n.pos)),
            Some(n) => (SegmentEnd::Straight, to(n.pos)),
            None => (SegmentEnd::Stop, b),
        };
        let seg = HermiteSegment::new(a, b, prev_vel, end, next);
        out.extend(
            seg.sample(samples)
                .into_iter()
                .skip(1)
                .map(|p| enu_to_lla_flat(origin, p)),
        );
        prev_vel = if end == SegmentEnd::Spline {
            Some(seg.dest_vel)
        } else {
            None
        };
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_abs_diff_eq;

    #[test]
    fn hermite_endpoints() {
        let o = Enu::new(0.0, 0.0, 10.0);
        let d = Enu::new(100.0, 0.0, 20.0);
        let s = HermiteSegment::new(o, d, None, SegmentEnd::Stop, d);
        let p0 = s.position(0.0);
        let p1 = s.position(1.0);
        assert_abs_diff_eq!(p0.e, 0.0);
        assert_abs_diff_eq!(p1.e, 100.0, epsilon = 1e-9);
        assert_abs_diff_eq!(p1.u, 20.0, epsilon = 1e-9);
        // stopped: velocity at ends is 10 % of chord
        assert_abs_diff_eq!(s.velocity(0.0).e, 10.0, epsilon = 1e-9);
        assert_abs_diff_eq!(s.velocity(1.0).e, 10.0, epsilon = 1e-9);
        assert_eq!(s.sample(4).len(), 5);
        assert_eq!(s.sample(0).len(), 2);
    }

    #[test]
    fn velocity_scaling_and_end_types() {
        let o = Enu::new(0.0, 0.0, 0.0);
        let d = Enu::new(10.0, 0.0, 0.0);
        let far = Enu::new(10.0, 1000.0, 0.0);
        let s = HermiteSegment::new(
            o,
            d,
            Some(Enu::new(0.0, 500.0, 0.0)),
            SegmentEnd::Straight,
            far,
        );
        // scaled so |v0+v1| <= 4|chord|
        assert!((s.c[1] + s.velocity(1.0)).norm() <= 40.0 + 1e-9);
        let sp = HermiteSegment::new(o, d, None, SegmentEnd::Spline, Enu::new(20.0, 10.0, 0.0));
        assert_abs_diff_eq!(sp.dest_vel.e, 20.0);
        assert_abs_diff_eq!(sp.dest_vel.n, 10.0);
    }

    #[test]
    fn preview() {
        let p = |lat: f64, lon: f64| Lla::new(lat, lon, 50.0);
        let wps = vec![
            PathWaypoint {
                pos: p(0.0, 0.0),
                spline: false,
            },
            PathWaypoint {
                pos: p(0.001, 0.0),
                spline: true,
            },
            PathWaypoint {
                pos: p(0.001, 0.001),
                spline: true,
            },
            PathWaypoint {
                pos: p(0.0, 0.001),
                spline: false,
            },
        ];
        let path = path_preview(&wps, 10);
        assert_eq!(path.len(), 1 + 10 + 10 + 1);
        assert_abs_diff_eq!(path[10].lat, 0.001, epsilon = 1e-9);
        assert_abs_diff_eq!(path[20].lon, 0.001, epsilon = 1e-9);
        // curve deviates from the straight chord
        assert!(path[15].lat > 0.001 + 1e-7 || path[15].lat < 0.001 - 1e-7);
        assert!(path_preview(&[], 5).is_empty());
        let last_spline = path_preview(&wps[..3], 4);
        assert_eq!(last_spline.len(), 9);
    }
}
