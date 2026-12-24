//! Geofence model and checks: inclusion/exclusion polygons and circles, altitude limits,
//! breach test and signed distance to the nearest fence boundary. Semantics follow
//! ArduPilot `AC_Fence`/`AC_PolyFence_loader`: the vehicle must be inside **every**
//! inclusion zone and outside every exclusion zone.

use crate::geodesy::haversine_distance;
use crate::polygon::{LocalProjection, open_ring, point_in_polygon_xy, point_segment_distance_xy};
use crate::types::Lla;
use crate::waypoint_file::{WpRow, cmd, frame};
use serde::{Deserialize, Serialize};

/// One fence zone.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum FenceZone {
    Polygon {
        points: Vec<Lla>,
        inclusion: bool,
    },
    Circle {
        center: Lla,
        radius: f64,
        inclusion: bool,
    },
}

impl FenceZone {
    pub fn is_inclusion(&self) -> bool {
        match self {
            FenceZone::Polygon { inclusion, .. } | FenceZone::Circle { inclusion, .. } => {
                *inclusion
            }
        }
    }

    /// Signed horizontal margin (m): positive when `p` satisfies this zone, negative when breached.
    pub fn margin(&self, p: Lla) -> f64 {
        match self {
            FenceZone::Circle {
                center,
                radius,
                inclusion,
            } => {
                let d = haversine_distance(*center, p);
                if *inclusion { radius - d } else { d - radius }
            }
            FenceZone::Polygon { points, inclusion } => {
                let ring = open_ring(points);
                if ring.len() < 3 {
                    return f64::INFINITY;
                }
                let proj = LocalProjection::around(ring);
                let xy = proj.to_xy_vec(ring);
                let q = proj.to_xy(p);
                let mut d = f64::INFINITY;
                for i in 0..xy.len() {
                    d = d.min(point_segment_distance_xy(q, xy[i], xy[(i + 1) % xy.len()]));
                }
                let inside = point_in_polygon_xy(q, &xy);
                if inside == *inclusion { d } else { -d }
            }
        }
    }
}

/// Reason a position breaches the fence.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Breach {
    MaxAlt,
    MinAlt,
    /// Outside the inclusion zone with this index in [`Geofence::zones`].
    OutsideInclusion(usize),
    /// Inside the exclusion zone with this index.
    InsideExclusion(usize),
}

/// A complete fence.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct Geofence {
    pub zones: Vec<FenceZone>,
    /// Maximum altitude (m, same datum as the altitudes passed to the checks — normally relative to home).
    pub max_alt: Option<f64>,
    pub min_alt: Option<f64>,
    /// Fence return point (plane).
    pub return_point: Option<Lla>,
}

impl Geofence {
    /// All breaches for position `p` (altitude in the same datum as `max_alt`).
    pub fn breaches(&self, p: Lla) -> Vec<Breach> {
        let mut v = Vec::new();
        if self.max_alt.is_some_and(|m| p.alt > m) {
            v.push(Breach::MaxAlt);
        }
        if self.min_alt.is_some_and(|m| p.alt < m) {
            v.push(Breach::MinAlt);
        }
        for (i, z) in self.zones.iter().enumerate() {
            if z.margin(p) < 0.0 {
                v.push(if z.is_inclusion() {
                    Breach::OutsideInclusion(i)
                } else {
                    Breach::InsideExclusion(i)
                });
            }
        }
        v
    }

    /// True if `p` breaches any limit.
    pub fn is_breached(&self, p: Lla) -> bool {
        !self.breaches(p).is_empty()
    }

    /// Signed distance (m) to the nearest fence limit: positive = safe margin, negative = depth
    /// of breach. Altitude limits are included. `None` if the fence is empty.
    pub fn distance_to_fence(&self, p: Lla) -> Option<f64> {
        let mut best: Option<f64> = None;
        let mut take = |m: f64| {
            if m.is_finite() {
                best = Some(best.map_or(m, |b: f64| b.min(m)));
            }
        };
        if let Some(m) = self.max_alt {
            take(m - p.alt);
        }
        if let Some(m) = self.min_alt {
            take(p.alt - m);
        }
        for z in &self.zones {
            take(z.margin(p));
        }
        best
    }

    /// Encode as an ArduPilot fence mission list (MAV_CMD_NAV_FENCE_*), the format used by
    /// MISSION_TYPE_FENCE uploads and Mission Planner's fence `.waypoints` files.
    pub fn to_wp_rows(&self) -> Vec<WpRow> {
        let mut rows = Vec::new();
        let base = WpRow {
            frame: frame::GLOBAL,
            ..Default::default()
        };
        if let Some(r) = self.return_point {
            rows.push(WpRow {
                command: cmd::NAV_FENCE_RETURN_POINT,
                lat: r.lat,
                lon: r.lon,
                alt: r.alt as f32,
                ..base
            });
        }
        for (group, z) in self.zones.iter().enumerate() {
            match z {
                FenceZone::Polygon { points, inclusion } => {
                    let ring = open_ring(points);
                    let c = if *inclusion {
                        cmd::NAV_FENCE_POLYGON_VERTEX_INCLUSION
                    } else {
                        cmd::NAV_FENCE_POLYGON_VERTEX_EXCLUSION
                    };
                    for p in ring {
                        rows.push(WpRow {
                            command: c,
                            p1: ring.len() as f32,
                            p2: if *inclusion { group as f32 } else { 0.0 },
                            lat: p.lat,
                            lon: p.lon,
                            ..base
                        });
                    }
                }
                FenceZone::Circle {
                    center,
                    radius,
                    inclusion,
                } => rows.push(WpRow {
                    command: if *inclusion {
                        cmd::NAV_FENCE_CIRCLE_INCLUSION
                    } else {
                        cmd::NAV_FENCE_CIRCLE_EXCLUSION
                    },
                    p1: *radius as f32,
                    lat: center.lat,
                    lon: center.lon,
                    ..base
                }),
            }
        }
        crate::waypoint_file::renumber(&mut rows);
        rows
    }

    /// Decode a fence mission list. Unknown commands are ignored; polygons are grouped by the
    /// vertex count in param1.
    pub fn from_wp_rows(rows: &[WpRow]) -> Geofence {
        let mut g = Geofence::default();
        let mut i = 0;
        while i < rows.len() {
            let r = rows[i];
            match r.command {
                cmd::NAV_FENCE_RETURN_POINT => g.return_point = Some(r.lla()),
                cmd::NAV_FENCE_CIRCLE_INCLUSION | cmd::NAV_FENCE_CIRCLE_EXCLUSION => {
                    g.zones.push(FenceZone::Circle {
                        center: r.lla().with_alt(0.0),
                        radius: r.p1 as f64,
                        inclusion: r.command == cmd::NAV_FENCE_CIRCLE_INCLUSION,
                    })
                }
                cmd::NAV_FENCE_POLYGON_VERTEX_INCLUSION
                | cmd::NAV_FENCE_POLYGON_VERTEX_EXCLUSION => {
                    let n = if r.p1.is_finite() && r.p1 >= 1.0 {
                        (r.p1 as usize).min(rows.len() - i)
                    } else {
                        1
                    };
                    let pts: Vec<Lla> = rows[i..i + n]
                        .iter()
                        .take_while(|q| q.command == r.command)
                        .map(|q| Lla::new(q.lat, q.lon, 0.0))
                        .collect();
                    let used = pts.len().max(1);
                    g.zones.push(FenceZone::Polygon {
                        points: pts,
                        inclusion: r.command == cmd::NAV_FENCE_POLYGON_VERTEX_INCLUSION,
                    });
                    i += used;
                    continue;
                }
                _ => {}
            }
            i += 1;
        }
        g
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_abs_diff_eq;

    fn square(lat: f64, lon: f64, d: f64) -> Vec<Lla> {
        vec![
            Lla::new(lat, lon, 0.0),
            Lla::new(lat, lon + d, 0.0),
            Lla::new(lat + d, lon + d, 0.0),
            Lla::new(lat + d, lon, 0.0),
        ]
    }

    fn fence() -> Geofence {
        Geofence {
            zones: vec![
                FenceZone::Polygon {
                    points: square(0.0, 0.0, 0.01),
                    inclusion: true,
                },
                FenceZone::Circle {
                    center: Lla::new(0.005, 0.005, 0.0),
                    radius: 100.0,
                    inclusion: false,
                },
            ],
            max_alt: Some(120.0),
            min_alt: Some(-5.0),
            return_point: Some(Lla::new(0.001, 0.001, 30.0)),
        }
    }

    #[test]
    fn breach_tests() {
        let f = fence();
        assert!(!f.is_breached(Lla::new(0.002, 0.002, 50.0)));
        assert_eq!(
            f.breaches(Lla::new(0.002, 0.002, 150.0)),
            vec![Breach::MaxAlt]
        );
        assert_eq!(
            f.breaches(Lla::new(0.002, 0.002, -10.0)),
            vec![Breach::MinAlt]
        );
        assert_eq!(
            f.breaches(Lla::new(0.02, 0.002, 50.0)),
            vec![Breach::OutsideInclusion(0)]
        );
        assert_eq!(
            f.breaches(Lla::new(0.005, 0.005, 50.0)),
            vec![Breach::InsideExclusion(1)]
        );
        assert!(f.zones[0].is_inclusion());
    }

    #[test]
    fn distances() {
        let f = fence();
        // near the south edge, 0.0001 deg north of it -> ~11.1 m margin
        let d = f.distance_to_fence(Lla::new(0.0001, 0.003, 10.0)).unwrap();
        assert_abs_diff_eq!(d, 11.1, epsilon = 0.2);
        let d = f.distance_to_fence(Lla::new(-0.0001, 0.003, 10.0)).unwrap();
        assert_abs_diff_eq!(d, -11.1, epsilon = 0.2);
        // inside exclusion circle centre: -100
        let d = f.distance_to_fence(Lla::new(0.005, 0.005, 10.0)).unwrap();
        assert_abs_diff_eq!(d, -100.0, epsilon = 0.01);
        // altitude dominates
        let d = f.distance_to_fence(Lla::new(0.002, 0.002, 119.0)).unwrap();
        assert_abs_diff_eq!(d, 1.0, epsilon = 1e-9);
        assert_eq!(Geofence::default().distance_to_fence(Lla::default()), None);
        let degenerate = FenceZone::Polygon {
            points: vec![Lla::default()],
            inclusion: true,
        };
        assert_eq!(degenerate.margin(Lla::default()), f64::INFINITY);
        let inc = FenceZone::Circle {
            center: Lla::default(),
            radius: 50.0,
            inclusion: true,
        };
        assert!(inc.margin(Lla::default()) > 49.0);
    }

    #[test]
    fn wp_rows_roundtrip() {
        let f = fence();
        let rows = f.to_wp_rows();
        assert_eq!(rows.len(), 1 + 4 + 1);
        assert_eq!(rows[0].command, cmd::NAV_FENCE_RETURN_POINT);
        assert_eq!(rows[1].p1, 4.0);
        let g = Geofence::from_wp_rows(&rows);
        assert_eq!(g.zones.len(), 2);
        assert_eq!(g.return_point.map(|p| p.lat), Some(0.001));
        match &g.zones[0] {
            FenceZone::Polygon { points, inclusion } => {
                assert!(*inclusion);
                assert_eq!(points.len(), 4);
            }
            _ => panic!(),
        }
        // malformed vertex counts never panic
        let bad = vec![
            WpRow {
                command: cmd::NAV_FENCE_POLYGON_VERTEX_EXCLUSION,
                p1: 99.0,
                ..Default::default()
            },
            WpRow {
                command: cmd::NAV_FENCE_POLYGON_VERTEX_INCLUSION,
                p1: f32::NAN,
                ..Default::default()
            },
            WpRow::default(),
        ];
        let g = Geofence::from_wp_rows(&bad);
        assert_eq!(g.zones.len(), 2);
    }
}
