//! Geofence and rally-point helpers: convert between friendly shapes and the MAVLink mission-protocol items
//! (`MAV_MISSION_TYPE_FENCE` / `MAV_MISSION_TYPE_RALLY`), plus simple containment checks.

use mavlink::dialects::ardupilotmega::{MavCmd, MavFrame};
use serde::{Deserialize, Serialize};

use crate::error::{CoreError, Result};
use crate::mission::{MissionItem, MissionType};
use crate::util::{deg_to_e7, e7_to_deg};

/// A fence element. Coordinates are degrees.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum FenceShape {
    /// Polygon (≥ 3 vertices) the vehicle must stay inside (`inclusion`) or outside of.
    Polygon {
        inclusion: bool,
        points: Vec<(f64, f64)>,
    },
    /// Circle of `radius` metres.
    Circle {
        inclusion: bool,
        lat: f64,
        lon: f64,
        radius: f32,
    },
    /// Where to fly on breach (alt metres relative to home).
    ReturnPoint { lat: f64, lon: f64, alt: f32 },
}

/// A rally (safe landing) point: degrees, metres relative to home.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct RallyPoint {
    pub lat: f64,
    pub lon: f64,
    pub alt: f32,
}

#[allow(
    clippy::too_many_arguments,
    reason = "mirrors the MAVLink mission item fields one to one"
)]
fn item(
    cmd: MavCmd,
    frame: MavFrame,
    p1: f32,
    p2: f32,
    lat: f64,
    lon: f64,
    z: f32,
    mt: MissionType,
) -> MissionItem {
    MissionItem {
        command: cmd,
        frame,
        param1: p1,
        param2: p2,
        x: deg_to_e7(lat),
        y: deg_to_e7(lon),
        z,
        mission_type: mt,
        ..Default::default()
    }
}

/// Shapes → fence items (seq numbered from 0).
pub fn fence_to_items(shapes: &[FenceShape]) -> Result<Vec<MissionItem>> {
    let mut out = Vec::new();
    for (group, s) in shapes.iter().enumerate() {
        match s {
            FenceShape::Polygon { inclusion, points } => {
                if points.len() < 3 {
                    return Err(CoreError::InvalidArgument(
                        "fence polygon needs at least 3 points".into(),
                    ));
                }
                let cmd = if *inclusion {
                    MavCmd::MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION
                } else {
                    MavCmd::MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION
                };
                for (lat, lon) in points {
                    out.push(item(
                        cmd,
                        MavFrame::MAV_FRAME_GLOBAL,
                        points.len() as f32,
                        group as f32,
                        *lat,
                        *lon,
                        0.0,
                        MissionType::Fence,
                    ));
                }
            }
            FenceShape::Circle {
                inclusion,
                lat,
                lon,
                radius,
            } => {
                if radius.is_nan() || *radius <= 0.0 {
                    return Err(CoreError::InvalidArgument(
                        "fence circle radius must be > 0".into(),
                    ));
                }
                let cmd = if *inclusion {
                    MavCmd::MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION
                } else {
                    MavCmd::MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION
                };
                out.push(item(
                    cmd,
                    MavFrame::MAV_FRAME_GLOBAL,
                    *radius,
                    group as f32,
                    *lat,
                    *lon,
                    0.0,
                    MissionType::Fence,
                ));
            }
            FenceShape::ReturnPoint { lat, lon, alt } => {
                out.push(item(
                    MavCmd::MAV_CMD_NAV_FENCE_RETURN_POINT,
                    MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT,
                    0.0,
                    0.0,
                    *lat,
                    *lon,
                    *alt,
                    MissionType::Fence,
                ));
            }
        }
    }
    for (i, it) in out.iter_mut().enumerate() {
        it.seq = i as u16;
    }
    Ok(out)
}

/// Fence items → shapes. Polygon vertices are grouped by their declared vertex count (param1).
pub fn items_to_fence(items: &[MissionItem]) -> Result<Vec<FenceShape>> {
    let mut out = Vec::new();
    let mut i = 0usize;
    while let Some(it) = items.get(i) {
        let (lat, lon) = (e7_to_deg(it.x), e7_to_deg(it.y));
        match it.command {
            MavCmd::MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION
            | MavCmd::MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION => {
                let n = it.param1.max(0.0) as usize;
                if n < 3 {
                    return Err(CoreError::Parse(format!(
                        "fence item {i}: polygon vertex count {n} < 3"
                    )));
                }
                let slice = items.get(i..i + n).ok_or_else(|| {
                    CoreError::Parse(format!("fence item {i}: polygon truncated"))
                })?;
                if slice.iter().any(|v| v.command != it.command) {
                    return Err(CoreError::Parse(format!(
                        "fence item {i}: mixed polygon vertices"
                    )));
                }
                out.push(FenceShape::Polygon {
                    inclusion: it.command == MavCmd::MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION,
                    points: slice
                        .iter()
                        .map(|v| (e7_to_deg(v.x), e7_to_deg(v.y)))
                        .collect(),
                });
                i += n;
                continue;
            }
            MavCmd::MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION
            | MavCmd::MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION => out.push(FenceShape::Circle {
                inclusion: it.command == MavCmd::MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION,
                lat,
                lon,
                radius: it.param1,
            }),
            MavCmd::MAV_CMD_NAV_FENCE_RETURN_POINT => out.push(FenceShape::ReturnPoint {
                lat,
                lon,
                alt: it.z,
            }),
            other => {
                return Err(CoreError::Parse(format!(
                    "fence item {i}: unexpected {other:?}"
                )));
            }
        }
        i += 1;
    }
    Ok(out)
}

/// Rally points → items.
pub fn rally_to_items(points: &[RallyPoint]) -> Vec<MissionItem> {
    points
        .iter()
        .enumerate()
        .map(|(i, p)| {
            let mut it = item(
                MavCmd::MAV_CMD_NAV_RALLY_POINT,
                MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT,
                0.0,
                0.0,
                p.lat,
                p.lon,
                p.alt,
                MissionType::Rally,
            );
            it.seq = i as u16;
            it
        })
        .collect()
}

/// Items → rally points (non-rally items are skipped).
pub fn items_to_rally(items: &[MissionItem]) -> Vec<RallyPoint> {
    items
        .iter()
        .filter(|i| i.command == MavCmd::MAV_CMD_NAV_RALLY_POINT)
        .map(|i| RallyPoint {
            lat: e7_to_deg(i.x),
            lon: e7_to_deg(i.y),
            alt: i.z,
        })
        .collect()
}

/// Ray-casting point-in-polygon on lat/lon (fine for fence-sized areas away from the poles/antimeridian).
pub fn point_in_polygon(lat: f64, lon: f64, poly: &[(f64, f64)]) -> bool {
    let n = poly.len();
    if n < 3 {
        return false;
    }
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let (yi, xi) = poly[i];
        let (yj, xj) = poly[j];
        if (yi > lat) != (yj > lat) && lon < (xj - xi) * (lat - yi) / (yj - yi) + xi {
            inside = !inside;
        }
        j = i;
    }
    inside
}

fn dist_m(lat1: f64, lon1: f64, lat2: f64, lon2: f64) -> f64 {
    let r = 6_371_008.8;
    let (p1, p2) = (lat1.to_radians(), lat2.to_radians());
    let a = ((p2 - p1) / 2.0).sin().powi(2)
        + p1.cos() * p2.cos() * ((lon2 - lon1).to_radians() / 2.0).sin().powi(2);
    2.0 * r * a.sqrt().min(1.0).asin()
}

/// Would a vehicle at `lat, lon` be inside the fence? (inside every inclusion zone, outside every exclusion).
/// With no inclusion zones only exclusions apply.
pub fn is_inside_fence(shapes: &[FenceShape], lat: f64, lon: f64) -> bool {
    for s in shapes {
        let inside = match s {
            FenceShape::Polygon { points, .. } => point_in_polygon(lat, lon, points),
            FenceShape::Circle {
                lat: clat,
                lon: clon,
                radius,
                ..
            } => dist_m(lat, lon, *clat, *clon) <= *radius as f64,
            FenceShape::ReturnPoint { .. } => continue,
        };
        let inclusion = matches!(
            s,
            FenceShape::Polygon {
                inclusion: true,
                ..
            } | FenceShape::Circle {
                inclusion: true,
                ..
            }
        );
        if inclusion != inside {
            return false;
        }
    }
    true
}

#[cfg(test)]
mod tests {
    use super::*;

    fn square() -> Vec<(f64, f64)> {
        vec![
            (-35.0, 149.0),
            (-35.0, 149.01),
            (-35.01, 149.01),
            (-35.01, 149.0),
        ]
    }

    #[test]
    fn fence_roundtrip() {
        let shapes = vec![
            FenceShape::Polygon {
                inclusion: true,
                points: square(),
            },
            FenceShape::Circle {
                inclusion: false,
                lat: -35.005,
                lon: 149.005,
                radius: 50.0,
            },
            FenceShape::ReturnPoint {
                lat: -35.002,
                lon: 149.002,
                alt: 30.0,
            },
        ];
        let items = fence_to_items(&shapes).unwrap();
        assert_eq!(items.len(), 6);
        assert_eq!(items[5].seq, 5);
        assert!(items.iter().all(|i| i.mission_type == MissionType::Fence));
        let back = items_to_fence(&items).unwrap();
        assert_eq!(back.len(), 3);
        if let FenceShape::Polygon { points, inclusion } = &back[0] {
            assert!(*inclusion);
            assert!((points[2].0 + 35.01).abs() < 1e-7);
        } else {
            panic!()
        }
        assert!(
            fence_to_items(&[FenceShape::Polygon {
                inclusion: true,
                points: vec![(0.0, 0.0)]
            }])
            .is_err()
        );
        assert!(
            fence_to_items(&[FenceShape::Circle {
                inclusion: true,
                lat: 0.0,
                lon: 0.0,
                radius: f32::NAN
            }])
            .is_err()
        );
        assert!(items_to_fence(&items[..2]).is_err());
        let mut bad = items.clone();
        bad[0].command = MavCmd::MAV_CMD_NAV_WAYPOINT;
        assert!(items_to_fence(&bad).is_err());
        let mut bad2 = items.clone();
        bad2[0].param1 = 1.0;
        assert!(items_to_fence(&bad2).is_err());
        let mut mixed = items.clone();
        mixed[1].command = MavCmd::MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION;
        assert!(items_to_fence(&mixed).is_err());
    }

    #[test]
    fn rally_roundtrip() {
        let pts = vec![
            RallyPoint {
                lat: 1.0,
                lon: 2.0,
                alt: 30.0,
            },
            RallyPoint {
                lat: -1.0,
                lon: -2.0,
                alt: 40.0,
            },
        ];
        let items = rally_to_items(&pts);
        assert_eq!(items[1].seq, 1);
        assert_eq!(items_to_rally(&items), pts);
    }

    #[test]
    fn containment() {
        assert!(point_in_polygon(-35.005, 149.005, &square()));
        assert!(!point_in_polygon(-35.02, 149.005, &square()));
        assert!(!point_in_polygon(0.0, 0.0, &[]));
        let shapes = vec![
            FenceShape::Polygon {
                inclusion: true,
                points: square(),
            },
            FenceShape::Circle {
                inclusion: false,
                lat: -35.005,
                lon: 149.005,
                radius: 50.0,
            },
            FenceShape::ReturnPoint {
                lat: 0.0,
                lon: 0.0,
                alt: 0.0,
            },
        ];
        assert!(!is_inside_fence(&shapes, -35.005, 149.005));
        assert!(is_inside_fence(&shapes, -35.001, 149.001));
        assert!(!is_inside_fence(&shapes, -36.0, 149.0));
        assert!(is_inside_fence(&[], 0.0, 0.0));
    }
}
