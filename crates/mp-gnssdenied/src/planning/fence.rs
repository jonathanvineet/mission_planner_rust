//! Local-frame geofences (polygons, cylinders; inclusion or exclusion) and 3D no-go volumes.

use serde::{Deserialize, Serialize};

use crate::frames::Ned;

/// Horizontal fence. Inclusion fences must contain the vehicle; exclusion fences must not.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum Geofence {
    Polygon {
        vertices: Vec<Ned>,
        inclusion: bool,
    },
    Cylinder {
        center: Ned,
        radius: f64,
        inclusion: bool,
    },
}

/// Ray-casting point-in-polygon on (n, e). Degenerate polygons (< 3 vertices) contain nothing.
pub fn point_in_polygon(p: Ned, poly: &[Ned]) -> bool {
    if poly.len() < 3 {
        return false;
    }
    let mut inside = false;
    let mut j = poly.len() - 1;
    for i in 0..poly.len() {
        let (a, b) = (poly[i], poly[j]);
        if (a.e > p.e) != (b.e > p.e) {
            let n_cross = (b.n - a.n) * (p.e - a.e) / (b.e - a.e) + a.n;
            if p.n < n_cross {
                inside = !inside;
            }
        }
        j = i;
    }
    inside
}

impl Geofence {
    pub fn is_inclusion(&self) -> bool {
        match self {
            Geofence::Polygon { inclusion, .. } | Geofence::Cylinder { inclusion, .. } => {
                *inclusion
            }
        }
    }
    /// True if the horizontal point lies inside the fence shape.
    pub fn contains(&self, p: Ned) -> bool {
        match self {
            Geofence::Polygon { vertices, .. } => point_in_polygon(p, vertices),
            Geofence::Cylinder { center, radius, .. } => p.distance_xy(center) <= *radius,
        }
    }
    /// True if being at `p` breaks this fence.
    pub fn violated_by(&self, p: Ned) -> bool {
        self.contains(p) != self.is_inclusion()
    }
    /// Horizontal bounding box (min, max) of the shape.
    pub fn bounds(&self) -> Option<(Ned, Ned)> {
        match self {
            Geofence::Polygon { vertices, .. } => {
                let first = vertices.first()?;
                let mut lo = *first;
                let mut hi = *first;
                for v in vertices {
                    lo.n = lo.n.min(v.n);
                    lo.e = lo.e.min(v.e);
                    hi.n = hi.n.max(v.n);
                    hi.e = hi.e.max(v.e);
                }
                Some((lo, hi))
            }
            Geofence::Cylinder { center, radius, .. } => Some((
                Ned::new(center.n - radius, center.e - radius, 0.0),
                Ned::new(center.n + radius, center.e + radius, 0.0),
            )),
        }
    }
}

/// A 3D region the vehicle must not enter. `d` is down (negative = above origin).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum NoGoVolume {
    /// Axis-aligned box between two corners.
    Box { min: Ned, max: Ned },
    /// Vertical cylinder from `d_top` (smaller d, higher) to `d_bottom`.
    Cylinder {
        center: Ned,
        radius: f64,
        d_top: f64,
        d_bottom: f64,
    },
}

impl NoGoVolume {
    pub fn contains(&self, p: Ned) -> bool {
        match self {
            NoGoVolume::Box { min, max } => {
                let (lo_n, hi_n) = (min.n.min(max.n), min.n.max(max.n));
                let (lo_e, hi_e) = (min.e.min(max.e), min.e.max(max.e));
                let (lo_d, hi_d) = (min.d.min(max.d), min.d.max(max.d));
                (lo_n..=hi_n).contains(&p.n)
                    && (lo_e..=hi_e).contains(&p.e)
                    && (lo_d..=hi_d).contains(&p.d)
            }
            NoGoVolume::Cylinder {
                center,
                radius,
                d_top,
                d_bottom,
            } => {
                let (lo, hi) = (d_top.min(*d_bottom), d_top.max(*d_bottom));
                p.distance_xy(center) <= *radius && (lo..=hi).contains(&p.d)
            }
        }
    }
    /// True if the horizontal point is inside the footprint and the vertical span `[d_a, d_b]` overlaps.
    pub fn blocks_column(&self, p: Ned, d_a: f64, d_b: f64) -> bool {
        let (lo, hi) = (d_a.min(d_b), d_a.max(d_b));
        match self {
            NoGoVolume::Box { min, max } => {
                let foot = (min.n.min(max.n)..=min.n.max(max.n)).contains(&p.n)
                    && (min.e.min(max.e)..=min.e.max(max.e)).contains(&p.e);
                foot && min.d.min(max.d) <= hi && min.d.max(max.d) >= lo
            }
            NoGoVolume::Cylinder {
                center,
                radius,
                d_top,
                d_bottom,
            } => {
                p.distance_xy(center) <= *radius
                    && d_top.min(*d_bottom) <= hi
                    && d_top.max(*d_bottom) >= lo
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn square() -> Vec<Ned> {
        vec![
            Ned::new(0.0, 0.0, 0.0),
            Ned::new(10.0, 0.0, 0.0),
            Ned::new(10.0, 10.0, 0.0),
            Ned::new(0.0, 10.0, 0.0),
        ]
    }

    #[test]
    fn polygon() {
        assert!(point_in_polygon(Ned::new(5.0, 5.0, 0.0), &square()));
        assert!(!point_in_polygon(Ned::new(15.0, 5.0, 0.0), &square()));
        assert!(!point_in_polygon(Ned::new(5.0, 5.0, 0.0), &square()[..2]));
        let inc = Geofence::Polygon {
            vertices: square(),
            inclusion: true,
        };
        assert!(inc.is_inclusion());
        assert!(!inc.violated_by(Ned::new(5.0, 5.0, 0.0)));
        assert!(inc.violated_by(Ned::new(-5.0, 5.0, 0.0)));
        assert_eq!(
            inc.bounds(),
            Some((Ned::new(0.0, 0.0, 0.0), Ned::new(10.0, 10.0, 0.0)))
        );
        assert_eq!(
            Geofence::Polygon {
                vertices: vec![],
                inclusion: true
            }
            .bounds(),
            None
        );
    }

    #[test]
    fn cylinder_fence() {
        let exc = Geofence::Cylinder {
            center: Ned::new(0.0, 0.0, 0.0),
            radius: 2.0,
            inclusion: false,
        };
        assert!(exc.violated_by(Ned::new(1.0, 1.0, 0.0)));
        assert!(!exc.violated_by(Ned::new(3.0, 0.0, 0.0)));
        assert!(exc.contains(Ned::new(0.0, 2.0, -50.0)));
        assert_eq!(exc.bounds().unwrap().0, Ned::new(-2.0, -2.0, 0.0));
    }

    #[test]
    fn volumes() {
        let b = NoGoVolume::Box {
            min: Ned::new(0.0, 0.0, -5.0),
            max: Ned::new(2.0, 2.0, 0.0),
        };
        assert!(b.contains(Ned::new(1.0, 1.0, -1.0)));
        assert!(!b.contains(Ned::new(1.0, 1.0, -6.0)));
        assert!(b.blocks_column(Ned::new(1.0, 1.0, 0.0), -10.0, -3.0));
        assert!(!b.blocks_column(Ned::new(1.0, 1.0, 0.0), -10.0, -6.0));
        assert!(!b.blocks_column(Ned::new(3.0, 1.0, 0.0), -10.0, 0.0));
        let c = NoGoVolume::Cylinder {
            center: Ned::ZERO,
            radius: 1.0,
            d_top: -10.0,
            d_bottom: -2.0,
        };
        assert!(c.contains(Ned::new(0.5, 0.0, -5.0)));
        assert!(!c.contains(Ned::new(0.5, 0.0, -1.0)));
        assert!(c.blocks_column(Ned::new(0.5, 0.0, 0.0), -3.0, -1.0));
        assert!(!c.blocks_column(Ned::new(0.5, 0.0, 0.0), -1.5, -1.0));
    }
}
