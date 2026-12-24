//! Pure logic behind the GNSS-denied screen: estimator grading and local-frame path planning.
//!
//! `mp-gnssdenied` is the long-term owner of this logic; the real backend may supply its own
//! grade, but the local planner (occupancy grid + A*) is used directly by the UI.

use crate::backend::Grade;

/// Inputs for grading the navigation estimator.
#[derive(Debug, Clone, Default)]
pub struct EstimatorInputs {
    pub vel_var: f32,
    pub pos_var: f32,
    pub hgt_var: f32,
    pub mag_var: f32,
    /// Whether the active source set uses external navigation.
    pub using_vio: bool,
    pub vio_tracking: bool,
    pub vio_quality_pct: f32,
    pub vio_features: u32,
    pub vio_rate_hz: f32,
    pub vio_latency_ms: f32,
    pub drift_m: f32,
    /// Whether the active source set uses GPS.
    pub using_gps: bool,
    pub gps_sats: u8,
    pub gps_hdop: f32,
}

fn bump(g: &mut Grade, to: Grade) {
    if to > *g {
        *g = to;
    }
}

/// Grade the estimator and explain why. Thresholds follow ArduPilot's EKF failsafe conventions
/// (variance 0.5 = warning, 0.8 = failsafe) and typical VIO integration guidance.
pub fn grade_estimator(i: &EstimatorInputs) -> (Grade, Vec<String>) {
    let mut g = Grade::Good;
    let mut reasons = Vec::new();
    let var_checks = [
        ("velocity", i.vel_var),
        ("horizontal position", i.pos_var),
        ("height", i.hgt_var),
        ("compass", i.mag_var),
    ];
    for (name, v) in var_checks {
        if v >= 0.8 {
            bump(&mut g, Grade::Bad);
            reasons.push(format!(
                "EKF {name} variance {v:.2} ≥ 0.80 (failsafe level)"
            ));
        } else if v >= 0.5 {
            bump(&mut g, Grade::Poor);
            reasons.push(format!("EKF {name} variance {v:.2} ≥ 0.50"));
        } else if v >= 0.3 {
            bump(&mut g, Grade::Fair);
            reasons.push(format!("EKF {name} variance {v:.2} elevated"));
        }
    }
    if i.using_vio {
        if !i.vio_tracking {
            bump(&mut g, Grade::Bad);
            reasons.push("VIO has lost tracking while it is the active position source".into());
        } else {
            if i.vio_quality_pct < 30.0 {
                bump(&mut g, Grade::Poor);
                reasons.push(format!("VIO quality {:.0}% < 30%", i.vio_quality_pct));
            } else if i.vio_quality_pct < 60.0 {
                bump(&mut g, Grade::Fair);
                reasons.push(format!("VIO quality {:.0}% < 60%", i.vio_quality_pct));
            }
            if i.vio_features < 40 {
                bump(&mut g, Grade::Fair);
                reasons.push(format!("Only {} tracked features (< 40)", i.vio_features));
            }
            if i.vio_rate_hz < 10.0 {
                bump(&mut g, Grade::Poor);
                reasons.push(format!("VIO rate {:.1} Hz < 10 Hz", i.vio_rate_hz));
            } else if i.vio_rate_hz < 20.0 {
                bump(&mut g, Grade::Fair);
                reasons.push(format!("VIO rate {:.1} Hz < 20 Hz", i.vio_rate_hz));
            }
            if i.vio_latency_ms > 150.0 {
                bump(&mut g, Grade::Poor);
                reasons.push(format!(
                    "VIO latency {:.0} ms > 150 ms (check time sync)",
                    i.vio_latency_ms
                ));
            } else if i.vio_latency_ms > 80.0 {
                bump(&mut g, Grade::Fair);
                reasons.push(format!("VIO latency {:.0} ms > 80 ms", i.vio_latency_ms));
            }
        }
        if i.drift_m > 5.0 {
            bump(&mut g, Grade::Poor);
            reasons.push(format!("Estimated drift {:.1} m > 5 m", i.drift_m));
        } else if i.drift_m > 2.0 {
            bump(&mut g, Grade::Fair);
            reasons.push(format!("Estimated drift {:.1} m > 2 m", i.drift_m));
        }
    }
    if i.using_gps {
        if i.gps_sats < 6 {
            bump(&mut g, Grade::Bad);
            reasons.push(format!(
                "GPS is the active source but only {} satellites",
                i.gps_sats
            ));
        } else if i.gps_hdop > 2.0 {
            bump(&mut g, Grade::Fair);
            reasons.push(format!("GPS HDOP {:.1} > 2.0", i.gps_hdop));
        }
    }
    if reasons.is_empty() {
        reasons.push("All estimator checks nominal".into());
    }
    (g, reasons)
}

/// Grade GNSS reception on its own.
pub fn grade_gnss(sats: u8, hdop: f32, fix_type: u8) -> Grade {
    if fix_type < 3 || sats < 5 {
        Grade::Bad
    } else if sats < 8 || hdop > 2.0 {
        Grade::Poor
    } else if sats < 11 || hdop > 1.2 {
        Grade::Fair
    } else {
        Grade::Good
    }
}

// ---------------------------------------------------------------------------------------------
// Local-frame planning on an occupancy grid
// ---------------------------------------------------------------------------------------------

/// Occupancy grid in the local NED frame. Cell (0,0) is at `origin_ne` (metres); x = east,
/// y = north, row-major. `true` = blocked.
#[derive(Debug, Clone)]
pub struct OccupancyGrid {
    pub width: usize,
    pub height: usize,
    pub resolution_m: f32,
    /// North/East of the cell (0,0) corner.
    pub origin_ne: [f32; 2],
    pub blocked: Vec<bool>,
}

impl OccupancyGrid {
    pub fn new(width: usize, height: usize, resolution_m: f32, origin_ne: [f32; 2]) -> Self {
        OccupancyGrid {
            width,
            height,
            resolution_m: resolution_m.max(0.01),
            origin_ne,
            blocked: vec![false; width * height],
        }
    }

    /// Build from luminance samples (0 = black = wall). `threshold` is 0..255.
    pub fn from_luma(
        width: usize,
        height: usize,
        luma: &[u8],
        threshold: u8,
        resolution_m: f32,
        origin_ne: [f32; 2],
    ) -> Self {
        let mut g = Self::new(width, height, resolution_m, origin_ne);
        for (i, b) in g.blocked.iter_mut().enumerate() {
            *b = luma.get(i).is_some_and(|&l| l < threshold);
        }
        g
    }

    pub fn cell_of(&self, n: f32, e: f32) -> Option<(usize, usize)> {
        let x = ((e - self.origin_ne[1]) / self.resolution_m).floor();
        let y = ((n - self.origin_ne[0]) / self.resolution_m).floor();
        if x < 0.0 || y < 0.0 {
            return None;
        }
        let (x, y) = (x as usize, y as usize);
        (x < self.width && y < self.height).then_some((x, y))
    }

    pub fn center_of(&self, x: usize, y: usize) -> [f32; 2] {
        [
            self.origin_ne[0] + (y as f32 + 0.5) * self.resolution_m,
            self.origin_ne[1] + (x as f32 + 0.5) * self.resolution_m,
        ]
    }

    pub fn is_blocked(&self, x: usize, y: usize) -> bool {
        self.blocked
            .get(y * self.width + x)
            .copied()
            .unwrap_or(true)
    }

    pub fn set_blocked(&mut self, x: usize, y: usize, v: bool) {
        if x < self.width && y < self.height {
            if let Some(c) = self.blocked.get_mut(y * self.width + x) {
                *c = v;
            }
        }
    }

    /// Mark every cell whose centre is inside the polygon (N/E vertices) as blocked.
    pub fn block_polygon(&mut self, poly_ne: &[[f32; 2]]) {
        let poly: Vec<(f64, f64)> = poly_ne.iter().map(|p| (p[1] as f64, p[0] as f64)).collect();
        for y in 0..self.height {
            for x in 0..self.width {
                let c = self.center_of(x, y);
                if crate::geo::point_in_polygon((c[1] as f64, c[0] as f64), &poly) {
                    self.set_blocked(x, y, true);
                }
            }
        }
    }

    /// Block everything outside the polygon (geofence).
    pub fn block_outside(&mut self, poly_ne: &[[f32; 2]]) {
        if poly_ne.len() < 3 {
            return;
        }
        let poly: Vec<(f64, f64)> = poly_ne.iter().map(|p| (p[1] as f64, p[0] as f64)).collect();
        for y in 0..self.height {
            for x in 0..self.width {
                let c = self.center_of(x, y);
                if !crate::geo::point_in_polygon((c[1] as f64, c[0] as f64), &poly) {
                    self.set_blocked(x, y, true);
                }
            }
        }
    }

    /// Grow obstacles by `cells` (vehicle radius).
    pub fn inflate(&self, cells: usize) -> OccupancyGrid {
        if cells == 0 {
            return self.clone();
        }
        let mut out = self.clone();
        let r = cells as isize;
        for y in 0..self.height {
            for x in 0..self.width {
                if !self.is_blocked(x, y) {
                    continue;
                }
                for dy in -r..=r {
                    for dx in -r..=r {
                        let (nx, ny) = (x as isize + dx, y as isize + dy);
                        if nx >= 0 && ny >= 0 {
                            out.set_blocked(nx as usize, ny as usize, true);
                        }
                    }
                }
            }
        }
        out
    }
}

/// A* on the grid (8-connected, no corner cutting). Returns cell path including start and goal.
pub fn astar(
    grid: &OccupancyGrid,
    start: (usize, usize),
    goal: (usize, usize),
) -> Option<Vec<(usize, usize)>> {
    use std::cmp::Ordering;
    use std::collections::BinaryHeap;

    #[derive(PartialEq)]
    struct Node(f32, usize);
    impl Eq for Node {}
    impl PartialOrd for Node {
        fn partial_cmp(&self, o: &Self) -> Option<Ordering> {
            Some(self.cmp(o))
        }
    }
    impl Ord for Node {
        fn cmp(&self, o: &Self) -> Ordering {
            o.0.partial_cmp(&self.0).unwrap_or(Ordering::Equal)
        }
    }

    let (w, h) = (grid.width, grid.height);
    if start.0 >= w || start.1 >= h || goal.0 >= w || goal.1 >= h {
        return None;
    }
    if grid.is_blocked(goal.0, goal.1) || grid.is_blocked(start.0, start.1) {
        return None;
    }
    let idx = |x: usize, y: usize| y * w + x;
    let heur = |x: usize, y: usize| {
        let dx = (x as f32 - goal.0 as f32).abs();
        let dy = (y as f32 - goal.1 as f32).abs();
        (dx + dy) + (std::f32::consts::SQRT_2 - 2.0) * dx.min(dy)
    };
    let mut g = vec![f32::INFINITY; w * h];
    let mut came = vec![usize::MAX; w * h];
    let mut open = BinaryHeap::new();
    let s = idx(start.0, start.1);
    g[s] = 0.0;
    open.push(Node(heur(start.0, start.1), s));
    while let Some(Node(_, cur)) = open.pop() {
        let (cx, cy) = (cur % w, cur / w);
        if (cx, cy) == goal {
            let mut path = vec![(cx, cy)];
            let mut c = cur;
            while came[c] != usize::MAX {
                c = came[c];
                path.push((c % w, c / w));
            }
            path.reverse();
            return Some(path);
        }
        for dy in -1isize..=1 {
            for dx in -1isize..=1 {
                if dx == 0 && dy == 0 {
                    continue;
                }
                let (nx, ny) = (cx as isize + dx, cy as isize + dy);
                if nx < 0 || ny < 0 || nx as usize >= w || ny as usize >= h {
                    continue;
                }
                let (nx, ny) = (nx as usize, ny as usize);
                if grid.is_blocked(nx, ny) {
                    continue;
                }
                if dx != 0 && dy != 0 && (grid.is_blocked(cx, ny) || grid.is_blocked(nx, cy)) {
                    continue;
                }
                let step = if dx != 0 && dy != 0 {
                    std::f32::consts::SQRT_2
                } else {
                    1.0
                };
                let ng = g[cur] + step;
                let ni = idx(nx, ny);
                if ng < g[ni] {
                    g[ni] = ng;
                    came[ni] = cur;
                    open.push(Node(ng + heur(nx, ny), ni));
                }
            }
        }
    }
    None
}

/// Remove intermediate cells that lie on straight lines (keeps turning points only).
pub fn simplify_path(path: &[(usize, usize)]) -> Vec<(usize, usize)> {
    if path.len() <= 2 {
        return path.to_vec();
    }
    let mut out = vec![path[0]];
    for w in path.windows(3) {
        let d1 = (
            w[1].0 as isize - w[0].0 as isize,
            w[1].1 as isize - w[0].1 as isize,
        );
        let d2 = (
            w[2].0 as isize - w[1].0 as isize,
            w[2].1 as isize - w[1].1 as isize,
        );
        if d1 != d2 {
            out.push(w[1]);
        }
    }
    if let Some(last) = path.last() {
        out.push(*last);
    }
    out
}

/// Plan through a sequence of goals (N/E metres). Returns the N/E waypoints of the combined,
/// simplified path, or the index of the first unreachable goal.
pub fn plan_route(
    grid: &OccupancyGrid,
    start_ne: [f32; 2],
    goals: &[[f32; 2]],
    inflate_cells: usize,
) -> Result<Vec<[f32; 2]>, usize> {
    let g = grid.inflate(inflate_cells);
    let mut out = Vec::new();
    let mut cur = g.cell_of(start_ne[0], start_ne[1]).ok_or(0usize)?;
    for (i, goal) in goals.iter().enumerate() {
        let gc = g.cell_of(goal[0], goal[1]).ok_or(i)?;
        let p = astar(&g, cur, gc).ok_or(i)?;
        let simp = simplify_path(&p);
        for (k, c) in simp.iter().enumerate() {
            if k == 0 && !out.is_empty() {
                continue;
            }
            out.push(g.center_of(c.0, c.1));
        }
        if let Some(last) = out.last_mut() {
            *last = *goal;
        }
        cur = gc;
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nominal_is_good() {
        let i = EstimatorInputs {
            using_gps: true,
            gps_sats: 14,
            gps_hdop: 0.8,
            vio_tracking: true,
            vio_quality_pct: 90.0,
            vio_features: 150,
            vio_rate_hz: 30.0,
            vio_latency_ms: 20.0,
            ..Default::default()
        };
        let (g, r) = grade_estimator(&i);
        assert_eq!(g, Grade::Good);
        assert_eq!(r.len(), 1);
    }

    #[test]
    fn vio_loss_is_bad_only_when_vio_active() {
        let mut i = EstimatorInputs {
            using_vio: true,
            vio_tracking: false,
            ..Default::default()
        };
        assert_eq!(grade_estimator(&i).0, Grade::Bad);
        i.using_vio = false;
        assert_eq!(grade_estimator(&i).0, Grade::Good);
    }

    #[test]
    fn variance_thresholds() {
        let i = EstimatorInputs {
            pos_var: 0.55,
            ..Default::default()
        };
        let (g, r) = grade_estimator(&i);
        assert_eq!(g, Grade::Poor);
        assert!(r[0].contains("horizontal position"));
        let i = EstimatorInputs {
            vel_var: 0.9,
            pos_var: 0.35,
            ..Default::default()
        };
        assert_eq!(grade_estimator(&i).0, Grade::Bad);
        assert_eq!(grade_estimator(&i).1.len(), 2);
    }

    #[test]
    fn gps_low_sats_when_used() {
        let i = EstimatorInputs {
            using_gps: true,
            gps_sats: 3,
            ..Default::default()
        };
        assert_eq!(grade_estimator(&i).0, Grade::Bad);
    }

    #[test]
    fn gnss_grade() {
        assert_eq!(grade_gnss(15, 0.7, 3), Grade::Good);
        assert_eq!(grade_gnss(9, 0.9, 3), Grade::Fair);
        assert_eq!(grade_gnss(7, 0.9, 3), Grade::Poor);
        assert_eq!(grade_gnss(12, 0.9, 1), Grade::Bad);
    }

    #[test]
    fn astar_routes_around_wall() {
        let mut g = OccupancyGrid::new(10, 10, 1.0, [0.0, 0.0]);
        for y in 0..8 {
            g.set_blocked(5, y, true);
        }
        let p = astar(&g, (0, 0), (9, 0)).unwrap();
        assert_eq!(p.first(), Some(&(0, 0)));
        assert_eq!(p.last(), Some(&(9, 0)));
        assert!(p.iter().all(|&(x, y)| !g.is_blocked(x, y)));
        assert!(p.iter().any(|&(_, y)| y >= 8));
    }

    #[test]
    fn astar_unreachable() {
        let mut g = OccupancyGrid::new(5, 5, 1.0, [0.0, 0.0]);
        for y in 0..5 {
            g.set_blocked(2, y, true);
        }
        assert!(astar(&g, (0, 0), (4, 4)).is_none());
        assert!(astar(&g, (0, 0), (40, 4)).is_none());
    }

    #[test]
    fn simplify_keeps_corners() {
        let p = [(0, 0), (1, 0), (2, 0), (2, 1), (2, 2)];
        assert_eq!(simplify_path(&p), vec![(0, 0), (2, 0), (2, 2)]);
    }

    #[test]
    fn plan_route_multi_goal() {
        let g = OccupancyGrid::new(20, 20, 0.5, [-5.0, -5.0]);
        let r = plan_route(&g, [0.0, 0.0], &[[3.0, 0.0], [3.0, 3.0]], 0).unwrap();
        assert_eq!(r.last(), Some(&[3.0, 3.0]));
        assert!(r.len() >= 2);
        assert_eq!(plan_route(&g, [0.0, 0.0], &[[100.0, 0.0]], 0), Err(0));
    }

    #[test]
    fn grid_polygons_and_luma() {
        let mut g = OccupancyGrid::new(10, 10, 1.0, [0.0, 0.0]);
        g.block_polygon(&[[2.0, 2.0], [2.0, 5.0], [5.0, 5.0], [5.0, 2.0]]);
        assert!(g.is_blocked(3, 3));
        assert!(!g.is_blocked(8, 8));
        g.block_outside(&[[0.0, 0.0], [0.0, 9.0], [9.0, 9.0], [9.0, 0.0]]);
        assert!(g.is_blocked(9, 9));
        let l = OccupancyGrid::from_luma(2, 1, &[0, 255], 128, 1.0, [0.0, 0.0]);
        assert!(l.is_blocked(0, 0) && !l.is_blocked(1, 0));
        let inf = l.inflate(1);
        assert!(inf.is_blocked(1, 0));
        assert_eq!(g.cell_of(-1.0, 0.0), None);
    }
}
