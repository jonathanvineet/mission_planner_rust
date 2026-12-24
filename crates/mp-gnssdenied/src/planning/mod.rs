//! Local-frame planning for GNSS-denied flight: goals in local NED on a SLAM map / floor plan, geofences,
//! no-go volumes, validation, A* paths and `SET_POSITION_TARGET_LOCAL_NED` target specs for Guided mode.

pub mod fence;
pub mod grid;
pub mod map_io;

use std::cmp::Ordering;
use std::collections::BinaryHeap;

use serde::{Deserialize, Serialize};
use thiserror::Error;

pub use fence::{Geofence, NoGoVolume, point_in_polygon};
pub use grid::{Cell, OccupancyGrid};
pub use map_io::{
    GrayImage, RosMapMeta, grid_from_ros, load_image_map, load_ros_map, parse_pgm, parse_ros_yaml,
};

use crate::frames::Ned;

#[derive(Debug, Clone, PartialEq, Error, Serialize, Deserialize)]
pub enum PlanError {
    #[error("invalid grid: {0}")]
    InvalidGrid(String),
    #[error("map format: {0}")]
    MapFormat(String),
    #[error("{which} is outside the map")]
    OutsideMap { which: String },
    #[error("{which} is inside an obstacle")]
    InObstacle { which: String },
    #[error("{which} breaks a geofence")]
    FenceViolation { which: String },
    #[error("{which} is inside a no-go volume")]
    InNoGoVolume { which: String },
    #[error("{which} is above the altitude limit")]
    AboveAltitudeLimit { which: String },
    #[error("{which} is not a finite position")]
    NotFinite { which: String },
    #[error("no path found")]
    NoPath,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PlannerConfig {
    /// Vehicle radius plus safety margin (m) used to inflate obstacles.
    pub inflation_m: f64,
    pub unknown_is_obstacle: bool,
    /// Grid resolution when planning without a map (m).
    pub free_space_resolution: f64,
    /// Margin added around start/goal/fences for map-less planning (m).
    pub free_space_margin: f64,
    /// Maximum height above origin (m, positive up); `None` = no limit.
    pub max_alt_m: Option<f64>,
    /// Safety cap on A* expansions.
    pub max_expansions: usize,
}

impl Default for PlannerConfig {
    fn default() -> Self {
        Self {
            inflation_m: 0.5,
            unknown_is_obstacle: true,
            free_space_resolution: 0.5,
            free_space_margin: 5.0,
            max_alt_m: None,
            max_expansions: 2_000_000,
        }
    }
}

/// Yaw handling for generated targets.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum YawMode {
    /// Leave yaw to the autopilot (yaw ignored in the type mask).
    Ignore,
    /// Face the direction of travel.
    FaceTravel,
    /// Fixed yaw (rad, 0 = north).
    Fixed(f64),
}

/// `SET_POSITION_TARGET_LOCAL_NED` fields as plain data (frame 1 = MAV_FRAME_LOCAL_NED).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct PositionTargetLocalNed {
    pub coordinate_frame: u8,
    pub type_mask: u16,
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub yaw: f32,
}

/// Type-mask bits (POSITION_TARGET_TYPEMASK).
pub const TYPEMASK_IGNORE_VEL: u16 = 8 | 16 | 32;
pub const TYPEMASK_IGNORE_ACC: u16 = 64 | 128 | 256;
pub const TYPEMASK_IGNORE_YAW: u16 = 1024;
pub const TYPEMASK_IGNORE_YAW_RATE: u16 = 2048;
/// MAV_FRAME_LOCAL_NED.
pub const MAV_FRAME_LOCAL_NED: u8 = 1;

/// Local planner holding the map and constraints.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
pub struct LocalPlanner {
    pub config: PlannerConfig,
    pub map: Option<OccupancyGrid>,
    pub fences: Vec<Geofence>,
    pub no_go: Vec<NoGoVolume>,
}

/// Serializable planner constraints (fences, volumes, config).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
pub struct PlannerConstraints {
    #[serde(default)]
    pub config: PlannerConfig,
    #[serde(default)]
    pub fences: Vec<Geofence>,
    #[serde(default)]
    pub no_go: Vec<NoGoVolume>,
}

#[derive(Copy, Clone, PartialEq)]
struct Node {
    f: f64,
    idx: usize,
}
impl Eq for Node {}
impl Ord for Node {
    fn cmp(&self, o: &Self) -> Ordering {
        o.f.partial_cmp(&self.f)
            .unwrap_or(Ordering::Equal)
            .then_with(|| o.idx.cmp(&self.idx))
    }
}
impl PartialOrd for Node {
    fn partial_cmp(&self, o: &Self) -> Option<Ordering> {
        Some(self.cmp(o))
    }
}

impl LocalPlanner {
    pub fn new(config: PlannerConfig) -> Self {
        Self {
            config,
            ..Default::default()
        }
    }

    /// Save fences, no-go volumes and config (not the map) as JSON.
    pub fn constraints_to_json(&self) -> Result<String, PlanError> {
        let c = PlannerConstraints {
            config: self.config.clone(),
            fences: self.fences.clone(),
            no_go: self.no_go.clone(),
        };
        serde_json::to_string_pretty(&c).map_err(|e| PlanError::MapFormat(e.to_string()))
    }

    /// Load fences, no-go volumes and config from JSON (keeps the current map).
    pub fn load_constraints_json(&mut self, s: &str) -> Result<(), PlanError> {
        let c: PlannerConstraints =
            serde_json::from_str(s).map_err(|e| PlanError::MapFormat(e.to_string()))?;
        self.apply_constraints(c);
        Ok(())
    }

    /// Load fences, no-go volumes and config from TOML (keeps the current map).
    pub fn load_constraints_toml(&mut self, s: &str) -> Result<(), PlanError> {
        let c: PlannerConstraints =
            toml::from_str(s).map_err(|e| PlanError::MapFormat(e.to_string()))?;
        self.apply_constraints(c);
        Ok(())
    }

    fn apply_constraints(&mut self, c: PlannerConstraints) {
        self.config = c.config;
        self.fences = c.fences;
        self.no_go = c.no_go;
    }

    /// Check a single point (with `which` naming it in the error).
    pub fn validate_point(&self, p: Ned, which: &str) -> Result<(), PlanError> {
        let w = || which.to_string();
        if !p.is_finite() {
            return Err(PlanError::NotFinite { which: w() });
        }
        if let Some(m) = &self.map {
            match m.cell_at(p) {
                None => return Err(PlanError::OutsideMap { which: w() }),
                Some(Cell::Occupied) => return Err(PlanError::InObstacle { which: w() }),
                Some(Cell::Unknown) if self.config.unknown_is_obstacle => {
                    return Err(PlanError::InObstacle { which: w() });
                }
                _ => {}
            }
        }
        if self.fences.iter().any(|f| f.violated_by(p)) {
            return Err(PlanError::FenceViolation { which: w() });
        }
        if self.no_go.iter().any(|v| v.contains(p)) {
            return Err(PlanError::InNoGoVolume { which: w() });
        }
        if let Some(max) = self.config.max_alt_m {
            if -p.d > max {
                return Err(PlanError::AboveAltitudeLimit { which: w() });
            }
        }
        Ok(())
    }

    /// Validate a goal.
    pub fn validate_goal(&self, goal: Ned) -> Result<(), PlanError> {
        self.validate_point(goal, "goal")
    }

    /// Check every segment of a path, sampling at half the resolution. Returns the first problem.
    pub fn validate_path(&self, path: &[Ned]) -> Result<(), PlanError> {
        let step = (self.resolution() / 2.0).max(0.05);
        for (k, w) in path.windows(2).enumerate() {
            let (a, b) = (w[0], w[1]);
            let n = ((a.distance(&b) / step).ceil() as usize).clamp(1, 100_000);
            for s in 0..=n {
                let p = a.add(&b.sub(&a).scale(s as f64 / n as f64));
                self.validate_point(p, &format!("segment {k}"))?;
            }
        }
        Ok(())
    }

    fn resolution(&self) -> f64 {
        self.map
            .as_ref()
            .map(|m| m.resolution)
            .unwrap_or(self.config.free_space_resolution)
    }

    /// Build the planning grid for flight between heights `d_a` and `d_b`.
    fn planning_grid(&self, start: Ned, goal: Ned) -> Result<OccupancyGrid, PlanError> {
        let base = match &self.map {
            Some(m) => m.clone(),
            None => {
                let res = self.config.free_space_resolution.max(0.05);
                let mut lo = Ned::new(start.n.min(goal.n), start.e.min(goal.e), 0.0);
                let mut hi = Ned::new(start.n.max(goal.n), start.e.max(goal.e), 0.0);
                for f in &self.fences {
                    if let Some((a, b)) = f.bounds() {
                        lo = Ned::new(lo.n.min(a.n), lo.e.min(a.e), 0.0);
                        hi = Ned::new(hi.n.max(b.n), hi.e.max(b.e), 0.0);
                    }
                }
                let m = self.config.free_space_margin.max(res);
                let rows = (((hi.n - lo.n) + 2.0 * m) / res).ceil() as usize + 1;
                let cols = (((hi.e - lo.e) + 2.0 * m) / res).ceil() as usize + 1;
                OccupancyGrid::new(
                    rows,
                    cols,
                    res,
                    Ned::new(lo.n - m, lo.e - m, 0.0),
                    Cell::Free,
                )?
            }
        };
        let mut g = base.inflate(self.config.inflation_m, self.config.unknown_is_obstacle);
        if !self.fences.is_empty() || !self.no_go.is_empty() {
            let r = self.config.inflation_m;
            for i in 0..g.rows {
                for j in 0..g.cols {
                    let c = g.cell_center(i, j);
                    let fence_bad = self.fences.iter().any(|f| f.violated_by(c));
                    let vol_bad = self.no_go.iter().any(|v| {
                        // inflate horizontally by checking a small ring
                        [(0.0, 0.0), (r, 0.0), (-r, 0.0), (0.0, r), (0.0, -r)]
                            .iter()
                            .any(|(dn, de)| {
                                v.blocks_column(Ned::new(c.n + dn, c.e + de, 0.0), start.d, goal.d)
                            })
                    });
                    if fence_bad || vol_bad {
                        g.set(i, j, Cell::Occupied);
                    }
                }
            }
        }
        Ok(g)
    }

    /// Plan a collision-free path from `start` to `goal`. Height is interpolated linearly along the path.
    pub fn plan(&self, start: Ned, goal: Ned) -> Result<Vec<Ned>, PlanError> {
        self.validate_point(start, "start").or_else(|e| match e {
            // Starting inside an inflated margin is allowed; starting outside the map or not finite is not.
            PlanError::NotFinite { .. } | PlanError::OutsideMap { .. } => Err(e),
            _ => Ok(()),
        })?;
        self.validate_goal(goal)?;
        let g = self.planning_grid(start, goal)?;
        let s = g.world_to_cell(start).ok_or(PlanError::OutsideMap {
            which: "start".into(),
        })?;
        let t = g.world_to_cell(goal).ok_or(PlanError::OutsideMap {
            which: "goal".into(),
        })?;
        let cells = astar(&g, s, t, self.config.max_expansions)?;
        let smoothed = smooth(&g, &cells);
        let mut pts: Vec<Ned> = smoothed
            .iter()
            .map(|(i, j)| g.cell_center(*i, *j))
            .collect();
        if let Some(first) = pts.first_mut() {
            *first = start;
        }
        if let Some(last) = pts.last_mut() {
            *last = goal;
        }
        if pts.len() == 1 {
            pts.push(goal);
        }
        // Interpolate height by cumulative distance.
        let total: f64 = pts.windows(2).map(|w| w[0].distance_xy(&w[1])).sum();
        let mut acc = 0.0;
        let n = pts.len();
        for k in 0..n {
            if k > 0 {
                acc += pts[k - 1].distance_xy(&pts[k]);
            }
            let f = if total > 0.0 { acc / total } else { 1.0 };
            pts[k].d = start.d + (goal.d - start.d) * f;
        }
        Ok(pts)
    }
}

fn walkable(g: &OccupancyGrid, i: i64, j: i64) -> bool {
    i >= 0 && j >= 0 && g.get(i as usize, j as usize) == Some(Cell::Free)
}

/// 8-connected A* (no corner cutting). The start cell is always considered walkable.
pub fn astar(
    g: &OccupancyGrid,
    s: (usize, usize),
    t: (usize, usize),
    max_expansions: usize,
) -> Result<Vec<(usize, usize)>, PlanError> {
    let cols = g.cols;
    let n = g.rows * g.cols;
    let idx = |i: usize, j: usize| i * cols + j;
    if g.get(t.0, t.1) != Some(Cell::Free) {
        return Err(PlanError::InObstacle {
            which: "goal".into(),
        });
    }
    let h = |i: usize, j: usize| {
        let di = (i as f64 - t.0 as f64).abs();
        let dj = (j as f64 - t.1 as f64).abs();
        di.max(dj) + (std::f64::consts::SQRT_2 - 1.0) * di.min(dj)
    };
    let mut gcost = vec![f64::INFINITY; n];
    let mut parent = vec![usize::MAX; n];
    let mut closed = vec![false; n];
    let mut open = BinaryHeap::new();
    let si = idx(s.0, s.1);
    if let Some(x) = gcost.get_mut(si) {
        *x = 0.0;
    }
    open.push(Node {
        f: h(s.0, s.1),
        idx: si,
    });
    let mut expansions = 0;
    while let Some(Node { idx: cur, .. }) = open.pop() {
        if closed.get(cur).copied().unwrap_or(true) {
            continue;
        }
        if let Some(c) = closed.get_mut(cur) {
            *c = true;
        }
        let (ci, cj) = (cur / cols, cur % cols);
        if (ci, cj) == t {
            let mut path = vec![(ci, cj)];
            let mut k = cur;
            while let Some(&p) = parent.get(k) {
                if p == usize::MAX {
                    break;
                }
                path.push((p / cols, p % cols));
                k = p;
            }
            path.reverse();
            return Ok(path);
        }
        expansions += 1;
        if expansions > max_expansions {
            break;
        }
        let gc = gcost.get(cur).copied().unwrap_or(f64::INFINITY);
        for (di, dj) in [
            (-1i64, 0i64),
            (1, 0),
            (0, -1),
            (0, 1),
            (-1, -1),
            (-1, 1),
            (1, -1),
            (1, 1),
        ] {
            let (ni, nj) = (ci as i64 + di, cj as i64 + dj);
            if !walkable(g, ni, nj) {
                continue;
            }
            if di != 0
                && dj != 0
                && (!walkable(g, ci as i64 + di, cj as i64)
                    || !walkable(g, ci as i64, cj as i64 + dj))
            {
                continue;
            }
            let ni_ = idx(ni as usize, nj as usize);
            let step = if di != 0 && dj != 0 {
                std::f64::consts::SQRT_2
            } else {
                1.0
            };
            let ng = gc + step;
            if ng < gcost.get(ni_).copied().unwrap_or(0.0) {
                if let Some(x) = gcost.get_mut(ni_) {
                    *x = ng;
                }
                if let Some(x) = parent.get_mut(ni_) {
                    *x = cur;
                }
                open.push(Node {
                    f: ng + h(ni as usize, nj as usize),
                    idx: ni_,
                });
            }
        }
    }
    Err(PlanError::NoPath)
}

/// True if the straight segment between two cell centres crosses only free cells (supercover sampling).
pub fn line_of_sight(g: &OccupancyGrid, a: (usize, usize), b: (usize, usize)) -> bool {
    let (ai, aj) = (a.0 as f64, a.1 as f64);
    let (bi, bj) = (b.0 as f64, b.1 as f64);
    let steps = (((bi - ai).abs().max((bj - aj).abs())) * 3.0)
        .ceil()
        .max(1.0) as usize;
    for s in 0..=steps {
        let f = s as f64 / steps as f64;
        let (pi, pj) = (ai + (bi - ai) * f, aj + (bj - aj) * f);
        // check the cells touched around the sample (catches diagonal corner cuts)
        for (oi, oj) in [
            (0.0, 0.0),
            (0.3, 0.3),
            (-0.3, -0.3),
            (0.3, -0.3),
            (-0.3, 0.3),
        ] {
            let (ci, cj) = (
                (pi + oi + 0.5).floor() as i64,
                (pj + oj + 0.5).floor() as i64,
            );
            if (ci, cj) != (a.0 as i64, a.1 as i64) && !walkable(g, ci, cj) {
                return false;
            }
        }
    }
    true
}

/// Remove intermediate cells when a straight line is clear.
pub fn smooth(g: &OccupancyGrid, cells: &[(usize, usize)]) -> Vec<(usize, usize)> {
    let Some(&first) = cells.first() else {
        return Vec::new();
    };
    let mut out = vec![first];
    let mut anchor = 0;
    let mut k = 1;
    while k < cells.len() {
        let next = k + 1;
        let can_skip = next < cells.len()
            && cells
                .get(anchor)
                .zip(cells.get(next))
                .is_some_and(|(a, b)| line_of_sight(g, *a, *b));
        if !can_skip {
            if let Some(c) = cells.get(k) {
                out.push(*c);
            }
            anchor = k;
        }
        k += 1;
    }
    out
}

/// Turn a path into Guided-mode targets (skipping the first point, which is the start).
pub fn to_position_targets(path: &[Ned], yaw: YawMode) -> Vec<PositionTargetLocalNed> {
    let base = TYPEMASK_IGNORE_VEL | TYPEMASK_IGNORE_ACC | TYPEMASK_IGNORE_YAW_RATE;
    path.windows(2)
        .map(|w| {
            let (a, b) = (w[0], w[1]);
            let (mask, y) = match yaw {
                YawMode::Ignore => (base | TYPEMASK_IGNORE_YAW, 0.0),
                YawMode::Fixed(y) => (base, y),
                YawMode::FaceTravel => {
                    let d = b.sub(&a);
                    (
                        base,
                        if d.norm_xy() > 1e-6 {
                            d.e.atan2(d.n)
                        } else {
                            0.0
                        },
                    )
                }
            };
            PositionTargetLocalNed {
                coordinate_frame: MAV_FRAME_LOCAL_NED,
                type_mask: mask,
                x: b.n as f32,
                y: b.e as f32,
                z: b.d as f32,
                yaw: y as f32,
            }
        })
        .collect()
}

/// Total 3D length of a path.
pub fn path_length(path: &[Ned]) -> f64 {
    path.windows(2).map(|w| w[0].distance(&w[1])).sum()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn wall_grid() -> OccupancyGrid {
        // 20 x 20 cells of 0.5 m, wall along i = 10 from j = 0..15 (gap at the east end)
        let mut g = OccupancyGrid::new(20, 20, 0.5, Ned::ZERO, Cell::Free).unwrap();
        for j in 0..15 {
            g.set(10, j, Cell::Occupied);
        }
        g
    }

    #[test]
    fn plan_around_wall() {
        let mut p = LocalPlanner::new(PlannerConfig {
            inflation_m: 0.4,
            ..Default::default()
        });
        p.map = Some(wall_grid());
        let start = Ned::new(1.0, 1.0, -1.0);
        let goal = Ned::new(9.0, 1.0, -2.0);
        let path = p.plan(start, goal).unwrap();
        assert_eq!(path.first(), Some(&start));
        assert_eq!(path.last(), Some(&goal));
        assert!(path.len() >= 3, "{path:?}");
        assert!(path_length(&path) > 14.0, "{}", path_length(&path));
        // every intermediate point stays east of the wall end when crossing
        p.validate_path(&path).unwrap();
        let t = to_position_targets(&path, YawMode::FaceTravel);
        assert_eq!(t.len(), path.len() - 1);
        assert_eq!(t[0].coordinate_frame, 1);
        assert_eq!(t[0].type_mask, 2552);
        assert!((t.last().unwrap().z + 2.0).abs() < 1e-6);
        assert_eq!(
            to_position_targets(&path, YawMode::Ignore)[0].type_mask,
            3576
        );
        assert_eq!(to_position_targets(&path, YawMode::Fixed(1.0))[0].yaw, 1.0);
    }

    #[test]
    fn goal_validation() {
        let mut p = LocalPlanner::new(PlannerConfig {
            max_alt_m: Some(10.0),
            ..Default::default()
        });
        p.map = Some(wall_grid());
        assert!(matches!(
            p.validate_goal(Ned::new(5.0, 2.0, -1.0)),
            Err(PlanError::InObstacle { .. })
        ));
        assert!(matches!(
            p.validate_goal(Ned::new(50.0, 2.0, -1.0)),
            Err(PlanError::OutsideMap { .. })
        ));
        assert!(matches!(
            p.validate_goal(Ned::new(f64::NAN, 2.0, -1.0)),
            Err(PlanError::NotFinite { .. })
        ));
        assert!(matches!(
            p.validate_goal(Ned::new(2.0, 2.0, -20.0)),
            Err(PlanError::AboveAltitudeLimit { .. })
        ));
        p.fences.push(Geofence::Cylinder {
            center: Ned::new(2.0, 2.0, 0.0),
            radius: 1.0,
            inclusion: false,
        });
        assert!(matches!(
            p.validate_goal(Ned::new(2.0, 2.0, -1.0)),
            Err(PlanError::FenceViolation { .. })
        ));
        p.no_go.push(NoGoVolume::Box {
            min: Ned::new(6.0, 6.0, -5.0),
            max: Ned::new(7.0, 7.0, 0.0),
        });
        assert!(matches!(
            p.validate_goal(Ned::new(6.5, 6.5, -1.0)),
            Err(PlanError::InNoGoVolume { .. })
        ));
        assert!(p.validate_goal(Ned::new(6.5, 6.5, -6.0)).is_ok());
        let e = PlanError::NoPath;
        assert_eq!(e.to_string(), "no path found");
    }

    #[test]
    fn free_space_with_fences_and_volumes() {
        let mut p = LocalPlanner::new(PlannerConfig::default());
        p.fences.push(Geofence::Polygon {
            vertices: vec![
                Ned::new(-2.0, -2.0, 0.0),
                Ned::new(22.0, -2.0, 0.0),
                Ned::new(22.0, 12.0, 0.0),
                Ned::new(-2.0, 12.0, 0.0),
            ],
            inclusion: true,
        });
        p.no_go.push(NoGoVolume::Cylinder {
            center: Ned::new(10.0, 0.0, 0.0),
            radius: 3.0,
            d_top: -30.0,
            d_bottom: 0.0,
        });
        let start = Ned::new(0.0, 0.0, -3.0);
        let goal = Ned::new(20.0, 0.0, -3.0);
        let path = p.plan(start, goal).unwrap();
        for q in &path {
            assert!(q.distance_xy(&Ned::new(10.0, 0.0, 0.0)) > 3.0, "{q:?}");
        }
        p.validate_path(&path).unwrap();
        // goal outside the inclusion fence
        assert!(matches!(
            p.plan(start, Ned::new(30.0, 0.0, -3.0)),
            Err(PlanError::FenceViolation { .. })
        ));
        // straight line through the volume is invalid
        assert!(p.validate_path(&[start, goal]).is_err());
    }

    #[test]
    fn constraints_roundtrip() {
        let mut p = LocalPlanner::new(PlannerConfig {
            inflation_m: 0.7,
            ..Default::default()
        });
        p.fences.push(Geofence::Cylinder {
            center: Ned::ZERO,
            radius: 5.0,
            inclusion: true,
        });
        p.no_go.push(NoGoVolume::Box {
            min: Ned::ZERO,
            max: Ned::new(1.0, 1.0, -1.0),
        });
        let j = p.constraints_to_json().unwrap();
        let mut q = LocalPlanner::default();
        q.load_constraints_json(&j).unwrap();
        assert_eq!(q.fences, p.fences);
        assert_eq!(q.no_go, p.no_go);
        assert_eq!(q.config.inflation_m, 0.7);
        assert!(q.load_constraints_json("nope").is_err());
        let t = "[[fences]]\n[fences.Cylinder]\ncenter = { n = 1.0, e = 2.0, d = 0.0 }\nradius = 3.0\ninclusion = false\n";
        q.load_constraints_toml(t).unwrap();
        assert_eq!(q.fences.len(), 1);
        assert!(q.no_go.is_empty());
        assert!(q.load_constraints_toml("x = [").is_err());
    }

    #[test]
    fn no_path_and_astar_edge_cases() {
        let mut g = OccupancyGrid::new(10, 10, 1.0, Ned::ZERO, Cell::Free).unwrap();
        for j in 0..10 {
            g.set(5, j, Cell::Occupied);
        }
        assert_eq!(astar(&g, (1, 1), (8, 8), 10_000), Err(PlanError::NoPath));
        assert!(matches!(
            astar(&g, (1, 1), (5, 5), 10_000),
            Err(PlanError::InObstacle { .. })
        ));
        assert_eq!(astar(&g, (1, 1), (1, 1), 10).unwrap(), vec![(1, 1)]);
        assert_eq!(astar(&g, (1, 1), (4, 4), 1), Err(PlanError::NoPath));
        let mut p = LocalPlanner::new(PlannerConfig {
            inflation_m: 0.0,
            ..Default::default()
        });
        p.map = Some(g.clone());
        assert_eq!(
            p.plan(Ned::new(1.5, 1.5, 0.0), Ned::new(8.5, 8.5, 0.0)),
            Err(PlanError::NoPath)
        );
        assert!(matches!(
            p.plan(Ned::new(-1.0, 1.5, 0.0), Ned::new(3.5, 3.5, 0.0)),
            Err(PlanError::OutsideMap { .. })
        ));
        let same = p
            .plan(Ned::new(1.5, 1.5, 0.0), Ned::new(1.6, 1.6, -1.0))
            .unwrap();
        assert_eq!(same.len(), 2);
        assert!(smooth(&g, &[]).is_empty());
        assert!(line_of_sight(&g, (1, 1), (4, 8)));
        assert!(!line_of_sight(&g, (1, 1), (8, 1)));
    }
}
