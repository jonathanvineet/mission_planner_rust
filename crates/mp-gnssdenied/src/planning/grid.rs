//! 2D occupancy grid aligned with local NED. Cell (i, j): i counts north, j counts east; `origin` is the
//! NED position of the south-west corner of cell (0, 0).

use serde::{Deserialize, Serialize};

use super::PlanError;
use crate::frames::Ned;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Cell {
    Free,
    Occupied,
    Unknown,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct OccupancyGrid {
    /// Cells along north.
    pub rows: usize,
    /// Cells along east.
    pub cols: usize,
    /// Metres per cell.
    pub resolution: f64,
    pub origin: Ned,
    cells: Vec<Cell>,
}

/// Largest grid accepted (cells) to bound memory.
pub const MAX_CELLS: usize = 16_000_000;

impl OccupancyGrid {
    /// New grid filled with `fill`.
    pub fn new(
        rows: usize,
        cols: usize,
        resolution: f64,
        origin: Ned,
        fill: Cell,
    ) -> Result<Self, PlanError> {
        if rows == 0 || cols == 0 {
            return Err(PlanError::InvalidGrid("grid has zero size".into()));
        }
        if !(resolution.is_finite() && resolution > 0.0) {
            return Err(PlanError::InvalidGrid(format!(
                "resolution {resolution} must be > 0"
            )));
        }
        if !origin.is_finite() {
            return Err(PlanError::InvalidGrid("origin is not finite".into()));
        }
        let n = rows
            .checked_mul(cols)
            .filter(|n| *n <= MAX_CELLS)
            .ok_or_else(|| PlanError::InvalidGrid("grid too large".into()))?;
        Ok(Self {
            rows,
            cols,
            resolution,
            origin,
            cells: vec![fill; n],
        })
    }

    pub fn get(&self, i: usize, j: usize) -> Option<Cell> {
        if i < self.rows && j < self.cols {
            self.cells.get(i * self.cols + j).copied()
        } else {
            None
        }
    }

    /// Set a cell; out-of-range is ignored and returns false.
    pub fn set(&mut self, i: usize, j: usize, c: Cell) -> bool {
        if i < self.rows && j < self.cols {
            if let Some(x) = self.cells.get_mut(i * self.cols + j) {
                *x = c;
                return true;
            }
        }
        false
    }

    /// Cell containing a NED point (ignores d).
    pub fn world_to_cell(&self, p: Ned) -> Option<(usize, usize)> {
        if !p.is_finite() {
            return None;
        }
        let fi = ((p.n - self.origin.n) / self.resolution).floor();
        let fj = ((p.e - self.origin.e) / self.resolution).floor();
        if fi < 0.0 || fj < 0.0 || fi >= self.rows as f64 || fj >= self.cols as f64 {
            return None;
        }
        Some((fi as usize, fj as usize))
    }

    /// Centre of a cell (d = origin.d).
    pub fn cell_center(&self, i: usize, j: usize) -> Ned {
        Ned::new(
            self.origin.n + (i as f64 + 0.5) * self.resolution,
            self.origin.e + (j as f64 + 0.5) * self.resolution,
            self.origin.d,
        )
    }

    /// Cell at a NED point; `None` outside the grid.
    pub fn cell_at(&self, p: Ned) -> Option<Cell> {
        self.world_to_cell(p).and_then(|(i, j)| self.get(i, j))
    }

    /// Counts of (free, occupied, unknown).
    pub fn counts(&self) -> (usize, usize, usize) {
        let mut c = (0, 0, 0);
        for x in &self.cells {
            match x {
                Cell::Free => c.0 += 1,
                Cell::Occupied => c.1 += 1,
                Cell::Unknown => c.2 += 1,
            }
        }
        c
    }

    /// Copy with occupied cells grown by `radius_m` (vehicle radius + margin). Unknown cells become
    /// occupied when `unknown_is_obstacle`.
    pub fn inflate(&self, radius_m: f64, unknown_is_obstacle: bool) -> OccupancyGrid {
        let mut out = self.clone();
        let r = if radius_m.is_finite() && radius_m > 0.0 {
            (radius_m / self.resolution).ceil() as i64
        } else {
            0
        };
        let blocked = |c: Cell| c == Cell::Occupied || (unknown_is_obstacle && c == Cell::Unknown);
        for i in 0..self.rows {
            for j in 0..self.cols {
                if !self.get(i, j).is_some_and(blocked) {
                    continue;
                }
                for di in -r..=r {
                    for dj in -r..=r {
                        if di * di + dj * dj > r * r {
                            continue;
                        }
                        let (ni, nj) = (i as i64 + di, j as i64 + dj);
                        if ni >= 0 && nj >= 0 {
                            out.set(ni as usize, nj as usize, Cell::Occupied);
                        }
                    }
                }
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn construction_and_access() {
        assert!(OccupancyGrid::new(0, 5, 1.0, Ned::ZERO, Cell::Free).is_err());
        assert!(OccupancyGrid::new(5, 5, 0.0, Ned::ZERO, Cell::Free).is_err());
        assert!(OccupancyGrid::new(5, 5, 1.0, Ned::new(f64::NAN, 0.0, 0.0), Cell::Free).is_err());
        assert!(OccupancyGrid::new(100_000, 100_000, 1.0, Ned::ZERO, Cell::Free).is_err());
        let mut g = OccupancyGrid::new(10, 20, 0.5, Ned::new(-1.0, -2.0, 0.0), Cell::Free).unwrap();
        assert_eq!(g.get(10, 0), None);
        assert!(g.set(3, 4, Cell::Occupied));
        assert!(!g.set(30, 4, Cell::Occupied));
        assert_eq!(g.get(3, 4), Some(Cell::Occupied));
        let c = g.cell_center(3, 4);
        assert_eq!(g.world_to_cell(c), Some((3, 4)));
        assert_eq!(g.cell_at(c), Some(Cell::Occupied));
        assert_eq!(g.world_to_cell(Ned::new(-5.0, 0.0, 0.0)), None);
        assert_eq!(g.world_to_cell(Ned::new(f64::NAN, 0.0, 0.0)), None);
        assert_eq!(g.counts(), (199, 1, 0));
    }

    #[test]
    fn inflation() {
        let mut g = OccupancyGrid::new(11, 11, 1.0, Ned::ZERO, Cell::Free).unwrap();
        g.set(5, 5, Cell::Occupied);
        g.set(0, 0, Cell::Unknown);
        let inf = g.inflate(2.0, false);
        assert_eq!(inf.get(5, 7), Some(Cell::Occupied));
        assert_eq!(inf.get(5, 8), Some(Cell::Free));
        assert_eq!(inf.get(7, 7), Some(Cell::Free)); // outside the circle
        assert_eq!(inf.get(0, 1), Some(Cell::Free));
        let inf2 = g.inflate(1.0, true);
        assert_eq!(inf2.get(0, 1), Some(Cell::Occupied));
        assert_eq!(g.inflate(f64::NAN, false), g);
    }
}
