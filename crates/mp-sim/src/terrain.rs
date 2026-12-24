//! Pluggable terrain: a height function of local (north, east) in metres relative to the simulation
//! origin. Used for ground contact, the rangefinder / optical flow, terrain-frame mission items
//! (terrain following) and the vehicle-side MAVLink terrain protocol.

use std::sync::Arc;

/// Terrain height above the simulation origin (m) at local (north, east) (m).
pub type TerrainFn = Arc<dyn Fn(f64, f64) -> f64 + Send + Sync>;

/// Flat ground at height `h`.
pub fn flat(h: f64) -> TerrainFn {
    Arc::new(move |_, _| h)
}

/// Plane through the origin rising `grade_n` m per m north and `grade_e` m per m east.
pub fn slope(grade_n: f64, grade_e: f64) -> TerrainFn {
    Arc::new(move |n, e| n * grade_n + e * grade_e)
}

/// Rolling hills: smooth sum of sinusoids of `amplitude` (m) and `wavelength` (m), zero at the origin.
pub fn hills(amplitude: f64, wavelength: f64) -> TerrainFn {
    let k = std::f64::consts::TAU / wavelength.max(1.0);
    Arc::new(move |n, e| {
        amplitude * 0.5 * ((k * n).sin() + (k * 0.7 * e).sin() + (k * 0.4 * (n + e)).sin() / 2.0)
    })
}

/// Regular height grid (row = north index, column = east index) with bilinear interpolation;
/// clamps outside the grid. `origin_n/e` is the position of `rows[0][0]`.
pub fn from_grid(origin_n: f64, origin_e: f64, spacing: f64, rows: Vec<Vec<f64>>) -> TerrainFn {
    let spacing = if spacing > 0.0 { spacing } else { 1.0 };
    Arc::new(move |n, e| {
        let nr = rows.len();
        let nc = rows.first().map(Vec::len).unwrap_or(0);
        if nr == 0 || nc == 0 {
            return 0.0;
        }
        let fr = ((n - origin_n) / spacing).clamp(0.0, (nr - 1) as f64);
        let fc = ((e - origin_e) / spacing).clamp(0.0, (nc - 1) as f64);
        let (r0, c0) = (fr.floor() as usize, fc.floor() as usize);
        let (r1, c1) = ((r0 + 1).min(nr - 1), (c0 + 1).min(nc - 1));
        let (tr, tc) = (fr - r0 as f64, fc - c0 as f64);
        let g = |r: usize, c: usize| {
            rows.get(r)
                .and_then(|row| row.get(c))
                .copied()
                .unwrap_or(0.0)
        };
        let a = g(r0, c0) * (1.0 - tc) + g(r0, c1) * tc;
        let b = g(r1, c0) * (1.0 - tc) + g(r1, c1) * tc;
        a * (1.0 - tr) + b * tr
    })
}

/// Parse a terrain spec for the CLI: `flat:H`, `slope:GN,GE`, `hills:AMP,WAVELENGTH`.
pub fn parse(spec: &str) -> Option<TerrainFn> {
    let (kind, args) = spec.split_once(':').unwrap_or((spec, ""));
    let v: Vec<f64> = args
        .split(',')
        .filter(|s| !s.trim().is_empty())
        .map(|s| s.trim().parse::<f64>())
        .collect::<Result<_, _>>()
        .ok()?;
    match (kind.trim().to_ascii_lowercase().as_str(), v.as_slice()) {
        ("flat", []) => Some(flat(0.0)),
        ("flat", [h]) => Some(flat(*h)),
        ("slope", [n, e]) => Some(slope(*n, *e)),
        ("hills", [a, w]) => Some(hills(*a, *w)),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn shapes() {
        assert_eq!(flat(3.0)(10.0, -4.0), 3.0);
        assert!((slope(0.1, 0.0)(50.0, 7.0) - 5.0).abs() < 1e-9);
        let h = hills(20.0, 200.0);
        assert!(h(0.0, 0.0).abs() < 1e-9);
        let max = (0..100)
            .map(|i| h(f64::from(i) * 10.0, 0.0).abs())
            .fold(0.0, f64::max);
        assert!(max > 5.0 && max <= 25.0);
        let g = from_grid(0.0, 0.0, 10.0, vec![vec![0.0, 10.0], vec![20.0, 30.0]]);
        assert!((g(5.0, 5.0) - 15.0).abs() < 1e-9);
        assert_eq!(g(-100.0, -100.0), 0.0);
        assert_eq!(g(100.0, 100.0), 30.0);
        assert_eq!(from_grid(0.0, 0.0, 0.0, vec![])(1.0, 1.0), 0.0);
        assert_eq!(parse("flat:5").unwrap()(0.0, 0.0), 5.0);
        assert_eq!(parse("flat").unwrap()(0.0, 0.0), 0.0);
        assert!((parse("slope:0.1,0.2").unwrap()(10.0, 10.0) - 3.0).abs() < 1e-9);
        assert!(parse("hills:10,100").is_some());
        assert!(parse("mountain:1").is_none());
        assert!(parse("slope:x,y").is_none());
    }
}
