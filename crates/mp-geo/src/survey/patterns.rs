//! Simple orbit, spiral and Mission Planner "circle survey" patterns.

use crate::geodesy::{destination, mp_newpos};
use crate::types::Lla;
use crate::waypoint_file::{WpRow, cmd, frame, renumber};

/// `count` points evenly spaced on a circle of `radius` m around `center`, starting at compass
/// `start_bearing` and going clockwise (or counter-clockwise). Altitude = `alt`.
pub fn orbit_points(
    center: Lla,
    radius: f64,
    count: usize,
    start_bearing: f64,
    clockwise: bool,
    alt: f64,
) -> Vec<Lla> {
    if count == 0 || !radius.is_finite() || radius < 0.0 {
        return Vec::new();
    }
    let count = count.min(100_000);
    let step = 360.0 / count as f64 * if clockwise { 1.0 } else { -1.0 };
    (0..count)
        .map(|i| destination(center, start_bearing + step * i as f64, radius).with_alt(alt))
        .collect()
}

/// Archimedean spiral with radius going `radii.0` → `radii.1` (m) over `turns` turns,
/// `points_per_turn` samples per turn; altitude interpolated `alts.0` → `alts.1`.
pub fn spiral_points(
    center: Lla,
    radii: (f64, f64),
    alts: (f64, f64),
    turns: f64,
    points_per_turn: usize,
    clockwise: bool,
) -> Vec<Lla> {
    let (start_radius, end_radius) = radii;
    let (start_alt, end_alt) = alts;
    if !(turns.is_finite() && turns > 0.0)
        || points_per_turn == 0
        || !start_radius.is_finite()
        || !end_radius.is_finite()
    {
        return Vec::new();
    }
    let n = ((turns * points_per_turn as f64).ceil() as usize).min(1_000_000);
    let dir = if clockwise { 1.0 } else { -1.0 };
    (0..=n)
        .map(|i| {
            let f = i as f64 / n as f64;
            let r = (start_radius + (end_radius - start_radius) * f).max(0.0);
            let b = dir * 360.0 * turns * f;
            destination(center, b, r).with_alt(start_alt + (end_alt - start_alt) * f)
        })
        .collect()
}

/// Mission Planner `CircleSurveyMission.createGrid`: ROI at the centre, then for each altitude
/// from `start_alt` to `end_alt` step `separation`, `photos` waypoints around the circle each
/// followed by a `DO_DIGICAM_CONTROL` shot. Rows are numbered from 1.
pub fn circle_survey(
    center: Lla,
    start_alt: f64,
    end_alt: f64,
    separation: f64,
    radius: f64,
    photos: u32,
    start_heading: f64,
) -> Vec<WpRow> {
    let mut rows = vec![WpRow {
        frame: frame::GLOBAL_RELATIVE_ALT,
        ..WpRow::nav(cmd::DO_SET_ROI, center)
    }];
    if photos == 0
        || !(separation.is_finite() && separation > 0.0)
        || !start_alt.is_finite()
        || !end_alt.is_finite()
    {
        return rows;
    }
    let step = (360 / photos).max(1) as f64;
    let mut alt = start_alt;
    let mut guard = 0;
    while alt <= end_alt && guard < 10_000 {
        let mut h = start_heading;
        while h <= start_heading + 360.0 {
            let p = mp_newpos(center, h, radius);
            rows.push(WpRow {
                p1: 2.0,
                ..WpRow::nav(cmd::NAV_WAYPOINT, p.with_alt(alt))
            });
            // MP: DO_DIGICAM_CONTROL(0,0,0,0, x=0, y(lat/param5)=1, 0) -> shoot
            rows.push(WpRow {
                lat: 1.0,
                ..WpRow::command(cmd::DO_DIGICAM_CONTROL, [0.0; 4])
            });
            h += step;
        }
        alt += separation;
        guard += 1;
    }
    renumber(&mut rows);
    for r in rows.iter_mut() {
        r.seq = r.seq.saturating_add(1);
    }
    rows
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geodesy::haversine_distance;
    use approx::assert_abs_diff_eq;

    #[test]
    fn orbit() {
        let c = Lla::new(-35.0, 149.0, 0.0);
        let p = orbit_points(c, 100.0, 8, 0.0, true, 30.0);
        assert_eq!(p.len(), 8);
        for q in &p {
            assert_abs_diff_eq!(haversine_distance(c, *q), 100.0, epsilon = 1e-6);
            assert_eq!(q.alt, 30.0);
        }
        assert!(p[2].lon > c.lon); // clockwise: 90° = east
        let ccw = orbit_points(c, 100.0, 4, 0.0, false, 0.0);
        assert!(ccw[1].lon < c.lon);
        assert!(orbit_points(c, 100.0, 0, 0.0, true, 0.0).is_empty());
        assert!(orbit_points(c, -1.0, 3, 0.0, true, 0.0).is_empty());
    }

    #[test]
    fn spiral() {
        let c = Lla::new(10.0, 10.0, 0.0);
        let p = spiral_points(c, (10.0, 110.0), (20.0, 40.0), 2.0, 10, true);
        assert_eq!(p.len(), 21);
        assert_abs_diff_eq!(haversine_distance(c, p[0]), 10.0, epsilon = 1e-6);
        assert_abs_diff_eq!(haversine_distance(c, p[20]), 110.0, epsilon = 1e-6);
        assert_eq!(p[20].alt, 40.0);
        assert!(spiral_points(c, (1.0, 2.0), (0.0, 0.0), 0.0, 10, true).is_empty());
        assert_eq!(
            spiral_points(c, (1.0, 2.0), (0.0, 0.0), 1.0, 4, false).len(),
            5
        );
    }

    #[test]
    fn circle_survey_mp() {
        let c = Lla::new(-35.0, 149.0, 5.0);
        let rows = circle_survey(c, 10.0, 20.0, 2.0, 5.0, 50, 0.0);
        // 6 altitudes x (0..=360 step 7 -> 52 headings) x 2 rows + ROI
        assert_eq!(rows.len(), 1 + 6 * 52 * 2);
        assert_eq!(rows[0].command, cmd::DO_SET_ROI);
        assert_eq!(rows[0].seq, 1);
        assert_eq!(rows[1].command, cmd::NAV_WAYPOINT);
        assert_eq!(rows[1].alt, 10.0);
        assert_eq!(rows[2].command, cmd::DO_DIGICAM_CONTROL);
        assert_eq!(rows[2].lat, 1.0);
        assert_eq!(circle_survey(c, 10.0, 20.0, 0.0, 5.0, 50, 0.0).len(), 1);
        assert_eq!(circle_survey(c, 10.0, 20.0, 1.0, 5.0, 0, 0.0).len(), 1);
    }
}
