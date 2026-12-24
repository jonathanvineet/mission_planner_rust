//! Mission analysis: flattened flight path (DO_JUMP aware), distance, ETA, path preview with
//! splines, and altitude-frame conversions (absolute / relative-to-home / terrain).

use crate::geodesy::haversine_distance;
use crate::spline::{PathWaypoint, path_preview};
use crate::types::Lla;
use crate::waypoint_file::{WpRow, cmd, frame};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;

/// Altitude reference.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum AltFrame {
    /// Above mean sea level.
    Absolute,
    /// Relative to home altitude.
    Relative,
    /// Above terrain.
    Terrain,
}

impl AltFrame {
    /// Map a MAV_FRAME to an altitude reference (non-global frames → None).
    pub fn from_mav_frame(f: u8) -> Option<AltFrame> {
        match f {
            frame::GLOBAL | frame::GLOBAL_INT => Some(AltFrame::Absolute),
            frame::GLOBAL_RELATIVE_ALT | frame::GLOBAL_RELATIVE_ALT_INT => Some(AltFrame::Relative),
            frame::GLOBAL_TERRAIN_ALT | frame::GLOBAL_TERRAIN_ALT_INT => Some(AltFrame::Terrain),
            _ => None,
        }
    }
    /// The (non-INT) MAV_FRAME for this reference.
    pub fn to_mav_frame(self) -> u8 {
        match self {
            AltFrame::Absolute => frame::GLOBAL,
            AltFrame::Relative => frame::GLOBAL_RELATIVE_ALT,
            AltFrame::Terrain => frame::GLOBAL_TERRAIN_ALT,
        }
    }
}

/// Convert an altitude between frames. `home_amsl` = home altitude AMSL; `terrain_amsl` = ground
/// elevation AMSL under the point (needed only when either frame is `Terrain`).
pub fn convert_alt(
    alt: f64,
    from: AltFrame,
    to: AltFrame,
    home_amsl: f64,
    terrain_amsl: Option<f64>,
) -> Option<f64> {
    if from == to {
        return Some(alt);
    }
    let amsl = match from {
        AltFrame::Absolute => alt,
        AltFrame::Relative => alt + home_amsl,
        AltFrame::Terrain => alt + terrain_amsl?,
    };
    Some(match to {
        AltFrame::Absolute => amsl,
        AltFrame::Relative => amsl - home_amsl,
        AltFrame::Terrain => amsl - terrain_amsl?,
    })
}

/// Convert every located row to `to` in place. `terrain` gives ground AMSL at a position.
/// Rows whose conversion needs unavailable terrain are left unchanged and their indices returned.
pub fn convert_rows_alt_frame(
    rows: &mut [WpRow],
    to: AltFrame,
    home_amsl: f64,
    terrain: &dyn Fn(f64, f64) -> Option<f64>,
) -> Vec<usize> {
    let mut failed = Vec::new();
    for (i, r) in rows.iter_mut().enumerate() {
        let Some(from) = AltFrame::from_mav_frame(r.frame) else {
            continue;
        };
        if from == to || !(cmd::is_nav_with_location(r.command) || r.command == cmd::DO_SET_ROI) {
            continue;
        }
        let needs = from == AltFrame::Terrain || to == AltFrame::Terrain;
        let t = if needs { terrain(r.lat, r.lon) } else { None };
        match convert_alt(r.alt as f64, from, to, home_amsl, t) {
            Some(a) => {
                r.alt = a as f32;
                r.frame = to.to_mav_frame();
            }
            None => failed.push(i),
        }
    }
    failed
}

/// One step of the executed mission.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FlownItem {
    /// Index into the input rows (None for the implicit return to home after RTL).
    pub index: Option<usize>,
    pub row: WpRow,
}

/// Walk the mission as the autopilot would, following DO_JUMP (with repeat counts; infinite
/// jumps are taken once) and stopping at RTL/LAND. Rows should exclude home (seq 0).
/// At most `max_steps` items are produced.
pub fn flatten(rows: &[WpRow], max_steps: usize) -> Vec<FlownItem> {
    let mut out = Vec::new();
    let by_seq: HashMap<u16, usize> = rows.iter().enumerate().map(|(i, r)| (r.seq, i)).collect();
    let mut remaining: HashMap<usize, i64> = HashMap::new();
    let mut i = 0;
    let mut steps = 0;
    while i < rows.len() && steps < max_steps {
        steps += 1;
        let r = rows[i];
        if r.command == cmd::DO_JUMP {
            let target = if r.p1.is_finite() && r.p1 >= 0.0 && r.p1 <= u16::MAX as f32 {
                by_seq.get(&(r.p1 as u16)).copied()
            } else {
                None
            };
            let rep = remaining
                .entry(i)
                .or_insert(if r.p2.is_finite() && r.p2 >= 0.0 {
                    (r.p2 as i64).min(1_000_000)
                } else {
                    1
                });
            if let Some(t) = target {
                if *rep > 0 {
                    *rep -= 1;
                    i = t;
                    continue;
                }
            }
            i += 1;
            continue;
        }
        out.push(FlownItem {
            index: Some(i),
            row: r,
        });
        if r.command == cmd::NAV_RETURN_TO_LAUNCH
            || r.command == cmd::NAV_LAND
            || r.command == cmd::NAV_VTOL_LAND
        {
            break;
        }
        i += 1;
    }
    out
}

/// Ordered positions the vehicle flies through: home (altitude 0), each located nav item, back to
/// home on RTL. Takeoff without lat/lon climbs over the current position. Altitudes are taken
/// from the rows as-is (normally relative to home).
pub fn flight_path(rows: &[WpRow], home: Lla) -> Vec<PathWaypoint> {
    let mut v = vec![PathWaypoint {
        pos: home.with_alt(0.0),
        spline: false,
    }];
    for it in flatten(rows, 100_000) {
        let r = it.row;
        let cur = v.last().map(|w| w.pos).unwrap_or(home);
        if r.command == cmd::NAV_RETURN_TO_LAUNCH {
            v.push(PathWaypoint {
                pos: home.with_alt(cur.alt),
                spline: false,
            });
            v.push(PathWaypoint {
                pos: home.with_alt(0.0),
                spline: false,
            });
        } else if (r.command == cmd::NAV_TAKEOFF || r.command == cmd::NAV_VTOL_TAKEOFF)
            && !r.has_location()
        {
            v.push(PathWaypoint {
                pos: cur.with_alt(r.alt as f64),
                spline: false,
            });
        } else if r.has_location() {
            v.push(PathWaypoint {
                pos: r.lla(),
                spline: r.command == cmd::NAV_SPLINE_WAYPOINT,
            });
        } else if r.command == cmd::NAV_LAND || r.command == cmd::NAV_VTOL_LAND {
            v.push(PathWaypoint {
                pos: cur.with_alt(0.0),
                spline: false,
            });
        }
    }
    v
}

/// Map preview polyline including spline legs.
pub fn mission_preview(rows: &[WpRow], home: Lla, spline_samples: usize) -> Vec<Lla> {
    path_preview(&flight_path(rows, home), spline_samples)
}

/// Horizontal mission length (m) along the preview path (splines sampled).
pub fn mission_distance(rows: &[WpRow], home: Lla) -> f64 {
    mission_preview(rows, home, 20)
        .windows(2)
        .map(|w| haversine_distance(w[0], w[1]))
        .sum()
}

/// ETA model parameters.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct EtaConfig {
    /// Horizontal cruise speed (m/s).
    pub speed: f64,
    /// Climb rate (m/s).
    pub climb_rate: f64,
    /// Descent rate (m/s).
    pub descent_rate: f64,
    /// Loiter radius used when a row specifies none (m).
    pub default_loiter_radius: f64,
}

impl Default for EtaConfig {
    fn default() -> Self {
        EtaConfig {
            speed: 10.0,
            climb_rate: 2.5,
            descent_rate: 1.5,
            default_loiter_radius: 60.0,
        }
    }
}

/// Mission time estimate.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct MissionEstimate {
    pub distance_m: f64,
    pub time_s: f64,
}

/// Estimate distance and flight time: each leg takes max(horizontal/speed, vertical/rate);
/// DO_CHANGE_SPEED (p2 > 0) changes speed; LOITER_TIME / DELAY / CONDITION_DELAY add time;
/// LOITER_TURNS adds the circumference flown.
pub fn mission_eta(rows: &[WpRow], home: Lla, cfg: &EtaConfig) -> MissionEstimate {
    let mut speed = if cfg.speed > 0.0 { cfg.speed } else { 1.0 };
    let climb = cfg.climb_rate.max(0.01);
    let descent = cfg.descent_rate.max(0.01);
    let mut cur = home.with_alt(0.0);
    let mut est = MissionEstimate::default();
    let leg = |from: Lla, to: Lla, speed: f64, est: &mut MissionEstimate| {
        let h = haversine_distance(from, to);
        let dz = to.alt - from.alt;
        let vt = if dz > 0.0 { dz / climb } else { -dz / descent };
        est.distance_m += h;
        est.time_s += (h / speed).max(vt);
    };
    for it in flatten(rows, 100_000) {
        let r = it.row;
        let pos = |r: &WpRow| {
            if r.has_location() {
                r.lla()
            } else {
                cur.with_alt(r.alt as f64)
            }
        };
        match r.command {
            cmd::DO_CHANGE_SPEED if r.p2 > 0.0 && r.p2.is_finite() => speed = r.p2 as f64,
            cmd::NAV_DELAY | cmd::CONDITION_DELAY if r.p1 > 0.0 && r.p1.is_finite() => {
                est.time_s += r.p1 as f64
            }
            cmd::NAV_RETURN_TO_LAUNCH => {
                let back = home.with_alt(cur.alt);
                leg(cur, back, speed, &mut est);
                leg(back, home.with_alt(0.0), speed, &mut est);
                cur = home.with_alt(0.0);
            }
            cmd::NAV_LAND | cmd::NAV_VTOL_LAND => {
                let p = if r.has_location() {
                    r.lla().with_alt(cur.alt)
                } else {
                    cur
                };
                leg(cur, p, speed, &mut est);
                leg(p, p.with_alt(0.0), speed, &mut est);
                cur = p.with_alt(0.0);
            }
            c if cmd::is_nav_with_location(c) => {
                let p = pos(&r);
                leg(cur, p, speed, &mut est);
                cur = p;
                match c {
                    cmd::NAV_LOITER_TIME if r.p1.is_finite() && r.p1 > 0.0 => {
                        est.time_s += r.p1 as f64
                    }
                    cmd::NAV_LOITER_TURNS if r.p1.is_finite() && r.p1 > 0.0 => {
                        let rad = if r.p3.is_finite() && r.p3.abs() > 0.0 {
                            r.p3.abs() as f64
                        } else {
                            cfg.default_loiter_radius
                        };
                        let d = 2.0 * std::f64::consts::PI * rad * r.p1 as f64;
                        est.distance_m += d;
                        est.time_s += d / speed;
                    }
                    _ => {}
                }
            }
            _ => {}
        }
    }
    est
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geodesy::destination;
    use approx::assert_abs_diff_eq;

    fn home() -> Lla {
        Lla::new(-35.0, 149.0, 600.0)
    }

    fn mission() -> Vec<WpRow> {
        let h = home();
        let a = destination(h, 0.0, 1000.0).with_alt(50.0);
        let b = destination(a, 90.0, 1000.0).with_alt(50.0);
        let mut rows = vec![
            WpRow::command(cmd::NAV_TAKEOFF, [0.0; 4]),
            WpRow::nav(cmd::NAV_WAYPOINT, a),
            WpRow::nav(cmd::NAV_WAYPOINT, b),
            WpRow::command(cmd::NAV_RETURN_TO_LAUNCH, [0.0; 4]),
        ];
        rows[0].alt = 50.0;
        for (i, r) in rows.iter_mut().enumerate() {
            r.seq = i as u16 + 1;
        }
        rows
    }

    #[test]
    fn alt_frames() {
        assert_eq!(AltFrame::from_mav_frame(3), Some(AltFrame::Relative));
        assert_eq!(AltFrame::from_mav_frame(5), Some(AltFrame::Absolute));
        assert_eq!(AltFrame::from_mav_frame(11), Some(AltFrame::Terrain));
        assert_eq!(AltFrame::from_mav_frame(1), None);
        assert_eq!(AltFrame::Terrain.to_mav_frame(), 10);
        assert_eq!(
            convert_alt(50.0, AltFrame::Relative, AltFrame::Absolute, 600.0, None),
            Some(650.0)
        );
        assert_eq!(
            convert_alt(650.0, AltFrame::Absolute, AltFrame::Relative, 600.0, None),
            Some(50.0)
        );
        assert_eq!(
            convert_alt(
                50.0,
                AltFrame::Relative,
                AltFrame::Terrain,
                600.0,
                Some(620.0)
            ),
            Some(30.0)
        );
        assert_eq!(
            convert_alt(
                30.0,
                AltFrame::Terrain,
                AltFrame::Absolute,
                600.0,
                Some(620.0)
            ),
            Some(650.0)
        );
        assert_eq!(
            convert_alt(30.0, AltFrame::Terrain, AltFrame::Absolute, 600.0, None),
            None
        );
        assert_eq!(
            convert_alt(30.0, AltFrame::Terrain, AltFrame::Terrain, 600.0, None),
            Some(30.0)
        );
        let mut rows = mission();
        let failed = convert_rows_alt_frame(&mut rows, AltFrame::Absolute, 600.0, &|_, _| None);
        assert!(failed.is_empty());
        assert_eq!(rows[1].alt, 650.0);
        assert_eq!(rows[1].frame, frame::GLOBAL);
        let failed = convert_rows_alt_frame(&mut rows, AltFrame::Terrain, 600.0, &|_, _| None);
        assert_eq!(failed.len(), 3);
        let failed =
            convert_rows_alt_frame(&mut rows, AltFrame::Terrain, 600.0, &|_, _| Some(610.0));
        assert!(failed.is_empty());
        assert_eq!(rows[1].alt, 40.0);
    }

    #[test]
    fn distance_and_eta() {
        let rows = mission();
        let d = mission_distance(&rows, home());
        let expect = 1000.0 + 1000.0 + 2f64.sqrt() * 1000.0;
        assert_abs_diff_eq!(d, expect, epsilon = 2.0);
        let e = mission_eta(&rows, home(), &EtaConfig::default());
        assert_abs_diff_eq!(e.distance_m, expect, epsilon = 2.0);
        // takeoff 50/2.5=20 s, legs at 10 m/s, final descent 50/1.5
        assert_abs_diff_eq!(e.time_s, 20.0 + expect / 10.0 + 50.0 / 1.5, epsilon = 1.0);
        let path = mission_preview(&rows, home(), 10);
        assert_eq!(path.len(), 6);
    }

    #[test]
    fn eta_modifiers() {
        let mut rows = mission();
        rows.insert(
            1,
            WpRow::command(cmd::DO_CHANGE_SPEED, [0.0, 20.0, 0.0, 0.0]),
        );
        let a = destination(home(), 0.0, 1000.0).with_alt(50.0);
        rows.insert(
            3,
            WpRow {
                p1: 30.0,
                ..WpRow::nav(cmd::NAV_LOITER_TIME, a)
            },
        );
        rows.insert(
            4,
            WpRow {
                p1: 2.0,
                p3: 50.0,
                ..WpRow::nav(cmd::NAV_LOITER_TURNS, a)
            },
        );
        rows.insert(
            5,
            WpRow::command(cmd::CONDITION_DELAY, [5.0, 0.0, 0.0, 0.0]),
        );
        let e = mission_eta(&rows, home(), &EtaConfig::default());
        let base = 1000.0 + 1000.0 + 2f64.sqrt() * 1000.0;
        let turns = 2.0 * std::f64::consts::PI * 50.0 * 2.0;
        assert_abs_diff_eq!(e.distance_m, base + turns, epsilon = 3.0);
        assert_abs_diff_eq!(
            e.time_s,
            20.0 + (base + turns) / 20.0 + 30.0 + 5.0 + 50.0 / 1.5,
            epsilon = 1.0
        );
        // land at a location
        let land = vec![WpRow {
            seq: 1,
            ..WpRow::nav(cmd::NAV_LAND, destination(home(), 90.0, 500.0))
        }];
        let e = mission_eta(&land, home(), &EtaConfig::default());
        assert_abs_diff_eq!(e.distance_m, 500.0, epsilon = 0.5);
        let p = flight_path(&[WpRow::command(cmd::NAV_LAND, [0.0; 4])], home());
        assert_eq!(p.len(), 2);
    }

    #[test]
    fn jumps() {
        let h = home();
        let mut rows = vec![
            WpRow::nav(cmd::NAV_WAYPOINT, destination(h, 0.0, 100.0)),
            WpRow::nav(cmd::NAV_WAYPOINT, destination(h, 90.0, 100.0)),
            WpRow::command(cmd::DO_JUMP, [1.0, 2.0, 0.0, 0.0]),
            WpRow::command(cmd::DO_JUMP, [99.0, 2.0, 0.0, 0.0]),
            WpRow::command(cmd::DO_JUMP, [1.0, -1.0, 0.0, 0.0]),
        ];
        for (i, r) in rows.iter_mut().enumerate() {
            r.seq = i as u16 + 1;
        }
        let f = flatten(&rows, 1000);
        // 2 wps x (1 + 2 repeats) + infinite jump taken once => 2 more
        assert_eq!(f.len(), 8);
        assert!(f.iter().all(|x| x.row.command == cmd::NAV_WAYPOINT));
        assert_eq!(flatten(&rows, 3).len(), 2);
    }

    #[test]
    fn splines_in_preview() {
        let h = home();
        let rows = vec![
            WpRow::nav(
                cmd::NAV_SPLINE_WAYPOINT,
                destination(h, 0.0, 100.0).with_alt(20.0),
            ),
            WpRow::nav(
                cmd::NAV_SPLINE_WAYPOINT,
                destination(h, 45.0, 150.0).with_alt(20.0),
            ),
            WpRow::nav(
                cmd::NAV_WAYPOINT,
                destination(h, 90.0, 100.0).with_alt(20.0),
            ),
        ];
        let p = mission_preview(&rows, h, 8);
        assert_eq!(p.len(), 1 + 8 + 8 + 1);
        assert!(mission_distance(&rows, h) > 300.0);
    }
}
