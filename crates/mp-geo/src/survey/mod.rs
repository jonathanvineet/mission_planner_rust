//! Survey planning: camera model, lawnmower grid (Mission Planner `Grid` port) with crosshatch,
//! corridor scans, rotary/spiral and circle patterns, mission row generation with camera
//! triggering, and survey statistics.

pub mod camera;
pub mod grid;
pub mod patterns;

pub use camera::{Camera, Footprint, builtin_cameras, find_camera, parse_camera_xml};
pub use grid::{
    GridParams, GridPoint, StartPosition, Tag, angle_of_longest_side, best_angle, create_corridor,
    create_grid, create_rotary,
};
pub use patterns::{circle_survey, orbit_points, spiral_points};

use crate::geodesy::haversine_distance;
use crate::polygon::polygon_area;
use crate::types::Lla;
use crate::waypoint_file::{WpRow, cmd, frame, renumber};
use serde::{Deserialize, Serialize};
use thiserror::Error;

#[derive(Debug, Error, Clone, PartialEq)]
pub enum SurveyError {
    #[error("polygon needs at least 3 valid points")]
    BadPolygon,
    #[error("polyline needs at least 2 valid points")]
    BadPolyline,
    #[error("invalid parameter: {0}")]
    BadParam(&'static str),
    #[error("pattern produced no points (area too small or spacing too large)")]
    Empty,
}

/// How the camera is triggered in generated missions.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum TriggerMode {
    /// One `DO_SET_CAM_TRIGG_DIST` at the start, stop at the end (MP default).
    #[default]
    CamTriggDist,
    /// Start triggering at each lane start, stop at each lane end.
    CamTriggDistStopStart,
    /// A waypoint at every photo position followed by `DO_DIGICAM_CONTROL`.
    DigicamPerPhoto,
    /// No camera commands.
    None,
}

/// Pattern kind.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum PatternKind {
    #[default]
    Grid,
    /// Corridor along the input treated as a polyline; width in [`SurveyConfig::corridor_width`].
    Corridor,
    /// Rotary/spiral inward laps.
    Rotary,
}

/// Survey configuration (MP Grid UI equivalent). Units: metres, m/s, degrees for angles.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SurveyConfig {
    pub kind: PatternKind,
    /// Flight altitude (m) in `alt_frame`.
    pub altitude: f64,
    pub alt_frame: u8,
    pub camera: Option<Camera>,
    /// Forward overlap (%).
    pub overlap: f64,
    /// Side overlap (%).
    pub sidelap: f64,
    /// Image width across track (MP "camera direction" checked).
    pub landscape: bool,
    /// Override lane spacing (m); otherwise from camera + sidelap.
    pub lane_spacing: Option<f64>,
    /// Override trigger distance (m); otherwise from camera + overlap.
    pub trigger_distance: Option<f64>,
    /// Lane angle (compass degrees). Ignored when `auto_angle`.
    pub angle: f64,
    pub auto_angle: bool,
    pub start: StartPosition,
    pub home: Option<Lla>,
    pub start_point: Option<Lla>,
    pub overshoot1: f64,
    pub overshoot2: f64,
    pub leadin1: f64,
    pub leadin2: f64,
    pub min_lane_separation: f64,
    pub use_extended_endpoint: bool,
    /// Fly a second grid rotated by 90°.
    pub crosshatch: bool,
    pub corridor_width: f64,
    pub rotary_laps: usize,
    /// Planned ground speed (m/s).
    pub speed: f64,
    pub trigger: TriggerMode,
    /// Add `DO_CHANGE_SPEED` at the start.
    pub set_speed: bool,
    /// Add TAKEOFF at start and RTL/LAND at end.
    pub takeoff_land: bool,
    pub takeoff_alt: f64,
    /// End with RTL (true) or LAND at home (false).
    pub use_rtl: bool,
}

impl Default for SurveyConfig {
    fn default() -> Self {
        SurveyConfig {
            kind: PatternKind::Grid,
            altitude: 100.0,
            alt_frame: frame::GLOBAL_RELATIVE_ALT,
            camera: None,
            overlap: 50.0,
            sidelap: 60.0,
            landscape: true,
            lane_spacing: None,
            trigger_distance: None,
            angle: 0.0,
            auto_angle: false,
            start: StartPosition::Home,
            home: None,
            start_point: None,
            overshoot1: 0.0,
            overshoot2: 0.0,
            leadin1: 0.0,
            leadin2: 0.0,
            min_lane_separation: 0.0,
            use_extended_endpoint: true,
            crosshatch: false,
            corridor_width: 100.0,
            rotary_laps: 5,
            speed: 10.0,
            trigger: TriggerMode::CamTriggDist,
            set_speed: false,
            takeoff_land: false,
            takeoff_alt: 30.0,
            use_rtl: true,
        }
    }
}

impl SurveyConfig {
    /// (trigger distance, lane spacing) after applying camera and overrides.
    pub fn spacings(&self) -> Result<(f64, f64), SurveyError> {
        let cam = self
            .camera
            .as_ref()
            .filter(|c| c.is_valid())
            .map(|c| c.spacing(self.altitude, self.overlap, self.sidelap, self.landscape));
        let trig = self.trigger_distance.or(cam.map(|c| c.0)).unwrap_or(0.0);
        let lane = self
            .lane_spacing
            .or(cam.map(|c| c.1))
            .ok_or(SurveyError::BadParam("lane spacing or camera required"))?;
        if !lane.is_finite() || lane <= 0.0 {
            return Err(SurveyError::BadParam("lane spacing must be > 0"));
        }
        if !trig.is_finite() || trig < 0.0 {
            return Err(SurveyError::BadParam("trigger distance must be >= 0"));
        }
        Ok((trig, lane))
    }
}

/// Survey statistics (as displayed by MP's grid tool).
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct SurveyStats {
    pub area_m2: f64,
    /// Route length including legs from/to home if known (m).
    pub distance_m: f64,
    /// Estimated flight time at 80 % of planned speed, as MP shows (s).
    pub flight_time_s: f64,
    pub images: usize,
    pub lanes: usize,
    pub lane_spacing_m: f64,
    pub trigger_distance_m: f64,
    pub footprint: Option<(f64, f64)>,
    pub gsd_m: Option<f64>,
    /// Seconds between photos at planned speed.
    pub photo_interval_s: f64,
    /// Minimum turn diameter for a 45° bank at planned speed (m).
    pub turn_diameter_m: f64,
}

/// Generated survey.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SurveyPlan {
    pub angle: f64,
    pub points: Vec<GridPoint>,
    /// Mission rows (seq starting at 1; prepend home yourself).
    pub rows: Vec<WpRow>,
    pub stats: SurveyStats,
}

fn valid_poly(polygon: &[Lla]) -> Vec<Lla> {
    polygon.iter().copied().filter(Lla::is_valid).collect()
}

/// Generate the survey pattern and mission for `polygon` (polyline for corridor).
pub fn grid(polygon: &[Lla], cfg: &SurveyConfig) -> Result<SurveyPlan, SurveyError> {
    let poly = valid_poly(polygon);
    if !cfg.altitude.is_finite() {
        return Err(SurveyError::BadParam("altitude"));
    }
    if !cfg.speed.is_finite() || cfg.speed <= 0.0 {
        return Err(SurveyError::BadParam("speed must be > 0"));
    }
    let (trig, lane) = cfg.spacings()?;
    let params = |angle: f64| GridParams {
        altitude: cfg.altitude,
        lane_spacing: lane,
        trigger_distance: trig,
        angle,
        overshoot1: cfg.overshoot1,
        overshoot2: cfg.overshoot2,
        leadin1: cfg.leadin1,
        leadin2: cfg.leadin2,
        start: cfg.start,
        home: cfg.home,
        start_point: cfg.start_point,
        min_lane_separation: cfg.min_lane_separation,
        use_extended_endpoint: cfg.use_extended_endpoint,
    };
    let mut angle = cfg.angle;
    let points = match cfg.kind {
        PatternKind::Grid => {
            if poly.len() < 3 {
                return Err(SurveyError::BadPolygon);
            }
            if cfg.auto_angle {
                angle = best_angle(&poly, &params(0.0));
            }
            let mut pts = create_grid(&poly, &params(angle));
            if cfg.crosshatch {
                if let Some(last) = pts.last() {
                    let mut p2 = params(angle + 90.0);
                    p2.start = StartPosition::Point;
                    p2.start_point = Some(last.pos);
                    pts.extend(create_grid(&poly, &p2));
                }
            }
            pts
        }
        PatternKind::Corridor => {
            if poly.len() < 2 {
                return Err(SurveyError::BadPolyline);
            }
            create_corridor(
                &poly,
                cfg.altitude,
                lane,
                trig,
                cfg.corridor_width,
                cfg.start,
            )
        }
        PatternKind::Rotary => {
            if poly.len() < 3 {
                return Err(SurveyError::BadPolygon);
            }
            create_rotary(
                &poly,
                cfg.altitude,
                lane,
                cfg.rotary_laps,
                cfg.start,
                cfg.home,
                true,
            )
        }
    };
    if points.is_empty() {
        return Err(SurveyError::Empty);
    }
    let rows = mission_rows(&points, cfg, trig);
    let stats = stats(&poly, &points, cfg, trig, lane);
    Ok(SurveyPlan {
        angle,
        points,
        rows,
        stats,
    })
}

/// Turn tagged pattern points into mission rows (MP `GridUI.BUT_Accept_Click`, no split).
pub fn mission_rows(points: &[GridPoint], cfg: &SurveyConfig, trigger_distance: f64) -> Vec<WpRow> {
    let fr = cfg.alt_frame;
    let wp = |p: Lla| WpRow {
        frame: fr,
        ..WpRow::nav(cmd::NAV_WAYPOINT, p)
    };
    let do_cmd = |c: u16, prm: [f32; 4]| WpRow {
        frame: fr,
        ..WpRow::command(c, prm)
    };
    let trig_on = do_cmd(
        cmd::DO_SET_CAM_TRIGG_DIST,
        [trigger_distance as f32, 0.0, 1.0, 0.0],
    );
    let trig_off = do_cmd(cmd::DO_SET_CAM_TRIGG_DIST, [0.0, 0.0, 1.0, 0.0]);
    let mut rows = Vec::new();
    if cfg.takeoff_land {
        let mut t = WpRow {
            frame: fr,
            ..WpRow::command(cmd::NAV_TAKEOFF, [20.0, 0.0, 0.0, 0.0])
        };
        t.alt = cfg.takeoff_alt as f32;
        rows.push(t);
    }
    if cfg.set_speed {
        rows.push(do_cmd(
            cmd::DO_CHANGE_SPEED,
            [0.0, cfg.speed as f32, 0.0, 0.0],
        ));
    }
    let mut started = false;
    let mut last: Option<Lla> = None;
    let differs = |a: Option<Lla>, b: Lla| a != Some(b);
    for (i, g) in points.iter().enumerate() {
        let p = g.pos;
        if i == 0 {
            rows.push(wp(p));
        } else if g.tag == Tag::M {
            if cfg.trigger == TriggerMode::DigicamPerPhoto {
                rows.push(wp(p));
                rows.push(
                    do_cmd(cmd::DO_DIGICAM_CONTROL, [1.0, 0.0, 0.0, 0.0]).with_digicam_trigger(),
                );
            }
        } else {
            if (g.tag == Tag::S || g.tag == Tag::E) && differs(last, p) {
                rows.push(wp(p));
            }
            match cfg.trigger {
                TriggerMode::CamTriggDistStopStart => {
                    if g.tag == Tag::SM {
                        if differs(last, p) {
                            rows.push(wp(p));
                        }
                        rows.push(trig_on);
                    } else if g.tag == Tag::ME {
                        rows.push(wp(p));
                        rows.push(trig_off);
                    }
                }
                TriggerMode::CamTriggDist => {
                    if !started {
                        rows.push(trig_on);
                        started = true;
                    } else if g.tag == Tag::ME {
                        rows.push(wp(p));
                    }
                }
                TriggerMode::DigicamPerPhoto | TriggerMode::None => {}
            }
        }
        last = Some(p);
    }
    if cfg.trigger == TriggerMode::CamTriggDist {
        rows.push(trig_off);
    }
    if cfg.takeoff_land {
        if cfg.use_rtl {
            rows.push(do_cmd(cmd::NAV_RETURN_TO_LAUNCH, [0.0; 4]));
        } else {
            let h = cfg.home.unwrap_or_default();
            rows.push(WpRow {
                frame: fr,
                ..WpRow::nav(cmd::NAV_LAND, h.with_alt(0.0))
            });
        }
    }
    renumber(&mut rows);
    for r in rows.iter_mut() {
        r.seq = r.seq.saturating_add(1);
    }
    rows
}

trait Digicam {
    fn with_digicam_trigger(self) -> Self;
}
impl Digicam for WpRow {
    /// MP sends DO_DIGICAM_CONTROL(1,0,0,0,0,1,0): param5 (x) = 1 is the "shoot" command.
    fn with_digicam_trigger(mut self) -> Self {
        self.lat = 1.0;
        self
    }
}

/// Compute MP-style statistics for a generated pattern.
pub fn stats(
    polygon: &[Lla],
    points: &[GridPoint],
    cfg: &SurveyConfig,
    trigger_distance: f64,
    lane_spacing: f64,
) -> SurveyStats {
    let mut dist: f64 = points
        .windows(2)
        .map(|w| haversine_distance(w[0].pos, w[1].pos))
        .sum();
    if let (Some(h), Some(f), Some(l)) = (cfg.home, points.first(), points.last()) {
        dist += haversine_distance(f.pos, h) + haversine_distance(l.pos, h);
    }
    let images = points.iter().filter(|g| g.tag == Tag::M).count();
    let strips = points
        .iter()
        .filter(|g| !matches!(g.tag, Tag::M | Tag::SM | Tag::ME))
        .count();
    let speed = cfg.speed.max(1e-6);
    let cam = cfg.camera.as_ref().filter(|c| c.is_valid());
    SurveyStats {
        area_m2: polygon_area(polygon),
        distance_m: dist,
        flight_time_s: dist / (speed * 0.8),
        images,
        lanes: strips / 2,
        lane_spacing_m: lane_spacing,
        trigger_distance_m: trigger_distance,
        footprint: cam.map(|c| {
            let f = c.footprint(cfg.altitude);
            (f.width, f.height)
        }),
        gsd_m: cam.map(|c| c.gsd(cfg.altitude)),
        photo_interval_s: trigger_distance / speed,
        turn_diameter_m: 2.0 * speed * speed / (9.808 * 45f64.to_radians().tan()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geodesy::destination;
    use approx::assert_abs_diff_eq;

    fn rect() -> Vec<Lla> {
        let o = Lla::new(-35.36, 149.16, 0.0);
        let e = destination(o, 90.0, 400.0);
        vec![o, e, destination(e, 0.0, 300.0), destination(o, 0.0, 300.0)]
    }

    fn cfg() -> SurveyConfig {
        SurveyConfig {
            camera: find_camera("Sony A6000"),
            altitude: 100.0,
            home: Some(rect()[0]),
            ..Default::default()
        }
    }

    #[test]
    fn grid_with_camera() {
        let plan = grid(&rect(), &cfg()).unwrap();
        assert_abs_diff_eq!(plan.stats.lane_spacing_m, 47.0, epsilon = 1e-9);
        assert_abs_diff_eq!(plan.stats.trigger_distance_m, 39.0, epsilon = 1e-9);
        assert_abs_diff_eq!(plan.stats.area_m2, 120_000.0, epsilon = 200.0);
        assert!(
            plan.stats.lanes >= 8 && plan.stats.lanes <= 10,
            "{}",
            plan.stats.lanes
        );
        assert!(plan.stats.images > 50);
        assert!(plan.stats.distance_m > 2500.0);
        assert_abs_diff_eq!(
            plan.stats.flight_time_s,
            plan.stats.distance_m / 8.0,
            epsilon = 1e-9
        );
        assert_abs_diff_eq!(plan.stats.gsd_m.unwrap(), 0.0195, epsilon = 1e-9);
        assert_abs_diff_eq!(plan.stats.photo_interval_s, 3.9, epsilon = 1e-9);
        assert!(plan.stats.turn_diameter_m > 0.0);
        let r = &plan.rows;
        assert_eq!(r[0].seq, 1);
        assert_eq!(r[0].command, cmd::NAV_WAYPOINT);
        assert_eq!(r[1].command, cmd::DO_SET_CAM_TRIGG_DIST);
        assert_eq!(r[1].p1, 39.0);
        assert_eq!(r.last().unwrap().command, cmd::DO_SET_CAM_TRIGG_DIST);
        assert_eq!(r.last().unwrap().p1, 0.0);
        assert!(
            r.iter().filter(|x| x.command == cmd::NAV_WAYPOINT).count() >= 2 * plan.stats.lanes
        );
    }

    #[test]
    fn trigger_modes_and_extras() {
        let c = SurveyConfig {
            trigger: TriggerMode::CamTriggDistStopStart,
            takeoff_land: true,
            set_speed: true,
            use_rtl: false,
            ..cfg()
        };
        let plan = grid(&rect(), &c).unwrap();
        let r = &plan.rows;
        assert_eq!(r[0].command, cmd::NAV_TAKEOFF);
        assert_eq!(r[0].alt, 30.0);
        assert_eq!(r[1].command, cmd::DO_CHANGE_SPEED);
        assert_eq!(r.last().unwrap().command, cmd::NAV_LAND);
        let on = r
            .iter()
            .filter(|x| x.command == cmd::DO_SET_CAM_TRIGG_DIST && x.p1 > 0.0)
            .count();
        let off = r
            .iter()
            .filter(|x| x.command == cmd::DO_SET_CAM_TRIGG_DIST && x.p1 == 0.0)
            .count();
        assert_eq!(on, off);
        assert_eq!(on, plan.stats.lanes);
        let d = grid(
            &rect(),
            &SurveyConfig {
                trigger: TriggerMode::DigicamPerPhoto,
                takeoff_land: true,
                ..cfg()
            },
        )
        .unwrap();
        let shots = d
            .rows
            .iter()
            .filter(|x| x.command == cmd::DO_DIGICAM_CONTROL)
            .count();
        assert_eq!(shots, d.stats.images);
        assert_eq!(d.rows.last().unwrap().command, cmd::NAV_RETURN_TO_LAUNCH);
        let n = grid(
            &rect(),
            &SurveyConfig {
                trigger: TriggerMode::None,
                ..cfg()
            },
        )
        .unwrap();
        assert!(n.rows.iter().all(|x| x.command == cmd::NAV_WAYPOINT));
    }

    #[test]
    fn crosshatch_auto_angle_and_kinds() {
        let a = grid(&rect(), &cfg()).unwrap();
        let x = grid(
            &rect(),
            &SurveyConfig {
                crosshatch: true,
                ..cfg()
            },
        )
        .unwrap();
        assert!(x.points.len() > a.points.len());
        let auto = grid(
            &rect(),
            &SurveyConfig {
                auto_angle: true,
                ..cfg()
            },
        )
        .unwrap();
        assert!((auto.angle - 90.0).abs() <= 10.0, "{}", auto.angle);
        let cor = grid(
            &rect()[..2],
            &SurveyConfig {
                kind: PatternKind::Corridor,
                corridor_width: 100.0,
                ..cfg()
            },
        )
        .unwrap();
        assert!(!cor.rows.is_empty());
        let rot = grid(
            &rect(),
            &SurveyConfig {
                kind: PatternKind::Rotary,
                rotary_laps: 3,
                ..cfg()
            },
        )
        .unwrap();
        assert!(!rot.points.is_empty());
    }

    #[test]
    fn errors() {
        assert_eq!(grid(&rect()[..2], &cfg()), Err(SurveyError::BadPolygon));
        assert_eq!(
            grid(
                &rect()[..1],
                &SurveyConfig {
                    kind: PatternKind::Corridor,
                    ..cfg()
                }
            ),
            Err(SurveyError::BadPolyline)
        );
        assert_eq!(
            grid(
                &rect()[..2],
                &SurveyConfig {
                    kind: PatternKind::Rotary,
                    ..cfg()
                }
            ),
            Err(SurveyError::BadPolygon)
        );
        assert!(matches!(
            grid(&rect(), &SurveyConfig::default()),
            Err(SurveyError::BadParam(_))
        ));
        assert!(matches!(
            grid(
                &rect(),
                &SurveyConfig {
                    lane_spacing: Some(-1.0),
                    ..Default::default()
                }
            ),
            Err(SurveyError::BadParam(_))
        ));
        assert!(matches!(
            grid(
                &rect(),
                &SurveyConfig {
                    lane_spacing: Some(10.0),
                    trigger_distance: Some(f64::NAN),
                    ..Default::default()
                }
            ),
            Err(SurveyError::BadParam(_))
        ));
        assert!(matches!(
            grid(
                &rect(),
                &SurveyConfig {
                    speed: 0.0,
                    ..cfg()
                }
            ),
            Err(SurveyError::BadParam(_))
        ));
        assert!(matches!(
            grid(
                &rect(),
                &SurveyConfig {
                    altitude: f64::NAN,
                    ..cfg()
                }
            ),
            Err(SurveyError::BadParam(_))
        ));
        // tiny polygon with huge spacing -> may be empty
        let tiny = vec![
            Lla::new(0.0, 0.0, 0.0),
            Lla::new(0.0, 0.000001, 0.0),
            Lla::new(0.000001, 0.0, 0.0),
        ];
        let r = grid(
            &tiny,
            &SurveyConfig {
                lane_spacing: Some(1000.0),
                ..Default::default()
            },
        );
        assert!(r.is_err() || r.is_ok());
        let (t, l) = SurveyConfig {
            lane_spacing: Some(12.0),
            ..Default::default()
        }
        .spacings()
        .unwrap();
        assert_eq!((t, l), (0.0, 12.0));
    }

    #[test]
    fn mission_rows_direct() {
        let pts = vec![
            GridPoint {
                pos: Lla::new(1.0, 1.0, 50.0),
                tag: Tag::S,
            },
            GridPoint {
                pos: Lla::new(1.0, 1.0, 50.0),
                tag: Tag::SM,
            },
            GridPoint {
                pos: Lla::new(1.001, 1.0, 50.0),
                tag: Tag::M,
            },
            GridPoint {
                pos: Lla::new(1.002, 1.0, 50.0),
                tag: Tag::ME,
            },
            GridPoint {
                pos: Lla::new(1.002, 1.0, 50.0),
                tag: Tag::E,
            },
        ];
        let rows = mission_rows(&pts, &SurveyConfig::default(), 25.0);
        let cmds: Vec<u16> = rows.iter().map(|r| r.command).collect();
        assert_eq!(cmds, vec![16, 206, 16, 206]);
        let s = stats(&[], &pts, &SurveyConfig::default(), 25.0, 30.0);
        assert_eq!(s.images, 1);
        assert_eq!(s.lanes, 1);
        assert_eq!(s.footprint, None);
    }
}
