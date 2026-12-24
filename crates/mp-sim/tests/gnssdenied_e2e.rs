//! Cross-crate closed loop: mp-sim (vehicle) ⇄ MAVLink ⇄ a minimal GCS running mp-gnssdenied's
//! detector / health grading / fallback machine, whose actions are executed back over MAVLink.
#![allow(deprecated)]

use std::sync::Arc;

use crossbeam_channel::Receiver;
use mavlink::MessageData;
use mavlink::dialects::ardupilotmega::*;
use mp_gnssdenied::Ned;
use mp_gnssdenied::fallback::{FallbackAction, FallbackConfig, FallbackMachine, FallbackPolicy};
use mp_gnssdenied::frame_check::{FrameIssue, MotionPair, diagnose};
use mp_gnssdenied::gps_degradation::{
    AlertLevel, BaroSample, DetectorConfig, GpsDegradationDetector, GpsSample, VoSample,
};
use mp_gnssdenied::health::{EkfSample, EstimatorHealth, Grade, HealthThresholds, VisionSample};
use mp_mavlink::{Frame, MavHeader, MavMsg, MavTransport, MemoryLink, memory_pair};
use mp_sim::geo::{Lla, e7_to_deg};
use mp_sim::scenario::builtin;
use mp_sim::sensors::FrameError;
use mp_sim::{Mode, Sim, SimConfig, SimControl, SimServer, VehicleKind};

const GCS: MavHeader = MavHeader {
    system_id: 255,
    component_id: 190,
    sequence: 0,
};
const TICK: f64 = 0.02;

/// Minimal GNSS-denied-aware ground station.
struct Gcs {
    server: SimServer,
    link: MemoryLink,
    rx: Receiver<Frame>,
    origin: Option<Lla>,
    local: Ned,
    det: GpsDegradationDetector,
    health: EstimatorHealth,
    fb: FallbackMachine,
    path: Vec<Ned>,
    path_target_sent: Option<Ned>,
    statustext: Vec<String>,
    acks: Vec<(MavCmd, MavResult)>,
    alert_at: Option<f64>,
    switch_at: Option<f64>,
    actions: Vec<FallbackAction>,
    odometry: Vec<(f64, Ned)>,
    max_health: Grade,
    worst_health: Option<mp_gnssdenied::health::HealthReport>,
    /// Only grade health after this time.
    health_from: f64,
    /// Execute fallback actions (off for the frame test: a mis-rotated VIO legitimately disagrees with GPS).
    fallback_enabled: bool,
}

impl Gcs {
    fn new(cfg: SimConfig, fb: FallbackConfig) -> Self {
        let (a, b) = memory_pair();
        let rx = b.subscribe();
        Gcs {
            server: SimServer::new(Sim::new(cfg), Arc::new(a)),
            link: b,
            rx,
            origin: None,
            local: Ned::ZERO,
            det: GpsDegradationDetector::new(DetectorConfig::default()),
            health: EstimatorHealth::new(HealthThresholds::default(), 512),
            fb: FallbackMachine::new(fb),
            path: Vec::new(),
            path_target_sent: None,
            statustext: Vec::new(),
            acks: Vec::new(),
            alert_at: None,
            switch_at: None,
            actions: Vec::new(),
            odometry: Vec::new(),
            max_health: Grade::Green,
            worst_health: None,
            health_from: f64::INFINITY,
            fallback_enabled: true,
        }
    }

    fn t(&self) -> f64 {
        self.server.sim.t
    }

    fn send(&self, m: MavMsg) {
        self.link.send(GCS, &m).unwrap();
    }

    fn command(&self, cmd: MavCmd, p: [f32; 7]) {
        self.send(MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
            command: cmd,
            param1: p[0],
            param2: p[1],
            param7: p[6],
            target_system: 1,
            target_component: 1,
            ..Default::default()
        }));
    }

    fn set_mode(&self, m: Mode) {
        let cm = m.custom_mode(VehicleKind::Copter).unwrap() as f32;
        self.command(
            MavCmd::MAV_CMD_DO_SET_MODE,
            [1.0, cm, 0.0, 0.0, 0.0, 0.0, 0.0],
        );
    }

    fn goto_local(&self, p: Ned) {
        self.send(MavMessage::SET_POSITION_TARGET_LOCAL_NED(
            SET_POSITION_TARGET_LOCAL_NED_DATA {
                x: p.n as f32,
                y: p.e as f32,
                z: p.d as f32,
                type_mask: PositionTargetTypemask::from_bits_truncate(3576),
                target_system: 1,
                target_component: 1,
                coordinate_frame: MavFrame::MAV_FRAME_LOCAL_NED,
                ..Default::default()
            },
        ));
    }

    fn to_local(&self, lat: f64, lon: f64, alt: f64) -> Option<Ned> {
        let o = self.origin?;
        let v = o.ned_to(&Lla::new(lat, lon, alt));
        Some(Ned::new(v.x, v.y, v.z))
    }

    fn handle(&mut self, m: MavMsg) {
        let t = self.t();
        match m {
            MavMessage::GPS_GLOBAL_ORIGIN(o) => {
                self.origin = Some(Lla::new(
                    e7_to_deg(o.latitude),
                    e7_to_deg(o.longitude),
                    f64::from(o.altitude) / 1000.0,
                ));
            }
            MavMessage::GPS_RAW_INT(g) => {
                let fix = g.fix_type as u8;
                let pos = if fix >= 3 {
                    self.to_local(
                        e7_to_deg(g.lat),
                        e7_to_deg(g.lon),
                        f64::from(g.alt) / 1000.0,
                    )
                } else {
                    Some(Ned::new(f64::NAN, f64::NAN, f64::NAN))
                };
                let Some(pos) = pos else { return };
                let spd = f64::from(g.vel) / 100.0;
                let cog = (f64::from(g.cog) / 100.0).to_radians();
                self.det.push_gps(GpsSample {
                    t,
                    pos,
                    vel: Ned::new(spd * cog.cos(), spd * cog.sin(), 0.0),
                    fix_type: fix,
                    sats: g.satellites_visible,
                    hdop: f64::from(g.eph) / 100.0,
                    gps_time_s: None,
                    jamming_indicator: None,
                });
            }
            MavMessage::ODOMETRY(o) => {
                let p = Ned::new(f64::from(o.x), f64::from(o.y), f64::from(o.z));
                self.odometry.push((t, p));
                self.det.push_vo(VoSample {
                    t,
                    pos: p,
                    quality: Some(o.quality),
                });
                self.health.push_vision(VisionSample {
                    t,
                    sample_time: Some(o.time_usec as f64 / 1e6),
                    pos: p,
                    quality: Some(o.quality),
                    features: None,
                    reset_counter: Some(o.reset_counter),
                });
            }
            MavMessage::EKF_STATUS_REPORT(e) => self.health.push_ekf(EkfSample {
                t,
                velocity_variance: e.velocity_variance,
                pos_horiz_variance: e.pos_horiz_variance,
                pos_vert_variance: e.pos_vert_variance,
                compass_variance: e.compass_variance,
                terrain_alt_variance: e.terrain_alt_variance,
                flags: e.flags.bits(),
            }),
            MavMessage::LOCAL_POSITION_NED(l) => {
                self.local = Ned::new(f64::from(l.x), f64::from(l.y), f64::from(l.z))
            }
            MavMessage::VFR_HUD(v) => {
                if let Some(o) = self.origin {
                    self.det.push_baro(BaroSample {
                        t,
                        height_m: f64::from(v.alt) - o.alt,
                    });
                }
            }
            MavMessage::STATUSTEXT(s) => self
                .statustext
                .push(s.text.to_str().unwrap_or("").to_string()),
            MavMessage::COMMAND_ACK(a) => self.acks.push((a.command, a.result)),
            _ => {}
        }
    }

    fn execute(&mut self, a: FallbackAction) {
        match &a {
            FallbackAction::SwitchSourceSet(n) => {
                self.command(
                    MavCmd::MAV_CMD_SET_EKF_SOURCE_SET,
                    [f32::from(*n), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                );
                self.switch_at.get_or_insert(self.t());
                self.det.reset_vo_baseline();
            }
            FallbackAction::Hold => self.set_mode(Mode::Loiter),
            FallbackAction::Land => self.set_mode(Mode::Land),
            FallbackAction::FollowPath(p) => {
                self.set_mode(Mode::Guided);
                self.path = p.clone();
                self.path_target_sent = None;
            }
            FallbackAction::Notify(_) => {}
        }
        self.actions.push(a);
    }

    fn run(&mut self, secs: f64) {
        let n = (secs / TICK).round() as usize;
        for _ in 0..n {
            self.server.tick(TICK);
            let msgs: Vec<MavMsg> = self.rx.try_iter().map(|f| f.msg).collect();
            for m in msgs {
                self.handle(m);
            }
            let now = self.t();
            if self.origin.is_none() {
                continue;
            }
            let status = self.det.evaluate(now);
            if status.level >= AlertLevel::Warning && self.alert_at.is_none() {
                self.alert_at = Some(now);
            }
            if self.fallback_enabled {
                for a in self.fb.update(now, &status, Some(self.local)) {
                    self.execute(a);
                }
            }
            if now >= self.health_from {
                let r = self.health.report(now);
                if r.grade > self.max_health {
                    self.max_health = r.grade;
                    self.worst_health = Some(r);
                }
            }
            // follow the retrace path
            if let Some(&next) = self.path.first() {
                if self.path_target_sent != Some(next) {
                    self.goto_local(next);
                    self.path_target_sent = Some(next);
                }
                if self.local.distance_xy(&next) < 1.5 && (self.local.d - next.d).abs() < 1.5 {
                    self.path.remove(0);
                }
            }
        }
    }

    /// Arm, take off to `alt` in Guided and wait until the GCS knows the EKF origin.
    fn takeoff(&mut self, alt: f32) {
        self.send(MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            mavtype: MavType::MAV_TYPE_GCS,
            ..Default::default()
        }));
        self.run(3.0);
        self.command(
            MavCmd::MAV_CMD_REQUEST_MESSAGE,
            [
                GPS_GLOBAL_ORIGIN_DATA::ID as f32,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
            ],
        );
        self.set_mode(Mode::Guided);
        self.run(0.2);
        self.command(
            MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
            [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        );
        self.run(0.2);
        self.command(
            MavCmd::MAV_CMD_NAV_TAKEOFF,
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, alt],
        );
        self.run(f64::from(alt) + 8.0);
        assert!(self.origin.is_some(), "no GPS_GLOBAL_ORIGIN");
        assert!(self.server.sim.ap.armed);
        assert!((self.server.sim.relative_alt() - f64::from(alt)).abs() < 1.0);
    }

    /// Load a built-in scenario with its first event moved to `lead_s` seconds from now.
    fn scenario_in(&mut self, name: &str, lead_s: f64) -> f64 {
        let mut sc = builtin(name).unwrap();
        let first = sc
            .events
            .iter()
            .map(|e| e.at_s)
            .fold(f64::INFINITY, f64::min);
        for e in &mut sc.events {
            e.at_s += lead_s - first;
        }
        self.server.control(SimControl::LoadScenario(sc));
        self.t() + lead_s
    }

    /// Truth position in the EKF-origin local frame.
    fn truth_local(&self) -> Ned {
        let s = &self.server.sim;
        let off = s.config.home.ned_to(&s.est.origin.unwrap());
        let p = s.truth.pos - off;
        Ned::new(p.x, p.y, p.z)
    }

    fn acked(&self, cmd: MavCmd) -> bool {
        self.acks
            .iter()
            .any(|(c, r)| *c == cmd && *r == MavResult::MAV_RESULT_ACCEPTED)
    }
}

fn policy(p: FallbackPolicy) -> FallbackConfig {
    FallbackConfig {
        policy: p,
        ..Default::default()
    }
}

#[test]
fn jam_detect_switch_source_and_hold_position() {
    let mut g = Gcs::new(
        SimConfig::default(),
        policy(FallbackPolicy::SwitchSource(2)),
    );
    g.takeoff(10.0);
    let hold = g.truth_local();
    let jam_at = g.scenario_in("gps-jam-mid-mission", 2.0);
    g.run(60.0);
    let alert = g.alert_at.expect("detector never alerted");
    assert!(
        alert >= jam_at && alert - jam_at < 2.0,
        "alert latency {}",
        alert - jam_at
    );
    let sw = g.switch_at.expect("no source switch");
    assert!(sw - jam_at < 2.0);
    assert!(g.acked(MavCmd::MAV_CMD_SET_EKF_SOURCE_SET));
    assert!(
        g.statustext.iter().any(|t| t.contains("source set 2")),
        "{:?}",
        g.statustext
    );
    assert_eq!(g.server.sim.est.active_set, 2);
    assert_eq!(g.server.sim.ap.mode, Mode::Guided);
    let err = g.truth_local().distance_xy(&hold);
    assert!(err < 3.0, "position error after 60 s jammed: {err}");
    assert!(g.server.sim.est.position_ok());
}

#[test]
fn jam_with_hold_policy_brakes_on_vio() {
    let mut g = Gcs::new(SimConfig::default(), policy(FallbackPolicy::Hold));
    g.takeoff(10.0);
    let start = g.truth_local();
    // moving east when the jam hits
    g.goto_local(Ned::new(start.n, start.e + 40.0, -10.0));
    g.run(3.0);
    let jam_at = g.scenario_in("gps-jam-mid-mission", 0.5);
    g.run(30.0);
    assert!(g.alert_at.unwrap() - jam_at < 2.0);
    assert!(g.actions.contains(&FallbackAction::Hold));
    assert_eq!(g.server.sim.ap.mode, Mode::Loiter);
    assert_eq!(g.server.sim.est.active_set, 2);
    let p1 = g.truth_local();
    g.run(20.0);
    let drift = g.truth_local().distance_xy(&p1);
    assert!(drift < 2.0, "drift while holding on VIO: {drift}");
    assert!(g.server.sim.truth.vel.norm() < 0.5);
}

#[test]
fn jam_with_land_policy_lands_in_place() {
    let mut g = Gcs::new(SimConfig::default(), policy(FallbackPolicy::Land));
    g.takeoff(10.0);
    let p0 = g.truth_local();
    g.scenario_in("gps-jam-mid-mission", 1.0);
    g.run(40.0);
    assert!(g.actions.contains(&FallbackAction::Land));
    assert!(
        !g.server.sim.ap.armed,
        "should have landed and disarmed (mode {:?})",
        g.server.sim.ap.mode
    );
    assert!(g.server.sim.truth.on_ground);
    assert!(g.truth_local().distance_xy(&p0) < 3.0);
}

#[test]
fn jam_with_retrace_policy_returns_along_breadcrumbs() {
    let mut g = Gcs::new(SimConfig::default(), policy(FallbackPolicy::Retrace));
    g.takeoff(10.0);
    let start = g.truth_local();
    for (n, e) in [(25.0, 0.0), (25.0, 25.0), (50.0, 25.0)] {
        g.goto_local(Ned::new(start.n + n, start.e + e, -10.0));
        g.run(14.0);
    }
    let far = g.truth_local();
    assert!(far.distance_xy(&start) > 45.0);
    let jam_at = g.scenario_in("gps-jam-mid-mission", 0.5);
    g.run(80.0);
    assert!(g.alert_at.unwrap() - jam_at < 2.0);
    assert!(
        g.actions
            .iter()
            .any(|a| matches!(a, FallbackAction::FollowPath(p) if p.len() > 10)),
        "{:?}",
        g.actions
    );
    assert!(
        g.path.is_empty(),
        "retrace unfinished, {} points left",
        g.path.len()
    );
    let end = g.truth_local();
    assert!(
        end.distance_xy(&start) < 4.0,
        "ended {:.1} m from the start",
        end.distance_xy(&start)
    );
    assert_eq!(g.server.sim.est.active_set, 2);
}

#[test]
fn slow_spoof_detected_by_vo_disagreement_and_contained() {
    let mut g = Gcs::new(
        SimConfig::default(),
        policy(FallbackPolicy::SwitchSource(2)),
    );
    g.takeoff(10.0);
    let hold = g.truth_local();
    let spoof_at = g.scenario_in("slow-spoof-drift", 2.0);
    g.run(40.0);
    let alert = g.alert_at.expect("spoof not detected");
    assert!(
        alert > spoof_at && alert - spoof_at < 20.0,
        "spoof detection latency {}",
        alert - spoof_at
    );
    let sw = g.switch_at.unwrap();
    // the vehicle was dragged by the spoofed GPS until the switch; after it, no more drift
    let err_at_switch_bound = 0.5 * (sw - spoof_at) + 2.0;
    let err_now = g.truth_local().distance_xy(&hold);
    assert!(
        err_now < err_at_switch_bound + 2.0,
        "error {err_now} (bound {err_at_switch_bound})"
    );
    let p1 = g.truth_local();
    g.run(30.0);
    assert!(
        g.truth_local().distance_xy(&p1) < 2.0,
        "still drifting after switch"
    );
    assert_eq!(g.server.sim.est.active_set, 2);
}

#[test]
fn urban_canyon_degrades_health_and_triggers_hold() {
    let cfg = FallbackConfig {
        policy: FallbackPolicy::Hold,
        trigger: AlertLevel::Caution,
        ..Default::default()
    };
    let mut g = Gcs::new(SimConfig::default(), cfg);
    g.takeoff(10.0);
    let canyon_at = g.scenario_in("urban-canyon", 2.0);
    g.run(40.0);
    let status = g.det.evaluate(g.t());
    assert!(
        status.level >= AlertLevel::Caution || g.actions.contains(&FallbackAction::Hold),
        "{status:?}"
    );
    assert!(g.actions.contains(&FallbackAction::Hold), "{:?}", g.actions);
    assert_eq!(g.server.sim.ap.mode, Mode::Loiter);
    assert!(g.server.sim.est.position_ok());
    assert!(canyon_at < g.t());
}

#[test]
fn healthy_flight_raises_no_alert() {
    let mut g = Gcs::new(SimConfig::default(), policy(FallbackPolicy::Land));
    g.takeoff(10.0);
    g.health_from = g.t() + 2.0;
    g.run(40.0);
    assert!(g.alert_at.is_none());
    assert!(g.actions.is_empty(), "{:?}", g.actions);
    assert_eq!(g.server.sim.ap.mode, Mode::Guided);
    assert!(g.max_health <= Grade::Amber, "{:?}", g.worst_health);
}

/// Fly the move-by-hand pattern and compare truth motion with what ODOMETRY reported.
fn frame_test(err: FrameError) -> mp_gnssdenied::frame_check::FrameDiagnosis {
    let mut g = Gcs::new(
        SimConfig {
            ext_nav_frame_error: err,
            ..Default::default()
        },
        policy(FallbackPolicy::Land),
    );
    g.fallback_enabled = false;
    g.takeoff(5.0);
    let mut pairs = Vec::new();
    let base = g.truth_local();
    for d in [
        Ned::new(4.0, 0.0, 0.0),
        Ned::new(0.0, 4.0, 0.0),
        Ned::new(0.0, 0.0, -2.0),
    ] {
        let a0 = g.truth_local();
        let r0 = g.odometry.last().unwrap().1;
        let tgt = a0.add(&d);
        g.goto_local(Ned::new(g.local.n + d.n, g.local.e + d.e, g.local.d + d.d));
        g.run(10.0);
        let a1 = g.truth_local();
        let r1 = g.odometry.last().unwrap().1;
        assert!(
            a1.distance(&tgt) < 1.0,
            "move did not complete: {err:?} {d:?} a0 {a0:?} a1 {a1:?} local {:?} mode {:?} {:?}",
            g.local,
            g.server.sim.ap.mode,
            g.statustext
        );
        pairs.push(MotionPair {
            actual: a1.sub(&a0),
            reported: r1.sub(&r0),
        });
    }
    assert!(g.truth_local().distance(&base) > 4.0);
    let params = g.server.sim.params.to_map();
    diagnose(&pairs, &params)
}

#[test]
fn frame_check_on_sim_vio_suggests_fixes() {
    let ok = frame_test(FrameError::None);
    assert!(ok.ok, "{ok:?}");

    let yaw = frame_test(FrameError::YawOffsetDeg(-90.0));
    assert!(
        yaw.issues
            .iter()
            .any(|i| matches!(i, FrameIssue::YawOffset { .. })),
        "{yaw:?}"
    );
    assert!(
        yaw.fixes
            .iter()
            .any(|f| f.name == "VISO_ORIENT" && f.value == 2.0),
        "{:?}",
        yaw.fixes
    );

    let yaw180 = frame_test(FrameError::YawOffsetDeg(180.0));
    assert!(
        yaw180
            .fixes
            .iter()
            .any(|f| f.name == "VISO_ORIENT" && f.value == 4.0),
        "{:?}",
        yaw180.fixes
    );

    let enu = frame_test(FrameError::EnuAsNed);
    assert!(
        enu.mirrored && enu.issues.contains(&FrameIssue::EnuSentAsNed),
        "{enu:?}"
    );
    assert!(enu.z_flipped);
    assert!(!enu.companion_fixes.is_empty());

    let z = frame_test(FrameError::ZFlipped);
    assert!(z.z_flipped && !z.mirrored, "{z:?}");
}
