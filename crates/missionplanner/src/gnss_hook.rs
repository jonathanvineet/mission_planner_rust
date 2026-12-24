//! GNSS-denied assistant: feeds live `VehicleState` into mp-gnssdenied and executes its outputs
//! through mp-core.
//!
//! * source sets from `EK3_SRCn_*` params, active set via `ActiveSourceTracker` (acks, status text, RC switch)
//! * `GpsDegradationDetector` → alerts; `FallbackMachine` (armed only) → 42007 switch / hold / land / retrace
//! * `EstimatorHealth` → grade, VIO status and the estimator plots
//! * pre-arm checklist, setup wizard, move-by-hand test
//! * `GuidedLocalTargets` → a SET_POSITION_TARGET_LOCAL_NED path follower

use std::collections::VecDeque;
use std::sync::Arc;
use std::time::Instant;

use mp_app::backend::{
    self as app, Alert, AlertLevel as UiAlert, ArmPolicy, BackendSnapshot, CheckState,
    ChecklistItem, Command, EstimatorSeries, FallbackPolicy as UiPolicy, Grade, HandTestState,
    SourceKind, ToastLevel,
};
use mp_core::params::SetManyReport;
use mp_core::{CommandOutcome, CoreError, Task, Vehicle, VehicleState};
use mp_gnssdenied::fallback::{
    FallbackAction, FallbackConfig, FallbackMachine, FallbackPolicy, FallbackState,
};
use mp_gnssdenied::gps_degradation::{
    AlertLevel, BaroSample, DegradationStatus, DetectorConfig, FindingKind, GpsDegradationDetector,
    GpsSample, VoSample,
};
use mp_gnssdenied::health::{
    Channel, EkfSample, EstimatorHealth, GpsRefSample, HealthReport, HealthThresholds, VisionSample,
};
use mp_gnssdenied::prearm::{self, MoveByHandTest, MoveTestState, PreArmConfig, PreArmInput};
use mp_gnssdenied::source_set::{
    AckInfo, ActiveSourceTracker, NavSource, SourceSetKind, SourceSets, TrackerEvent,
};
use mp_gnssdenied::wizard::{self, StepStatus, WizardTelemetry};
use mp_gnssdenied::{Ned, ParamMap};

use crate::hooks::{BackendHook, HookContext};

/// MAV_CMD_SET_EKF_SOURCE_SET.
const CMD_SOURCE_SET: u16 = 42007;
/// Arrival radius for path following (m).
const ARRIVE_M: f64 = 1.0;
const MAX_ALERTS: usize = 200;
const SAT_SERIES_LEN: usize = 600;

pub fn ui_source(s: NavSource) -> SourceKind {
    match s {
        NavSource::None | NavSource::Invalid(_) => SourceKind::None,
        NavSource::Baro => SourceKind::Baro,
        NavSource::RangeFinder => SourceKind::RangeFinder,
        NavSource::Gps | NavSource::GpsYaw => SourceKind::Gps,
        NavSource::GpsYawCompassFallback => SourceKind::GpsWithCompassFallback,
        NavSource::Beacon => SourceKind::Beacon,
        NavSource::OpticalFlow => SourceKind::OpticalFlow,
        NavSource::ExternalNav => SourceKind::ExternalNav,
        NavSource::WheelEncoder => SourceKind::WheelEncoder,
        NavSource::Compass => SourceKind::Compass,
        NavSource::Gsf => SourceKind::Gsf,
    }
}

pub fn ui_source_sets(sets: &SourceSets) -> [app::SourceSet; 3] {
    let one = |i: u8| match sets.get(i) {
        Some(s) => app::SourceSet {
            index: i,
            pos_xy: ui_source(s.posxy),
            vel_xy: ui_source(s.velxy),
            pos_z: ui_source(s.posz),
            vel_z: ui_source(s.velz),
            yaw: ui_source(s.yaw),
        },
        None => app::SourceSet {
            index: i,
            ..Default::default()
        },
    };
    [one(1), one(2), one(3)]
}

pub fn gnss_grade(l: AlertLevel) -> Grade {
    match l {
        AlertLevel::Normal => Grade::Good,
        AlertLevel::Caution => Grade::Fair,
        AlertLevel::Warning => Grade::Poor,
        AlertLevel::Critical => Grade::Bad,
    }
}

pub fn health_grade(g: mp_gnssdenied::health::Grade) -> Grade {
    match g {
        mp_gnssdenied::health::Grade::Green => Grade::Good,
        mp_gnssdenied::health::Grade::Amber => Grade::Fair,
        mp_gnssdenied::health::Grade::Red => Grade::Bad,
    }
}

fn ui_alert_level(l: AlertLevel) -> UiAlert {
    match l {
        AlertLevel::Normal | AlertLevel::Caution => UiAlert::Info,
        AlertLevel::Warning => UiAlert::Warning,
        AlertLevel::Critical => UiAlert::Critical,
    }
}

/// Engine policy for the GUI policy (SwitchSource uses the first GNSS-free set, default 2).
pub fn engine_policy(p: UiPolicy, sets: &SourceSets) -> FallbackPolicy {
    match p {
        UiPolicy::Hold => FallbackPolicy::Hold,
        UiPolicy::Land => FallbackPolicy::Land,
        UiPolicy::Retrace => FallbackPolicy::Retrace,
        UiPolicy::SwitchSource => FallbackPolicy::SwitchSource(nav_set(sets)),
    }
}

/// The set to fall back to: first ExtNav / optical-flow set, else 2.
pub fn nav_set(sets: &SourceSets) -> u8 {
    sets.find_kind(SourceSetKind::ExternalNav)
        .or_else(|| sets.find_kind(SourceSetKind::OpticalFlow))
        .unwrap_or(2)
}

/// Flat-earth offset of (lat, lon) from a reference, metres north/east.
pub fn flat_ned(lat0: f64, lon0: f64, lat: f64, lon: f64) -> (f64, f64) {
    const R: f64 = 6_378_137.0;
    let n = (lat - lat0).to_radians() * R;
    let e = (lon - lon0).to_radians() * R * lat0.to_radians().cos();
    (n, e)
}

enum Pending {
    Switch {
        set: u8,
        task: Task<CommandOutcome>,
        user: bool,
    },
    Cmd {
        what: String,
        task: Task<CommandOutcome>,
    },
    Params {
        what: String,
        task: Task<SetManyReport>,
    },
}

/// The GNSS-denied hook (slot `gnss`).
pub struct GnssHook {
    params: ParamMap,
    params_at: Option<Instant>,
    sets: SourceSets,
    tracker: ActiveSourceTracker,
    detector: GpsDegradationDetector,
    status: DegradationStatus,
    last_level: AlertLevel,
    fallback: FallbackMachine,
    policy: UiPolicy,
    arm_policy: ArmPolicy,
    health: EstimatorHealth,
    report: Option<HealthReport>,
    gps_ref: Option<(f64, f64)>,
    last_gps: Option<Instant>,
    last_vision: Option<Instant>,
    last_ekf_sample: f64,
    last_status_text: Option<Instant>,
    last_eval: f64,
    sats: VecDeque<[f64; 2]>,
    alerts: Vec<Alert>,
    next_alert: u64,
    pending: Vec<Pending>,
    path: VecDeque<Ned>,
    hand: Option<MoveByHandTest>,
    hand_log: Vec<String>,
    hand_result: Option<bool>,
    checklist: Vec<ChecklistItem>,
    wizard: Vec<app::WizardStep>,
    origin_set: bool,
    local: Option<Ned>,
    last_flags: u16,
    connected: bool,
}

impl Default for GnssHook {
    fn default() -> Self {
        Self::new()
    }
}

impl GnssHook {
    pub fn new() -> GnssHook {
        let params = ParamMap::new();
        let sets = SourceSets::from_params(&params);
        GnssHook {
            params,
            params_at: None,
            sets,
            tracker: ActiveSourceTracker::new(),
            detector: GpsDegradationDetector::new(DetectorConfig::default()),
            status: DegradationStatus {
                level: AlertLevel::Normal,
                raw_level: AlertLevel::Normal,
                findings: Vec::new(),
                since: 0.0,
            },
            last_level: AlertLevel::Normal,
            fallback: FallbackMachine::new(FallbackConfig {
                policy: FallbackPolicy::Hold,
                ..FallbackConfig::default()
            }),
            policy: UiPolicy::Hold,
            arm_policy: ArmPolicy::WarnOnly,
            health: EstimatorHealth::new(HealthThresholds::default(), 600),
            report: None,
            gps_ref: None,
            last_gps: None,
            last_vision: None,
            last_ekf_sample: -1.0,
            last_status_text: None,
            last_eval: -1.0,
            sats: VecDeque::new(),
            alerts: Vec::new(),
            next_alert: 1,
            pending: Vec::new(),
            path: VecDeque::new(),
            hand: None,
            hand_log: Vec::new(),
            hand_result: None,
            checklist: Vec::new(),
            wizard: Vec::new(),
            origin_set: false,
            local: None,
            last_flags: 0,
            connected: false,
        }
    }

    /// Current degradation status.
    pub fn degradation(&self) -> &DegradationStatus {
        &self.status
    }

    fn alert(&mut self, time_s: f64, level: UiAlert, text: impl Into<String>) {
        self.alerts.push(Alert {
            id: self.next_alert,
            time_s,
            level,
            source: "GNSS".into(),
            text: text.into(),
            acknowledged: false,
        });
        self.next_alert += 1;
        if self.alerts.len() > MAX_ALERTS {
            self.alerts.remove(0);
        }
    }

    fn reset_fallback(&mut self) {
        let cfg = FallbackConfig {
            policy: engine_policy(self.policy, &self.sets),
            nav_fallback_set: Some(nav_set(&self.sets)),
            ..FallbackConfig::default()
        };
        let crumbs = self.fallback.breadcrumbs.clone();
        self.fallback = FallbackMachine::new(cfg);
        self.fallback.breadcrumbs = crumbs;
    }

    fn switch(&mut self, v: &Vehicle, set: u8, time_s: f64, user: bool) -> Result<(), String> {
        self.tracker
            .on_command_sent(set, time_s)
            .map_err(|e| e.to_string())?;
        self.pending.push(Pending::Switch {
            set,
            task: v.commands().set_ekf_source_set(set),
            user,
        });
        Ok(())
    }

    fn guided_number(st: &VehicleState) -> Option<u32> {
        crate::convert::mode_number(crate::convert::app_vehicle_type(st.vehicle_type), "Guided")
    }

    fn ensure_guided(&mut self, v: &Vehicle) {
        let st = v.state();
        if let Some(g) = Self::guided_number(&st) {
            if st.mode.number != g {
                self.pending.push(Pending::Cmd {
                    what: "Mode Guided".into(),
                    task: v.commands().set_mode_number(g),
                });
            }
        }
    }

    fn set_mode(&mut self, v: &Vehicle, name: &str) {
        let vt = crate::convert::app_vehicle_type(v.state().vehicle_type);
        if let Some(n) = crate::convert::mode_number(vt, name) {
            self.pending.push(Pending::Cmd {
                what: format!("Mode {name}"),
                task: v.commands().set_mode_number(n),
            });
        }
    }

    fn execute(&mut self, actions: Vec<FallbackAction>, v: &Vehicle, ctx: &mut HookContext<'_>) {
        for a in actions {
            match a {
                FallbackAction::SwitchSourceSet(n) => {
                    if let Err(e) = self.switch(v, n, ctx.time_s, false) {
                        ctx.toast(ToastLevel::Error, format!("Source switch failed: {e}"));
                    }
                }
                FallbackAction::Hold => {
                    let st = v.state();
                    let in_guided = Self::guided_number(&st).is_some_and(|g| g == st.mode.number);
                    match (in_guided, self.local) {
                        (true, Some(p)) => {
                            self.path.clear();
                            let _ = v
                                .commands()
                                .guided_goto_local_ned(p.n as f32, p.e as f32, p.d as f32, None);
                        }
                        _ => self.set_mode(v, "Loiter"),
                    }
                }
                FallbackAction::Land => self.set_mode(v, "Land"),
                FallbackAction::FollowPath(path) => {
                    self.ensure_guided(v);
                    self.path = path.into();
                    self.send_next_target(v);
                }
                FallbackAction::Notify(text) => {
                    ctx.toast(ToastLevel::Warning, text.clone());
                    self.alert(ctx.time_s, UiAlert::Warning, text);
                }
            }
        }
    }

    fn send_next_target(&mut self, v: &Vehicle) {
        if let Some(p) = self.path.front() {
            let _ = v
                .commands()
                .guided_goto_local_ned(p.n as f32, p.e as f32, p.d as f32, None);
        }
    }

    fn refresh_params(&mut self, v: &Vehicle) {
        let now = Instant::now();
        if self
            .params_at
            .is_some_and(|t| now.saturating_duration_since(t).as_secs_f32() < 1.0)
        {
            return;
        }
        self.params_at = Some(now);
        let table = v.params().table();
        if table.params.is_empty() {
            return;
        }
        let map: ParamMap = table
            .params
            .iter()
            .map(|(k, p)| (k.clone(), p.value.as_f64() as f32))
            .collect();
        if map != self.params {
            self.params = map;
            self.sets = SourceSets::from_params(&self.params);
            if matches!(self.fallback.state(), FallbackState::Monitoring) {
                self.reset_fallback();
            }
        }
    }

    fn feed(&mut self, st: &VehicleState, t: f64) {
        let g = &st.gps[0];
        if g.last_update.is_some() && g.last_update != self.last_gps {
            self.last_gps = g.last_update;
            if g.fix_type >= 3 && self.gps_ref.is_none() {
                self.gps_ref = Some((g.lat, g.lon));
            }
            let (n, e) = self
                .gps_ref
                .map(|(a, b)| flat_ned(a, b, g.lat, g.lon))
                .unwrap_or((0.0, 0.0));
            let pos = Ned::new(n, e, -f64::from(g.alt_msl));
            let gs = f64::from(g.ground_speed);
            let c = f64::from(g.course);
            let fix_ok = g.fix_type >= 3;
            self.detector.push_gps(GpsSample {
                t,
                pos: if fix_ok { pos } else { Ned::ZERO },
                vel: Ned::new(gs * c.cos(), gs * c.sin(), 0.0),
                fix_type: g.fix_type,
                sats: g.satellites,
                hdop: f64::from(g.hdop.unwrap_or(99.0)),
                gps_time_s: None,
                jamming_indicator: None,
            });
            self.health.push_gps(GpsRefSample {
                t,
                pos,
                good: fix_ok && g.satellites >= 6,
            });
            self.sats.push_back([t, f64::from(g.satellites)]);
            if self.sats.len() > SAT_SERIES_LEN {
                self.sats.pop_front();
            }
        }
        if let Some(vis) = &st.vision {
            if vis.last_update.is_some() && vis.last_update != self.last_vision {
                self.last_vision = vis.last_update;
                let pos = Ned::new(f64::from(vis.x), f64::from(vis.y), f64::from(vis.z));
                self.detector.push_vo(VoSample {
                    t,
                    pos,
                    quality: vis.quality,
                });
                self.health.push_vision(VisionSample {
                    t,
                    sample_time: None,
                    pos,
                    quality: vis.quality,
                    features: None,
                    reset_counter: Some(vis.reset_counter),
                });
            }
        }
        if t - self.last_ekf_sample >= 0.1 {
            self.last_ekf_sample = t;
            let k = &st.ekf;
            self.health.push_ekf(EkfSample {
                t,
                velocity_variance: k.velocity_variance,
                pos_horiz_variance: k.pos_horiz_variance,
                pos_vert_variance: k.pos_vert_variance,
                compass_variance: k.compass_variance,
                terrain_alt_variance: k.terrain_alt_variance,
                flags: k.flags,
            });
            if let Some(p) = &st.position {
                self.detector.push_baro(BaroSample {
                    t,
                    height_m: f64::from(p.alt_rel),
                });
            }
        }
        // status text → active-set tracker
        let newest = st.status_text.back().and_then(|s| s.received);
        if newest != self.last_status_text {
            let from = self.last_status_text;
            for s in st
                .status_text
                .iter()
                .filter(|s| s.received > from || from.is_none())
            {
                if let Some(ev) = self.tracker.on_status_text(&s.text) {
                    self.tracker_event(ev, t);
                }
            }
            self.last_status_text = newest;
        }
        let rc: Vec<u16> = st.rc_in.to_vec();
        if let Some(ev) = self.tracker.on_rc_channels(&rc, &self.params) {
            self.tracker_event(ev, t);
        }
        self.origin_set = st.gps_origin.is_some();
        self.local = st
            .local_position
            .as_ref()
            .map(|l| Ned::new(f64::from(l.north), f64::from(l.east), f64::from(l.down)));
    }

    fn tracker_event(&mut self, ev: TrackerEvent, t: f64) {
        match ev {
            TrackerEvent::Changed { to, origin, .. } => self.alert(
                t,
                UiAlert::Info,
                format!("EKF source set {to} active ({origin:?})"),
            ),
            TrackerEvent::Rejected { requested, result } => self.alert(
                t,
                UiAlert::Warning,
                format!("Source set {requested} rejected (result {result})"),
            ),
            TrackerEvent::TimedOut { requested } => self.alert(
                t,
                UiAlert::Warning,
                format!("Source set {requested}: no acknowledgement"),
            ),
        }
    }

    fn evaluate(&mut self, v: &Vehicle, st: &VehicleState, ctx: &mut HookContext<'_>) {
        let t = ctx.time_s;
        self.status = self.detector.evaluate(t);
        if self.status.level > self.last_level && self.status.level > AlertLevel::Normal {
            let text = if self.status.findings.is_empty() {
                format!("GPS {:?}", self.status.level)
            } else {
                self.status
                    .findings
                    .iter()
                    .map(|f| f.detail.clone())
                    .collect::<Vec<_>>()
                    .join("; ")
            };
            self.alert(t, ui_alert_level(self.status.level), text.clone());
            if self.status.level >= AlertLevel::Warning {
                ctx.toast(ToastLevel::Warning, format!("GNSS degraded: {text}"));
            }
        } else if self.status.level == AlertLevel::Normal && self.last_level > AlertLevel::Normal {
            self.alert(t, UiAlert::Info, "GPS healthy again");
        }
        self.last_level = self.status.level;
        if st.armed {
            let actions = self.fallback.update(t, &self.status, self.local);
            self.execute(actions, v, ctx);
        }
        if let Some(ev) = self.tracker.poll(t) {
            self.tracker_event(ev, t);
        }
        self.report = Some(self.health.report(t));
        self.recompute_checks();
    }

    fn recompute_checks(&mut self) {
        let m = self.report.as_ref().map(|r| r.metrics);
        let input = PreArmInput {
            params: self.params.clone(),
            odometry_rate_hz: m.map(|m| m.vision_rate_hz).filter(|r| *r > 0.0),
            map_initialized: None,
            ekf_flags: Some(self.health_flags()),
            active_set: self.tracker.active(),
            origin_set: self.origin_set,
            vision_quality: m.and_then(|m| m.quality),
            move_test_passed: self.hand_result,
        };
        self.checklist = prearm::evaluate(&input, &PreArmConfig::default())
            .into_iter()
            .map(|c| ChecklistItem {
                id: format!("{:?}", c.check),
                title: format!("{:?}", c.check),
                fix_hint: (c.state == prearm::CheckState::Fail).then(|| c.detail.clone()),
                detail: c.detail,
                state: match c.state {
                    prearm::CheckState::Pass => CheckState::Pass,
                    prearm::CheckState::Fail => CheckState::Fail,
                    prearm::CheckState::Unknown => CheckState::Pending,
                },
            })
            .collect();
        let tel = WizardTelemetry {
            origin_set: self.origin_set,
            vision_rate_hz: m.map(|m| m.vision_rate_hz).filter(|r| *r > 0.0),
            vision_latency_ms: m.and_then(|m| m.latency_ms),
            vision_jitter_ms: m.and_then(|m| m.jitter_ms),
            motion_pairs: self
                .hand
                .as_ref()
                .map(|h| h.pairs().to_vec())
                .unwrap_or_default(),
        };
        self.wizard = wizard::run(&self.params, &tel)
            .into_iter()
            .map(|r| app::WizardStep {
                id: format!("{:?}", r.step),
                title: r.step.title().to_string(),
                description: r.step.instructions().to_string(),
                state: match r.status {
                    StepStatus::Pass | StepStatus::Skipped => CheckState::Pass,
                    StepStatus::Pending => CheckState::Pending,
                    StepStatus::Warn => CheckState::Warn,
                    StepStatus::Fail => CheckState::Fail,
                },
                findings: r.messages,
                fixes: if r.fixes.is_empty() {
                    Vec::new()
                } else {
                    vec![app::SuggestedFix {
                        id: format!("{:?}", r.step),
                        description: r
                            .fixes
                            .iter()
                            .map(|f| f.reason.clone())
                            .collect::<Vec<_>>()
                            .join("; "),
                        params: r
                            .fixes
                            .iter()
                            .map(|f| (f.name.clone(), f64::from(f.value)))
                            .collect(),
                    }]
                },
            })
            .collect();
    }

    fn health_flags(&self) -> u16 {
        self.last_flags
    }

    fn poll_pending(&mut self, ctx: &mut HookContext<'_>) {
        let pending = std::mem::take(&mut self.pending);
        for p in pending {
            match p {
                Pending::Switch { set, task, user } => match task.poll() {
                    None => self.pending.push(Pending::Switch { set, task, user }),
                    Some(r) => {
                        let result = match &r {
                            Ok(o) => o.result as u8,
                            Err(CoreError::CommandRejected { result, .. }) => *result as u8,
                            Err(_) => 255,
                        };
                        if result != 255 {
                            if let Some(ev) = self.tracker.on_command_ack(AckInfo {
                                command: CMD_SOURCE_SET,
                                result,
                            }) {
                                self.tracker_event(ev, ctx.time_s);
                            }
                        }
                        let ok = result == 0;
                        let text = match &r {
                            Ok(o) => crate::convert::mav_result_text(o.result),
                            Err(e) => e.to_string(),
                        };
                        if user || !ok {
                            ctx.result(format!("EKF source set {set}"), ok, text);
                        }
                    }
                },
                Pending::Cmd { what, task } => match task.poll() {
                    None => self.pending.push(Pending::Cmd { what, task }),
                    Some(Ok(o)) => ctx.result(
                        what,
                        o.result == mp_core::dialect::MavResult::MAV_RESULT_ACCEPTED,
                        crate::convert::mav_result_text(o.result),
                    ),
                    Some(Err(e)) => ctx.result(what, false, e.to_string()),
                },
                Pending::Params { what, task } => match task.poll() {
                    None => self.pending.push(Pending::Params { what, task }),
                    Some(Ok(rep)) => {
                        for (n, _) in &rep.ok {
                            ctx.event(app::BackendEvent::ParamWritten {
                                name: n.clone(),
                                ok: true,
                            });
                        }
                        let ok = rep.failed.is_empty();
                        ctx.result(
                            what,
                            ok,
                            if ok {
                                format!("{} parameters written", rep.ok.len())
                            } else {
                                format!("{} failed", rep.failed.len())
                            },
                        );
                        self.params_at = None;
                    }
                    Some(Err(e)) => ctx.result(what, false, e.to_string()),
                },
            }
        }
    }

    fn follow_path(&mut self, v: &Vehicle) {
        let (Some(front), Some(here)) = (self.path.front().copied(), self.local) else {
            return;
        };
        let d =
            ((front.n - here.n).powi(2) + (front.e - here.e).powi(2) + (front.d - here.d).powi(2))
                .sqrt();
        if d < ARRIVE_M {
            self.path.pop_front();
            self.send_next_target(v);
        }
    }

    fn hand_state(&self) -> app::HandMoveTest {
        let Some(h) = &self.hand else {
            let state = match self.hand_result {
                Some(true) => HandTestState::Passed,
                Some(false) => HandTestState::Failed,
                None => HandTestState::Idle,
            };
            return app::HandMoveTest {
                state,
                log: self.hand_log.clone(),
                ..Default::default()
            };
        };
        let state = match h.state() {
            MoveTestState::Idle => HandTestState::Idle,
            MoveTestState::Step { index } => HandTestState::WaitingMove {
                step: u8::try_from(*index).unwrap_or(u8::MAX),
            },
            MoveTestState::Done => {
                if self.hand_result == Some(true) {
                    HandTestState::Passed
                } else {
                    HandTestState::Failed
                }
            }
        };
        app::HandMoveTest {
            state,
            instruction: h
                .current_instruction()
                .map(|i| i.text.clone())
                .unwrap_or_default(),
            measured: self
                .local
                .map(|p| [p.n as f32, p.e as f32, p.d as f32])
                .unwrap_or_default(),
            log: self.hand_log.clone(),
        }
    }

    fn arm_blocked(&self) -> Option<String> {
        match self.arm_policy {
            ArmPolicy::WarnOnly => None,
            ArmPolicy::RequireGnss if self.status.level >= AlertLevel::Warning => {
                Some("GNSS is degraded (arm policy: require healthy GNSS)".into())
            }
            ArmPolicy::AllowGnssFree if self.status.level >= AlertLevel::Warning => {
                let gnss_free = self
                    .tracker
                    .active()
                    .and_then(|a| self.sets.get(a))
                    .is_some_and(|s| !s.uses_gps());
                let grade_ok = self
                    .report
                    .as_ref()
                    .is_some_and(|r| r.grade == mp_gnssdenied::health::Grade::Green);
                if gnss_free && grade_ok {
                    None
                } else {
                    Some("GNSS degraded and the active source set is not GNSS-free with a GOOD estimator".into())
                }
            }
            _ => None,
        }
    }
}

impl BackendHook for GnssHook {
    fn name(&self) -> &str {
        "gnss"
    }

    fn handles(&self, cmd: &Command) -> bool {
        match cmd {
            Command::SetSourceSet(_)
            | Command::ApplyFix(_)
            | Command::RerunChecklist
            | Command::HandTestStart
            | Command::HandTestNext
            | Command::GuidedLocalTargets(_)
            | Command::SetFallbackPolicy(_)
            | Command::SetArmPolicy(_)
            | Command::AcknowledgeAlert(_)
            | Command::ClearAlerts => true,
            Command::Arm {
                arm: true,
                force: false,
            } => self.arm_blocked().is_some(),
            _ => false,
        }
    }

    fn handle(&mut self, cmd: Command, ctx: &mut HookContext<'_>) {
        let v = ctx.vehicle.clone();
        let need = |ctx: &mut HookContext<'_>, what: &str| -> Option<Arc<Vehicle>> {
            if v.is_none() {
                ctx.result(what, false, "not connected to a vehicle");
            }
            v.clone()
        };
        match cmd {
            Command::Arm { .. } => {
                let why = self.arm_blocked().unwrap_or_default();
                ctx.toast(ToastLevel::Error, format!("Arming refused: {why}"));
                ctx.result("Arm", false, why);
            }
            Command::SetSourceSet(set) => {
                let what = format!("EKF source set {set}");
                let Some(v) = need(ctx, &what) else { return };
                if let Err(e) = self.switch(&v, set, ctx.time_s, true) {
                    ctx.result(what, false, e);
                }
            }
            Command::ApplyFix(fix) => {
                let what = format!("Apply fix {}", fix.id);
                let Some(v) = need(ctx, &what) else { return };
                self.pending.push(Pending::Params {
                    what,
                    task: v.params().set_many(fix.params),
                });
            }
            Command::RerunChecklist => {
                self.recompute_checks();
                ctx.result("Checklist", true, "re-evaluated");
            }
            Command::HandTestStart => {
                let Some(p) = self.local else {
                    ctx.result(
                        "Move-by-hand test",
                        false,
                        "no local position from the vehicle",
                    );
                    return;
                };
                let mut t = MoveByHandTest::default();
                match t.start(p) {
                    Ok(()) => {
                        self.hand_log = vec!["Test started".into()];
                        self.hand_result = None;
                        self.hand = Some(t);
                    }
                    Err(e) => ctx.result("Move-by-hand test", false, e.to_string()),
                }
            }
            Command::HandTestNext => {
                let (Some(t), Some(p)) = (self.hand.as_mut(), self.local) else {
                    ctx.result("Move-by-hand test", false, "test not running");
                    return;
                };
                match t.record(p, &self.params) {
                    Ok(Some(res)) => {
                        self.hand_result = Some(res.passed);
                        self.hand_log.push(format!(
                            "Result: {} ({:?})",
                            if res.passed { "PASS" } else { "FAIL" },
                            res.diagnosis
                        ));
                        ctx.result(
                            "Move-by-hand test",
                            res.passed,
                            if res.passed { "passed" } else { "failed" },
                        );
                    }
                    Ok(None) => self.hand_log.push(format!(
                        "Step recorded at N {:.2} E {:.2} D {:.2}",
                        p.n, p.e, p.d
                    )),
                    Err(e) => ctx.result("Move-by-hand test", false, e.to_string()),
                }
            }
            Command::GuidedLocalTargets(targets) => {
                let Some(v) = need(ctx, "Guided path") else {
                    return;
                };
                if targets.is_empty() {
                    ctx.result("Guided path", false, "no targets");
                    return;
                }
                self.ensure_guided(&v);
                self.path = targets
                    .iter()
                    .map(|[n, e, d]| Ned::new(f64::from(*n), f64::from(*e), f64::from(*d)))
                    .collect();
                self.send_next_target(&v);
                ctx.result("Guided path", true, format!("{} targets", targets.len()));
            }
            Command::SetFallbackPolicy(p) => {
                self.policy = p;
                self.reset_fallback();
            }
            Command::SetArmPolicy(p) => self.arm_policy = p,
            Command::AcknowledgeAlert(id) => {
                if let Some(a) = self.alerts.iter_mut().find(|a| a.id == id) {
                    a.acknowledged = true;
                }
                if matches!(self.fallback.state(), FallbackState::Engaged { .. })
                    && self.status.level == AlertLevel::Normal
                {
                    self.fallback.reset();
                }
            }
            Command::ClearAlerts => self.alerts.clear(),
            _ => {}
        }
    }

    fn tick(&mut self, ctx: &mut HookContext<'_>) {
        self.poll_pending(ctx);
        let Some(v) = ctx.vehicle.clone() else { return };
        self.refresh_params(&v);
        let st = v.state();
        self.last_flags = st.ekf.flags;
        self.feed(&st, ctx.time_s);
        self.follow_path(&v);
        if ctx.time_s - self.last_eval >= 0.1 {
            self.last_eval = ctx.time_s;
            self.evaluate(&v, &st, ctx);
        }
    }

    fn fill_snapshot(&self, snap: &mut BackendSnapshot) {
        let g = &mut snap.gnss;
        g.source_sets = ui_source_sets(&self.sets);
        g.active_set = self.tracker.active().unwrap_or(1);
        g.gnss_level = gnss_grade(self.status.level);
        g.fallback_policy = self.policy;
        g.arm_policy = self.arm_policy;
        g.fallback_state = match self.fallback.state() {
            FallbackState::Monitoring => "Monitoring".into(),
            FallbackState::Engaged { since } => format!(
                "Engaged ({:?}) since {since:.0} s",
                self.fallback.config.policy
            ),
        };
        g.ekf_origin_set = self.origin_set;
        g.hand_test = self.hand_state();
        if let Some(r) = &self.report {
            g.estimator_grade = health_grade(r.grade);
            g.grade_reasons = r.reasons.iter().map(|x| x.text.clone()).collect();
            let m = &r.metrics;
            g.vio = app::VioStatus {
                tracking: m.vision_rate_hz > 1.0,
                quality_pct: m.quality.unwrap_or(0.0) as f32,
                features: m.features.unwrap_or(0.0) as u32,
                rate_hz: m.vision_rate_hz as f32,
                latency_ms: m.latency_ms.unwrap_or(0.0) as f32,
                drift_m: m.drift_m.unwrap_or(0.0) as f32,
            };
            g.gps_vio_disagreement_m = m.drift_m.unwrap_or(0.0) as f32;
        }
        if let Some(f) = self
            .status
            .findings
            .iter()
            .find(|f| f.kind == FindingKind::GpsVoDisagreement)
        {
            g.grade_reasons.push(f.detail.clone());
        }
        let pts = |ch: Channel| {
            self.health
                .series(ch)
                .into_iter()
                .map(|(t, v)| [t, v])
                .collect::<Vec<_>>()
        };
        snap.estimator = Arc::new(EstimatorSeries {
            vel_var: pts(Channel::VelocityVariance),
            pos_var: pts(Channel::PosHorizVariance),
            hgt_var: pts(Channel::PosVertVariance),
            mag_var: pts(Channel::CompassVariance),
            gps_innov: pts(Channel::PosInnovation),
            vio_innov: pts(Channel::VelInnovation),
            vio_quality: pts(Channel::VisionQuality),
            features: pts(Channel::VisionFeatures),
            vio_rate: Vec::new(),
            latency: pts(Channel::VisionLatencyMs),
            drift: pts(Channel::DriftM),
            satellites: self.sats.iter().copied().collect(),
        });
        snap.alerts = self.alerts.clone();
        snap.checklist = self.checklist.clone();
        snap.wizard = self.wizard.clone();
    }

    fn on_link_changed(&mut self, connected: bool) {
        if connected != self.connected {
            let alerts = std::mem::take(&mut self.alerts);
            let next = self.next_alert;
            let (policy, arm) = (self.policy, self.arm_policy);
            *self = GnssHook::new();
            self.alerts = alerts;
            self.next_alert = next;
            self.policy = policy;
            self.arm_policy = arm;
            self.reset_fallback();
            self.connected = connected;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn conversions() {
        assert_eq!(ui_source(NavSource::ExternalNav), SourceKind::ExternalNav);
        assert_eq!(ui_source(NavSource::Invalid(9)), SourceKind::None);
        assert_eq!(gnss_grade(AlertLevel::Critical), Grade::Bad);
        assert_eq!(
            health_grade(mp_gnssdenied::health::Grade::Amber),
            Grade::Fair
        );
        let mut p = ParamMap::new();
        p.insert("EK3_SRC2_POSXY".into(), 6.0);
        p.insert("EK3_SRC2_VELXY".into(), 6.0);
        let sets = SourceSets::from_params(&p);
        let ui = ui_source_sets(&sets);
        assert_eq!(ui[0].pos_xy, SourceKind::Gps);
        assert_eq!(ui[1].pos_xy, SourceKind::ExternalNav);
        assert_eq!(
            engine_policy(UiPolicy::SwitchSource, &sets),
            FallbackPolicy::SwitchSource(nav_set(&sets))
        );
        let (n, e) = flat_ned(-35.0, 149.0, -35.0 + 1e-5, 149.0);
        assert!((n - 1.11).abs() < 0.01 && e.abs() < 1e-9);
    }

    #[test]
    fn commands_without_vehicle_and_alerts() {
        let mut h = GnssHook::new();
        assert!(h.handles(&Command::SetSourceSet(2)));
        assert!(!h.handles(&Command::Arm {
            arm: true,
            force: false
        }));
        assert!(!h.handles(&Command::Land));
        let (mut ev, mut at, mut dc) = (Vec::new(), None, false);
        let mut ctx = HookContext {
            vehicle: None,
            vehicles: Vec::new(),
            transport: None,
            time_s: 0.0,
            events: &mut ev,
            attach: &mut at,
            disconnect: &mut dc,
        };
        h.handle(Command::SetSourceSet(2), &mut ctx);
        h.handle(Command::HandTestStart, &mut ctx);
        h.handle(Command::HandTestNext, &mut ctx);
        h.handle(
            Command::GuidedLocalTargets(vec![[1.0, 0.0, -2.0]]),
            &mut ctx,
        );
        h.handle(Command::SetFallbackPolicy(UiPolicy::Land), &mut ctx);
        h.handle(Command::SetArmPolicy(ArmPolicy::RequireGnss), &mut ctx);
        h.handle(Command::RerunChecklist, &mut ctx);
        h.tick(&mut ctx);
        assert_eq!(
            ev.iter()
                .filter(|e| matches!(e, app::BackendEvent::CommandResult { ok: false, .. }))
                .count(),
            4
        );
        h.alert(1.0, UiAlert::Warning, "x");
        let id = h.alerts[0].id;
        let mut ctx = HookContext {
            vehicle: None,
            vehicles: Vec::new(),
            transport: None,
            time_s: 0.0,
            events: &mut ev,
            attach: &mut at,
            disconnect: &mut dc,
        };
        h.handle(Command::AcknowledgeAlert(id), &mut ctx);
        let mut snap = BackendSnapshot::default();
        h.fill_snapshot(&mut snap);
        assert!(snap.alerts[0].acknowledged);
        assert_eq!(snap.gnss.fallback_policy, UiPolicy::Land);
        assert!(!snap.checklist.is_empty());
        assert!(!snap.wizard.is_empty());
        let mut ctx = HookContext {
            vehicle: None,
            vehicles: Vec::new(),
            transport: None,
            time_s: 0.0,
            events: &mut ev,
            attach: &mut at,
            disconnect: &mut dc,
        };
        h.handle(Command::ClearAlerts, &mut ctx);
        assert!(h.alerts.is_empty());
        // degraded GNSS blocks arming under RequireGnss
        h.status.level = AlertLevel::Warning;
        assert!(h.handles(&Command::Arm {
            arm: true,
            force: false
        }));
        assert!(!h.handles(&Command::Arm {
            arm: true,
            force: true
        }));
    }
}
