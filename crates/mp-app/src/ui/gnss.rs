//! GNSS-DENIED screen: navigation source sets, estimator health, setup wizard, pre-arm checklist
//! with guided hand test, local-frame planner, GPS degradation alerts.

use super::common::{
    self, BAD, FilePurpose, FileResult, INFO, MP_GREEN, MUTED, OK, WARN, alert_color, check_color,
    check_icon, grade_color,
};
use crate::app::MpApp;
use crate::backend::{
    AlertLevel, ArmPolicy, CheckState, Command, FallbackPolicy, HandTestState, SourceKind,
    SourceSet,
};
use crate::gnss_logic::{self, OccupancyGrid};
use crate::i18n::tr;
use crate::settings::Settings;
use crossbeam_channel::Receiver;
use egui::{Align2, Color32, FontId, Pos2, Rect, RichText, Sense, Stroke, Ui, pos2, vec2};
use egui_plot::{HLine, Legend, Line, Plot};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GnssTab {
    Source,
    Health,
    Wizard,
    Checklist,
    Planner,
    RosMap,
    Alerts,
}

impl GnssTab {
    pub const ALL: [GnssTab; 7] = [
        GnssTab::Source,
        GnssTab::Health,
        GnssTab::Wizard,
        GnssTab::Checklist,
        GnssTab::Planner,
        GnssTab::RosMap,
        GnssTab::Alerts,
    ];
    pub fn label(self) -> &'static str {
        match self {
            GnssTab::Source => tr("Navigation Source"),
            GnssTab::Health => tr("Estimator Health"),
            GnssTab::Wizard => tr("Setup Wizard"),
            GnssTab::Checklist => tr("Pre-arm Checklist"),
            GnssTab::Planner => tr("Local-frame Planner"),
            GnssTab::RosMap => tr("Live ROS map"),
            GnssTab::Alerts => tr("GPS Degradation Alerts"),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PlannerTool {
    Goal,
    Fence,
    NoGo,
    Pan,
}

pub struct FloorPlan {
    pub name: String,
    pub image: egui::ColorImage,
    pub luma: Vec<u8>,
    pub texture: Option<egui::TextureHandle>,
}

/// Local planner model (pure; drawing is separate).
pub struct LocalPlanner {
    pub resolution_m: f32,
    pub size_m: [f32; 2],
    /// N/E of the south-west corner.
    pub origin_ne: [f32; 2],
    pub goals: Vec<[f32; 2]>,
    pub fence: Vec<[f32; 2]>,
    pub nogo: Vec<Vec<[f32; 2]>>,
    pub current_nogo: Vec<[f32; 2]>,
    pub floor: Option<FloorPlan>,
    pub inflate_m: f32,
    pub alt_m: f32,
    pub route: Option<Result<Vec<[f32; 2]>, usize>>,
    dirty: bool,
}

impl Default for LocalPlanner {
    fn default() -> Self {
        LocalPlanner {
            resolution_m: 0.25,
            size_m: [40.0, 40.0],
            origin_ne: [-20.0, -20.0],
            goals: Vec::new(),
            fence: Vec::new(),
            nogo: Vec::new(),
            current_nogo: Vec::new(),
            floor: None,
            inflate_m: 0.5,
            alt_m: 1.5,
            route: None,
            dirty: true,
        }
    }
}

impl LocalPlanner {
    pub fn mark_dirty(&mut self) {
        self.dirty = true;
    }

    /// Move the planning area so it is centred on `ne` (e.g. the vehicle).
    pub fn center_on(&mut self, ne: [f32; 2]) {
        self.origin_ne = [ne[0] - self.size_m[0] / 2.0, ne[1] - self.size_m[1] / 2.0];
        self.dirty = true;
    }

    pub fn grid(&self) -> OccupancyGrid {
        let w = ((self.size_m[1] / self.resolution_m).round() as usize).clamp(4, 400);
        let h = ((self.size_m[0] / self.resolution_m).round() as usize).clamp(4, 400);
        let mut g = match &self.floor {
            Some(f) if f.luma.len() == f.image.resolution()[0] * f.image.resolution()[1] => {
                // sample the image into the grid; image row 0 is north-most
                let (iw, ih) = (f.image.resolution()[0], f.image.resolution()[1]);
                let mut luma = vec![255u8; w * h];
                for gy in 0..h {
                    for gx in 0..w {
                        let ix = gx * iw / w;
                        let iy = (h - 1 - gy) * ih / h;
                        luma[gy * w + gx] = f.luma.get(iy * iw + ix).copied().unwrap_or(255);
                    }
                }
                OccupancyGrid::from_luma(w, h, &luma, 100, self.resolution_m, self.origin_ne)
            }
            _ => OccupancyGrid::new(w, h, self.resolution_m, self.origin_ne),
        };
        for z in &self.nogo {
            g.block_polygon(z);
        }
        g.block_outside(&self.fence);
        g
    }

    /// Recompute the route if anything changed.
    pub fn update_route(&mut self, start_ne: [f32; 2]) {
        if !self.dirty {
            return;
        }
        self.dirty = false;
        if self.goals.is_empty() {
            self.route = None;
            return;
        }
        let g = self.grid();
        let cells = (self.inflate_m / self.resolution_m).ceil().max(0.0) as usize;
        self.route = Some(gnss_logic::plan_route(&g, start_ne, &self.goals, cells));
    }

    pub fn route_length(&self) -> f32 {
        match &self.route {
            Some(Ok(r)) => r
                .windows(2)
                .map(|w| ((w[1][0] - w[0][0]).powi(2) + (w[1][1] - w[0][1]).powi(2)).sqrt())
                .sum(),
            _ => 0.0,
        }
    }

    /// Guided targets (N, E, D) for the route.
    pub fn targets(&self) -> Vec<[f32; 3]> {
        match &self.route {
            Some(Ok(r)) => r.iter().map(|p| [p[0], p[1], -self.alt_m]).collect(),
            _ => Vec::new(),
        }
    }
}

/// Decoded floor plan: (file name, image, luma).
type DecodeResult = Result<(String, egui::ColorImage, Vec<u8>), String>;

pub struct GnssState {
    pub tab: GnssTab,
    pub planner: LocalPlanner,
    pub(super) ros_map: super::ros_map::MapView,
    pub tool: PlannerTool,
    pub view_center: [f32; 2],
    pub view_scale: f32,
    pub plot_window_s: f64,
    pub alert_min: AlertLevel,
    pub wizard_sel: usize,
    decode_rx: Option<Receiver<DecodeResult>>,
    pub local_trail: Vec<[f32; 2]>,
}

impl GnssState {
    pub fn new(_s: &Settings) -> Self {
        GnssState {
            tab: GnssTab::Source,
            planner: LocalPlanner::default(),
            ros_map: Default::default(),
            tool: PlannerTool::Goal,
            view_center: [0.0, 0.0],
            view_scale: 14.0,
            plot_window_s: 60.0,
            alert_min: AlertLevel::Info,
            wizard_sel: 0,
            decode_rx: None,
            local_trail: Vec::new(),
        }
    }
}

/// Decode a floor plan image on a worker thread.
pub fn on_file(app: &mut MpApp, r: FileResult) {
    let FileResult::Opened { path, bytes, .. } = r else {
        return;
    };
    let bytes = match bytes {
        Ok(b) => b,
        Err(e) => return app.toasts.error(format!("{}: {e}", path.display())),
    };
    let (tx, rx) = crossbeam_channel::bounded(1);
    let name = path
        .file_name()
        .map(|n| n.to_string_lossy().into_owned())
        .unwrap_or_default();
    let _ = std::thread::Builder::new()
        .name("floorplan-decode".into())
        .spawn(move || {
            let res = image::load_from_memory(&bytes)
                .map_err(|e| e.to_string())
                .map(|img| {
                    let img = if img.width() > 1024 || img.height() > 1024 {
                        img.thumbnail(1024, 1024)
                    } else {
                        img
                    };
                    let rgba = img.to_rgba8();
                    let luma = img.to_luma8().into_raw();
                    let ci = egui::ColorImage::from_rgba_unmultiplied(
                        [rgba.width() as usize, rgba.height() as usize],
                        rgba.as_raw(),
                    );
                    (name, ci, luma)
                });
            let _ = tx.send(res);
        });
    app.gnss.decode_rx = Some(rx);
}

pub fn show(ui: &mut Ui, app: &mut MpApp) {
    // finished floor plan decode?
    if let Some(rx) = &app.gnss.decode_rx {
        if let Ok(res) = rx.try_recv() {
            app.gnss.decode_rx = None;
            match res {
                Ok((name, image, luma)) => {
                    let p = &mut app.gnss.planner;
                    // keep the configured resolution; size from image aspect
                    let aspect = image.resolution()[1] as f32 / image.resolution()[0].max(1) as f32;
                    p.size_m = [p.size_m[1] * aspect, p.size_m[1]];
                    p.origin_ne = [-p.size_m[0] / 2.0, -p.size_m[1] / 2.0];
                    p.floor = Some(FloorPlan {
                        name: name.clone(),
                        image,
                        luma,
                        texture: None,
                    });
                    p.mark_dirty();
                    app.toasts.ok(format!("Floor plan {name} loaded"));
                }
                Err(e) => app.toasts.error(format!("Floor plan: {e}")),
            }
        }
    }
    let snap = app.snap.clone();
    let g = &snap.gnss;
    // header strip
    ui.horizontal_wrapped(|ui| {
        if app.gnss.tab == GnssTab::RosMap && snap.ros.sar.is_some() {
            common::badge(ui, "AirMouse · PX4 SITL", INFO);
            ui.label("See the ROS mission report for fusion and fence status.");
        } else {
            common::badge(
                ui,
                &format!("GNSS {}", g.gnss_level.label()),
                grade_color(g.gnss_level),
            );
            common::badge(
                ui,
                &format!("Estimator {}", g.estimator_grade.label()),
                grade_color(g.estimator_grade),
            );
            common::badge(
                ui,
                &format!("Source set {}", g.active_set),
                if g.source_sets
                    .get((g.active_set.clamp(1, 3) - 1) as usize)
                    .is_some_and(SourceSet::gnss_free)
                {
                    INFO
                } else {
                    OK
                },
            );
            common::badge(
                ui,
                if g.vio.tracking {
                    tr("VIO tracking")
                } else {
                    tr("VIO LOST")
                },
                if g.vio.tracking { OK } else { BAD },
            );
            common::badge(
                ui,
                &format!("Fallback: {}", g.fallback_state),
                if g.fallback_state == "Monitoring" {
                    MUTED
                } else {
                    WARN
                },
            );
        }
        let unack = snap
            .alerts
            .iter()
            .filter(|a| !a.acknowledged && a.level >= AlertLevel::Warning)
            .count();
        if unack > 0 {
            common::badge(ui, &format!("{unack} unacknowledged alerts"), BAD);
        }
    });
    ui.horizontal_wrapped(|ui| {
        for t in GnssTab::ALL {
            if t == GnssTab::RosMap && !cfg!(target_os = "linux") {
                continue;
            }
            ui.selectable_value(&mut app.gnss.tab, t, RichText::new(t.label()).strong());
        }
    });
    ui.separator();
    match app.gnss.tab {
        GnssTab::Source => source_panel(ui, app),
        GnssTab::Health => health(ui, app),
        GnssTab::Wizard => wizard(ui, app),
        GnssTab::Checklist => checklist(ui, app),
        GnssTab::Planner => planner(ui, app),
        GnssTab::RosMap => super::ros_map::show(ui, app),
        GnssTab::Alerts => alerts(ui, app),
    }
}

fn kind_short(k: SourceKind) -> &'static str {
    match k {
        SourceKind::None => tr("None"),
        SourceKind::Baro => tr("Baro"),
        SourceKind::RangeFinder => "RangeFinder",
        SourceKind::Gps => "GPS",
        SourceKind::Beacon => tr("Beacon"),
        SourceKind::OpticalFlow => "OpticalFlow",
        SourceKind::ExternalNav => "ExternalNav",
        SourceKind::WheelEncoder => "WheelEncoder",
        SourceKind::Compass => tr("Compass"),
        SourceKind::GpsWithCompassFallback => "GPS+Compass",
        SourceKind::Gsf => "GSF",
    }
}

fn source_panel(ui: &mut Ui, app: &mut MpApp) {
    let g = app.snap.gnss.clone();
    ui.label("ArduPilot's EKF3 can hold three sets of sensor sources. Switching sets (MAV_CMD_SET_EKF_SOURCE_SET) changes what the estimator trusts in flight.");
    ui.add_space(6.0);
    ui.columns(3, |cols| {
        for (i, set) in g.source_sets.iter().enumerate() {
            let ui = &mut cols[i];
            let n = (i + 1) as u8;
            let active = g.active_set == n;
            egui::Frame::new()
                .fill(if active { common::MP_GREEN_DARK.gamma_multiply(0.5) } else { common::DARKER })
                .stroke(Stroke::new(if active { 2.5 } else { 1.0 }, if active { MP_GREEN } else { Color32::GRAY }))
                .corner_radius(8.0)
                .inner_margin(12.0)
                .show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.label(RichText::new(format!("Source set {n}")).size(18.0).strong());
                        if active {
                            common::badge(ui, tr("ACTIVE"), MP_GREEN);
                        }
                        if set.gnss_free() {
                            common::badge(ui, tr("GNSS-free"), INFO);
                        }
                    });
                    ui.add_space(4.0);
                    ui.label(RichText::new(set.describe()).size(14.0));
                    ui.add_space(4.0);
                    egui::Grid::new(("srcgrid", i)).num_columns(2).show(ui, |ui| {
                        for (l, k) in [("Position (horiz)", set.pos_xy), ("Velocity (horiz)", set.vel_xy), (tr("Height"), set.pos_z), (tr("Vertical speed"), set.vel_z), (tr("Heading"), set.yaw)] {
                            ui.label(RichText::new(l).color(MUTED));
                            ui.label(RichText::new(kind_short(k)).monospace());
                            ui.end_row();
                        }
                    });
                    ui.add_space(6.0);
                    let warn = if set.gnss_free() && !g.vio.tracking && set.pos_xy == SourceKind::ExternalNav {
                        Some(tr("VIO is not tracking — switching to this set now will degrade navigation."))
                    } else if !set.gnss_free() && g.gnss_level >= crate::backend::Grade::Poor {
                        Some(tr("GNSS is degraded — this set depends on GPS."))
                    } else {
                        None
                    };
                    if let Some(w) = warn {
                        ui.label(RichText::new(format!("⚠ {w}")).color(WARN));
                    }
                    if !active && common::action_button(ui, &format!("Switch to set {n}")).clicked() {
                        let mut text = format!("Switch the EKF to source set {n}?\n\n{}", set.describe());
                        if let Some(w) = warn {
                            text.push_str(&format!("\n\nWarning: {w}"));
                        }
                        app.ask(format!("Switch to source set {n}"), text, vec![Command::SetSourceSet(n)]);
                    }
                    ui.collapsing(tr("Edit parameters"), |ui| {
                        egui::Grid::new(("srcp", i)).num_columns(3).show(ui, |ui| {
                            for f in ["POSXY", "VELXY", "POSZ", "VELZ", "YAW"] {
                                super::config::param_row(ui, app, &format!("EK3_SRC{n}_{f}"), true);
                            }
                        });
                    });
                });
        }
    });
    ui.add_space(8.0);
    egui::Grid::new("src_extra").num_columns(3).show(ui, |ui| {
        super::config::param_row(ui, app, "EK3_SRC_OPTIONS", true);
        super::config::param_row(ui, app, "RC7_OPTION", true);
    });
    ui.label(
        RichText::new(format!(
            "GPS ⇄ VIO disagreement: {}",
            app.settings.units.dist(g.gps_vio_disagreement_m as f64)
        ))
        .color(if g.gps_vio_disagreement_m > 5.0 {
            BAD
        } else {
            MUTED
        }),
    );
}

fn window(series: &[[f64; 2]], now: f64, win: f64) -> Vec<[f64; 2]> {
    series
        .iter()
        .filter(|p| p[0] >= now - win)
        .map(|p| [p[0] - now, p[1]])
        .collect()
}

fn health(ui: &mut Ui, app: &mut MpApp) {
    let g = app.snap.gnss.clone();
    let s = app.snap.estimator.clone();
    let now = app.snap.time_s;
    ui.horizontal(|ui| {
        ui.label(
            RichText::new(format!("Estimator: {}", g.estimator_grade.label()))
                .size(20.0)
                .strong()
                .color(grade_color(g.estimator_grade)),
        );
        ui.separator();
        ui.label(tr("Window"));
        for w in [30.0, 60.0, 120.0] {
            ui.selectable_value(&mut app.gnss.plot_window_s, w, format!("{w:.0} s"));
        }
    });
    for r in &g.grade_reasons {
        ui.label(RichText::new(format!("• {r}")).color(
            if g.estimator_grade == crate::backend::Grade::Good {
                MUTED
            } else {
                grade_color(g.estimator_grade)
            },
        ));
    }
    ui.horizontal_wrapped(|ui| {
        ui.label(format!(
            "VIO: {}  quality {:.0}%  features {}  rate {:.1} Hz  latency {:.0} ms  drift {:.2} m",
            if g.vio.tracking {
                "tracking"
            } else {
                tr("LOST")
            },
            g.vio.quality_pct,
            g.vio.features,
            g.vio.rate_hz,
            g.vio.latency_ms,
            g.vio.drift_m
        ));
    });
    let win = app.gnss.plot_window_s;
    let link = egui::Id::unique("est_link");
    let h = ((ui.available_height() - 20.0) / 4.0).clamp(110.0, 220.0);
    egui::ScrollArea::vertical().show(ui, |ui| {
        ui.columns(2, |cols| {
            #[allow(clippy::type_complexity)]
            let plots: [(
                &str,
                Vec<(&str, &Vec<[f64; 2]>, Color32)>,
                Option<(f64, f64)>,
            ); 8] = [
                (
                    "EKF variances (normalised)",
                    vec![
                        ("velocity", &s.vel_var, INFO),
                        ("position", &s.pos_var, OK),
                        ("height", &s.hgt_var, WARN),
                        ("compass", &s.mag_var, Color32::from_rgb(200, 120, 255)),
                    ],
                    Some((0.5, 0.8)),
                ),
                (
                    "Innovations (m)",
                    vec![("GPS", &s.gps_innov, WARN), ("VIO", &s.vio_innov, INFO)],
                    None,
                ),
                (
                    "VIO quality (%)",
                    vec![("quality", &s.vio_quality, OK)],
                    Some((60.0, 30.0)),
                ),
                (
                    tr("Tracked features"),
                    vec![("features", &s.features, INFO)],
                    Some((40.0, 0.0)),
                ),
                (
                    "VIO rate (Hz)",
                    vec![("rate", &s.vio_rate, OK)],
                    Some((20.0, 10.0)),
                ),
                (
                    "VIO latency (ms)",
                    vec![("latency", &s.latency, WARN)],
                    Some((80.0, 150.0)),
                ),
                (
                    "Estimated drift (m)",
                    vec![("drift", &s.drift, BAD)],
                    Some((2.0, 5.0)),
                ),
                (
                    tr("GPS satellites"),
                    vec![("sats", &s.satellites, MP_GREEN)],
                    Some((6.0, 0.0)),
                ),
            ];
            for (i, (title, lines, thr)) in plots.into_iter().enumerate() {
                let ui = &mut cols[i % 2];
                ui.label(RichText::new(title).strong());
                Plot::new(("est", i))
                    .height(h)
                    .legend(Legend::default())
                    .link_axis(link, [true, false])
                    .allow_scroll(false)
                    .include_y(0.0)
                    .show(ui, |pu| {
                        for (name, data, col) in lines {
                            pu.line(
                                Line::new(name, window(data, now, win))
                                    .color(col)
                                    .width(1.5),
                            );
                        }
                        if let Some((a, b)) = thr {
                            pu.hline(HLine::new("warn", a).color(WARN.gamma_multiply(0.6)));
                            if b > 0.0 {
                                pu.hline(HLine::new("limit", b).color(BAD.gamma_multiply(0.6)));
                            }
                        }
                    });
            }
        });
    });
}

fn wizard(ui: &mut Ui, app: &mut MpApp) {
    let steps = app.snap.wizard.clone();
    let passed = steps.iter().filter(|s| s.state == CheckState::Pass).count();
    ui.horizontal(|ui| {
        ui.label(
            RichText::new(format!("{passed} / {} checks passing", steps.len()))
                .size(16.0)
                .strong(),
        );
        ui.add(
            egui::ProgressBar::new(passed as f32 / steps.len().max(1) as f32).desired_width(220.0),
        );
        let all_fixes: Vec<Command> = steps
            .iter()
            .flat_map(|s| s.fixes.iter().cloned())
            .map(Command::ApplyFix)
            .collect();
        if ui
            .add_enabled(
                !all_fixes.is_empty(),
                egui::Button::new(tr("Apply all suggested fixes")),
            )
            .clicked()
        {
            let n = all_fixes.len();
            app.ask(
                tr("Apply all fixes"),
                format!("Apply {n} suggested fixes (parameter changes) to the vehicle?"),
                all_fixes,
            );
        }
    });
    ui.separator();
    egui::Panel::left("wiz_steps")
        .resizable(true)
        .default_size(300.0)
        .show(ui, |ui| {
            for (i, s) in steps.iter().enumerate() {
                let txt = RichText::new(format!("{} {}. {}", check_icon(s.state), i + 1, s.title))
                    .color(check_color(s.state));
                if ui.selectable_label(app.gnss.wizard_sel == i, txt).clicked() {
                    app.gnss.wizard_sel = i;
                }
            }
        });
    egui::CentralPanel::default_margins().show(ui, |ui| {
        let Some(s) = steps.get(app.gnss.wizard_sel).or(steps.first()) else {
            ui.label("No wizard data (connect a vehicle)");
            return;
        };
        ui.label(RichText::new(&s.title).size(18.0).strong());
        ui.label(
            RichText::new(format!("{} {:?}", check_icon(s.state), s.state))
                .color(check_color(s.state))
                .strong(),
        );
        ui.add_space(4.0);
        ui.label(&s.description);
        common::section(ui, tr("Findings"));
        for f in &s.findings {
            ui.label(format!("• {f}"));
        }
        if !s.fixes.is_empty() {
            common::section(ui, tr("Suggested fixes"));
            for fix in &s.fixes {
                egui::Frame::new()
                    .fill(common::DARKER)
                    .corner_radius(6.0)
                    .inner_margin(8.0)
                    .show(ui, |ui| {
                        ui.label(RichText::new(&fix.description).strong());
                        for (n, v) in &fix.params {
                            ui.label(
                                RichText::new(format!("  {n} = {}", super::config::fmt_value(*v)))
                                    .monospace()
                                    .color(MUTED),
                            );
                        }
                        if common::action_button(ui, tr("Apply")).clicked() {
                            app.send(Command::ApplyFix(fix.clone()));
                        }
                    });
            }
        }
        ui.add_space(8.0);
        ui.horizontal(|ui| {
            if ui
                .add_enabled(app.gnss.wizard_sel > 0, egui::Button::new(tr("◀ Previous")))
                .clicked()
            {
                app.gnss.wizard_sel -= 1;
            }
            if ui
                .add_enabled(
                    app.gnss.wizard_sel + 1 < steps.len(),
                    egui::Button::new(tr("Next ▶")),
                )
                .clicked()
            {
                app.gnss.wizard_sel += 1;
            }
        });
    });
}

fn checklist(ui: &mut Ui, app: &mut MpApp) {
    let items = app.snap.checklist.clone();
    let g = app.snap.gnss.clone();
    let fails = items.iter().filter(|i| i.state == CheckState::Fail).count();
    ui.horizontal(|ui| {
        let (t, c) = if fails == 0 {
            (tr("READY TO ARM (GNSS-denied checks)"), OK)
        } else {
            (tr("NOT READY"), BAD)
        };
        ui.label(RichText::new(t).size(18.0).strong().color(c));
        if ui.button(tr("⟳ Re-run checks")).clicked() {
            app.send(Command::RerunChecklist);
        }
        ui.separator();
        ui.label(tr("Arm policy"));
        let mut ap = g.arm_policy;
        egui::ComboBox::from_id_salt("arm_policy")
            .selected_text(ap.label())
            .show_ui(ui, |ui| {
                for p in ArmPolicy::ALL {
                    ui.selectable_value(&mut ap, p, p.label());
                }
            });
        if ap != g.arm_policy {
            app.settings.arm_policy = ap;
            app.send(Command::SetArmPolicy(ap));
        }
    });
    ui.separator();
    ui.columns(2, |cols| {
        let ui = &mut cols[0];
        egui::ScrollArea::vertical().id_salt("chk").show(ui, |ui| {
            for it in &items {
                ui.horizontal(|ui| {
                    ui.label(RichText::new(check_icon(it.state)).size(18.0).color(check_color(it.state)));
                    ui.vertical(|ui| {
                        ui.label(RichText::new(&it.title).strong());
                        ui.label(RichText::new(&it.detail).color(Color32::LIGHT_GRAY));
                        if matches!(it.state, CheckState::Fail | CheckState::Warn) {
                            if let Some(h) = &it.fix_hint {
                                ui.label(RichText::new(format!("→ {h}")).color(WARN));
                            }
                        }
                    });
                });
                ui.separator();
            }
        });
        let ui = &mut cols[1];
        common::section(ui, tr("Guided “move by hand” test"));
        ui.label(tr("Verifies that the VIO / external-nav axes reach the EKF as North-East-Down. Hold the vehicle level, facing North, and follow the prompts."));
        let ht = &g.hand_test;
        let (st, col) = match ht.state {
            HandTestState::Idle => (tr("not run"), MUTED),
            HandTestState::WaitingMove { .. } => (tr("in progress"), INFO),
            HandTestState::Passed => (tr("PASSED"), OK),
            HandTestState::Failed => (tr("FAILED"), BAD),
        };
        ui.label(RichText::new(format!("Status: {st}")).strong().color(col));
        if !ht.instruction.is_empty() {
            ui.label(RichText::new(&ht.instruction).size(16.0).strong());
        }
        if let HandTestState::WaitingMove { step } = ht.state {
            for (i, (axis, v)) in [tr("North"), tr("East"), tr("Down")].iter().zip(ht.measured).enumerate() {
                ui.horizontal(|ui| {
                    ui.label(format!("{axis:>5}"));
                    let (rect, _) = ui.allocate_exact_size(vec2(240.0, 16.0), Sense::hover());
                    let p = ui.painter_at(rect);
                    p.rect_filled(rect, 2.0, common::DARKER);
                    let mid = rect.center().x;
                    p.line_segment([pos2(mid, rect.top()), pos2(mid, rect.bottom())], Stroke::new(1.0, Color32::GRAY));
                    let x = mid + (v.clamp(-1.5, 1.5) / 1.5) * rect.width() / 2.0;
                    let expected = i == step as usize;
                    p.rect_filled(Rect::from_two_pos(pos2(mid, rect.top() + 2.0), pos2(x, rect.bottom() - 2.0)), 1.0, if expected { MP_GREEN } else { WARN });
                    ui.label(format!("{v:+.2} m"));
                });
            }
            if common::action_button(ui, tr("Next ▶")).clicked() {
                app.send(Command::HandTestNext);
            }
        } else if common::action_button(ui, if ht.state == HandTestState::Idle { "Start hand test" } else { "Run again" }).clicked() {
            app.send(Command::HandTestStart);
        }
        for l in &ht.log {
            ui.label(RichText::new(l).monospace().size(11.0));
        }
        ui.add_space(10.0);
        let v = &app.snap.vehicle;
        if !v.armed && ui.add(egui::Button::new(RichText::new(tr("ARM")).strong().color(Color32::BLACK)).fill(if fails == 0 { OK } else { BAD })).clicked() {
            let text = if fails == 0 { tr("All GNSS-denied checks pass. Arm?").to_owned() } else { format!("{fails} checks are failing. The arm policy may refuse. Arm anyway?") };
            app.ask(tr("Arm"), text, vec![Command::Arm { arm: true, force: false }]);
        }
    });
}

/// Canvas transform for the local planner.
#[derive(Debug, Clone, Copy)]
pub struct CanvasXf {
    pub center_px: Pos2,
    pub center_ne: [f32; 2],
    pub scale: f32,
}

impl CanvasXf {
    pub fn to_screen(&self, ne: [f32; 2]) -> Pos2 {
        pos2(
            self.center_px.x + (ne[1] - self.center_ne[1]) * self.scale,
            self.center_px.y - (ne[0] - self.center_ne[0]) * self.scale,
        )
    }
    pub fn to_ne(&self, p: Pos2) -> [f32; 2] {
        [
            self.center_ne[0] - (p.y - self.center_px.y) / self.scale,
            self.center_ne[1] + (p.x - self.center_px.x) / self.scale,
        ]
    }
}

fn planner(ui: &mut Ui, app: &mut MpApp) {
    let v = app.snap.vehicle.clone();
    let here = [v.local_ned[0], v.local_ned[1]];
    if v.connected {
        let t = &mut app.gnss.local_trail;
        if t.last()
            .is_none_or(|l| (l[0] - here[0]).abs() + (l[1] - here[1]).abs() > 0.1)
        {
            t.push(here);
            if t.len() > 3000 {
                t.remove(0);
            }
        }
    }
    app.gnss.planner.update_route(here);
    // toolbar
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Tool:"));
        ui.selectable_value(&mut app.gnss.tool, PlannerTool::Goal, tr("🎯 Goal"));
        ui.selectable_value(&mut app.gnss.tool, PlannerTool::Fence, "⬠ Geofence");
        ui.selectable_value(&mut app.gnss.tool, PlannerTool::NoGo, "⛔ No-go zone");
        ui.selectable_value(&mut app.gnss.tool, PlannerTool::Pan, "✋ Pan");
        ui.separator();
        let p = &mut app.gnss.planner;
        if ui
            .add_enabled(
                p.current_nogo.len() >= 3,
                egui::Button::new(tr("Close no-go zone")),
            )
            .clicked()
        {
            let z = std::mem::take(&mut p.current_nogo);
            p.nogo.push(z);
            p.mark_dirty();
        }
        if ui.button(tr("Undo point")).clicked() {
            match app.gnss.tool {
                PlannerTool::Goal => {
                    p.goals.pop();
                }
                PlannerTool::Fence => {
                    p.fence.pop();
                }
                PlannerTool::NoGo => {
                    if p.current_nogo.pop().is_none() {
                        p.nogo.pop();
                    }
                }
                PlannerTool::Pan => {}
            }
            p.mark_dirty();
        }
        if ui.button(tr("Clear goals")).clicked() {
            p.goals.clear();
            p.mark_dirty();
        }
        if ui.button(tr("Clear fence")).clicked() {
            p.fence.clear();
            p.mark_dirty();
        }
        if ui.button(tr("Clear no-go")).clicked() {
            p.nogo.clear();
            p.current_nogo.clear();
            p.mark_dirty();
        }
        ui.separator();
        if ui.button(tr("📂 Floor plan / occupancy image…")).clicked() {
            app.files
                .open(FilePurpose::FloorPlan, common::IMAGE_FILTERS);
        }
        if ui.button(tr("⌖ Centre area on vehicle")).clicked() {
            app.gnss.planner.center_on(here);
            app.gnss.view_center = here;
        }
        if app.gnss.planner.floor.is_some() && ui.button(tr("Remove image")).clicked() {
            app.gnss.planner.floor = None;
            app.gnss.planner.mark_dirty();
        }
    });
    ui.horizontal_wrapped(|ui| {
        let p = &mut app.gnss.planner;
        let mut changed = false;
        ui.label(tr("Area"));
        changed |= ui.add(egui::DragValue::new(&mut p.size_m[1]).range(4.0..=100.0).suffix(" m E")).changed();
        changed |= ui.add(egui::DragValue::new(&mut p.size_m[0]).range(4.0..=100.0).suffix(" m N")).changed();
        ui.label(tr("Resolution"));
        changed |= ui.add(egui::DragValue::new(&mut p.resolution_m).range(0.1..=2.0).speed(0.01).suffix(" m")).changed();
        ui.label(tr("Clearance"));
        changed |= ui.add(egui::DragValue::new(&mut p.inflate_m).range(0.0..=5.0).speed(0.05).suffix(" m")).changed();
        ui.label(tr("Altitude"));
        ui.add(egui::DragValue::new(&mut p.alt_m).range(0.3..=50.0).speed(0.1).suffix(" m"));
        if changed {
            p.origin_ne = [-p.size_m[0] / 2.0, -p.size_m[1] / 2.0];
            p.mark_dirty();
        }
        ui.separator();
        match &p.route {
            Some(Ok(r)) => {
                ui.label(RichText::new(format!("Path: {} waypoints, {:.1} m", r.len(), p.route_length())).color(OK));
            }
            Some(Err(i)) => {
                ui.label(RichText::new(format!("Goal {} is unreachable (blocked or outside the fence)", i + 1)).color(BAD));
            }
            None => {
                ui.label(RichText::new(tr("Click on the canvas to add goals")).color(MUTED));
            }
        }
        let targets = p.targets();
        if ui.add_enabled(!targets.is_empty(), egui::Button::new(RichText::new(tr("Send Guided targets")).strong().color(Color32::BLACK)).fill(MP_GREEN)).clicked() {
            let n = targets.len();
            app.ask(
                tr("Send Guided targets"),
                format!("Switch to GUIDED and fly {n} local-frame targets (SET_POSITION_TARGET_LOCAL_NED) at {:.1} m?", app.gnss.planner.alt_m),
                vec![Command::GuidedLocalTargets(targets)],
            );
        }
    });
    // canvas
    let avail = ui.available_size();
    let (rect, resp) =
        ui.allocate_exact_size(avail.max(vec2(200.0, 200.0)), Sense::click_and_drag());
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, 0.0, Color32::from_rgb(0x18, 0x1A, 0x1E));
    // zoom & pan
    if resp.hovered() {
        let scroll = ui.input(|i| i.smooth_scroll_delta.y);
        if scroll != 0.0 {
            app.gnss.view_scale = (app.gnss.view_scale * (1.0 + scroll * 0.002)).clamp(2.0, 200.0);
        }
    }
    let pan = app.gnss.tool == PlannerTool::Pan
        || resp.dragged_by(egui::PointerButton::Secondary)
        || resp.dragged_by(egui::PointerButton::Middle);
    if resp.dragged() && pan {
        let d = resp.drag_delta();
        app.gnss.view_center[0] += d.y / app.gnss.view_scale;
        app.gnss.view_center[1] -= d.x / app.gnss.view_scale;
    }
    let xf = CanvasXf {
        center_px: rect.center(),
        center_ne: app.gnss.view_center,
        scale: app.gnss.view_scale,
    };
    let p = &mut app.gnss.planner;
    // floor plan image
    let sw = [p.origin_ne[0], p.origin_ne[1]];
    let ne = [p.origin_ne[0] + p.size_m[0], p.origin_ne[1] + p.size_m[1]];
    let area = Rect::from_two_pos(xf.to_screen([ne[0], sw[1]]), xf.to_screen([sw[0], ne[1]]));
    if let Some(f) = p.floor.as_mut() {
        let tex = f.texture.get_or_insert_with(|| {
            ui.ctx().load_texture(
                format!("floor-{}", f.name),
                f.image.clone(),
                egui::TextureOptions::LINEAR,
            )
        });
        painter.image(
            tex.id(),
            area,
            Rect::from_min_max(pos2(0.0, 0.0), pos2(1.0, 1.0)),
            Color32::WHITE,
        );
    }
    painter.rect_stroke(
        area,
        0.0,
        Stroke::new(1.0, Color32::GRAY),
        egui::StrokeKind::Inside,
    );
    // 1 m grid
    let grid_step = if xf.scale > 8.0 { 1.0 } else { 5.0 };
    let mut n = (sw[0] / grid_step).ceil() * grid_step;
    while n <= ne[0] {
        painter.line_segment(
            [xf.to_screen([n, sw[1]]), xf.to_screen([n, ne[1]])],
            Stroke::new(
                if n == 0.0 { 1.5 } else { 0.5 },
                Color32::from_white_alpha(if n == 0.0 { 60 } else { 18 }),
            ),
        );
        n += grid_step;
    }
    let mut e = (sw[1] / grid_step).ceil() * grid_step;
    while e <= ne[1] {
        painter.line_segment(
            [xf.to_screen([sw[0], e]), xf.to_screen([ne[0], e])],
            Stroke::new(
                if e == 0.0 { 1.5 } else { 0.5 },
                Color32::from_white_alpha(if e == 0.0 { 60 } else { 18 }),
            ),
        );
        e += grid_step;
    }
    // fence & no-go
    let poly = |pts: &[[f32; 2]], col: Color32, closed: bool| {
        let mut s: Vec<Pos2> = pts.iter().map(|q| xf.to_screen(*q)).collect();
        if closed && s.len() >= 3 {
            s.push(s[0]);
        }
        if s.len() >= 2 {
            painter.add(egui::Shape::line(s.clone(), Stroke::new(2.0, col)));
        }
        for q in s {
            painter.circle_filled(q, 3.0, col);
        }
    };
    poly(&p.fence, Color32::from_rgb(0x30, 0xD0, 0x30), true);
    for z in &p.nogo {
        let s: Vec<Pos2> = z.iter().map(|q| xf.to_screen(*q)).collect();
        if s.len() >= 3 {
            for i in 1..s.len() - 1 {
                painter.add(egui::Shape::convex_polygon(
                    vec![s[0], s[i], s[i + 1]],
                    BAD.gamma_multiply(0.25),
                    Stroke::NONE,
                ));
            }
        }
        poly(z, BAD, true);
    }
    poly(&p.current_nogo, WARN, false);
    // route
    if let Some(Ok(r)) = &p.route {
        let mut pts = vec![xf.to_screen(here)];
        pts.extend(r.iter().map(|q| xf.to_screen(*q)));
        painter.add(egui::Shape::line(
            pts,
            Stroke::new(2.5, Color32::from_rgb(0xFF, 0x80, 0x00)),
        ));
    }
    for (i, gl) in p.goals.iter().enumerate() {
        let s = xf.to_screen(*gl);
        painter.circle_filled(s, 9.0, Color32::from_rgb(0xF0, 0xF0, 0x40));
        painter.text(
            s,
            Align2::CENTER_CENTER,
            format!("{}", i + 1),
            FontId::proportional(11.0),
            Color32::BLACK,
        );
    }
    // vehicle & trail
    let trail: Vec<Pos2> = app
        .gnss
        .local_trail
        .iter()
        .map(|q| xf.to_screen(*q))
        .collect();
    if trail.len() >= 2 {
        painter.add(egui::Shape::line(
            trail,
            Stroke::new(1.5, Color32::from_rgb(0xFF, 0x40, 0x40).gamma_multiply(0.7)),
        ));
    }
    if v.connected {
        super::map::draw_vehicle(&painter, xf.to_screen(here), v.heading_deg, MP_GREEN);
    }
    painter.text(
        rect.left_top() + vec2(8.0, 8.0),
        Align2::LEFT_TOP,
        tr("Local NED frame (origin = EKF origin). North up. Scroll to zoom, right-drag to pan."),
        FontId::proportional(11.0),
        Color32::from_gray(200),
    );
    if let Some(hp) = resp.hover_pos() {
        let q = xf.to_ne(hp);
        painter.text(
            rect.left_bottom() + vec2(8.0, -8.0),
            Align2::LEFT_BOTTOM,
            format!("N {:+.2} m  E {:+.2} m", q[0], q[1]),
            FontId::monospace(11.0),
            Color32::WHITE,
        );
    }
    if resp.clicked() {
        if let Some(pos) = resp.interact_pointer_pos() {
            let q = xf.to_ne(pos);
            let p = &mut app.gnss.planner;
            match app.gnss.tool {
                PlannerTool::Goal => p.goals.push(q),
                PlannerTool::Fence => p.fence.push(q),
                PlannerTool::NoGo => p.current_nogo.push(q),
                PlannerTool::Pan => {}
            }
            p.mark_dirty();
        }
    }
}

fn alerts(ui: &mut Ui, app: &mut MpApp) {
    let g = app.snap.gnss.clone();
    let v = app.snap.vehicle.clone();
    ui.horizontal_wrapped(|ui| {
        ui.label(
            RichText::new(format!("GPS level: {}", g.gnss_level.label()))
                .size(18.0)
                .strong()
                .color(grade_color(g.gnss_level)),
        );
        ui.label(format!(
            "{} — {} sats, HDOP {:.1}",
            v.gps[0].fix_label(),
            v.gps[0].satellites,
            v.gps[0].hdop
        ));
        ui.label(
            RichText::new(format!(
                "GPS⇄VIO disagreement {}",
                app.settings.units.dist(g.gps_vio_disagreement_m as f64)
            ))
            .color(if g.gps_vio_disagreement_m > 5.0 {
                BAD
            } else {
                MUTED
            }),
        );
    });
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Fallback policy"));
        let mut fp = g.fallback_policy;
        egui::ComboBox::from_id_salt("fallback")
            .selected_text(fp.label())
            .show_ui(ui, |ui| {
                for p in FallbackPolicy::ALL {
                    ui.selectable_value(&mut fp, p, p.label());
                }
            });
        if fp != g.fallback_policy {
            app.settings.fallback = fp;
            app.send(Command::SetFallbackPolicy(fp));
        }
        ui.label(tr("Arm policy"));
        let mut ap = g.arm_policy;
        egui::ComboBox::from_id_salt("arm_policy2")
            .selected_text(ap.label())
            .show_ui(ui, |ui| {
                for p in ArmPolicy::ALL {
                    ui.selectable_value(&mut ap, p, p.label());
                }
            });
        if ap != g.arm_policy {
            app.settings.arm_policy = ap;
            app.send(Command::SetArmPolicy(ap));
        }
        ui.label(RichText::new(format!("State: {}", g.fallback_state)).strong());
    });
    ui.horizontal(|ui| {
        ui.label(tr("Show"));
        for l in [AlertLevel::Info, AlertLevel::Warning, AlertLevel::Critical] {
            ui.selectable_value(&mut app.gnss.alert_min, l, format!("≥ {l:?}"));
        }
        if ui.button(tr("Acknowledge all")).clicked() {
            for a in app.snap.alerts.iter().filter(|a| !a.acknowledged) {
                app.backend.send(Command::AcknowledgeAlert(a.id));
            }
        }
        if ui.button(tr("Clear log")).clicked() {
            app.send(Command::ClearAlerts);
        }
    });
    ui.separator();
    let min = app.gnss.alert_min;
    let alerts: Vec<_> = app
        .snap
        .alerts
        .iter()
        .rev()
        .filter(|a| a.level >= min)
        .cloned()
        .collect();
    if alerts.is_empty() {
        ui.label(RichText::new(tr("No alerts")).color(MUTED));
    }
    egui::ScrollArea::vertical().show(ui, |ui| {
        egui::Grid::new("alerts")
            .num_columns(5)
            .striped(true)
            .show(ui, |ui| {
                for h in [tr("Time"), tr("Level"), tr("Source"), tr("Message"), ""] {
                    ui.label(RichText::new(h).strong());
                }
                ui.end_row();
                for a in alerts.iter().take(500) {
                    ui.label(RichText::new(crate::units::format_duration(a.time_s)).monospace());
                    ui.label(
                        RichText::new(format!("{:?}", a.level))
                            .color(alert_color(a.level))
                            .strong(),
                    );
                    ui.label(&a.source);
                    ui.label(RichText::new(&a.text).color(if a.acknowledged {
                        MUTED
                    } else {
                        Color32::WHITE
                    }));
                    if a.acknowledged {
                        ui.label(RichText::new("ack").color(MUTED));
                    } else if ui.small_button(tr("Ack")).clicked() {
                        app.send(Command::AcknowledgeAlert(a.id));
                    }
                    ui.end_row();
                }
            });
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn canvas_roundtrip() {
        let xf = CanvasXf {
            center_px: pos2(100.0, 100.0),
            center_ne: [2.0, 3.0],
            scale: 10.0,
        };
        let p = xf.to_screen([5.0, 7.0]);
        assert_eq!(p, pos2(140.0, 70.0));
        let q = xf.to_ne(p);
        assert!((q[0] - 5.0).abs() < 1e-5 && (q[1] - 7.0).abs() < 1e-5);
    }

    #[test]
    fn planner_routes_and_targets() {
        let mut p = LocalPlanner::default();
        p.goals.push([5.0, 5.0]);
        p.nogo
            .push(vec![[1.0, -3.0], [1.0, 8.0], [2.0, 8.0], [2.0, -3.0]]);
        p.mark_dirty();
        p.update_route([0.0, 0.0]);
        let r = p.route.clone().unwrap().unwrap();
        assert_eq!(r.last(), Some(&[5.0, 5.0]));
        assert!(p.route_length() > 7.0);
        let t = p.targets();
        assert_eq!(t.last().unwrap()[2], -p.alt_m);
        // goal outside fence is unreachable
        p.fence = vec![[-3.0, -3.0], [-3.0, 3.0], [3.0, 3.0], [3.0, -3.0]];
        p.mark_dirty();
        p.update_route([0.0, 0.0]);
        assert_eq!(p.route, Some(Err(0)));
        assert!(p.targets().is_empty());
        p.goals.clear();
        p.mark_dirty();
        p.update_route([0.0, 0.0]);
        assert!(p.route.is_none());
    }

    #[test]
    fn floor_plan_image_blocks_cells() {
        let mut p = LocalPlanner {
            size_m: [4.0, 4.0],
            origin_ne: [0.0, 0.0],
            resolution_m: 1.0,
            ..Default::default()
        };
        // 4x4 image, top row (north) black
        let mut luma = vec![255u8; 16];
        luma[..4].fill(0);
        p.floor = Some(FloorPlan {
            name: "t".into(),
            image: egui::ColorImage::filled([4, 4], Color32::WHITE),
            luma,
            texture: None,
        });
        let g = p.grid();
        assert!(g.is_blocked(0, 3));
        assert!(!g.is_blocked(0, 0));
    }

    #[test]
    fn plot_window() {
        let s = vec![[0.0, 1.0], [50.0, 2.0], [100.0, 3.0]];
        assert_eq!(window(&s, 100.0, 60.0), vec![[-50.0, 2.0], [0.0, 3.0]]);
    }
}
