//! PLAN screen (Mission Planner "Flight Plan"): map editing, waypoint table, files, survey,
//! fence/rally, terrain profile, undo/redo.

use super::common::{self, BAD, FilePurpose, FileResult, MP_GREEN, MUTED, OK, WARN};
use super::map;
use crate::app::MpApp;
use crate::backend::{Command, GeoPoint, MissionKind, MissionRow};
use crate::i18n::tr;
use crate::mavcmd::{self, CmdFamily};
use crate::mission::{self, MissionEditor, SurveyPlan};
use crate::settings::Settings;
use crate::units::Quantity;
use egui::{Align2, Color32, FontId, Id, Rect, RichText, Sense, Stroke, Ui, vec2};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DrawMode {
    /// Clicking the map adds items to the current list.
    Add,
    /// Clicking the map adds polygon vertices (survey / fence source).
    Polygon,
    /// Clicking does nothing (pan only).
    Pan,
}

pub const FRAMES: [(u8, &str); 3] = [(0, "Absolute"), (3, "Relative"), (10, "Terrain")];

pub fn frame_label(f: u8) -> &'static str {
    FRAMES
        .iter()
        .find(|(v, _)| *v == f)
        .map(|(_, l)| *l)
        .unwrap_or(tr("Other"))
}

pub struct PlanState {
    pub editor: MissionEditor,
    pub kind: MissionKind,
    pub map: map::MapView,
    pub draw: DrawMode,
    pub polygon: Vec<(f64, f64)>,
    pub show_survey: bool,
    pub survey_preview: Option<Result<SurveyPlan, String>>,
    pub show_terrain: bool,
    pub auto_read: bool,
    pub ctx_click: Option<(f64, f64)>,
    pub fence_circle_radius: f32,
}

impl PlanState {
    pub fn new(_s: &Settings) -> Self {
        let m = map::MapView {
            follow: false,
            ..Default::default()
        };
        let mut editor = MissionEditor::new(GeoPoint {
            lat: crate::backend::demo::HOME_LAT,
            lon: crate::backend::demo::HOME_LON,
            alt: crate::backend::demo::HOME_ALT,
        });
        editor.dirty = false;
        PlanState {
            editor,
            kind: MissionKind::Mission,
            map: m,
            draw: DrawMode::Add,
            polygon: Vec::new(),
            show_survey: false,
            survey_preview: None,
            show_terrain: false,
            auto_read: false,
            ctx_click: None,
            fence_circle_radius: 100.0,
        }
    }

    pub fn on_downloaded(
        &mut self,
        kind: MissionKind,
        rows: Vec<MissionRow>,
        home: Option<GeoPoint>,
    ) {
        self.editor.replace_all(kind, rows);
        if let Some(h) = home {
            self.editor.set_home(h);
        }
        self.editor.dirty = false;
        if kind == MissionKind::Rally {
            self.auto_read = false;
        }
    }

    /// New row at a clicked location for the current list.
    pub fn new_row(&self, lat: f64, lon: f64, s: &Settings) -> MissionRow {
        let mut r = MissionRow::waypoint(lat, lon, s.default_alt);
        r.frame = s.alt_frame;
        match self.kind {
            MissionKind::Mission => {}
            MissionKind::Fence => {
                r.command = 5001;
                r.frame = 0;
                r.alt = 0.0;
            }
            MissionKind::Rally => r.command = 5100,
        }
        r
    }
}

pub fn save_mission(app: &mut MpApp) {
    let e = &app.plan.editor;
    let txt = mission::write_wpl110(e.home(), e.rows(MissionKind::Mission));
    app.files.save(
        FilePurpose::SaveMission,
        "mission.waypoints",
        common::WP_FILTERS,
        txt,
    );
}

pub fn load_mission(app: &mut MpApp) {
    app.files.open(FilePurpose::LoadMission, common::WP_FILTERS);
}

pub fn delete_selected(app: &mut MpApp) {
    if let Some(i) = app.plan.editor.selected {
        let k = app.plan.kind;
        app.plan.editor.delete(k, i);
        if k == MissionKind::Fence {
            app.plan.editor.normalize_fence();
        }
    }
}

pub fn on_file(app: &mut MpApp, r: FileResult) {
    let FileResult::Opened {
        purpose,
        path,
        bytes,
    } = r
    else {
        return;
    };
    let text = match bytes {
        Ok(b) => String::from_utf8_lossy(&b).into_owned(),
        Err(e) => {
            app.toasts
                .error(format!("Could not read {}: {e}", path.display()));
            return;
        }
    };
    let name = path
        .file_name()
        .map(|n| n.to_string_lossy().into_owned())
        .unwrap_or_default();
    let alt = app.settings.default_alt;
    let p = &mut app.plan;
    let result: Result<String, String> = match purpose {
        FilePurpose::LoadMission => mission::parse_wpl110(&text).map(|(home, rows)| {
            let n = rows.len();
            p.editor.replace_all(MissionKind::Mission, rows);
            if let Some(h) = home {
                p.editor.set_home(h);
            }
            p.kind = MissionKind::Mission;
            format!("Loaded {n} waypoints from {name}")
        }),
        FilePurpose::LoadPlan => mission::parse_plan(&text).map(|pf| {
            let n = pf.mission.len();
            p.editor.replace_all(MissionKind::Mission, pf.mission);
            p.editor.replace_all(MissionKind::Fence, pf.fence);
            p.editor.replace_all(MissionKind::Rally, pf.rally);
            if let Some(h) = pf.home {
                p.editor.set_home(h);
            }
            format!("Loaded plan {name} ({n} mission items)")
        }),
        FilePurpose::LoadKml => mission::parse_kml(&text).map(|pts| {
            let rows: Vec<MissionRow> = pts
                .iter()
                .map(|&(la, lo, a)| {
                    MissionRow::waypoint(la, lo, if a > 0.0 { a as f32 } else { alt })
                })
                .collect();
            let n = rows.len();
            for r in rows {
                p.editor.push(MissionKind::Mission, r);
            }
            format!("Imported {n} points from {name}")
        }),
        FilePurpose::LoadPoly => mission::parse_poly(&text).map(|pts| {
            let n = pts.len();
            p.polygon = pts;
            p.draw = DrawMode::Polygon;
            format!("Loaded polygon with {n} points")
        }),
        FilePurpose::LoadFence => mission::parse_poly(&text).map(|pts| {
            let n = pts.len();
            p.editor
                .replace_all(MissionKind::Fence, mission::polygon_to_fence(&pts, true));
            p.kind = MissionKind::Fence;
            format!("Loaded fence with {n} vertices")
        }),
        _ => Ok(String::new()),
    };
    match result {
        Ok(m) if !m.is_empty() => app.toasts.ok(m),
        Ok(_) => {}
        Err(e) => app.toasts.error(format!("{name}: {e}")),
    }
}

pub fn show(ui: &mut Ui, app: &mut MpApp) {
    egui::Panel::top("plan_toolbar").show(ui, |ui| toolbar(ui, app));
    egui::Panel::bottom("plan_table")
        .resizable(true)
        .default_size(250.0)
        .show(ui, |ui| table(ui, app));
    if app.plan.show_terrain {
        egui::Panel::right("plan_terrain")
            .resizable(true)
            .default_size(360.0)
            .show(ui, |ui| terrain_profile(ui, app));
    }
    egui::CentralPanel::no_frame().show(ui, |ui| plan_map(ui, app));
    if app.plan.show_survey {
        survey_window(ui.ctx(), app);
    }
}

fn toolbar(ui: &mut Ui, app: &mut MpApp) {
    ui.horizontal_wrapped(|ui| {
        for k in [MissionKind::Mission, MissionKind::Fence, MissionKind::Rally] {
            if ui
                .selectable_label(app.plan.kind == k, RichText::new(tr(k.label())).strong())
                .clicked()
            {
                app.plan.kind = k;
                app.plan.editor.selected = None;
            }
        }
        ui.separator();
        ui.label(tr("Click:"));
        ui.selectable_value(&mut app.plan.draw, DrawMode::Add, tr("Add item"));
        ui.selectable_value(&mut app.plan.draw, DrawMode::Polygon, tr("Draw polygon"));
        ui.selectable_value(&mut app.plan.draw, DrawMode::Pan, tr("Pan only"));
        ui.separator();
        let k = app.plan.kind;
        if common::action_button(ui, tr("Read"))
            .on_hover_text(tr("Read from vehicle (Ctrl+R)"))
            .clicked()
        {
            app.send(Command::ReadMission(k));
        }
        if common::action_button(ui, tr("Write"))
            .on_hover_text(tr("Write to vehicle"))
            .clicked()
        {
            let rows = app.plan.editor.rows(k).to_vec();
            if rows.is_empty() {
                app.ask(
                    format!("Write empty {}", k.label()),
                    tr("This clears the list on the vehicle. Continue?"),
                    vec![Command::WriteMission { kind: k, rows }],
                );
            } else {
                app.send(Command::WriteMission { kind: k, rows });
            }
        }
        ui.menu_button(tr("📂 File"), |ui| {
            if ui.button(tr("Load WP file (.waypoints)…")).clicked() {
                load_mission(app);
                ui.close();
            }
            if ui.button(tr("Save WP file…")).clicked() {
                save_mission(app);
                ui.close();
            }
            ui.separator();
            if ui.button(tr("Load QGC plan (.plan)…")).clicked() {
                app.files.open(FilePurpose::LoadPlan, common::PLAN_FILTERS);
                ui.close();
            }
            if ui.button(tr("Save QGC plan…")).clicked() {
                let e = &app.plan.editor;
                let txt = mission::write_plan(
                    e.home(),
                    e.rows(MissionKind::Mission),
                    e.rows(MissionKind::Fence),
                    e.rows(MissionKind::Rally),
                    app.settings.planner_speed as f64,
                );
                app.files.save(
                    FilePurpose::SavePlan,
                    "mission.plan",
                    common::PLAN_FILTERS,
                    txt,
                );
                ui.close();
            }
            ui.separator();
            if ui.button(tr("Import KML…")).clicked() {
                app.files.open(FilePurpose::LoadKml, common::KML_FILTERS);
                ui.close();
            }
            if ui.button(tr("Export KML…")).clicked() {
                let e = &app.plan.editor;
                let txt = mission::write_kml("Mission", e.home(), e.rows(MissionKind::Mission));
                app.files.save(
                    FilePurpose::ExportKml,
                    "mission.kml",
                    common::KML_FILTERS,
                    txt,
                );
                ui.close();
            }
            ui.separator();
            if ui.button(tr("Load polygon (.poly)…")).clicked() {
                app.files.open(FilePurpose::LoadPoly, common::POLY_FILTERS);
                ui.close();
            }
            if ui.button(tr("Save polygon…")).clicked() {
                let txt = mission::write_poly(&app.plan.polygon);
                app.files.save(
                    FilePurpose::SavePoly,
                    "polygon.poly",
                    common::POLY_FILTERS,
                    txt,
                );
                ui.close();
            }
            if ui.button(tr("Load fence from .poly…")).clicked() {
                app.files.open(FilePurpose::LoadFence, common::POLY_FILTERS);
                ui.close();
            }
            if ui.button(tr("Save fence as .poly…")).clicked() {
                let (polys, _) = mission::fence_shapes(app.plan.editor.rows(MissionKind::Fence));
                let pts = polys.into_iter().next().map(|p| p.1).unwrap_or_default();
                app.files.save(
                    FilePurpose::SaveFence,
                    "fence.poly",
                    common::POLY_FILTERS,
                    mission::write_poly(&pts),
                );
                ui.close();
            }
        });
        if ui
            .add_enabled(app.plan.editor.can_undo(), egui::Button::new(tr("↶ Undo")))
            .on_hover_text("Ctrl+Z")
            .clicked()
        {
            app.plan.editor.undo();
        }
        if ui
            .add_enabled(app.plan.editor.can_redo(), egui::Button::new(tr("↷ Redo")))
            .on_hover_text("Ctrl+Y")
            .clicked()
        {
            app.plan.editor.redo();
        }
        if ui
            .button(tr("🗑 Clear"))
            .on_hover_text(tr("Clear this list (undo with Ctrl+Z)"))
            .clicked()
        {
            app.plan.editor.clear(k);
            app.toasts
                .info(format!("{} cleared — Ctrl+Z to undo", k.label()));
        }
        if ui.button(tr("⇅ Reverse")).clicked() {
            app.plan.editor.reverse(k);
        }
        if ui.button(tr("▦ Survey (Grid)")).clicked() {
            app.plan.show_survey = true;
        }
        ui.toggle_value(&mut app.plan.show_terrain, tr("⛰ Terrain"));
    });
    ui.horizontal_wrapped(|ui| {
        let s = &mut app.settings;
        ui.label(tr("Default alt"));
        let u = s.units;
        common::unit_drag(
            ui,
            &mut s.default_alt,
            &u,
            Quantity::Altitude,
            0.0..=10_000.0,
        );
        egui::ComboBox::from_id_salt("alt_frame")
            .width(90.0)
            .selected_text(tr(frame_label(s.alt_frame)))
            .show_ui(ui, |ui| {
                for (v, l) in FRAMES {
                    ui.selectable_value(&mut s.alt_frame, v, tr(l));
                }
            });
        let alt = s.default_alt;
        if ui.button(tr("Set all alt")).clicked() {
            app.plan.editor.set_all_alt(MissionKind::Mission, alt);
        }
        ui.label(tr("WP radius"));
        let u = app.settings.units;
        common::unit_drag(
            ui,
            &mut app.settings.wp_radius,
            &u,
            Quantity::Distance,
            0.1..=500.0,
        );
        ui.label(tr("Speed"));
        common::unit_drag(
            ui,
            &mut app.settings.planner_speed,
            &u,
            Quantity::Speed,
            0.5..=100.0,
        );
        ui.separator();
        let e = &app.plan.editor;
        let stats = mission::mission_stats(
            e.rows(MissionKind::Mission),
            e.home(),
            app.settings.planner_speed as f64,
        );
        let u = app.settings.units;
        ui.label(RichText::new(format!("Distance {}", u.long_dist(stats.total_m))).strong());
        ui.label(
            RichText::new(format!(
                "ETA {}",
                crate::units::format_duration(stats.eta_s)
            ))
            .strong(),
        );
        ui.label(format!(
            "Max from home {}",
            u.long_dist(stats.max_from_home_m)
        ));
        let h = e.home();
        ui.label(
            RichText::new(format!(
                "Home {:.6}, {:.6} @ {}",
                h.lat,
                h.lon,
                u.alt(h.alt)
            ))
            .color(MUTED),
        );
        if e.dirty {
            ui.label(RichText::new(tr("● unsaved changes")).color(WARN));
        }
    });
}

fn kind_color(k: MissionKind) -> Color32 {
    match k {
        MissionKind::Mission => Color32::from_rgb(0xF0, 0xF0, 0x40),
        MissionKind::Fence => Color32::from_rgb(0x40, 0xD0, 0x40),
        MissionKind::Rally => Color32::from_rgb(0x90, 0x50, 0xE0),
    }
}

fn plan_map(ui: &mut Ui, app: &mut MpApp) {
    let units = app.settings.units;
    let snap = app.snap.clone();
    let v = &snap.vehicle;
    let home = app.plan.editor.home();
    let center = (home.lat, home.lon);
    let kind = app.plan.kind;
    let rows = app.plan.editor.rows(kind).to_vec();
    let others: Vec<(MissionKind, Vec<MissionRow>)> =
        [MissionKind::Mission, MissionKind::Fence, MissionKind::Rally]
            .into_iter()
            .filter(|k| *k != kind)
            .map(|k| (k, app.plan.editor.rows(k).to_vec()))
            .collect();
    let polygon = app.plan.polygon.clone();
    let selected = app.plan.editor.selected;
    let preview = match &app.plan.survey_preview {
        Some(Ok(p)) if app.plan.show_survey => p.waypoints.clone(),
        _ => vec![],
    };
    let mut drags: Vec<(usize, (f64, f64))> = Vec::new();
    let mut select: Option<usize> = None;
    let mut add_at: Option<(f64, f64)> = None;
    let mut home_drag: Option<(f64, f64)> = None;
    let mut poly_drag: Vec<(usize, (f64, f64))> = Vec::new();
    let mut right_click: Option<(f64, f64)> = None;
    let draw = app.plan.draw;
    let tiles = app.tiles.as_mut();
    let (resp, _) = map::show(ui, tiles, &mut app.plan.map, center, |ui, resp, proj| {
        let p = ui.painter_at(resp.rect);
        // other lists, faint
        for (k, rs) in &others {
            draw_list(&p, proj, *k, rs, None, home, 0.45);
        }
        draw_list(&p, proj, kind, &rows, selected, home, 1.0);
        // polygon being drawn
        let pp: Vec<_> = polygon
            .iter()
            .map(|(a, b)| map::to_screen(proj, *a, *b))
            .collect();
        map::draw_polygon(
            &p,
            &pp,
            Color32::from_rgb(0x30, 0xA0, 0xFF),
            Color32::TRANSPARENT,
        );
        for (i, s) in pp.iter().enumerate() {
            let r = Rect::from_center_size(*s, vec2(14.0, 14.0));
            let resp_m = ui.interact(r, Id::unique(("poly", i)), Sense::drag());
            p.rect_filled(r.shrink(2.0), 2.0, Color32::from_rgb(0x30, 0xA0, 0xFF));
            if resp_m.dragged() {
                if let Some(pos) = resp_m.interact_pointer_pos() {
                    poly_drag.push((i, map::to_latlon(proj, pos)));
                }
            }
        }
        // survey preview
        let sp: Vec<_> = preview
            .iter()
            .map(|(a, b)| map::to_screen(proj, *a, *b))
            .collect();
        map::draw_path(&p, sp, Color32::from_rgb(0xFF, 0x80, 0x00), 1.5);
        // draggable markers for the current list
        for (i, r) in rows.iter().enumerate() {
            if r.lat == 0.0 && r.lon == 0.0 {
                continue;
            }
            let s = map::to_screen(proj, r.lat, r.lon);
            let rect = Rect::from_center_size(s, vec2(22.0, 22.0));
            let m = ui.interact(
                rect,
                Id::unique(("wp", kind as u8, i)),
                Sense::click_and_drag(),
            );
            if m.clicked() || m.drag_started() {
                select = Some(i);
            }
            if m.dragged() {
                if let Some(pos) = m.interact_pointer_pos() {
                    drags.push((i, map::to_latlon(proj, pos)));
                }
            }
            if m.hovered() {
                ui.ctx().set_cursor_icon(egui::CursorIcon::Grab);
            }
        }
        // home marker (draggable)
        let hs = map::to_screen(proj, home.lat, home.lon);
        let hm = ui.interact(
            Rect::from_center_size(hs, vec2(20.0, 20.0)),
            Id::unique("plan_home"),
            Sense::drag(),
        );
        if hm.dragged() {
            if let Some(pos) = hm.interact_pointer_pos() {
                home_drag = Some(map::to_latlon(proj, pos));
            }
        }
        map::draw_home(&p, hs);
        if v.connected {
            map::draw_vehicle(
                &p,
                map::to_screen(proj, v.lat, v.lon),
                v.heading_deg,
                MP_GREEN,
            );
            if app.settings.show_adsb {
                map::draw_adsb(&p, proj, &snap.adsb, v.alt_amsl as f64, &units);
            }
        }
        if resp.clicked() {
            if let Some(pos) = resp.interact_pointer_pos() {
                add_at = Some(map::to_latlon(proj, pos));
            }
        }
        if resp.secondary_clicked() {
            if let Some(pos) = resp.interact_pointer_pos() {
                right_click = Some(map::to_latlon(proj, pos));
            }
        }
        if let Some(pos) = resp.hover_pos() {
            let (la, lo) = map::to_latlon(proj, pos);
            let d = crate::geo::haversine_m(home.lat, home.lon, la, lo);
            p.text(
                resp.rect.left_top() + vec2(8.0, 8.0),
                Align2::LEFT_TOP,
                format!("{la:.7}, {lo:.7}   {} from home", units.long_dist(d)),
                FontId::monospace(11.0),
                Color32::WHITE,
            );
        }
        map::legend(
            ui,
            resp.rect.left_bottom() + vec2(8.0, -70.0),
            &[
                (tr("Mission"), kind_color(MissionKind::Mission)),
                (tr("Fence"), kind_color(MissionKind::Fence)),
                ("Rally", kind_color(MissionKind::Rally)),
                (tr("Polygon"), Color32::from_rgb(0x30, 0xA0, 0xFF)),
            ],
        );
    });
    // apply interactions
    for (i, (lat, lon)) in drags {
        if let Some(mut r) = app.plan.editor.rows(kind).get(i).cloned() {
            r.lat = lat;
            r.lon = lon;
            app.plan.editor.set_row(kind, i, r, &format!("drag{i}"));
        }
    }
    for (i, pt) in poly_drag {
        if let Some(p) = app.plan.polygon.get_mut(i) {
            *p = pt;
        }
    }
    if let Some(i) = select {
        app.plan.editor.selected = Some(i);
    }
    if let Some((lat, lon)) = home_drag {
        let alt = app.backend.terrain_height(lat, lon).unwrap_or(home.alt);
        app.plan.editor.set_home(GeoPoint { lat, lon, alt });
    }
    if let Some((lat, lon)) = add_at {
        match draw {
            DrawMode::Add => {
                let row = app.plan.new_row(lat, lon, &app.settings);
                app.plan.editor.push(kind, row);
                if kind == MissionKind::Fence {
                    app.plan.editor.normalize_fence();
                }
                app.plan.editor.selected = Some(app.plan.editor.rows(kind).len().saturating_sub(1));
            }
            DrawMode::Polygon => app.plan.polygon.push((lat, lon)),
            DrawMode::Pan => {}
        }
    }
    if let Some(c) = right_click {
        app.plan.ctx_click = Some(c);
    }
    resp.context_menu(|ui| plan_context_menu(ui, app));
}

fn draw_list(
    p: &egui::Painter,
    proj: &walkers::Projector,
    kind: MissionKind,
    rows: &[MissionRow],
    selected: Option<usize>,
    home: GeoPoint,
    alpha: f32,
) {
    let col = kind_color(kind).gamma_multiply(alpha);
    match kind {
        MissionKind::Mission => {
            let mut path = vec![map::to_screen(proj, home.lat, home.lon)];
            for (i, r) in rows.iter().enumerate() {
                if mavcmd::is_nav_with_location(r.command) && (r.lat != 0.0 || r.lon != 0.0) {
                    let s = map::to_screen(proj, r.lat, r.lon);
                    path.push(s);
                    map::draw_wp(p, s, &format!("{}", i + 1), col, selected == Some(i));
                    if alpha >= 1.0 && r.command == 16 {
                        // acceptance radius ring
                        let rr = map::m_to_px(proj, r.lat, r.lon, 2.0);
                        if rr > 6.0 {
                            p.circle_stroke(s, rr, Stroke::new(1.0, col.gamma_multiply(0.5)));
                        }
                    }
                }
            }
            map::draw_path(p, path, col, 2.0);
        }
        MissionKind::Fence => {
            let (polys, circles) = mission::fence_shapes(rows);
            for (incl, pts) in polys {
                let sp: Vec<_> = pts
                    .iter()
                    .map(|(a, b)| map::to_screen(proj, *a, *b))
                    .collect();
                map::draw_polygon(
                    p,
                    &sp,
                    if incl { col } else { BAD.gamma_multiply(alpha) },
                    Color32::TRANSPARENT,
                );
            }
            for (incl, la, lo, r) in circles {
                p.circle_stroke(
                    map::to_screen(proj, la, lo),
                    map::m_to_px(proj, la, lo, r as f64),
                    Stroke::new(2.0, if incl { col } else { BAD }),
                );
            }
            for (i, r) in rows.iter().enumerate() {
                let s = map::to_screen(proj, r.lat, r.lon);
                p.circle_filled(s, if selected == Some(i) { 7.0 } else { 5.0 }, col);
            }
        }
        MissionKind::Rally => {
            for (i, r) in rows.iter().enumerate() {
                let s = map::to_screen(proj, r.lat, r.lon);
                map::draw_wp(p, s, "R", col, selected == Some(i));
            }
        }
    }
}

fn plan_context_menu(ui: &mut Ui, app: &mut MpApp) {
    let Some((lat, lon)) = app.plan.ctx_click else {
        ui.label(tr("Right-click on the map"));
        return;
    };
    let kind = app.plan.kind;
    ui.label(RichText::new(format!("{lat:.6}, {lon:.6}")).color(MUTED));
    if ui
        .button(tr("➕ Insert item here (before selected)"))
        .clicked()
    {
        let row = app.plan.new_row(lat, lon, &app.settings);
        let at = app
            .plan
            .editor
            .selected
            .unwrap_or(app.plan.editor.rows(kind).len());
        app.plan.editor.insert(kind, at, row);
        if kind == MissionKind::Fence {
            app.plan.editor.normalize_fence();
        }
        ui.close();
    }
    if ui
        .add_enabled(
            app.plan.editor.selected.is_some(),
            egui::Button::new(tr("✖ Delete selected")),
        )
        .clicked()
    {
        delete_selected(app);
        ui.close();
    }
    if ui.button(tr("🏠 Set home here")).clicked() {
        let alt = app.backend.terrain_height(lat, lon).unwrap_or(0.0);
        app.plan.editor.set_home(GeoPoint { lat, lon, alt });
        ui.close();
    }
    ui.separator();
    if ui.button(tr("⬠ Add polygon point")).clicked() {
        app.plan.polygon.push((lat, lon));
        ui.close();
    }
    if ui
        .add_enabled(
            !app.plan.polygon.is_empty(),
            egui::Button::new(tr("Clear polygon")),
        )
        .clicked()
    {
        app.plan.polygon.clear();
        ui.close();
    }
    if ui
        .add_enabled(
            app.plan.polygon.len() >= 3,
            egui::Button::new(tr("Polygon → inclusion fence")),
        )
        .clicked()
    {
        let rows = mission::polygon_to_fence(&app.plan.polygon, true);
        app.plan.editor.replace_all(MissionKind::Fence, rows);
        app.plan.kind = MissionKind::Fence;
        ui.close();
    }
    if ui
        .add_enabled(
            app.plan.polygon.len() >= 3,
            egui::Button::new(tr("Polygon → exclusion fence")),
        )
        .clicked()
    {
        let mut rows = app.plan.editor.rows(MissionKind::Fence).to_vec();
        rows.extend(mission::polygon_to_fence(&app.plan.polygon, false));
        app.plan.editor.replace_all(MissionKind::Fence, rows);
        app.plan.kind = MissionKind::Fence;
        ui.close();
    }
    if ui
        .add_enabled(
            app.plan.polygon.len() >= 3,
            egui::Button::new(tr("Survey (Grid) from polygon…")),
        )
        .clicked()
    {
        app.plan.show_survey = true;
        ui.close();
    }
    ui.separator();
    ui.horizontal(|ui| {
        let u = app.settings.units;
        common::unit_drag(
            ui,
            &mut app.plan.fence_circle_radius,
            &u,
            Quantity::Distance,
            5.0..=10_000.0,
        );
        if ui.button(tr("Circle fence here")).clicked() {
            let mut r = MissionRow::waypoint(lat, lon, 0.0);
            r.command = 5003;
            r.frame = 0;
            r.p1 = app.plan.fence_circle_radius;
            app.plan.editor.push(MissionKind::Fence, r);
            ui.close();
        }
    });
    if ui.button(tr("Rally point here")).clicked() {
        let mut r = MissionRow::waypoint(lat, lon, app.settings.default_alt);
        r.command = 5100;
        app.plan.editor.push(MissionKind::Rally, r);
        ui.close();
    }
}

fn table(ui: &mut Ui, app: &mut MpApp) {
    let kind = app.plan.kind;
    let fam = CmdFamily::from(app.snap.vehicle.vehicle_type);
    let rows = app.plan.editor.rows(kind).to_vec();
    let home = app.plan.editor.home();
    let stats = mission::mission_stats(&rows, home, app.settings.planner_speed as f64);
    let sel = app.plan.editor.selected;
    let header_labels = sel
        .and_then(|i| rows.get(i))
        .map(|r| mavcmd::labels(fam, r.command))
        .unwrap_or_else(|| mavcmd::labels(fam, 16));
    let cmd_choices: Vec<(u16, String)> = match kind {
        MissionKind::Mission => mavcmd::table()
            .commands(fam)
            .iter()
            .map(|c| (c.id, c.name.clone()))
            .collect(),
        MissionKind::Fence => [5001u16, 5002, 5003, 5004, 5000]
            .iter()
            .map(|c| (*c, mavcmd::cmd_name(*c)))
            .collect(),
        MissionKind::Rally => vec![(5100, mavcmd::cmd_name(5100))],
    };
    let u = app.settings.units;
    let mut action: Option<(&'static str, usize)> = None;
    let mut edits: Vec<(usize, MissionRow)> = Vec::new();
    ui.horizontal(|ui| {
        ui.label(RichText::new(format!("{} items: {}", kind.label(), rows.len())).strong());
        if let Some(i) = sel {
            ui.label(RichText::new(format!("selected #{}", i + 1)).color(MP_GREEN));
        }
        if ui.button(tr("Add below")).clicked() {
            let at = sel.map(|i| i + 1).unwrap_or(rows.len());
            let base = sel
                .and_then(|i| rows.get(i))
                .cloned()
                .unwrap_or_else(|| app.plan.new_row(home.lat, home.lon, &app.settings));
            app.plan.editor.insert(kind, at, base);
            app.plan.editor.selected = Some(at);
        }
    });
    egui::ScrollArea::both()
        .id_salt("wp_table")
        .auto_shrink([false, false])
        .show(ui, |ui| {
            egui::Grid::new(("wp_grid", kind as u8))
                .striped(true)
                .min_col_width(20.0)
                .show(ui, |ui| {
                    for h in [
                        "#",
                        tr("Command"),
                        &header_labels[0],
                        &header_labels[1],
                        &header_labels[2],
                        &header_labels[3],
                        "Lat",
                        "Long",
                        "Alt",
                        tr("Frame"),
                        "",
                        "",
                        "",
                        tr("Grad %"),
                        tr("Angle"),
                        "Dist",
                        "AZ",
                    ] {
                        ui.label(
                            RichText::new(if h.is_empty() { " " } else { h })
                                .strong()
                                .color(MP_GREEN),
                        );
                    }
                    ui.end_row();
                    for (i, r) in rows.iter().enumerate() {
                        let mut row = r.clone();
                        let labels = mavcmd::labels(fam, r.command);
                        let is_sel = sel == Some(i);
                        if ui.selectable_label(is_sel, format!("{}", i + 1)).clicked() {
                            app.plan.editor.selected = Some(i);
                        }
                        egui::ComboBox::from_id_salt(("cmd", kind as u8, i))
                            .width(150.0)
                            .selected_text(mavcmd::cmd_name(row.command))
                            .show_ui(ui, |ui| {
                                for (id, name) in &cmd_choices {
                                    ui.selectable_value(&mut row.command, *id, name);
                                }
                            });
                        for (k, val) in [&mut row.p1, &mut row.p2, &mut row.p3, &mut row.p4]
                            .into_iter()
                            .enumerate()
                        {
                            let lbl = &labels[k];
                            let enabled = !lbl.is_empty() || *val != 0.0;
                            let dv = egui::DragValue::new(val).speed(0.1).max_decimals(3);
                            let resp = ui.add_enabled(enabled, dv);
                            if !lbl.is_empty() {
                                resp.on_hover_text(lbl.as_str());
                            }
                        }
                        ui.add(
                            egui::DragValue::new(&mut row.lat)
                                .speed(0.00001)
                                .max_decimals(7)
                                .min_decimals(7),
                        );
                        ui.add(
                            egui::DragValue::new(&mut row.lon)
                                .speed(0.00001)
                                .max_decimals(7)
                                .min_decimals(7),
                        );
                        let mut alt_disp = u.altitude.from_m(row.alt as f64);
                        if ui
                            .add(
                                egui::DragValue::new(&mut alt_disp)
                                    .speed(0.5)
                                    .max_decimals(1)
                                    .suffix(u.distance.suffix()),
                            )
                            .changed()
                        {
                            row.alt = u.altitude.to_m(alt_disp) as f32;
                        }
                        egui::ComboBox::from_id_salt(("frame", kind as u8, i))
                            .width(80.0)
                            .selected_text(tr(frame_label(row.frame)))
                            .show_ui(ui, |ui| {
                                for (fv, fl) in FRAMES {
                                    ui.selectable_value(&mut row.frame, fv, tr(fl));
                                }
                            });
                        if ui.small_button("✖").on_hover_text(tr("Delete")).clicked() {
                            action = Some(("del", i));
                        }
                        if ui.small_button("▲").on_hover_text(tr("Move up")).clicked() {
                            action = Some(("up", i));
                        }
                        if ui
                            .small_button("▼")
                            .on_hover_text(tr("Move down"))
                            .clicked()
                        {
                            action = Some(("down", i));
                        }
                        let leg = stats.legs.get(i).cloned().unwrap_or_default();
                        ui.label(format!("{:.1}", leg.gradient_pct));
                        ui.label(format!("{:.1}", leg.angle_deg));
                        ui.label(u.dist(leg.dist_m));
                        ui.label(format!("{:.0}", leg.azimuth_deg));
                        ui.end_row();
                        if row != *r {
                            edits.push((i, row));
                        }
                    }
                });
        });
    for (i, row) in edits {
        app.plan.editor.set_row(kind, i, row, &format!("cell{i}"));
        app.plan.editor.selected = Some(i);
    }
    match action {
        Some(("del", i)) => {
            app.plan.editor.delete(kind, i);
        }
        Some(("up", i)) if app.plan.editor.move_up(kind, i) => {
            app.plan.editor.selected = Some(i - 1);
        }
        Some(("down", i)) if app.plan.editor.move_down(kind, i) => {
            app.plan.editor.selected = Some(i + 1);
        }
        _ => {}
    }
    if kind == MissionKind::Fence && action.is_some() {
        app.plan.editor.normalize_fence();
    }
}

/// Altitude profile along the mission plus sampled terrain.
pub fn profile_points(app: &MpApp) -> (Vec<[f64; 2]>, Vec<[f64; 2]>) {
    let e = &app.plan.editor;
    let home = e.home();
    let mut path = vec![[0.0, home.alt]];
    let mut terrain = Vec::new();
    let (mut plat, mut plon) = (home.lat, home.lon);
    let mut dist = 0.0;
    for r in e.rows(MissionKind::Mission) {
        if !mavcmd::is_nav_with_location(r.command) || (r.lat == 0.0 && r.lon == 0.0) {
            continue;
        }
        let leg = crate::geo::haversine_m(plat, plon, r.lat, r.lon);
        let steps = ((leg / 10.0).ceil() as usize).clamp(1, 200);
        for s in 0..=steps {
            let f = s as f64 / steps as f64;
            let la = plat + (r.lat - plat) * f;
            let lo = plon + (r.lon - plon) * f;
            if let Some(h) = app.backend.terrain_height(la, lo) {
                terrain.push([dist + leg * f, h]);
            }
        }
        dist += leg;
        let amsl = match r.frame {
            0 => r.alt as f64,
            10 => app.backend.terrain_height(r.lat, r.lon).unwrap_or(home.alt) + r.alt as f64,
            _ => home.alt + r.alt as f64,
        };
        path.push([dist, amsl]);
        plat = r.lat;
        plon = r.lon;
    }
    (path, terrain)
}

fn terrain_profile(ui: &mut Ui, app: &mut MpApp) {
    common::section(ui, tr("Terrain profile"));
    let (path, terrain) = profile_points(app);
    let clearance = path
        .iter()
        .skip(1)
        .filter_map(|p| {
            terrain
                .iter()
                .min_by(|a, b| (a[0] - p[0]).abs().total_cmp(&(b[0] - p[0]).abs()))
                .map(|t| p[1] - t[1])
        })
        .fold(f64::INFINITY, f64::min);
    if clearance.is_finite() {
        let col = if clearance < 10.0 {
            BAD
        } else if clearance < 30.0 {
            WARN
        } else {
            OK
        };
        ui.label(
            RichText::new(format!(
                "Minimum clearance at waypoints: {}",
                app.settings.units.fmt(Quantity::Altitude, clearance, 0)
            ))
            .color(col),
        );
    }
    egui_plot::Plot::new("terrain_plot")
        .legend(egui_plot::Legend::default())
        .x_axis_label("distance (m)")
        .y_axis_label("alt AMSL (m)")
        .show(ui, |pu| {
            pu.line(
                egui_plot::Line::new("terrain", terrain)
                    .color(Color32::from_rgb(0x8B, 0x5A, 0x2B))
                    .width(2.0),
            );
            pu.line(
                egui_plot::Line::new("path", path)
                    .color(Color32::from_rgb(0xF0, 0xF0, 0x40))
                    .width(2.0),
            );
        });
}

fn survey_window(ctx: &egui::Context, app: &mut MpApp) {
    let mut open = true;
    let poly = app.plan.polygon.clone();
    egui::Window::new("Survey (Grid)").open(&mut open).default_width(360.0).show(ctx, |ui| {
        let u = app.settings.units;
        let c = &mut app.settings.survey;
        if poly.len() < 3 {
            ui.label(RichText::new(tr("Draw a polygon first: choose “Draw polygon” and click at least 3 points on the map.")).color(WARN));
        }
        egui::Grid::new("survey_cfg").num_columns(2).show(ui, |ui| {
            ui.label(tr("Altitude"));
            common::unit_drag64(ui, &mut c.alt_m, &u, Quantity::Altitude, 5.0..=1000.0);
            ui.end_row();
            ui.label(tr("Angle"));
            ui.add(egui::DragValue::new(&mut c.angle_deg).range(0.0..=359.0).suffix("°"));
            ui.end_row();
            ui.label(tr("Overlap"));
            ui.add(egui::Slider::new(&mut c.overlap_pct, 0.0..=95.0).suffix("%"));
            ui.end_row();
            ui.label(tr("Sidelap"));
            ui.add(egui::Slider::new(&mut c.sidelap_pct, 0.0..=95.0).suffix("%"));
            ui.end_row();
            ui.label(tr("Sensor W×H"));
            ui.horizontal(|ui| {
                ui.add(egui::DragValue::new(&mut c.sensor_w_mm).range(1.0..=100.0).suffix(" mm"));
                ui.add(egui::DragValue::new(&mut c.sensor_h_mm).range(1.0..=100.0).suffix(" mm"));
            });
            ui.end_row();
            ui.label(tr("Focal length"));
            ui.add(egui::DragValue::new(&mut c.focal_mm).range(1.0..=200.0).suffix(" mm"));
            ui.end_row();
            ui.label(tr("Spacing override"));
            let mut ov = c.spacing_override_m.is_some();
            ui.horizontal(|ui| {
                ui.checkbox(&mut ov, "");
                let mut v = c.spacing_override_m.unwrap_or(30.0);
                ui.add_enabled_ui(ov, |ui| common::unit_drag64(ui, &mut v, &u, Quantity::Distance, 0.5..=1000.0));
                c.spacing_override_m = ov.then_some(v);
            });
            ui.end_row();
            ui.label(tr("Overshoot"));
            common::unit_drag64(ui, &mut c.overshoot_m, &u, Quantity::Distance, 0.0..=200.0);
            ui.end_row();
            ui.label(tr("Camera trigger"));
            ui.checkbox(&mut c.add_camera_trigger, "DO_SET_CAM_TRIGG_DIST");
            ui.end_row();
        });
        let res = mission::survey_grid(&poly, c);
        match &res {
            Ok(p) => {
                ui.separator();
                ui.label(format!("Area {}   Lines {}   Spacing {}", u.area(p.area_m2), p.lines, u.dist(p.spacing_m)));
                ui.label(format!("Path {}   Photos ≈{}   Trigger every {}   GSD ≈{:.2} cm/px", u.long_dist(p.length_m), p.est_photos, u.dist(p.trigger_dist_m), p.gsd_cm));
                ui.label(format!("Flight time ≈ {}", crate::units::format_duration(p.length_m / app.settings.planner_speed.max(0.1) as f64)));
            }
            Err(e) => {
                ui.label(RichText::new(e).color(BAD));
            }
        }
        let ok = res.is_ok();
        app.plan.survey_preview = Some(res);
        ui.horizontal(|ui| {
            if ui.add_enabled(ok, egui::Button::new(RichText::new(tr("Accept")).strong())).clicked() {
                if let Some(Ok(p)) = &app.plan.survey_preview {
                    let rows = mission::survey_rows(p, &app.settings.survey);
                    let mut all = app.plan.editor.rows(MissionKind::Mission).to_vec();
                    if all.is_empty() {
                        let mut to = MissionRow::waypoint(0.0, 0.0, app.settings.survey.alt_m as f32);
                        to.command = 22;
                        all.push(to);
                    }
                    all.extend(rows);
                    app.plan.editor.replace_all(MissionKind::Mission, all);
                    app.plan.kind = MissionKind::Mission;
                    app.plan.show_survey = false;
                    app.toasts.ok(tr("Survey added to mission"));
                }
            }
            if ui.button(tr("Cancel")).clicked() {
                app.plan.show_survey = false;
            }
        });
    });
    if !open {
        app.plan.show_survey = false;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn new_row_per_kind() {
        let s = Settings::default();
        let mut p = PlanState::new(&s);
        assert_eq!(p.new_row(1.0, 2.0, &s).command, 16);
        assert_eq!(p.new_row(1.0, 2.0, &s).alt, s.default_alt);
        p.kind = MissionKind::Fence;
        assert_eq!(p.new_row(1.0, 2.0, &s).command, 5001);
        p.kind = MissionKind::Rally;
        assert_eq!(p.new_row(1.0, 2.0, &s).command, 5100);
    }

    #[test]
    fn downloaded_replaces_and_clears_dirty() {
        let s = Settings::default();
        let mut p = PlanState::new(&s);
        p.editor
            .push(MissionKind::Mission, MissionRow::waypoint(1.0, 1.0, 1.0));
        assert!(p.editor.dirty);
        p.auto_read = true;
        p.on_downloaded(
            MissionKind::Mission,
            vec![],
            Some(GeoPoint {
                lat: 3.0,
                lon: 4.0,
                alt: 5.0,
            }),
        );
        assert!(!p.editor.dirty);
        assert!(p.editor.rows(MissionKind::Mission).is_empty());
        assert_eq!(p.editor.home().lat, 3.0);
        p.on_downloaded(MissionKind::Rally, vec![], None);
        assert!(!p.auto_read);
    }

    #[test]
    fn frame_labels() {
        assert_eq!(frame_label(3), "Relative");
        assert_eq!(frame_label(99), "Other");
    }
}
