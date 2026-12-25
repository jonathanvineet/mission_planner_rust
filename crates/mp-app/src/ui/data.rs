//! DATA screen (Mission Planner "Flight Data"): HUD, map, and the lower tab strip.

use super::common::{self, BAD, FilePurpose, FileResult, MP_GREEN, MUTED, OK, WARN};
use super::{hud, map};
use crate::app::MpApp;
use crate::backend::{Command, MissionKind, VehicleSnapshot};
use crate::i18n::tr;
use crate::mavcmd;
use crate::mission;
use egui::{Align2, Color32, FontId, RichText, Sense, Stroke, Ui, pos2, vec2};
use std::collections::VecDeque;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LowerTab {
    Quick,
    Actions,
    Gauges,
    Status,
    Servo,
    TLogs,
    Messages,
    Scripts,
}

impl LowerTab {
    pub const ALL: [LowerTab; 8] = [
        LowerTab::Quick,
        LowerTab::Actions,
        LowerTab::Gauges,
        LowerTab::Status,
        LowerTab::Servo,
        LowerTab::TLogs,
        LowerTab::Messages,
        LowerTab::Scripts,
    ];
    pub fn label(self) -> &'static str {
        match self {
            LowerTab::Quick => tr("Quick"),
            LowerTab::Actions => tr("Actions"),
            LowerTab::Gauges => tr("Gauges"),
            LowerTab::Status => tr("Status"),
            LowerTab::Servo => tr("Servo/Relay"),
            LowerTab::TLogs => tr("Telemetry Logs"),
            LowerTab::Messages => tr("Messages"),
            LowerTab::Scripts => tr("Scripts"),
        }
    }
}

pub struct DataState {
    pub map: map::MapView,
    pub trail: VecDeque<(f64, f64)>,
    pub lower: LowerTab,
    pub quick_edit: bool,
    pub mode_sel: String,
    pub wp_sel: u16,
    pub alt_sel: f32,
    pub speed_sel: f32,
    pub takeoff_alt: f32,
    pub force_arm: bool,
    pub msg_filter: String,
    pub tlog_speed: f32,
    pub ctx_click: Option<(f64, f64)>,
    pub status_filter: String,
}

impl Default for DataState {
    fn default() -> Self {
        DataState {
            map: map::MapView::default(),
            trail: VecDeque::new(),
            lower: LowerTab::Quick,
            quick_edit: false,
            mode_sel: "Loiter".into(),
            wp_sel: 1,
            alt_sel: 50.0,
            speed_sel: 8.0,
            takeoff_alt: 10.0,
            force_arm: false,
            msg_filter: String::new(),
            tlog_speed: 1.0,
            ctx_click: None,
            status_filter: String::new(),
        }
    }
}

impl DataState {
    /// Append to the trail if the vehicle moved more than ~0.5 m.
    pub fn record_trail(&mut self, lat: f64, lon: f64, max: usize) {
        if lat == 0.0 && lon == 0.0 {
            return;
        }
        if let Some(&(plat, plon)) = self.trail.back() {
            if crate::geo::haversine_m(plat, plon, lat, lon) < 0.5 {
                return;
            }
        }
        self.trail.push_back((lat, lon));
        while self.trail.len() > max.max(2) {
            self.trail.pop_front();
        }
    }
}

pub fn on_file(app: &mut MpApp, r: FileResult) {
    if let FileResult::Picked {
        purpose: FilePurpose::PlayTlog,
        path,
    } = r
    {
        let speed = app.data.tlog_speed;
        app.send(Command::PlayTlog {
            path: path.display().to_string(),
            speed,
        });
    }
}

pub fn show(ui: &mut Ui, app: &mut MpApp) {
    let snap = app.snap.clone();
    let v = &snap.vehicle;
    if v.connected && app.settings.show_trail {
        let n = app.settings.trail_len;
        app.data.record_trail(v.lat, v.lon, n);
    }
    egui::Panel::left("data_left")
        .resizable(true)
        .default_size(440.0)
        .show(ui, |ui| {
            hud::show(
                ui,
                v,
                &app.settings.units,
                app.settings.hud_show_badges,
                snap.time_s,
            );
            ui.add_space(4.0);
            ui.horizontal_wrapped(|ui| {
                for t in LowerTab::ALL {
                    ui.selectable_value(&mut app.data.lower, t, t.label());
                }
            });
            ui.separator();
            egui::ScrollArea::vertical()
                .id_salt("lower_scroll")
                .show(ui, |ui| match app.data.lower {
                    LowerTab::Quick => quick(ui, app, v),
                    LowerTab::Actions => actions(ui, app, v),
                    LowerTab::Gauges => gauges(ui, app, v),
                    LowerTab::Status => status(ui, app, v),
                    LowerTab::Servo => servo(ui, app, v),
                    LowerTab::TLogs => tlogs(ui, app),
                    LowerTab::Messages => messages(ui, app),
                    LowerTab::Scripts => scripts(ui, app),
                });
        });
    egui::CentralPanel::no_frame().show(ui, |ui| flight_map(ui, app));
}

fn flight_map(ui: &mut Ui, app: &mut MpApp) {
    let snap = app.snap.clone();
    let v = &snap.vehicle;
    let center = if v.connected {
        (v.lat, v.lon)
    } else {
        (app.plan.editor.home().lat, app.plan.editor.home().lon)
    };
    let center = if center == (0.0, 0.0) {
        (
            crate::backend::demo::HOME_LAT,
            crate::backend::demo::HOME_LON,
        )
    } else {
        center
    };
    let mission_rows = app.plan.editor.rows(MissionKind::Mission).to_vec();
    let fence_rows = app.plan.editor.rows(MissionKind::Fence).to_vec();
    let rally_rows = app.plan.editor.rows(MissionKind::Rally).to_vec();
    let trail: Vec<(f64, f64)> = app.data.trail.iter().copied().collect();
    let home = v.home;
    let mut clicked: Option<(f64, f64)> = None;
    let tiles = app.tiles.as_mut();
    let (resp, _) = map::show(ui, tiles, &mut app.data.map, center, |ui, resp, proj| {
        let p = ui.painter_at(resp.rect);
        // fence
        let (polys, circles) = mission::fence_shapes(&fence_rows);
        for (incl, pts) in polys {
            let sp: Vec<_> = pts
                .iter()
                .map(|(a, b)| map::to_screen(proj, *a, *b))
                .collect();
            map::draw_polygon(
                &p,
                &sp,
                if incl {
                    Color32::from_rgb(0x30, 0xD0, 0x30)
                } else {
                    BAD
                },
                Color32::TRANSPARENT,
            );
        }
        for (incl, lat, lon, r) in circles {
            let c = map::to_screen(proj, lat, lon);
            p.circle_stroke(
                c,
                map::m_to_px(proj, lat, lon, r as f64),
                Stroke::new(2.0, if incl { OK } else { BAD }),
            );
        }
        // mission path
        let mut path = Vec::new();
        if let Some(h) = home {
            path.push(map::to_screen(proj, h.lat, h.lon));
        }
        for (i, r) in mission_rows.iter().enumerate() {
            if mavcmd::is_nav_with_location(r.command) && (r.lat != 0.0 || r.lon != 0.0) {
                let s = map::to_screen(proj, r.lat, r.lon);
                path.push(s);
                let col = if (i + 1) as u16 == v.wp_index {
                    Color32::from_rgb(255, 0, 255)
                } else {
                    Color32::from_rgb(0xF0, 0xF0, 0x40)
                };
                map::draw_wp(&p, s, &format!("{}", i + 1), col, false);
            }
        }
        map::draw_path(
            &p,
            path,
            Color32::from_rgb(0xF0, 0xF0, 0x40).gamma_multiply(0.8),
            2.0,
        );
        for r in &rally_rows {
            let s = map::to_screen(proj, r.lat, r.lon);
            p.circle_filled(s, 7.0, Color32::from_rgb(0x90, 0x50, 0xE0));
            p.text(
                s,
                Align2::CENTER_CENTER,
                "R",
                FontId::proportional(10.0),
                Color32::WHITE,
            );
        }
        // trail
        let tp: Vec<_> = trail
            .iter()
            .map(|(a, b)| map::to_screen(proj, *a, *b))
            .collect();
        map::draw_path(
            &p,
            tp,
            Color32::from_rgb(0xFF, 0x40, 0x40).gamma_multiply(0.8),
            2.0,
        );
        if let Some(h) = home {
            map::draw_home(&p, map::to_screen(proj, h.lat, h.lon));
        }
        if v.connected {
            let vp = map::to_screen(proj, v.lat, v.lon);
            // line to current target
            if v.wp_dist > 0.5 {
                let a = v.target_bearing_deg.to_radians();
                let len = map::m_to_px(proj, v.lat, v.lon, v.wp_dist as f64);
                p.line_segment(
                    [vp, vp + vec2(a.sin(), -a.cos()) * len],
                    Stroke::new(1.0, Color32::from_rgb(255, 120, 0)),
                );
            }
            map::draw_vehicle(&p, vp, v.heading_deg, MP_GREEN);
            if app.settings.show_adsb {
                map::draw_adsb(&p, proj, &snap.adsb, v.alt_amsl as f64, &app.settings.units);
            }
        }
        if resp.secondary_clicked() {
            if let Some(pos) = resp.interact_pointer_pos() {
                clicked = Some(map::to_latlon(proj, pos));
            }
        }
        if let Some(pos) = resp.hover_pos() {
            let (la, lo) = map::to_latlon(proj, pos);
            p.text(
                resp.rect.left_top() + vec2(8.0, 8.0),
                Align2::LEFT_TOP,
                format!("{la:.7}, {lo:.7}"),
                FontId::monospace(11.0),
                Color32::WHITE,
            );
        }
    });
    if let Some(c) = clicked {
        app.data.ctx_click = Some(c);
    }
    let alt = app.data.alt_sel;
    resp.context_menu(|ui| {
        let Some((lat, lon)) = app.data.ctx_click else {
            ui.label(tr("Right-click on the map"));
            return;
        };
        ui.label(RichText::new(format!("{lat:.6}, {lon:.6}")).color(MUTED));
        if ui
            .button(format!(
                "✈ Fly to here ({})",
                app.settings
                    .units
                    .fmt(crate::units::Quantity::Altitude, alt as f64, 0)
            ))
            .clicked()
        {
            app.send(Command::FlyTo { lat, lon, alt });
            ui.close();
        }
        if ui.button(tr("🏠 Set home here")).clicked() {
            let h = app.backend.terrain_height(lat, lon).unwrap_or(0.0);
            app.ask(
                tr("Set home"),
                format!(
                    "Set home to {lat:.6}, {lon:.6} (alt {} AMSL)?",
                    app.settings
                        .units
                        .fmt(crate::units::Quantity::Altitude, h, 0)
                ),
                vec![Command::SetHome { lat, lon, alt: h }],
            );
            ui.close();
        }
        if ui.button(tr("📍 Center map here")).clicked() {
            app.data.map.follow = false;
            app.data.map.memory.center_at(walkers::lat_lon(lat, lon));
            ui.close();
        }
        if ui.button(tr("🧹 Clear trail")).clicked() {
            app.data.trail.clear();
            ui.close();
        }
    });
}

fn quick(ui: &mut Ui, app: &mut MpApp, v: &VehicleSnapshot) {
    ui.horizontal(|ui| {
        ui.checkbox(&mut app.data.quick_edit, tr("Choose fields"));
        if app.data.quick_edit && ui.small_button(tr("+ add")).clicked() {
            app.settings.quick_fields.push("alt".into());
        }
    });
    let mut values = v.named_values();
    values.extend(app.snap.quick.named_values());
    let names: Vec<&'static str> = values.iter().map(|n| n.name).collect();
    let cols = 2;
    let mut remove = None;
    egui::Grid::new("quick")
        .num_columns(cols)
        .spacing(vec2(8.0, 8.0))
        .show(ui, |ui| {
            for (i, f) in app.settings.quick_fields.iter_mut().enumerate() {
                ui.vertical(|ui| {
                    ui.set_min_width(190.0);
                    if app.data.quick_edit {
                        ui.horizontal(|ui| {
                            egui::ComboBox::from_id_salt(("qf", i))
                                .selected_text(f.as_str())
                                .show_ui(ui, |ui| {
                                    for n in &names {
                                        ui.selectable_value(f, (*n).to_owned(), *n);
                                    }
                                });
                            if ui.small_button("✕").clicked() {
                                remove = Some(i);
                            }
                        });
                    } else {
                        ui.label(RichText::new(f.as_str()).color(MUTED));
                    }
                    let (val, unit) = match values.iter().find(|n| n.name == f.as_str()) {
                        Some(n) => quick_value(app.settings.units, n.name, n.value, n.unit),
                        None => ("--".into(), ""),
                    };
                    ui.label(RichText::new(val).size(30.0).strong().color(MP_GREEN));
                    ui.label(RichText::new(unit).color(MUTED));
                });
                if i % cols == cols - 1 {
                    ui.end_row();
                }
            }
        });
    if let Some(i) = remove {
        app.settings.quick_fields.remove(i);
    }
}

/// Convert a named SI value to the configured display units.
pub fn quick_value(
    units: crate::units::Units,
    name: &str,
    value: f64,
    unit: &'static str,
) -> (String, &'static str) {
    match unit {
        "m" if name.contains("alt") || name == "rangefinder" => (
            format!("{:.2}", units.altitude.from_m(value)),
            units.altitude.suffix(),
        ),
        "m" => (
            format!("{:.2}", units.distance.from_m(value)),
            units.distance.suffix(),
        ),
        "m/s" => (
            format!("{:.2}", units.speed.from_mps(value)),
            units.speed.suffix(),
        ),
        "s" if name.contains("time") => (crate::units::format_duration(value), ""),
        _ if name == "lat" || name == "lng" => (format!("{value:.7}"), unit),
        _ => (format!("{value:.2}"), unit),
    }
}

fn actions(ui: &mut Ui, app: &mut MpApp, v: &VehicleSnapshot) {
    let modes: Vec<&str> = v.vehicle_type.modes().to_vec();
    egui::Grid::new("actions")
        .num_columns(2)
        .spacing(vec2(8.0, 6.0))
        .show(ui, |ui| {
            egui::ComboBox::from_id_salt("mode_sel")
                .width(150.0)
                .selected_text(app.data.mode_sel.clone())
                .show_ui(ui, |ui| {
                    for m in &modes {
                        ui.selectable_value(&mut app.data.mode_sel, (*m).to_owned(), *m);
                    }
                });
            if common::action_button(ui, tr("Set Mode")).clicked() {
                app.send(Command::SetMode(app.data.mode_sel.clone()));
            }
            ui.end_row();

            let max_wp = v.mission_count.max(1);
            ui.add(
                egui::DragValue::new(&mut app.data.wp_sel)
                    .range(0..=max_wp)
                    .prefix("WP "),
            );
            if common::action_button(ui, tr("Set WP")).clicked() {
                app.send(Command::SetCurrentWaypoint(app.data.wp_sel));
            }
            ui.end_row();

            let u = app.settings.units;
            common::unit_drag(
                ui,
                &mut app.data.alt_sel,
                &u,
                crate::units::Quantity::Altitude,
                0.0..=5000.0,
            );
            if common::action_button(ui, tr("Change Alt")).clicked() {
                app.send(Command::ChangeAltitude(app.data.alt_sel));
            }
            ui.end_row();

            common::unit_drag(
                ui,
                &mut app.data.speed_sel,
                &u,
                crate::units::Quantity::Speed,
                0.5..=40.0,
            );
            if common::action_button(ui, tr("Change Speed")).clicked() {
                app.send(Command::ChangeSpeed(app.data.speed_sel));
            }
            ui.end_row();

            common::unit_drag(
                ui,
                &mut app.data.takeoff_alt,
                &u,
                crate::units::Quantity::Altitude,
                1.0..=500.0,
            );
            if common::action_button(ui, tr("Takeoff")).clicked() {
                app.send(Command::Takeoff {
                    alt: app.data.takeoff_alt,
                });
            }
            ui.end_row();
        });
    ui.add_space(6.0);
    ui.horizontal_wrapped(|ui| {
        for (label, cmd) in [
            ("Auto", Command::SetMode("Auto".into())),
            ("Loiter", Command::SetMode("Loiter".into())),
            ("RTL", Command::ReturnToLaunch),
            (tr("Land"), Command::Land),
            (tr("Restart Mission"), Command::RestartMission),
        ] {
            if common::action_button(ui, label).clicked() {
                app.send(cmd);
            }
        }
    });
    ui.add_space(6.0);
    ui.horizontal_wrapped(|ui| {
        ui.checkbox(&mut app.data.force_arm, "force");
        let force = app.data.force_arm;
        if ui
            .add(
                egui::Button::new(RichText::new(tr("ARM")).strong().color(Color32::BLACK))
                    .fill(BAD),
            )
            .clicked()
        {
            app.ask(
                tr("Arm motors"),
                tr("Arm the vehicle? Props will spin."),
                vec![Command::Arm { arm: true, force }],
            );
        }
        if ui
            .add(
                egui::Button::new(RichText::new(tr("DISARM")).strong().color(Color32::BLACK))
                    .fill(OK),
            )
            .clicked()
        {
            if v.alt_rel > 1.0 {
                app.ask(
                    tr("Disarm in flight"),
                    "The vehicle appears to be flying. Disarming will make it fall. Continue?",
                    vec![Command::Arm {
                        arm: false,
                        force: true,
                    }],
                );
            } else {
                app.send(Command::Arm { arm: false, force });
            }
        }
        if common::action_button(ui, tr("Set Home Here"))
            .on_hover_text(tr("Set home to the vehicle's current position"))
            .clicked()
        {
            app.ask(
                tr("Set home"),
                tr("Set home to the vehicle's current location?"),
                vec![Command::SetHomeHere],
            );
        }
        if ui.button(tr("Reboot")).clicked() {
            app.ask(
                tr("Reboot autopilot"),
                "Reboot the flight controller? The link will drop briefly.",
                vec![Command::Reboot],
            );
        }
    });
}

fn gauges(ui: &mut Ui, app: &mut MpApp, v: &VehicleSnapshot) {
    let u = app.settings.units;
    let w = (ui.available_width() / 2.0 - 8.0).clamp(120.0, 220.0);
    ui.horizontal(|ui| {
        gauge(
            ui,
            w,
            tr("Speed"),
            u.speed.suffix(),
            u.speed.from_mps(v.groundspeed as f64) as f32,
            0.0,
            u.speed.from_mps(25.0) as f32,
        );
        gauge(
            ui,
            w,
            tr("Altitude"),
            u.distance.suffix(),
            u.distance.from_m(v.alt_rel as f64) as f32,
            0.0,
            u.distance.from_m(150.0) as f32,
        );
    });
    ui.horizontal(|ui| {
        gauge(ui, w, tr("Vertical speed"), "m/s", v.climb_rate, -5.0, 5.0);
        gauge(ui, w, tr("Battery"), "V", v.battery.voltage, 12.0, 17.0);
    });
}

fn gauge(ui: &mut Ui, size: f32, title: &str, unit: &str, value: f32, min: f32, max: f32) {
    let (rect, _) = ui.allocate_exact_size(vec2(size, size * 0.8), Sense::hover());
    let p = ui.painter_at(rect);
    let c = pos2(rect.center().x, rect.top() + size * 0.5);
    let r = size * 0.42;
    p.circle_filled(c, r, common::DARKER);
    p.circle_stroke(c, r, Stroke::new(2.0, Color32::GRAY));
    let a0 = 135f32.to_radians();
    let sweep = 270f32.to_radians();
    for i in 0..=10 {
        let a = a0 + sweep * i as f32 / 10.0;
        let d = vec2(a.cos(), a.sin());
        p.line_segment(
            [c + d * (r - 8.0), c + d * r],
            Stroke::new(1.5, Color32::WHITE),
        );
        if i % 2 == 0 {
            let val = min + (max - min) * i as f32 / 10.0;
            p.text(
                c + d * (r - 18.0),
                Align2::CENTER_CENTER,
                format!("{val:.0}"),
                FontId::proportional(9.0),
                Color32::LIGHT_GRAY,
            );
        }
    }
    let frac = if max > min {
        ((value - min) / (max - min)).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let a = a0 + sweep * frac;
    p.line_segment(
        [c, c + vec2(a.cos(), a.sin()) * (r - 10.0)],
        Stroke::new(3.0, WARN),
    );
    p.circle_filled(c, 4.0, WARN);
    p.text(
        pos2(c.x, c.y + r * 0.45),
        Align2::CENTER_CENTER,
        format!("{value:.1} {unit}"),
        FontId::proportional(13.0),
        Color32::WHITE,
    );
    p.text(
        pos2(c.x, rect.bottom() - 6.0),
        Align2::CENTER_BOTTOM,
        title,
        FontId::proportional(12.0),
        MUTED,
    );
}

fn status(ui: &mut Ui, app: &mut MpApp, v: &VehicleSnapshot) {
    ui.horizontal(|ui| {
        ui.label(tr("Filter"));
        ui.text_edit_singleline(&mut app.data.status_filter);
    });
    let f = app.data.status_filter.to_lowercase();
    egui::Grid::new("status_grid")
        .num_columns(4)
        .striped(true)
        .show(ui, |ui| {
            let mut text_rows: Vec<(&str, String)> = vec![
                ("mode", v.mode.clone()),
                ("armed", v.armed.to_string()),
                ("firmware", v.firmware.clone()),
                ("frame", v.frame_class.clone()),
                ("vehicle", v.vehicle_type.label().to_owned()),
                ("sysid", v.sysid.to_string()),
                ("gpsfix", v.gps[0].fix_label().to_owned()),
                ("ekfflags", format!("0x{:04X}", v.ekf.flags)),
            ];
            text_rows.retain(|(n, _)| f.is_empty() || n.contains(&f));
            let mut col = 0;
            for (n, val) in text_rows {
                ui.label(RichText::new(n).color(MUTED));
                ui.label(val);
                col += 1;
                if col % 2 == 0 {
                    ui.end_row();
                }
            }
            for nv in v.named_values() {
                if !f.is_empty() && !nv.name.to_lowercase().contains(&f) {
                    continue;
                }
                ui.label(RichText::new(nv.name).color(MUTED));
                ui.label(format!("{:.3} {}", nv.value, nv.unit));
                col += 1;
                if col % 2 == 0 {
                    ui.end_row();
                }
            }
        });
}

fn servo(ui: &mut Ui, app: &mut MpApp, v: &VehicleSnapshot) {
    egui::Grid::new("servo_grid")
        .num_columns(5)
        .striped(true)
        .show(ui, |ui| {
            ui.label(RichText::new("Ch").strong());
            ui.label(RichText::new(tr("Output")).strong());
            ui.label("");
            ui.label("");
            ui.label("");
            ui.end_row();
            for ch in 5u8..=14 {
                let cur = v.servo_out.get(ch as usize - 1).copied().unwrap_or(0);
                ui.label(format!("{ch}"));
                ui.add(
                    egui::ProgressBar::new(((cur as f32 - 1000.0) / 1000.0).clamp(0.0, 1.0))
                        .text(format!("{cur}"))
                        .desired_width(100.0),
                );
                if ui.button(tr("Low")).clicked() {
                    app.send(Command::SetServo {
                        channel: ch,
                        pwm: 1100,
                    });
                }
                if ui.button(tr("High")).clicked() {
                    app.send(Command::SetServo {
                        channel: ch,
                        pwm: 1900,
                    });
                }
                if ui.button(tr("Toggle")).clicked() {
                    app.send(Command::SetServo {
                        channel: ch,
                        pwm: if cur > 1500 { 1100 } else { 1900 },
                    });
                }
                ui.end_row();
            }
        });
    ui.separator();
    ui.label(RichText::new(tr("Relays")).strong());
    ui.horizontal_wrapped(|ui| {
        for (i, on) in v.relays.iter().enumerate() {
            let label = format!("Relay {i}: {}", if *on { "ON" } else { "off" });
            if ui
                .add(egui::Button::new(label).fill(if *on {
                    common::MP_GREEN_DARK
                } else {
                    Color32::TRANSPARENT
                }))
                .clicked()
            {
                app.send(Command::SetRelay {
                    relay: i as u8,
                    on: !on,
                });
            }
        }
    });
}

fn tlogs(ui: &mut Ui, app: &mut MpApp) {
    let t = app.snap.tlog.clone();
    common::section(ui, tr("Record"));
    match &t.recording {
        Some(f) => {
            ui.label(RichText::new(format!("● Recording {f}")).color(BAD));
            if ui.button(tr("Stop recording")).clicked() {
                app.send(Command::StopTlogRecording);
            }
        }
        None => {
            if common::action_button(ui, tr("Start recording")).clicked() {
                app.send(Command::StartTlogRecording);
            }
        }
    }
    common::section(ui, tr("Playback"));
    ui.horizontal(|ui| {
        if common::action_button(ui, tr("Load Log")).clicked() {
            app.files
                .pick(FilePurpose::PlayTlog, false, "", common::TLOG_FILTERS);
        }
        ui.label(tr("Speed"));
        egui::ComboBox::from_id_salt("tlog_speed")
            .selected_text(format!("{}x", app.data.tlog_speed))
            .show_ui(ui, |ui| {
                for s in [0.25f32, 0.5, 1.0, 2.0, 5.0, 10.0] {
                    ui.selectable_value(&mut app.data.tlog_speed, s, format!("{s}x"));
                }
            });
    });
    if let Some(pb) = &t.playback {
        ui.label(&pb.path);
        ui.add(
            egui::ProgressBar::new((pb.position_s / pb.length_s.max(1e-6)) as f32).text(format!(
                "{} / {}",
                crate::units::format_duration(pb.position_s),
                crate::units::format_duration(pb.length_s)
            )),
        );
        ui.horizontal(|ui| {
            if ui
                .button(if pb.paused {
                    tr("▶ Play")
                } else {
                    tr("⏸ Pause")
                })
                .clicked()
            {
                app.send(Command::PauseTlog(!pb.paused));
            }
            if ui.button(tr("⏹ Stop")).clicked() {
                app.send(Command::StopTlog);
            }
        });
    } else {
        ui.label(RichText::new(tr("No telemetry log loaded")).color(MUTED));
    }
}

fn messages(ui: &mut Ui, app: &mut MpApp) {
    ui.horizontal(|ui| {
        ui.label(tr("Filter"));
        ui.text_edit_singleline(&mut app.data.msg_filter);
    });
    let f = app.data.msg_filter.to_lowercase();
    for m in app
        .snap
        .messages
        .iter()
        .rev()
        .filter(|m| f.is_empty() || m.text.to_lowercase().contains(&f))
        .take(300)
    {
        ui.horizontal(|ui| {
            ui.label(
                RichText::new(crate::units::format_duration(m.time_s))
                    .monospace()
                    .color(MUTED),
            );
            ui.label(RichText::new(&m.text).color(common::severity_color(m.severity)));
        });
    }
}

fn scripts(ui: &mut Ui, app: &mut MpApp) {
    ui.horizontal(|ui| {
        if ui.button(tr("⟳ Refresh")).clicked() {
            app.send(Command::RefreshScripts);
        }
        if ui
            .button(tr("⬆ Upload…"))
            .on_hover_text(tr("Upload a .lua file to /APM/scripts"))
            .clicked()
        {
            app.files.pick(
                common::FilePurpose::ScriptUpload,
                false,
                "",
                crate::ui::tools::LUA_FILTERS,
            );
        }
        if ui
            .button(tr("↻ Restart scripting"))
            .on_hover_text("MAV_CMD_SCRIPTING restart: reloads every script")
            .clicked()
        {
            app.send(Command::RestartScripting);
        }
    });
    let scripts = app.snap.scripts.clone();
    if scripts.is_empty() {
        ui.label(RichText::new(tr("No scripts")).color(MUTED));
    }
    egui::Grid::new("scripts")
        .num_columns(4)
        .striped(true)
        .show(ui, |ui| {
            for s in scripts {
                ui.vertical(|ui| {
                    ui.label(RichText::new(&s.name).strong());
                    ui.label(RichText::new(&s.description).color(MUTED));
                });
                ui.label(if s.running {
                    RichText::new(tr("running")).color(OK)
                } else {
                    RichText::new(tr("stopped")).color(MUTED)
                });
                if s.running {
                    if ui.button(tr("Stop")).clicked() {
                        app.send(Command::StopScript(s.name.clone()));
                    }
                } else if common::action_button(ui, tr("Run")).clicked() {
                    app.send(Command::RunScript(s.name.clone()));
                }
                if ui
                    .small_button("🗑")
                    .on_hover_text(tr("Delete from the vehicle"))
                    .clicked()
                {
                    app.ask(
                        tr("Delete script?"),
                        format!("Delete /APM/scripts/{} from the vehicle?", s.name),
                        vec![Command::DeleteScript(s.name.clone())],
                    );
                }
                ui.end_row();
            }
        });
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::units::{DistanceUnit, SpeedUnit, Units};

    #[test]
    fn trail_dedup_and_cap() {
        let mut d = DataState::default();
        d.record_trail(0.0, 0.0, 10);
        assert!(d.trail.is_empty());
        d.record_trail(1.0, 1.0, 10);
        d.record_trail(1.0, 1.0, 10);
        assert_eq!(d.trail.len(), 1);
        for i in 0..20 {
            d.record_trail(1.0 + i as f64 * 0.001, 1.0, 10);
        }
        assert_eq!(d.trail.len(), 10);
    }

    #[test]
    fn quick_units() {
        let u = Units {
            distance: DistanceUnit::Feet,
            speed: SpeedUnit::KilometersPerHour,
            altitude: DistanceUnit::Feet,
        };
        assert_eq!(quick_value(u, "alt", 0.3048, "m"), ("1.00".into(), "ft"));
        assert_eq!(
            quick_value(u, "groundspeed", 10.0, "m/s"),
            ("36.00".into(), "km/h")
        );
        assert_eq!(quick_value(u, "lat", -35.1234567, "deg").0, "-35.1234567");
        assert_eq!(quick_value(u, "roll", 1.234, "deg"), ("1.23".into(), "deg"));
    }

    #[test]
    fn lower_tabs_labels() {
        assert_eq!(LowerTab::ALL.len(), 8);
        assert_eq!(LowerTab::TLogs.label(), "Telemetry Logs");
    }
}
