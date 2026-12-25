//! TOOLS screen (Mission Planner's Ctrl-F "temp" menu and Flight Data extras): MAVLink
//! Inspector, Follow-Me, Swarm, Geotag images and the terrain server. Logic lives in the
//! backend (mp-core `inspector`, `followme`, `swarm`, `geotag`, `terrain`); these pages show
//! status and send [`Command`]s.

use super::common::{self, BAD, FilePurpose, FileResult, INFO, MP_GREEN, MUTED, OK, WARN};
use crate::app::{BAUDS, MpApp};
use crate::backend::{Command, FollowMeConfig, Formation, GeotagMatch, NmeaOutput, NmeaSource};
use crate::i18n::tr;
use crate::units::Quantity;
use egui::{Color32, RichText, Sense, Stroke, Ui, pos2, vec2};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ToolsPage {
    #[default]
    Inspector,
    FollowMe,
    Swarm,
    Geotag,
    Terrain,
    Camera,
    NmeaOut,
}

impl ToolsPage {
    pub const ALL: [ToolsPage; 7] = [
        ToolsPage::Inspector,
        ToolsPage::FollowMe,
        ToolsPage::Swarm,
        ToolsPage::Geotag,
        ToolsPage::Terrain,
        ToolsPage::Camera,
        ToolsPage::NmeaOut,
    ];
    pub fn label(self) -> &'static str {
        match self {
            ToolsPage::Inspector => tr("MAVLink Inspector"),
            ToolsPage::FollowMe => tr("Follow Me"),
            ToolsPage::Swarm => tr("Swarm / Formation"),
            ToolsPage::Geotag => tr("Geotag Images"),
            ToolsPage::Terrain => tr("Terrain Server"),
            ToolsPage::Camera => tr("Camera / Video"),
            ToolsPage::NmeaOut => tr("NMEA Output"),
        }
    }
}

#[derive(Debug, Clone)]
pub struct ToolsState {
    pub page: ToolsPage,
    pub inspector_filter: String,
    /// Expanded (sysid, compid, msgid) rows.
    pub inspector_open: Vec<(u8, u8, u32)>,
    pub follow: FollowMeConfig,
    pub follow_udp: bool,
    pub follow_udp_port: u16,
    pub swarm_formation: Formation,
    pub swarm_spacing: f32,
    pub swarm_mode: String,
    pub swarm_takeoff_alt: f32,
    pub geotag_log: String,
    pub geotag_folder: String,
    pub geotag_offset: f64,
    pub nmea_out: NmeaOutput,
    pub nmea_out_serial: bool,
}

impl Default for ToolsState {
    fn default() -> Self {
        ToolsState {
            page: ToolsPage::default(),
            inspector_filter: String::new(),
            inspector_open: Vec::new(),
            follow: FollowMeConfig::default(),
            follow_udp: false,
            follow_udp_port: 10110,
            swarm_formation: Formation::LineAbreast,
            swarm_spacing: 10.0,
            swarm_mode: "Guided".into(),
            swarm_takeoff_alt: 10.0,
            geotag_log: String::new(),
            geotag_folder: String::new(),
            geotag_offset: 0.0,
            nmea_out: NmeaOutput::default(),
            nmea_out_serial: false,
        }
    }
}

impl ToolsState {
    /// The Follow-Me config to send, with the chosen source.
    pub fn follow_config(&self) -> FollowMeConfig {
        let mut c = self.follow.clone();
        if self.follow_udp {
            c.source = NmeaSource::Udp {
                port: self.follow_udp_port,
            };
        }
        c
    }
}

pub const LUA_FILTERS: &[(&str, &[&str])] = &[("Lua scripts", &["lua"])];
pub const TXT_FILTERS: &[(&str, &[&str])] = &[("Text", &["txt"])];

pub fn on_file(app: &mut MpApp, r: FileResult) {
    if let FileResult::Picked { purpose, path } = r {
        let p = path.display().to_string();
        match purpose {
            FilePurpose::ScriptUpload => app.send(Command::UploadScript(p)),
            FilePurpose::GeotagLog => app.tools.geotag_log = p,
            FilePurpose::GeotagFolder => app.tools.geotag_folder = p,
            FilePurpose::GeotagExport => app.send(Command::GeotagExport(p)),
            _ => {}
        }
    }
}

pub fn show(ui: &mut Ui, app: &mut MpApp) {
    egui::Panel::left("tools_nav")
        .resizable(false)
        .exact_size(200.0)
        .show(ui, |ui| {
            ui.label(RichText::new(tr("Tools")).strong().color(MP_GREEN));
            for p in ToolsPage::ALL {
                if ui
                    .add_sized(
                        [190.0, 26.0],
                        egui::Button::selectable(app.tools.page == p, p.label()),
                    )
                    .clicked()
                {
                    app.tools.page = p;
                }
            }
            ui.add_space(8.0);
            ui.label(
                RichText::new("Ctrl+F opens this screen")
                    .small()
                    .color(MUTED),
            );
        });
    egui::CentralPanel::default_margins().show(ui, |ui| {
        egui::ScrollArea::vertical()
            .id_salt("tools_page")
            .show(ui, |ui| match app.tools.page {
                ToolsPage::Inspector => inspector(ui, app),
                ToolsPage::FollowMe => follow_me(ui, app),
                ToolsPage::Swarm => swarm(ui, app),
                ToolsPage::Geotag => geotag(ui, app),
                ToolsPage::Terrain => terrain(ui, app),
                ToolsPage::Camera => camera(ui, app),
                ToolsPage::NmeaOut => nmea_out(ui, app),
            });
    });
}

fn not_connected(ui: &mut Ui, app: &MpApp) -> bool {
    if !app.connected() {
        ui.label(
            RichText::new(tr("Not connected — connect to a vehicle to use this tool.")).color(WARN),
        );
        ui.separator();
        return true;
    }
    false
}

// ---------------------------------------------------------------------------------------------

fn inspector(ui: &mut Ui, app: &mut MpApp) {
    common::section(ui, tr("MAVLink Inspector"));
    not_connected(ui, app);
    let st = app.snap.inspector.clone();
    ui.horizontal(|ui| {
        ui.label(tr("Filter"));
        ui.add(
            egui::TextEdit::singleline(&mut app.tools.inspector_filter)
                .hint_text(tr("name, msgid, sysid/compid or field"))
                .desired_width(260.0),
        );
        if ui
            .button(if st.paused {
                tr("▶ Resume")
            } else {
                tr("⏸ Pause")
            })
            .clicked()
        {
            app.send(Command::InspectorPause(!st.paused));
        }
        if ui.button(tr("Clear")).clicked() {
            app.send(Command::InspectorClear);
        }
        ui.label(RichText::new(format!("{} streams", st.entries.len())).color(MUTED));
    });
    let rows = st.filtered(&app.tools.inspector_filter);
    if rows.is_empty() {
        ui.label(RichText::new(tr("No messages")).color(MUTED));
        return;
    }
    let mut last: Option<(u8, u8)> = None;
    for e in rows {
        if last != Some((e.sysid, e.compid)) {
            ui.add_space(4.0);
            ui.label(
                RichText::new(format!("Vehicle {}  component {}", e.sysid, e.compid))
                    .strong()
                    .color(INFO),
            );
            last = Some((e.sysid, e.compid));
        }
        let key = (e.sysid, e.compid, e.msgid);
        let open = app.tools.inspector_open.contains(&key);
        let r = ui.horizontal(|ui| {
            let arrow = if open { "▾" } else { "▸" };
            let r = ui.add(
                egui::Button::new(
                    RichText::new(format!("{arrow} {} ({})", e.name, e.msgid)).monospace(),
                )
                .frame(false)
                .min_size(vec2(300.0, 0.0)),
            );
            ui.label(
                RichText::new(format!("{:>6.1} Hz", e.rate_hz))
                    .monospace()
                    .color(MP_GREEN),
            );
            ui.label(
                RichText::new(format!("{:>8}", e.count))
                    .monospace()
                    .color(MUTED),
            );
            r
        });
        if r.inner.clicked() {
            if open {
                app.tools.inspector_open.retain(|k| *k != key);
            } else {
                app.tools.inspector_open.push(key);
            }
        }
        if open {
            egui::Grid::new(("insp_fields", key))
                .num_columns(2)
                .striped(true)
                .show(ui, |ui| {
                    for (n, v) in &e.fields {
                        ui.label(RichText::new(format!("    {n}")).monospace());
                        ui.label(RichText::new(v).monospace());
                        ui.end_row();
                    }
                });
        }
    }
}

// ---------------------------------------------------------------------------------------------

fn follow_me(ui: &mut Ui, app: &mut MpApp) {
    common::section(ui, tr("Follow Me"));
    ui.label(RichText::new(tr("Reads the ground station's position from an NMEA GPS (GGA/RMC) and sends Guided targets so the vehicle follows it.")).color(MUTED));
    not_connected(ui, app);
    let st = app.snap.follow_me.clone();
    let ports = app.snap.serial_ports.clone();
    let units = app.settings.units;
    let t = &mut app.tools;
    ui.add_enabled_ui(!st.active, |ui| {
        egui::Grid::new("follow_cfg")
            .num_columns(2)
            .spacing(vec2(10.0, 6.0))
            .show(ui, |ui| {
                ui.label(tr("NMEA source"));
                ui.horizontal(|ui| {
                    ui.radio_value(&mut t.follow_udp, false, "Serial");
                    ui.radio_value(&mut t.follow_udp, true, "UDP");
                });
                ui.end_row();
                if t.follow_udp {
                    ui.label(tr("UDP port"));
                    ui.add(egui::DragValue::new(&mut t.follow_udp_port).range(1..=65535));
                } else {
                    let (mut port, mut baud) = match &t.follow.source {
                        NmeaSource::Serial { port, baud } => (port.clone(), *baud),
                        NmeaSource::Udp { .. } => (String::new(), 4800),
                    };
                    ui.label(tr("Port / baud"));
                    ui.horizontal(|ui| {
                        egui::ComboBox::from_id_salt("fm_port")
                            .selected_text(if port.is_empty() {
                                "port".to_owned()
                            } else {
                                port.clone()
                            })
                            .show_ui(ui, |ui| {
                                for p in &ports {
                                    ui.selectable_value(
                                        &mut port,
                                        p.name.clone(),
                                        format!("{}  {}", p.name, p.description),
                                    );
                                }
                            });
                        egui::ComboBox::from_id_salt("fm_baud")
                            .selected_text(baud.to_string())
                            .show_ui(ui, |ui| {
                                for b in BAUDS.iter().filter(|b| **b > 0) {
                                    ui.selectable_value(&mut baud, *b, b.to_string());
                                }
                            });
                    });
                    t.follow.source = NmeaSource::Serial { port, baud };
                }
                ui.end_row();
                ui.label(tr("Offset north"));
                common::unit_drag(
                    ui,
                    &mut t.follow.offset_n_m,
                    &units,
                    Quantity::Distance,
                    -500.0..=500.0,
                );
                ui.end_row();
                ui.label(tr("Offset east"));
                common::unit_drag(
                    ui,
                    &mut t.follow.offset_e_m,
                    &units,
                    Quantity::Distance,
                    -500.0..=500.0,
                );
                ui.end_row();
                ui.label(tr("Altitude (above home)"));
                common::unit_drag(
                    ui,
                    &mut t.follow.alt_m,
                    &units,
                    Quantity::Altitude,
                    2.0..=500.0,
                );
                ui.end_row();
                ui.label(tr("Update rate"));
                ui.add(
                    egui::DragValue::new(&mut t.follow.rate_hz)
                        .range(0.2..=10.0)
                        .speed(0.1)
                        .suffix(" Hz"),
                );
                ui.end_row();
            });
    });
    ui.add_space(6.0);
    ui.horizontal(|ui| {
        if st.active {
            if ui
                .add(
                    egui::Button::new(RichText::new(tr("■ Stop Follow Me")).color(Color32::WHITE))
                        .fill(BAD),
                )
                .clicked()
            {
                app.send(Command::FollowMeStop);
            }
            common::badge(ui, tr("ACTIVE"), OK);
        } else if common::action_button(ui, tr("▶ Start Follow Me")).clicked() {
            let cfg = app.tools.follow_config();
            app.send(Command::FollowMeStart(cfg));
        }
    });
    if let Some(e) = &st.error {
        ui.label(RichText::new(e).color(BAD));
    }
    egui::Grid::new("follow_status")
        .num_columns(2)
        .show(ui, |ui| {
            ui.label(tr("Source"));
            ui.label(if st.active {
                st.config.source.describe()
            } else {
                "—".into()
            });
            ui.end_row();
            ui.label(tr("GCS position"));
            ui.label(
                st.gcs
                    .map(|g| format!("{:.7}, {:.7}", g.lat, g.lon))
                    .unwrap_or_else(|| tr("no fix").into()),
            );
            ui.end_row();
            ui.label(tr("Target"));
            ui.label(
                st.target
                    .map(|g| format!("{:.7}, {:.7} @ {}", g.lat, g.lon, units.alt(g.alt)))
                    .unwrap_or_else(|| "—".into()),
            );
            ui.end_row();
            ui.label(tr("NMEA sentences"));
            ui.label(st.sentences.to_string());
            ui.end_row();
            ui.label(tr("Targets sent"));
            ui.label(st.targets_sent.to_string());
            ui.end_row();
        });
}

// ---------------------------------------------------------------------------------------------

fn swarm(ui: &mut Ui, app: &mut MpApp) {
    common::section(ui, "Swarm / Formation");
    if not_connected(ui, app) {
        return;
    }
    let st = app.snap.swarm.clone();
    let units = app.settings.units;
    let modes: Vec<&str> = app.snap.vehicle.vehicle_type.modes().to_vec();
    ui.horizontal(|ui| {
        ui.label(tr("Formation"));
        let t = &mut app.tools;
        let mut changed = false;
        egui::ComboBox::from_id_salt("swarm_form")
            .selected_text(t.swarm_formation.label())
            .show_ui(ui, |ui| {
                for f in Formation::ALL {
                    changed |= ui
                        .selectable_value(&mut t.swarm_formation, f, f.label())
                        .changed();
                }
            });
        ui.label(tr("Spacing"));
        changed |= common::unit_drag(
            ui,
            &mut t.swarm_spacing,
            &units,
            Quantity::Distance,
            2.0..=200.0,
        )
        .changed();
        if changed {
            let (formation, spacing_m) = (t.swarm_formation, t.swarm_spacing);
            app.send(Command::SwarmSetFormation {
                formation,
                spacing_m,
            });
        }
    });
    ui.horizontal(|ui| {
        if common::action_button(ui, tr("Arm all")).clicked() {
            app.ask(
                tr("Arm all vehicles?"),
                format!("Arm {} vehicles at once.", st.vehicles.len()),
                vec![Command::SwarmArmAll(true)],
            );
        }
        if ui.button(tr("Disarm all")).clicked() {
            app.send(Command::SwarmArmAll(false));
        }
        egui::ComboBox::from_id_salt("swarm_mode")
            .selected_text(app.tools.swarm_mode.clone())
            .show_ui(ui, |ui| {
                for m in &modes {
                    ui.selectable_value(&mut app.tools.swarm_mode, (*m).to_owned(), *m);
                }
            });
        if ui.button(tr("Set mode all")).clicked() {
            app.send(Command::SwarmSetModeAll(app.tools.swarm_mode.clone()));
        }
        common::unit_drag(
            ui,
            &mut app.tools.swarm_takeoff_alt,
            &units,
            Quantity::Altitude,
            1.0..=200.0,
        );
        if ui.button(tr("Takeoff all")).clicked() {
            app.send(Command::SwarmTakeoffAll(app.tools.swarm_takeoff_alt));
        }
        if st.following {
            if ui
                .add(
                    egui::Button::new(RichText::new(tr("■ Stop formation")).color(Color32::WHITE))
                        .fill(BAD),
                )
                .clicked()
            {
                app.send(Command::SwarmFollow(false));
            }
        } else if common::action_button(ui, tr("▶ Hold formation")).clicked() {
            app.send(Command::SwarmFollow(true));
        }
    });
    ui.add_space(6.0);
    ui.horizontal_top(|ui| {
        egui::Grid::new("swarm_list")
            .num_columns(8)
            .striped(true)
            .spacing(vec2(12.0, 4.0))
            .show(ui, |ui| {
                for h in [
                    tr("Leader"),
                    tr("Sysid"),
                    tr("Mode"),
                    tr("Armed"),
                    "Alt",
                    tr("Battery"),
                    "GPS",
                    tr("Slot error"),
                ] {
                    ui.label(RichText::new(h).strong());
                }
                ui.end_row();
                for v in &st.vehicles {
                    let lead = st.leader == Some(v.sysid);
                    if ui.radio(lead, "").clicked() && !lead {
                        app.send(Command::SwarmSetLeader(v.sysid));
                    }
                    ui.label(RichText::new(v.sysid.to_string()).strong());
                    ui.label(&v.mode);
                    ui.label(if v.armed {
                        RichText::new(tr("ARMED")).color(BAD)
                    } else {
                        RichText::new(tr("disarmed")).color(MUTED)
                    });
                    ui.label(units.alt(v.alt_m as f64));
                    ui.label(format!("{:.0}%", v.battery_pct));
                    ui.label(if v.gps_ok {
                        RichText::new("OK").color(OK)
                    } else {
                        RichText::new(tr("NO FIX")).color(BAD)
                    });
                    ui.label(
                        v.slot_error_m
                            .map(|e| units.dist(e as f64))
                            .unwrap_or_else(|| if lead { "leader".into() } else { "—".into() }),
                    );
                    ui.end_row();
                }
            });
        formation_preview(ui, &st);
    });
}

/// Top-down sketch of the formation: leader in green, slots as rings, vehicles as dots.
fn formation_preview(ui: &mut Ui, st: &crate::backend::SwarmStatus) {
    let (rect, _) = ui.allocate_exact_size(vec2(220.0, 220.0), Sense::hover());
    let p = ui.painter_at(rect);
    p.rect_filled(rect, 4.0, common::DARKER);
    let n = st.vehicles.len().saturating_sub(1);
    let offs = st.formation.offsets(n, st.spacing_m.max(1.0));
    let extent = offs
        .iter()
        .map(|o| o[0].abs().max(o[1].abs()))
        .fold(st.spacing_m.max(1.0), f32::max);
    let k = 90.0 / extent;
    let c = rect.center();
    p.circle_filled(c, 6.0, MP_GREEN);
    for o in &offs {
        // forward = up, right = right
        p.circle_stroke(
            pos2(c.x + o[1] * k, c.y - o[0] * k),
            6.0,
            Stroke::new(1.5, INFO),
        );
    }
    p.text(
        rect.left_top() + vec2(6.0, 4.0),
        egui::Align2::LEFT_TOP,
        format!("{} · {:.0} m", st.formation.label(), st.spacing_m),
        egui::FontId::proportional(11.0),
        MUTED,
    );
}

// ---------------------------------------------------------------------------------------------

fn geotag(ui: &mut Ui, app: &mut MpApp) {
    common::section(ui, tr("Geotag Images"));
    ui.label(RichText::new(tr("Match photos to CAM/TRIG events (or the GPS track) in a DataFlash log and write location.txt.")).color(MUTED));
    let st = app.snap.geotag.clone();
    egui::Grid::new("geo_pick")
        .num_columns(3)
        .spacing(vec2(8.0, 6.0))
        .show(ui, |ui| {
            ui.label(tr("Log"));
            ui.add(egui::TextEdit::singleline(&mut app.tools.geotag_log).desired_width(360.0));
            if ui.button(tr("Browse…")).clicked() {
                app.files
                    .pick(FilePurpose::GeotagLog, false, "", common::LOG_FILTERS);
            }
            ui.end_row();
            ui.label(tr("Photo folder"));
            ui.add(egui::TextEdit::singleline(&mut app.tools.geotag_folder).desired_width(360.0));
            if ui.button(tr("Browse…")).clicked() {
                app.files.pick_folder(FilePurpose::GeotagFolder);
            }
            ui.end_row();
        });
    ui.horizontal(|ui| {
        let ready =
            !app.tools.geotag_log.trim().is_empty() && !app.tools.geotag_folder.trim().is_empty();
        if ui
            .add_enabled(ready && !st.busy, egui::Button::new(tr("Pre-process")))
            .clicked()
        {
            app.send(Command::GeotagLoad {
                log: app.tools.geotag_log.clone(),
                folder: app.tools.geotag_folder.clone(),
            });
        }
        if st.busy {
            ui.spinner();
        }
        ui.label(
            RichText::new(format!(
                "{} photos · {} CAM events",
                st.photos, st.cam_events
            ))
            .color(MUTED),
        );
    });
    ui.horizontal(|ui| {
        ui.label(tr("Match"));
        let mut mode = st.mode;
        for m in GeotagMatch::ALL {
            if ui.radio_value(&mut mode, m, m.label()).changed() {
                app.send(Command::GeotagSetMode(m));
            }
        }
    });
    ui.horizontal(|ui| {
        ui.label(tr("Camera clock offset"));
        if (app.tools.geotag_offset - st.offset_s).abs() > 1e-9
            && !ui.memory(|m| m.focused().is_some())
        {
            app.tools.geotag_offset = st.offset_s;
        }
        if ui
            .add(
                egui::DragValue::new(&mut app.tools.geotag_offset)
                    .speed(0.1)
                    .range(-86_400.0..=86_400.0)
                    .suffix(" s"),
            )
            .changed()
        {
            app.send(Command::GeotagSetOffset(app.tools.geotag_offset));
        }
        if ui
            .add_enabled(st.photos > 0, egui::Button::new(tr("Estimate offset")))
            .clicked()
        {
            app.send(Command::GeotagEstimateOffset);
        }
        if let Some(e) = st.estimated_offset_s {
            ui.label(RichText::new(format!("estimate {e:+.1} s")).color(INFO));
        }
    });
    let matched = st.rows.iter().filter(|r| r.matched).count();
    ui.horizontal(|ui| {
        ui.label(
            RichText::new(format!("{matched}/{} matched", st.rows.len())).color(
                if matched == st.rows.len() && matched > 0 {
                    OK
                } else {
                    WARN
                },
            ),
        );
        if ui
            .add_enabled(matched > 0, egui::Button::new(tr("Export location.txt…")))
            .clicked()
        {
            app.files
                .pick(FilePurpose::GeotagExport, true, "location.txt", TXT_FILTERS);
        }
        if let Some(p) = &st.exported {
            ui.label(RichText::new(format!("written: {p}")).color(MUTED));
        }
    });
    ui.add_space(4.0);
    egui::Grid::new("geo_rows")
        .num_columns(6)
        .striped(true)
        .spacing(vec2(12.0, 3.0))
        .show(ui, |ui| {
            for h in [
                tr("File"),
                tr("Photo time"),
                tr("Latitude"),
                tr("Longitude"),
                "Alt",
                tr("Yaw"),
            ] {
                ui.label(RichText::new(h).strong());
            }
            ui.end_row();
            for r in &st.rows {
                ui.label(RichText::new(&r.file).monospace().color(if r.matched {
                    Color32::WHITE
                } else {
                    MUTED
                }));
                ui.label(format!("{:.1} s", r.photo_time_s + st.offset_s));
                if r.matched {
                    ui.label(format!("{:.7}", r.lat));
                    ui.label(format!("{:.7}", r.lon));
                    ui.label(app.settings.units.alt(r.alt_m));
                    ui.label(format!("{:.0}°", r.yaw_deg));
                } else {
                    ui.label(RichText::new(tr("no match")).color(WARN));
                    ui.label("");
                    ui.label("");
                    ui.label("");
                }
                ui.end_row();
            }
        });
}

// ---------------------------------------------------------------------------------------------

fn terrain(ui: &mut Ui, app: &mut MpApp) {
    common::section(ui, tr("Terrain Server"));
    ui.label(RichText::new("Answers the vehicle's TERRAIN_REQUEST with TERRAIN_DATA from the ground station's elevation tiles (needed for terrain following without an SD-card terrain cache).").color(MUTED));
    let st = app.snap.terrain.clone();
    let mut enabled = st.enabled;
    if ui
        .checkbox(&mut enabled, tr("Serve terrain to the vehicle"))
        .changed()
    {
        app.send(Command::TerrainServerEnable(enabled));
    }
    egui::Grid::new("terrain_status")
        .num_columns(2)
        .spacing(vec2(12.0, 4.0))
        .show(ui, |ui| {
            ui.label(tr("Source"));
            ui.label(if st.source.is_empty() {
                "—".into()
            } else {
                st.source.clone()
            });
            ui.end_row();
            ui.label(tr("Requests served"));
            ui.label(
                RichText::new(st.requests_served.to_string())
                    .strong()
                    .color(MP_GREEN),
            );
            ui.end_row();
            ui.label(tr("Grid blocks sent"));
            ui.label(st.blocks_sent.to_string());
            ui.end_row();
            ui.label(tr("Dropped while busy"));
            ui.label(st.requests_dropped.to_string());
            ui.end_row();
            ui.label(tr("Terrain checks"));
            ui.label(st.checks.to_string());
            ui.end_row();
            ui.label(tr("Tiles cached"));
            ui.label(st.tiles_cached.to_string());
            ui.end_row();
            ui.label(tr("Last request"));
            ui.label(
                st.last_request
                    .map(|g| format!("{:.6}, {:.6}", g.lat, g.lon))
                    .unwrap_or_else(|| "—".into()),
            );
            ui.end_row();
        });
}

// ---------------------------------------------------------------------------------------------

fn camera(ui: &mut Ui, app: &mut MpApp) {
    common::section(ui, tr("Camera / Video"));
    ui.label(
        RichText::new(
            "MAVLink cameras (CAMERA_INFORMATION) and their video streams. Open a stream URI in a \
             video player (VLC, GStreamer, QGroundControl).",
        )
        .color(MUTED),
    );
    not_connected(ui, app);
    let st = app.snap.camera.clone();
    ui.horizontal(|ui| {
        if ui.button(tr("Refresh cameras")).clicked() {
            app.send(Command::CameraRefresh);
        }
        let ready = st.pending.is_none() && app.connected();
        if let Some(selected) = st.selected {
            ui.add_enabled_ui(ready && st.components.len() > 1, |ui| {
                egui::ComboBox::from_id_salt("camera_component")
                    .selected_text(format!("Component {selected}"))
                    .show_ui(ui, |ui| {
                        for &id in &st.components {
                            if ui
                                .selectable_label(id == selected, format!("Component {id}"))
                                .clicked()
                            {
                                app.send(Command::CameraSelect(id));
                            }
                        }
                    });
            });
        }
        if ui
            .add_enabled(ready, egui::Button::new("📷 Capture"))
            .clicked()
        {
            app.send(Command::CameraCapture);
        }
        if ui
            .add_enabled(ready, egui::Button::new(tr("Trigger shutter")))
            .on_hover_text("DO_DIGICAM_CONTROL (servo/relay triggered cameras)")
            .clicked()
        {
            app.send(Command::CameraTrigger);
        }
        let rec = if st.recording {
            tr("⏹ Stop recording")
        } else {
            tr("⏺ Record")
        };
        if ui.add_enabled(ready, egui::Button::new(rec)).clicked() {
            app.send(Command::CameraRecord(!st.recording));
        }
        ui.label(RichText::new(format!("{} images", st.images_captured)).color(MUTED));
    });
    if let Some(what) = &st.pending {
        ui.label(format!("{what} awaiting acknowledgement…"));
    } else if !st.recording_known {
        ui.label(RichText::new(tr("Recording status unknown")).color(MUTED));
    }
    if st.cameras.is_empty() {
        ui.label(RichText::new(tr("No MAVLink camera has announced itself yet")).color(MUTED));
    } else {
        egui::Grid::new("cameras")
            .num_columns(5)
            .striped(true)
            .show(ui, |ui| {
                for h in [
                    "ID",
                    tr("Vendor / model"),
                    tr("Firmware"),
                    tr("Resolution"),
                    tr("Modes"),
                ] {
                    ui.label(RichText::new(h).strong());
                }
                ui.end_row();
                for c in &st.cameras {
                    ui.label(format!("{}/{}", c.sysid, c.compid));
                    ui.label(format!("{} {}", c.vendor, c.model));
                    ui.label(&c.firmware);
                    ui.label(format!("{}×{}", c.resolution.0, c.resolution.1));
                    let mut m = Vec::new();
                    if c.can_capture_image {
                        m.push("photo");
                    }
                    if c.can_capture_video {
                        m.push("video");
                    }
                    ui.label(m.join(", "));
                    ui.end_row();
                }
            });
    }
    common::section(ui, tr("Video streams"));
    if st.streams.is_empty() {
        ui.label(RichText::new(tr("No video streams reported")).color(MUTED));
        return;
    }
    egui::Grid::new("camera_streams")
        .num_columns(6)
        .striped(true)
        .show(ui, |ui| {
            for h in [
                tr("Stream"),
                tr("Type"),
                tr("Format"),
                "URI",
                "",
                tr("State"),
            ] {
                ui.label(RichText::new(h).strong());
            }
            ui.end_row();
            for s in &st.streams {
                ui.label(format!("{} #{}", s.name, s.stream_id));
                ui.label(if s.thermal {
                    format!("{} (thermal)", s.kind)
                } else {
                    s.kind.clone()
                });
                ui.label(format!(
                    "{} {}×{} {:.0} fps",
                    s.encoding, s.resolution.0, s.resolution.1, s.framerate
                ));
                let url = s.playback_url.clone().unwrap_or_else(|| s.uri.clone());
                ui.label(RichText::new(&url).monospace());
                if ui.small_button(tr("Copy")).clicked() {
                    ui.ctx().copy_text(url);
                }
                ui.label(if s.running {
                    RichText::new(tr("streaming")).color(OK)
                } else {
                    RichText::new(tr("stopped")).color(MUTED)
                });
                ui.end_row();
            }
        });
}

fn nmea_out(ui: &mut Ui, app: &mut MpApp) {
    common::section(ui, tr("NMEA Output"));
    ui.label(
        RichText::new(
            "Sends the vehicle position as NMEA (GGA, RMC, VTG, GLL, HDG) at 5 Hz, for chart \
             plotters, trackers or other apps.",
        )
        .color(MUTED),
    );
    not_connected(ui, app);
    let st = app.snap.nmea_out.clone();
    let ports = app.snap.serial_ports.clone();
    let t = &mut app.tools;
    ui.add_enabled_ui(!st.active, |ui| {
        ui.horizontal(|ui| {
            ui.radio_value(&mut t.nmea_out_serial, false, "UDP");
            ui.radio_value(&mut t.nmea_out_serial, true, "Serial");
        });
        match (&mut t.nmea_out, t.nmea_out_serial) {
            (NmeaOutput::Udp { host, port }, false) => {
                ui.horizontal(|ui| {
                    ui.label(tr("Host"));
                    ui.add(egui::TextEdit::singleline(host).desired_width(140.0));
                    ui.label(tr("Port"));
                    ui.add(egui::DragValue::new(port).range(1..=65535));
                });
            }
            (NmeaOutput::Serial { port, baud }, true) => {
                ui.horizontal(|ui| {
                    egui::ComboBox::from_id_salt("nmea_out_port")
                        .selected_text(if port.is_empty() {
                            "port".to_owned()
                        } else {
                            port.clone()
                        })
                        .show_ui(ui, |ui| {
                            for p in &ports {
                                ui.selectable_value(
                                    port,
                                    p.name.clone(),
                                    format!("{}  {}", p.name, p.description),
                                );
                            }
                        });
                    egui::ComboBox::from_id_salt("nmea_out_baud")
                        .selected_text(baud.to_string())
                        .show_ui(ui, |ui| {
                            for b in BAUDS.iter().filter(|b| **b > 0) {
                                ui.selectable_value(baud, *b, b.to_string());
                            }
                        });
                });
            }
            (target, serial) => {
                *target = if serial {
                    NmeaOutput::Serial {
                        port: String::new(),
                        baud: 4800,
                    }
                } else {
                    NmeaOutput::default()
                };
            }
        }
    });
    ui.horizontal(|ui| {
        if st.active {
            if ui.button(tr("⏹ Stop")).clicked() {
                app.send(Command::NmeaOutStop);
            }
            let to = st.target.as_ref().map(|t| t.describe()).unwrap_or_default();
            common::badge(ui, &format!("sending to {to}"), OK);
        } else if ui.button(tr("▶ Start")).clicked() {
            let target = app.tools.nmea_out.clone();
            app.send(Command::NmeaOutStart(target));
        }
        ui.label(RichText::new(format!("{} sentences", st.sentences_sent)).color(MUTED));
    });
    if let Some(e) = &st.error {
        ui.label(RichText::new(e).color(BAD));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn follow_config_source() {
        let mut t = ToolsState::default();
        assert!(matches!(
            t.follow_config().source,
            NmeaSource::Serial { .. }
        ));
        t.follow_udp = true;
        assert_eq!(t.follow_config().source, NmeaSource::Udp { port: 10110 });
        assert_eq!(ToolsPage::ALL.len(), 7);
    }
}
