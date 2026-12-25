//! Peripheral setup pages: joystick, SiK telemetry radio, DroneCAN nodes, antenna tracker.
//! The device logic lives in the backend (mp-hw); these pages only show status and send
//! [`Command`]s.

use super::common::{self, BAD, FilePurpose, FileResult, INFO, MP_GREEN, MUTED, OK, WARN};
use crate::app::MpApp;
use crate::backend::{
    CanNodeHealth, CanNodeMode, Command, ConnectionKind, JoyButtonAction, JoystickMapping,
    SikRadio, TrackerStatus, VehicleType,
};
use crate::i18n::tr;
use egui::{Align2, Color32, FontId, Rect, RichText, Sense, Stroke, Ui, pos2, vec2};

/// Settings that must be identical on both radios for them to link.
pub const SIK_MUST_MATCH: [&str; 8] = [
    "NETID",
    "AIR_SPEED",
    "ECC",
    "MIN_FREQ",
    "MAX_FREQ",
    "NUM_CHANNELS",
    "LBT_RSSI",
    "MANCHESTER",
];

/// Names of settings that differ between local and remote although they must match.
pub fn sik_mismatches(local: &SikRadio, remote: &SikRadio) -> Vec<&'static str> {
    SIK_MUST_MATCH
        .iter()
        .copied()
        .filter(|n| local.get(n).is_some() && local.get(n) != remote.get(n))
        .collect()
}

/// Copy the must-match settings from local to remote.
pub fn sik_copy_required(local: &SikRadio, remote: &mut SikRadio) {
    for p in remote.params.iter_mut() {
        if SIK_MUST_MATCH.contains(&p.name.as_str()) {
            if let Some(v) = local.get(&p.name) {
                p.value = v;
            }
        }
    }
}

/// Approximate link budget hint from RSSI/noise (SiK reports ~ 0.5 dB per unit).
pub fn sik_fade_margin_db(rssi: u8, noise: u8) -> f32 {
    (rssi as f32 - noise as f32) / 1.9
}

/// Joystick button actions offered for a vehicle.
pub fn button_actions(vt: VehicleType) -> Vec<JoyButtonAction> {
    let mut v = vec![
        JoyButtonAction::None,
        JoyButtonAction::Arm,
        JoyButtonAction::Disarm,
        JoyButtonAction::DigicamControl,
        JoyButtonAction::MountMode,
    ];
    v.extend(
        vt.modes()
            .into_iter()
            .map(|m| JoyButtonAction::ChangeMode(m.to_owned())),
    );
    v.push(JoyButtonAction::DoSetRelay { relay: 0, on: true });
    v.push(JoyButtonAction::DoSetRelay {
        relay: 0,
        on: false,
    });
    v.push(JoyButtonAction::DoSetServo {
        channel: 9,
        pwm: 1900,
    });
    v.push(JoyButtonAction::DoSetServo {
        channel: 9,
        pwm: 1100,
    });
    v
}

pub const CHANNEL_NAMES: [&str; 8] = [
    "Roll", "Pitch", "Throttle", "Yaw", "RC 5", "RC 6", "RC 7", "RC 8",
];
pub const SUB_CHANNEL_NAMES: [&str; 8] = [
    "Pitch",
    "Roll",
    "Throttle (depth)",
    "Yaw",
    "Forward",
    "Lateral",
    "Camera pan",
    "Camera tilt",
];

pub struct HwState {
    pub joy_edit: Option<JoystickMapping>,
    pub sik_edit: Option<(SikRadio, Option<SikRadio>)>,
    pub can_bus: u8,
    pub can_param_edit: Vec<(String, f64)>,
    can_edit_target: Option<(u64, u8)>,
    pub tracker_kind: usize,
    pub tracker_port: String,
    pub tracker_baud: u32,
    pub tracker_udp: u16,
    pub tracker_yaw_pwm: u16,
    pub tracker_pitch_pwm: u16,
}

impl Default for HwState {
    fn default() -> Self {
        HwState {
            joy_edit: None,
            sik_edit: None,
            can_bus: 1,
            can_param_edit: Vec::new(),
            can_edit_target: None,
            tracker_kind: 0,
            tracker_port: String::new(),
            tracker_baud: 57600,
            tracker_udp: 14551,
            tracker_yaw_pwm: 1500,
            tracker_pitch_pwm: 1500,
        }
    }
}

impl HwState {
    pub fn tracker_connection(&self) -> ConnectionKind {
        if self.tracker_kind == 0 {
            ConnectionKind::Serial {
                port: self.tracker_port.clone(),
                baud: Some(self.tracker_baud),
            }
        } else {
            ConnectionKind::Udp {
                port: self.tracker_udp,
            }
        }
    }
}

pub fn on_file(app: &mut MpApp, r: FileResult) {
    if let FileResult::Picked { purpose, path } = r {
        let path = path.display().to_string();
        match purpose {
            FilePurpose::SikFirmware => app.send(Command::SikUploadFirmware(path)),
            FilePurpose::CanFirmware(node, session) => app.send(Command::CanUpdateFirmware {
                node,
                path,
                session,
            }),
            _ => {}
        }
    }
}

fn bar(ui: &mut Ui, value: f32, lo: f32, hi: f32, text: String, width: f32) {
    let (rect, _) = ui.allocate_exact_size(vec2(width, 16.0), Sense::hover());
    let p = ui.painter_at(rect);
    p.rect_filled(rect, 2.0, common::DARKER);
    let f = ((value - lo) / (hi - lo)).clamp(0.0, 1.0);
    p.rect_filled(
        Rect::from_min_max(
            rect.min,
            pos2(rect.left() + rect.width() * f, rect.bottom()),
        ),
        2.0,
        MP_GREEN,
    );
    p.text(
        rect.center(),
        Align2::CENTER_CENTER,
        text,
        FontId::monospace(10.0),
        Color32::WHITE,
    );
}

// ---------------------------------------------------------------------------------------------
// Joystick
// ---------------------------------------------------------------------------------------------

pub fn joystick(ui: &mut Ui, app: &mut MpApp) {
    let js = app.snap.joystick.clone();
    let vt = app.snap.vehicle.vehicle_type;
    common::section(ui, tr("Joystick"));
    ui.horizontal_wrapped(|ui| {
        let name = js
            .selected
            .and_then(|id| js.devices.iter().find(|d| d.id == id))
            .map(|d| d.name.clone())
            .unwrap_or_else(|| "— none —".into());
        egui::ComboBox::from_id_salt("joy_dev")
            .width(260.0)
            .selected_text(name)
            .show_ui(ui, |ui| {
                if ui
                    .selectable_label(js.selected.is_none(), "— none —")
                    .clicked()
                {
                    app.send(Command::JoystickSelect(None));
                }
                for d in &js.devices {
                    if ui
                        .selectable_label(
                            js.selected == Some(d.id),
                            format!("{} ({} axes, {} buttons)", d.name, d.axes, d.buttons),
                        )
                        .clicked()
                    {
                        app.send(Command::JoystickSelect(Some(d.id)));
                    }
                }
            });
        if ui.button(tr("⟳ Rescan")).clicked() {
            app.send(Command::JoystickRefresh);
        }
        let mut en = js.enabled;
        if ui
            .checkbox(&mut en, RichText::new("Enable (send RC override)").strong())
            .changed()
        {
            if en && !app.connected() {
                app.toasts.warn(tr(
                    "Connect to a vehicle first — joystick output goes to the vehicle",
                ));
            }
            app.send(Command::JoystickEnable(en));
        }
        if js.enabled {
            common::badge(
                ui,
                if js.mapping.manual_control {
                    "MANUAL_CONTROL active"
                } else {
                    "RC override active"
                },
                WARN,
            );
        }
    });
    if vt == VehicleType::Sub {
        ui.label(RichText::new("ArduSub: sticks are sent as MANUAL_CONTROL; buttons map to BTNn_FUNCTION on the vehicle.").color(MUTED));
    }
    let mut edit = app
        .setup
        .hw
        .joy_edit
        .take()
        .unwrap_or_else(|| js.mapping.clone());
    let edit = &mut edit;
    if vt == VehicleType::Sub {
        edit.manual_control = true;
    }
    let names = if vt == VehicleType::Sub {
        SUB_CHANNEL_NAMES
    } else {
        CHANNEL_NAMES
    };
    let n_axes = js.axes.len().max(
        js.selected
            .and_then(|id| js.devices.iter().find(|d| d.id == id))
            .map(|d| d.axes as usize)
            .unwrap_or(0),
    );
    ui.columns(2, |cols| {
        let ui = &mut cols[0];
        common::section(ui, tr("Axes → channels"));
        egui::Grid::new("joy_axes")
            .num_columns(6)
            .striped(true)
            .show(ui, |ui| {
                for h in [
                    tr("Channel"),
                    tr("Axis"),
                    "Rev",
                    "Expo",
                    tr("Deadzone"),
                    tr("Output"),
                ] {
                    ui.label(RichText::new(h).strong());
                }
                ui.end_row();
                for (i, ch) in edit.channels.iter_mut().enumerate() {
                    ui.label(names[i]);
                    let label = ch
                        .axis
                        .map(|a| format!("Axis {a}"))
                        .unwrap_or_else(|| "—".into());
                    egui::ComboBox::from_id_salt(("joyax", i))
                        .width(70.0)
                        .selected_text(label)
                        .show_ui(ui, |ui| {
                            ui.selectable_value(&mut ch.axis, None, "—");
                            for a in 0..n_axes.max(8) as u8 {
                                ui.selectable_value(&mut ch.axis, Some(a), format!("Axis {a}"));
                            }
                        });
                    ui.checkbox(&mut ch.reverse, "");
                    ui.add(egui::Slider::new(&mut ch.expo, 0.0..=1.0).show_value(false));
                    ui.add(
                        egui::DragValue::new(&mut ch.deadzone)
                            .range(0.0..=0.5)
                            .speed(0.005)
                            .max_decimals(2),
                    );
                    let pwm = js.output_pwm.get(i).copied().unwrap_or(1500);
                    bar(ui, pwm as f32, 1000.0, 2000.0, format!("{pwm}"), 110.0);
                    ui.end_row();
                }
            });
        if !js.axes.is_empty() {
            common::section(ui, tr("Raw axes"));
            for (i, a) in js.axes.iter().enumerate() {
                ui.horizontal(|ui| {
                    ui.label(format!("Axis {i}"));
                    bar(ui, *a, -1.0, 1.0, format!("{a:+.2}"), 200.0);
                });
            }
        }
        let ui = &mut cols[1];
        common::section(ui, tr("Buttons"));
        let actions = button_actions(vt);
        let n_buttons = js.buttons.len().max(edit.buttons.len()).max(8);
        edit.buttons.resize(n_buttons, JoyButtonAction::None);
        egui::Grid::new("joy_btn")
            .num_columns(3)
            .striped(true)
            .show(ui, |ui| {
                for (i, b) in edit.buttons.iter_mut().enumerate() {
                    let pressed = js.buttons.get(i).copied().unwrap_or(false);
                    ui.label(RichText::new(format!("Button {i}")).color(if pressed {
                        MP_GREEN
                    } else {
                        Color32::WHITE
                    }));
                    ui.label(
                        RichText::new(if pressed { "●" } else { "○" }).color(if pressed {
                            MP_GREEN
                        } else {
                            MUTED
                        }),
                    );
                    if vt == VehicleType::Sub {
                        ui.label(
                            RichText::new(format!("BTN{i}_FUNCTION"))
                                .monospace()
                                .color(MUTED),
                        );
                    } else {
                        egui::ComboBox::from_id_salt(("joybtn", i))
                            .width(180.0)
                            .selected_text(b.label())
                            .show_ui(ui, |ui| {
                                for a in &actions {
                                    if ui.selectable_label(a == b, a.label()).clicked() {
                                        *b = a.clone();
                                    }
                                }
                            });
                    }
                    ui.end_row();
                }
            });
        if vt == VehicleType::Sub {
            egui::Grid::new("sub_btn_params")
                .num_columns(3)
                .show(ui, |ui| {
                    for i in 0..edit.buttons.len().min(16) {
                        super::config::param_row(ui, app, &format!("BTN{i}_FUNCTION"), true);
                    }
                });
        }
    });
    let edit = edit.clone();
    app.setup.hw.joy_edit = Some(edit.clone());
    ui.horizontal(|ui| {
        if common::action_button(ui, tr("Save mapping")).clicked() {
            app.send(Command::JoystickSetMapping(edit));
        }
        if ui.button(tr("Revert")).clicked() {
            app.setup.hw.joy_edit = None;
        }
    });
}

// ---------------------------------------------------------------------------------------------
// SiK radio
// ---------------------------------------------------------------------------------------------

fn sik_column(ui: &mut Ui, id: &str, radio: &mut SikRadio, mismatched: &[&str]) {
    ui.label(
        RichText::new(format!(
            "{} — {} {}",
            radio.board, radio.version, radio.frequency
        ))
        .color(MUTED),
    );
    egui::Grid::new(id)
        .num_columns(2)
        .striped(true)
        .show(ui, |ui| {
            for p in radio.params.iter_mut() {
                let col = if mismatched.contains(&p.name.as_str()) {
                    BAD
                } else {
                    Color32::WHITE
                };
                ui.label(
                    RichText::new(format!("S{} {}", p.reg, p.name))
                        .monospace()
                        .color(col),
                );
                if !p.options.is_empty() {
                    egui::ComboBox::from_id_salt((id, p.reg))
                        .width(110.0)
                        .selected_text(p.value.to_string())
                        .show_ui(ui, |ui| {
                            for o in p.options.clone() {
                                ui.selectable_value(&mut p.value, o, o.to_string());
                            }
                        });
                } else {
                    let mut dv = egui::DragValue::new(&mut p.value);
                    if let Some((lo, hi)) = p.range {
                        dv = dv.range(lo..=hi);
                    }
                    ui.add(dv);
                }
                ui.end_row();
            }
        });
}

pub fn sik(ui: &mut Ui, app: &mut MpApp) {
    let st = app.snap.sik.clone();
    common::section(ui, tr("SiK Telemetry Radio"));
    ui.label(RichText::new(tr("Settings are read over the radio link with AT commands; disconnect MAVLink from the radio's serial port first.")).color(MUTED));
    ui.horizontal_wrapped(|ui| {
        if ui
            .add_enabled(st.busy.is_none(), egui::Button::new(tr("Load settings")))
            .clicked()
        {
            app.setup.hw.sik_edit = None;
            app.send(Command::SikLoad);
        }
        let can_save = app.setup.hw.sik_edit.is_some() && st.busy.is_none();
        if ui
            .add_enabled(
                can_save,
                egui::Button::new(RichText::new(tr("Save settings")).strong()),
            )
            .clicked()
        {
            if let Some((l, r)) = app.setup.hw.sik_edit.clone() {
                app.send(Command::SikSave {
                    local: l,
                    remote: r,
                });
            }
        }
        if ui
            .add_enabled(
                st.local.is_some(),
                egui::Button::new(tr("Reset to defaults")),
            )
            .clicked()
        {
            app.ask(
                tr("Reset radios"),
                tr("Restore factory defaults (AT&F) on both radios?"),
                vec![Command::SikResetDefaults],
            );
            app.setup.hw.sik_edit = None;
        }
        if ui
            .add_enabled(st.busy.is_none(), egui::Button::new(tr("Upload firmware…")))
            .clicked()
        {
            app.files.pick(
                FilePurpose::SikFirmware,
                false,
                "",
                common::FIRMWARE_FILTERS,
            );
        }
        if let Some(b) = &st.busy {
            ui.spinner();
            ui.label(b);
        }
    });
    if let Some(f) = st.upload_progress {
        ui.add(egui::ProgressBar::new(f).text(format!("Uploading {:.0}%", f * 100.0)));
    }
    if let Some(r) = st.rssi {
        ui.horizontal_wrapped(|ui| {
            ui.label(format!(
                "RSSI local {} / remote {}",
                r.local_rssi, r.remote_rssi
            ));
            ui.label(format!("noise {} / {}", r.local_noise, r.remote_noise));
            let fm = sik_fade_margin_db(r.local_rssi, r.local_noise)
                .min(sik_fade_margin_db(r.remote_rssi, r.remote_noise));
            ui.label(
                RichText::new(format!("fade margin ≈ {fm:.0} dB")).color(if fm > 20.0 {
                    OK
                } else if fm > 10.0 {
                    WARN
                } else {
                    BAD
                }),
            );
            ui.label(format!(
                "rx errors {}  fixed {}  txbuf {}%",
                r.rx_errors, r.fixed, r.tx_buffer_pct
            ));
        });
    }
    if app.setup.hw.sik_edit.is_none() {
        if let Some(l) = &st.local {
            app.setup.hw.sik_edit = Some((l.clone(), st.remote.clone()));
        }
    }
    let Some((local, remote)) = app.setup.hw.sik_edit.as_mut() else {
        ui.label(RichText::new(tr("Press Load settings")).color(MUTED));
        return;
    };
    let mism = remote
        .as_ref()
        .map(|r| sik_mismatches(local, r))
        .unwrap_or_default();
    if !mism.is_empty() {
        ui.label(
            RichText::new(format!(
                "⚠ These must match on both radios: {}",
                mism.join(", ")
            ))
            .color(BAD),
        );
    }
    let mut copy = false;
    ui.columns(2, |cols| {
        cols[0].label(RichText::new(tr("Local radio")).strong().color(MP_GREEN));
        sik_column(&mut cols[0], "sik_local", local, &mism);
        cols[1].horizontal(|ui| {
            ui.label(RichText::new(tr("Remote radio")).strong().color(MP_GREEN));
            copy = remote.is_some() && ui.small_button(tr("Copy required from local")).clicked();
        });
        match remote.as_mut() {
            Some(r) => sik_column(&mut cols[1], "sik_remote", r, &mism),
            None => {
                cols[1].label(
                    RichText::new("No remote radio answered (check NETID / power)").color(WARN),
                );
            }
        }
    });
    if copy {
        if let Some(r) = remote.as_mut() {
            sik_copy_required(local, r);
        }
    }
}

// ---------------------------------------------------------------------------------------------
// DroneCAN
// ---------------------------------------------------------------------------------------------

fn health_color(h: CanNodeHealth) -> Color32 {
    match h {
        CanNodeHealth::Ok => OK,
        CanNodeHealth::Warning => WARN,
        CanNodeHealth::Error | CanNodeHealth::Critical => BAD,
    }
}

pub fn dronecan(ui: &mut Ui, app: &mut MpApp) {
    let st = app.snap.dronecan.clone();
    let target = st.node_params.as_ref().map(|(node, _)| (st.session, *node));
    if app.setup.hw.can_edit_target != target {
        app.setup.hw.can_param_edit.clear();
        app.setup.hw.can_edit_target = target;
    }
    common::section(ui, "CAN ports (autopilot parameters)");
    egui::Grid::new("can_params").num_columns(3).show(ui, |ui| {
        for n in [
            "CAN_P1_DRIVER",
            "CAN_P1_BITRATE",
            "CAN_D1_PROTOCOL",
            "CAN_D1_UC_NODE",
        ] {
            super::config::param_row(ui, app, n, true);
        }
    });
    common::section(ui, tr("Nodes on the bus"));
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Bus"));
        ui.add(egui::DragValue::new(&mut app.setup.hw.can_bus).range(1..=2));
        if ui
            .add_enabled(app.connected(), egui::Button::new(tr("Start MAVCAN")))
            .on_hover_text("Forward CAN frames over MAVLink (CAN_FORWARD)")
            .clicked()
        {
            app.send(Command::CanStartBus(app.setup.hw.can_bus));
        }
        if ui
            .add_enabled(
                st.active_bus.is_some(),
                egui::Button::new("⟳ Refresh nodes"),
            )
            .clicked()
        {
            app.send(Command::CanRefreshNodes);
        }
        if let Some(b) = st.active_bus {
            common::badge(ui, &format!("bus {b} active"), OK);
        }
        if let Some(b) = &st.busy {
            ui.spinner();
            ui.label(b);
        }
    });
    if let Some((node, f)) = st.update_progress {
        ui.add(egui::ProgressBar::new(f).text(format!("Updating node {node}: {:.0}%", f * 100.0)));
    }
    if st.nodes.is_empty() {
        ui.label(
            RichText::new(if st.active_bus.is_some() {
                tr("No nodes seen yet")
            } else {
                tr("Start MAVCAN to list DroneCAN nodes")
            })
            .color(MUTED),
        );
    } else {
        egui::Grid::new("can_nodes")
            .num_columns(8)
            .striped(true)
            .show(ui, |ui| {
                for h in [
                    "ID",
                    tr("Name"),
                    tr("Mode"),
                    tr("Health"),
                    tr("Uptime"),
                    "SW",
                    "HW",
                    "",
                ] {
                    ui.label(RichText::new(h).strong());
                }
                ui.end_row();
                for n in &st.nodes {
                    ui.label(n.id.to_string());
                    ui.label(&n.name);
                    let mode_col = if n.mode == CanNodeMode::Operational {
                        Color32::WHITE
                    } else {
                        INFO
                    };
                    ui.label(RichText::new(format!("{:?}", n.mode)).color(mode_col));
                    ui.label(
                        RichText::new(format!("{:?}", n.health)).color(health_color(n.health)),
                    );
                    ui.label(crate::units::format_duration(n.uptime_s as f64));
                    ui.label(&n.sw_version);
                    ui.label(&n.hw_version);
                    ui.horizontal(|ui| {
                        if ui.small_button(tr("Params")).clicked() {
                            app.setup.hw.can_param_edit.clear();
                            app.send(Command::CanReadNodeParams(n.id));
                        }
                        if ui.small_button(tr("Restart")).clicked() {
                            app.send(Command::CanRestartNode(n.id));
                        }
                        if ui.small_button(tr("Update…")).clicked() {
                            app.files.pick(
                                FilePurpose::CanFirmware(n.id, st.session),
                                false,
                                "",
                                common::FIRMWARE_FILTERS,
                            );
                        }
                    });
                    ui.end_row();
                }
            });
    }
    if let Some((node, params)) = &st.node_params {
        common::section(ui, &format!("Node {node} parameters"));
        ui.horizontal(|ui| {
            if ui.button(tr("Refresh")).clicked() {
                app.send(Command::CanReadNodeParams(*node));
            }
            if ui
                .button(tr("Save to node"))
                .on_hover_text(tr("ExecuteOpcode SAVE: keep the values after a restart"))
                .clicked()
            {
                app.send(Command::CanSaveNodeParams(*node));
            }
            if ui
                .button(tr("Reset to defaults"))
                .on_hover_text(tr(
                    "ExecuteOpcode ERASE: defaults apply after the node restarts",
                ))
                .clicked()
            {
                app.send(Command::CanEraseNodeParams(*node));
            }
        });
        if app.setup.hw.can_param_edit.len() != params.len() {
            app.setup.hw.can_param_edit = params.clone();
        }
        let mut sends = Vec::new();
        egui::Grid::new("can_node_params")
            .num_columns(3)
            .striped(true)
            .show(ui, |ui| {
                for (i, (name, v)) in app.setup.hw.can_param_edit.iter_mut().enumerate() {
                    ui.label(RichText::new(name.as_str()).monospace());
                    ui.add(egui::DragValue::new(v).speed(0.1));
                    let changed = params
                        .get(i)
                        .is_some_and(|(_, orig)| (orig - *v).abs() > 1e-9);
                    if ui
                        .add_enabled(changed, egui::Button::new(tr("Save")).small())
                        .clicked()
                    {
                        sends.push(Command::CanSetNodeParam {
                            node: *node,
                            name: name.clone(),
                            value: *v,
                        });
                    }
                    ui.end_row();
                }
            });
        for c in sends {
            app.send(c);
        }
    }
}

// ---------------------------------------------------------------------------------------------
// Antenna tracker
// ---------------------------------------------------------------------------------------------

fn tracker_dial(ui: &mut Ui, t: &TrackerStatus) {
    let (rect, _) = ui.allocate_exact_size(vec2(220.0, 220.0), Sense::hover());
    let p = ui.painter_at(rect);
    let c = rect.center();
    let r = rect.width() * 0.45;
    p.circle_filled(c, r, common::DARKER);
    p.circle_stroke(c, r, Stroke::new(1.0, Color32::GRAY));
    for (a, l) in [(0.0f32, "N"), (90.0, "E"), (180.0, "S"), (270.0, "W")] {
        let d = vec2(a.to_radians().sin(), -a.to_radians().cos());
        p.text(
            c + d * (r - 10.0),
            Align2::CENTER_CENTER,
            l,
            FontId::proportional(12.0),
            MUTED,
        );
    }
    let needle = |deg: f32, len: f32, col: Color32, w: f32| {
        let d = vec2(deg.to_radians().sin(), -deg.to_radians().cos());
        p.line_segment([c, c + d * len], Stroke::new(w, col));
    };
    needle(t.target_yaw_deg, r * 0.9, WARN.gamma_multiply(0.7), 2.0);
    needle(t.yaw_deg, r * 0.8, MP_GREEN, 4.0);
    p.text(
        rect.center_bottom() - vec2(0.0, 4.0),
        Align2::CENTER_BOTTOM,
        format!(
            "yaw {:.0}° (→{:.0}°)  pitch {:.0}° (→{:.0}°)",
            t.yaw_deg, t.target_yaw_deg, t.pitch_deg, t.target_pitch_deg
        ),
        FontId::monospace(10.0),
        Color32::WHITE,
    );
}

pub fn tracker(ui: &mut Ui, app: &mut MpApp) {
    let t = app.snap.tracker.clone();
    common::section(ui, tr("Antenna Tracker"));
    ui.label(RichText::new(tr("A second MAVLink link to an ArduPilot AntennaTracker; it receives the vehicle position from the GCS.")).color(MUTED));
    ui.horizontal_wrapped(|ui| {
        let hw = &mut app.setup.hw;
        egui::ComboBox::from_id_salt("trk_kind")
            .selected_text(if hw.tracker_kind == 0 {
                "Serial"
            } else {
                "UDP"
            })
            .show_ui(ui, |ui| {
                ui.selectable_value(&mut hw.tracker_kind, 0, "Serial");
                ui.selectable_value(&mut hw.tracker_kind, 1, "UDP");
            });
        if hw.tracker_kind == 0 {
            let ports = app.snap.serial_ports.clone();
            egui::ComboBox::from_id_salt("trk_port")
                .selected_text(if hw.tracker_port.is_empty() {
                    "port".to_owned()
                } else {
                    hw.tracker_port.clone()
                })
                .show_ui(ui, |ui| {
                    for p in ports {
                        ui.selectable_value(&mut hw.tracker_port, p.name.clone(), p.name);
                    }
                });
            egui::ComboBox::from_id_salt("trk_baud")
                .selected_text(hw.tracker_baud.to_string())
                .show_ui(ui, |ui| {
                    for b in [9600u32, 57600, 115200] {
                        ui.selectable_value(&mut hw.tracker_baud, b, b.to_string());
                    }
                });
        } else {
            ui.add(egui::DragValue::new(&mut hw.tracker_udp).prefix("port "));
        }
        if t.connected {
            if ui.button(tr("Disconnect")).clicked() {
                app.send(Command::TrackerDisconnect);
            }
            common::badge(ui, &format!("connected {}", t.link), OK);
        } else if common::action_button(ui, tr("Connect tracker")).clicked() {
            let k = app.setup.hw.tracker_connection();
            app.send(Command::TrackerConnect(k));
        }
    });
    if !t.connected {
        return;
    }
    ui.horizontal_top(|ui| {
        tracker_dial(ui, &t);
        ui.vertical(|ui| {
            ui.horizontal_wrapped(|ui| {
                ui.label(tr("Mode"));
                for m in TrackerStatus::MODES {
                    if ui.selectable_label(t.mode == m, m).clicked() {
                        app.send(Command::TrackerSetMode(m.into()));
                    }
                }
            });
            ui.label(format!(
                "Tracker at {:.6}, {:.6}, {}",
                t.lat,
                t.lon,
                app.settings.units.alt(t.alt_m)
            ));
            if ui.button(tr("Set tracker home = vehicle home")).clicked() {
                app.send(Command::TrackerSetHomeHere);
            }
            ui.label(format!(
                "Servo PWM: yaw {}  pitch {}",
                t.yaw_pwm, t.pitch_pwm
            ));
            common::section(ui, tr("Servo test"));
            let hw = &mut app.setup.hw;
            ui.add(egui::Slider::new(&mut hw.tracker_yaw_pwm, 1000..=2000).text(tr("yaw PWM")));
            ui.add(egui::Slider::new(&mut hw.tracker_pitch_pwm, 1000..=2000).text(tr("pitch PWM")));
            let (y, p) = (hw.tracker_yaw_pwm, hw.tracker_pitch_pwm);
            if ui.button(tr("Move servos")).clicked() {
                app.send(Command::TrackerServoTest {
                    yaw_pwm: y,
                    pitch_pwm: p,
                });
            }
        });
    });
    if !t.params.is_empty() {
        common::section(ui, tr("Tracker parameters"));
        let mut sends = Vec::new();
        egui::Grid::new("trk_params")
            .num_columns(2)
            .striped(true)
            .show(ui, |ui| {
                for (n, v) in &t.params {
                    ui.label(RichText::new(n).monospace());
                    let mut x = *v;
                    let r = ui.add(egui::DragValue::new(&mut x).speed(0.1));
                    if (r.drag_stopped() || r.lost_focus()) && (x - v).abs() > 1e-9 {
                        sends.push(Command::TrackerSetParam {
                            name: n.clone(),
                            value: x,
                        });
                    }
                    ui.end_row();
                }
            });
        for c in sends {
            app.send(c);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::backend::SikParam;

    fn radio(netid: i64) -> SikRadio {
        let mk = |reg, name: &str, value| SikParam {
            reg,
            name: name.into(),
            value,
            options: vec![],
            range: None,
        };
        SikRadio {
            params: vec![
                mk(3, "NETID", netid),
                mk(2, "AIR_SPEED", 64),
                mk(4, "TXPOWER", 20),
            ],
            ..Default::default()
        }
    }

    #[test]
    fn sik_matching() {
        let l = radio(25);
        let mut r = radio(26);
        r.params[2].value = 11; // TXPOWER may differ
        assert_eq!(sik_mismatches(&l, &r), vec!["NETID"]);
        sik_copy_required(&l, &mut r);
        assert!(sik_mismatches(&l, &r).is_empty());
        assert_eq!(r.get("TXPOWER"), Some(11));
        assert!(sik_fade_margin_db(180, 40) > 60.0);
    }

    #[test]
    fn button_actions_follow_vehicle_modes() {
        let rover = button_actions(VehicleType::Rover);
        assert!(rover.contains(&JoyButtonAction::ChangeMode("Hold".into())));
        assert!(
            !rover.contains(&JoyButtonAction::ChangeMode("Loiter".into()))
                || VehicleType::Rover.modes().contains(&"Loiter")
        );
        assert!(
            button_actions(VehicleType::Copter)
                .contains(&JoyButtonAction::ChangeMode("PosHold".into()))
        );
    }

    #[test]
    fn tracker_connection_kind() {
        let mut h = HwState::default();
        assert!(matches!(
            h.tracker_connection(),
            ConnectionKind::Serial {
                baud: Some(57600),
                ..
            }
        ));
        h.tracker_kind = 1;
        assert_eq!(h.tracker_connection(), ConnectionKind::Udp { port: 14551 });
    }
}
